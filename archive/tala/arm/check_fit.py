"""Does it go together and move. Parts running into each other, screws, tools, gear teeth, and every joint through its whole range."""
import itertools
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import cadquery as cq
import numpy as np
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN
from scipy.spatial import cKDTree

import dims as D
from look import soup
from model import HEADS, NUTS, Arm, REST, frames, place, tooth_line, vec

MIN = 0.5  # cubic mm that count as a hit
LEVEL = np.radians([0, -30, 75, 0, 20, 0])


def bb(s):
    b = s.BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax])


def near(a, b, gap=0.0):
    return (a[:3] < b[3:] + gap).all() and (b[:3] < a[3:] + gap).all()


GEARS = {'floor': 'turn pinion', 'hub': 'lift pinion', 'crank gear': 'elbow pinion', 'roll gear': 'roll pinion', 'cradle': 'bend pinion', 'finger l': 'grip pinion', 'finger r': 'grip pinion'}


def meant(a, b, screws):
    """Pairs that are meant to overlap: a screw with its own thread, teeth that mesh, a rod that cuts its thread in an eye."""
    for x, y in ((a, b), (b, a)):
        s = screws.get(x)
        if s and (y == s.into or y == f'nut {x}' or s.into == 'set' and y in s.through + ['roll shaft']):
            return True
        if x in GEARS and y.startswith(GEARS[x]):
            return True  # checked tooth by tooth below
        if x == 'link rod' and y.startswith('eye'):
            return True
    return False


A = V = None


def arm():
    global A
    if A is None:
        A = Arm()
    return A


class View:
    """The arm in one pose, with its screws moved along."""

    def __init__(self, a, q, grip=20.0):
        f = frames(q, grip)
        self.parts = {p.name: p for p in place(a, q, grip)}
        self.screws = [replace(s, p=f[s.link][0] @ s.p + f[s.link][1], dir=f[s.link][0] @ s.dir) for s in a.screws]


def view():
    global V
    if V is None:
        V = View(arm(), LEVEL)
    return V


def hits_of(P, screws, only=None):
    B = [bb(p.shape) for p in P]
    out = []
    for i, j in itertools.combinations(range(len(P)), 2):
        a, c = P[i], P[j]
        if only and not (a.name in only or c.name in only) or not near(B[i], B[j], -1e-3) or meant(a.name, c.name, screws):
            continue
        v = a.shape.intersect(c.shape).Volume()
        if v > MIN:
            out.append((a.name, c.name, round(v, 1)))
    return out


def hits(args):
    k, n, q, grip = args
    a = arm()
    P = place(a, q, grip)
    S = {s.name: s for s in a.screws}
    B = [bb(p.shape) for p in P]
    out, m = [], 0
    for i, j in itertools.combinations(range(len(P)), 2):
        if not near(B[i], B[j], -1e-3) or meant(P[i].name, P[j].name, S):
            continue
        m += 1
        if m % n == k:
            v = P[i].shape.intersect(P[j].shape).Volume()
            if v > MIN:
                out.append((P[i].name, P[j].name, round(v, 1)))
    return out


def ring(s):
    u = np.cross(s.dir, [1, 0, 0] if abs(s.dir[0]) < 0.9 else [0, 1, 0])
    u /= np.linalg.norm(u)
    return u, np.cross(s.dir, u)


class Near:
    """Which points near a screw are inside a part, asked of a small piece of the part."""

    def __init__(self, p, s):
        c = p.shape.intersect(cq.Solid.makeCylinder(12.0, s.L + 16, vec(s.p - s.dir * 8), vec(s.dir)))
        self.k = []
        for b in c.Solids():
            k = BRepClass3d_SolidClassifier(b.wrapped)
            self.k.append(k)

    def __call__(self, q):
        for k in self.k:
            k.Perform(gp_Pnt(*map(float, q)), 1e-4)
            if k.State() == TopAbs_IN:
                return True
        return False


def screws(a, only=()):
    """Under every head there has to be something, through every part a hole, and at the end enough thread."""
    bad = []
    for s in a.screws:
        if only and not any(s is o for o in only):
            continue
        u, v = ring(s)
        seen = {}

        def inside(p, q):
            if p.name not in seen:
                seen[p.name] = Near(p, s)
            return seen[p.name](q)

        around = lambda z, r, n=12: [s.p + s.dir * z + r * (np.cos(t) * u + np.sin(t) * v) for t in np.linspace(0, 2 * np.pi, n, endpoint=False)]
        need = [a.parts[n] for n in s.through]
        if s.into != 'set':
            r = (s.d / 2 + HEADS[s.d][0] / 2) / 2
            seat = sum(any(inside(p, q) for p in need) for q in around(0.1, r))
            if seat < 8:
                bad.append((s.name, f'head seat {seat}/12 on {s.through}'))
        for p in need:
            depth = np.linspace(0.2, s.L - 0.2, 50)
            rim = [any(inside(p, q) for q in around(z, s.d / 2 + 1.4, 8)) for z in depth]
            core = [any(inside(p, q) for q in [s.p + s.dir * z] + around(z, 0.44 * s.d, 6)) for z in depth]
            own = s.into == p.name or s.into == 'set' or s.tap
            if not any(rim):
                bad.append((s.name, f'does not pass through {p.name}'))
            if any(core) and not own:
                bad.append((s.name, f'no hole in {p.name}'))
        e = s.L - s.grip
        least = {2: 3.0, 3: 2.0, 4: 3.0, 5: 3.8, 8: 4.7}[s.d] if not s.tap else 1.2 * s.d
        if e < least - 1e-6:
            bad.append((s.name, f'only {e:.1f} mm of thread in {s.into} from {s.through}'))
        if s.into in a.parts and a.parts[s.into].sku.startswith('STS') and e > {2: 5.0, 3: 2.6}[s.d]:
            bad.append((s.name, f'bottoms in {s.into}'))
        if s.tap:
            p = a.parts[s.into]
            got = np.mean([np.mean([inside(p, q) for q in around(z, s.d / 2 + 0.25, 8)]) for z in np.linspace(s.grip + 0.5, s.L - 0.5, 12)])
            if got < 0.8:
                bad.append((s.name, f'{100 * got:.0f}% of its thread in {s.into}'))
        elif s.into in a.parts:
            p = a.parts[s.into]
            got = np.mean([any(inside(p, q) for q in around(z, s.d / 2 + 0.5, 8)) for z in np.linspace(s.grip + 0.2, min(s.L, s.grip + 2.4) - 0.1, 8)])
            if got < 0.6 or any(inside(p, s.p + s.dir * z) for z in np.linspace(s.grip + 0.3, s.L - 0.3, 6)):
                bad.append((s.name, f'misses {s.into}'))
        if s.nut:  # two opposite flats have to sit against the part, or a wrench has to reach it
            f, t = NUTS[s.d]
            z = s.grip + t / 2
            held = any(sum(inside(p, q) for q in around(z, f / np.sqrt(3) + 0.9, 36)) >= 12 for p in need)
            if not held and f'nut {s.name}' not in OPEN(a):
                bad.append((s.name, 'its nut is not held and no wrench is listed for it'))
            back = [any(inside(p, q) for p in need + [a.parts[w] for w in [f'washer {s.name}'] if w in a.parts]) for q in around(s.grip - 0.15, (s.d / 2 + f / 2) / 2)]
            if sum(back) < 7:
                bad.append((s.name, f'nut seat {sum(back)}/12'))
    return bad


def OPEN(a):
    """Nuts a wrench holds: under the two flange bearings, the clamp, and on the bolts' far ends."""
    return {f'nut {s.name}' for s in a.screws if s.nut and any('turn bearing' in n for n in s.through)}


# the order it is built in. a part takes the stage of the longest name that starts its own
STAGES = [('bracket', ('bracket', 'turn bearing')), ('turn servos', ('turn servo', 'turn pinion')), ('cheeks', ('cheek', 'lift servo', 'elbow servo', 'lift pinion', 'elbow pinion')), ('floor', ('floor', 'turn shaft', 'tie')), ('crank', ('crank', 'eye near', 'eye bearing near', 'link rod')),
          ('roll', ('roll gear', 'roll shaft', 'yoke')), ('fork', ('fork', 'roll servo', 'roll pinion', 'roll bearing', 'eye far', 'eye bearing far')), ('roll in', ('collar',)), ('wrist servo', ('bend servo', 'bend pinion')), ('upper arm', ('hub', 'tube', 'tongue', 'elbow bearing')),
          ('hand servo', ('cradle', 'hand servo')), ('wrist', ('bend bearing',)), ('palm', ('palm', 'hand bearing')), ('gripper', ('grip servo', 'grip pinion')), ('fingers', ('finger', 'slide', 'pad', 'grip rod')), ('cover', ('cover',)),
          ('elbow', ('elbow shaft', 'elbow cap', 'elbow spacer')), ('shoulder', ('lift shaft', 'cap')), ('on the panel', ())]
# what is on the bench at that stage. stages not listed have everything from the stages before them
BENCH = {'bracket': ('bracket', 'turn bearing'), 'turn servos': ('bracket', 'turn'), 'cheeks': ('cheek', 'lift servo', 'lift pinion', 'elbow servo', 'elbow pinion'), 'floor': ('floor', 'turn shaft', 'tie', 'cheek', 'lift servo', 'lift pinion', 'elbow servo', 'elbow pinion'), 'crank': ('crank', 'eye near', 'eye bearing near', 'link rod'), 'roll': ('roll gear', 'roll shaft', 'yoke'), 'fork': ('fork', 'roll servo', 'roll pinion', 'roll bearing', 'eye far', 'eye bearing far', 'link rod'),
         'roll in': ('fork', 'roll', 'eye', 'link rod', 'collar', 'yoke'), 'wrist servo': ('yoke', 'roll gear', 'roll shaft', 'bend'), 'upper arm': ('hub', 'tube', 'tongue'), 'hand servo': ('cradle', 'hand servo'), 'palm': ('cradle', 'hand', 'palm', 'yoke', 'bend')}


def stage(name):
    best = (-1, 0)
    for i, (_, keys) in enumerate(STAGES):
        for k in keys:
            if name.startswith(k) and len(k) > best[1]:
                best = (i, len(k))
    return best[0]


def access(a):
    """Heads an L key cannot reach when their turn comes. A part with a bench list only has those parts round it."""
    B = {n: bb(p.shape) for n, p in a.parts.items()}
    out = []
    for s in a.screws:
        hh = HEADS[s.d][1]
        r, L = {2: (1.5, 45), 3: (1.3, 45), 4: (1.9, 25), 5: (2.4, 28), 8: (2.9, 28)}[s.d]
        tool = cq.Solid.makeCylinder(r, L, vec(s.p - s.dir * (hh + 0.2)), vec(-s.dir))
        tb, first = bb(tool), s.through[0]
        turn = max(stage(n) for n in s.through + ([s.into] if s.into in a.parts else []))
        bench = BENCH.get(STAGES[turn][0])
        for n, q in a.parts.items():
            if q.kind in ('screw', 'nut') or n in s.through or not near(tb, B[n]) or stage(n) > turn:
                continue
            if bench and not n.startswith(bench) or s.d == 2 and n == s.into.replace('servo', 'pinion'):
                continue  # a servo goes on before its pinion
            if q.shape.intersect(tool).Volume() > 1:
                out.append((s.name, first, n))
                break
    return out


HELD = {'shim': 'on the shaft', 'elbow spacer': 'on the elbow shaft', 'lift shaft': 'the two caps', 'elbow shaft': 'the two caps', 'grip rod': 'two screws in the palm', 'slide': 'pressed in, the finger closes over it', 'pad': 'glue', 'turn shaft': 'the clamp in the floor and the bearings\' own set screws', 'roll shaft': 'set screws in the yoke and the collar',
        'link rod': 'its own thread in both eyes', 'hub bearing': 'pressed in', 'elbow bearing': 'pressed in', 'crank bearing': 'pressed in', 'roll bearing': 'pressed in', 'hand bearing': 'pressed in, behind the palm', 'eye near': 'bolt through its bearing', 'eye far': 'bolt through its bearing', 'finger': 'slides on the rod', 'tube': '', 'tie': '', 'hand servo': '', 'turn servo': ''}


def loose(a):
    touched = {n for s in a.screws for n in s.through + [s.into]}
    return [p.name for p in a.parts.values() if p.kind not in ('screw', 'nut') and p.name not in touched and not any(p.name.startswith(k) for k in HELD)]


def stack():
    """Along each shaft the parts have to fit with room, and nothing that turns may rub."""
    bad = []
    g = D.SERVO['seat']
    for what, got, lo, hi in (('gear A to left cheek, two 1 mm shims', D.CL[0] - D.GA[1], 2.0, 2.0), ('hub to crank gear, two shims', -D.HUB + 18.0, 2.0, 2.0), ('crank gear to right cheek, two shims', D.GB[0] - D.CR[1], 2.0, 2.0), ('elbow, tongue to left cheek, two shims', D.FK_L[0] - 15, 2.0, 2.0),
                              ('link pin head to the hub', -D.HUB - (D.EYE[0] + 7.5 + HEADS[8][1]), 0.8, 6.0), ('eye to crank gear', D.EYE[0] - D.GB[1], 2.0, 6.0), ('eye to fork', D.EYE[0] - D.FK_R[1], 1.0, 4.0), ('lift pinion tooth overlap', min(D.GA[1], D.CL[1] - g - 4.1) - max(D.GA[0], D.CL[1] - g - 19.1), 12.0, 15.0),
                              ('elbow pinion tooth overlap', min(D.GB[1], D.CR[0] + g + 19.1) - max(D.GB[0], D.CR[0] + g + 4.1), 12.0, 15.0), ('turn pinion tooth overlap', min(D.GC[1], D.TOP[0] + g + 19.1) - max(D.GC[0], D.TOP[0] + g + 4.1), 12.0, 15.0), ('turning gear to bracket', D.GC[0] - D.TOP[1], 2.5, 5.0),
                              ('roll pinion tooth overlap', min(D.GD[1], 112 + g + 19.1) - max(D.GD[0], 112 + g + 4.1), 12.0, 15.0), ('bend pinion tooth overlap', min(D.GE[1], 12 + g + 19.1) - max(D.GE[0], 12 + g + 4.1), 12.0, 15.0), ('grip pinion to rack overlap', min(27.0, 6 + g + 19.1) - max(15.0, 6 + g + 4.1), 11.0, 15.0),
                              ('horn inside its plate, 7 mm plates', 7 - g - D.SERVO['horn_t'] + D.SERVO['horn_t'], 3.0, 4.0), ('turn shaft past the low bearing', -(D.FLOOR[1] + 15 - D.TURN_L) - (-(D.LOW[0]) + D.KFL['H']), 1.0, 12.0), ('finger travel to the end of the rod blocks', 66 - 26.4 - D.TRAVEL, 0.3, 2.0)):
        ok = lo - 1e-6 <= got <= hi + 1e-6
        print(f'  {"ok  " if ok else "FAIL"} {what}: {got:.2f} mm ({lo:g} to {hi:g})')
        bad += [] if ok else [what]
    return bad


def poly(n):
    from shapely.geometry import Polygon
    P = [(r * np.cos(2 * np.pi * k / n + a), r * np.sin(2 * np.pi * k / n + a)) for k in range(n) for r, a in tooth_line(n, 12)]
    return Polygon(P)


def teeth(off=0.0):
    """Every gear pair rolled through one tooth in the plane: they must never overlap, and one tooth must hand over before the last lets go. off moves the pinion in or out."""
    from shapely.affinity import rotate, translate
    bad = []
    pin = poly(D.N1)
    for name, n in (('turn', D.N_TURN), ('lift', D.N_LIFT), ('elbow', D.N_ELBOW), ('roll', D.N_ROLL), ('bend', D.N_BEND)):
        big, c = poly(n), D.M * (D.N1 + n) / 2 + off
        over, play = 0.0, []
        for k in range(6):
            t = 360 / D.N1 * k / 6
            g = rotate(big, -t * D.N1 / n, origin=(0, 0), use_radians=False)
            base = 180 + 180 / D.N1 + t if n % 2 == 0 else 180 + t
            best = None
            for s in np.linspace(-2.5, 2.5, 51):  # how far the pinion turns before both sides touch
                p = translate(rotate(pin, base + s, origin=(0, 0)), c, 0)
                if best is None or p.intersection(g).area < best[0]:
                    best = (p.intersection(g).area, s)
            free = [s for s in np.linspace(-2.5, 2.5, 101) if translate(rotate(pin, base + s, origin=(0, 0)), c, 0).intersection(g).area < 2e-3]
            over, play = max(over, best[0]), play + [len(free) * 0.05]
        a = np.radians(20)
        rb = lambda N: D.M * N / 2 * np.cos(a)
        ra = lambda N: D.M * N / 2 + D.M
        cw = np.arccos(min(1, D.M * (D.N1 + n) / 2 * np.cos(a) / c))
        ratio = (np.sqrt(ra(D.N1) ** 2 - rb(D.N1) ** 2) + np.sqrt(ra(n) ** 2 - rb(n) ** 2) - c * np.sin(cw)) / (np.pi * D.M * np.cos(a))
        lim = np.degrees(np.mean(play) / 57.3 * D.N1 / n)
        ok = over < 5e-3 and ratio > 1.3 and min(play) > 0.05 and np.mean(play) < 2.0
        if not off:
            print(f'  {"ok  " if ok else "FAIL"} {name}, {D.N1} and {n} teeth, {c:.0f} mm apart: overlap {over:.4f} mm2, {ratio:.2f} teeth in contact, the pinion can move {np.mean(play):.2f} deg, the joint {lim:.3f} deg')
        bad += [] if ok else [name]
    return bad


# --- the whole range, with points spread over every surface
STEP = 1.6
SKIP = [('pinion', 'floor'), ('pinion', 'hub'), ('pinion', 'crank gear'), ('pinion', 'roll gear'), ('pinion', 'cradle'), ('pinion', 'finger')]
TOUCH = {('base', 'head'): ('turn bearing', 'turn shaft', 'turn pinion', 'M3'), ('head', 'upper'): ('lift shaft', 'hub bearing', 'lift pinion', 'M3'), ('head', 'crank'): ('lift shaft', 'crank bearing', 'elbow pinion', 'M3'), ('upper', 'crank'): ('hub bearing', 'crank bearing'),
         ('crank', 'link'): ('eye bearing', 'M8'), ('link', 'fore'): ('eye bearing', 'M8'), ('upper', 'fore'): ('elbow',), ('fore', 'roll'): ('roll bearing', 'roll shaft', 'roll pinion', 'collar', 'M3'), ('roll', 'cradle'): ('bend bearing', 'bend pinion', 'M5', 'M3'), ('cradle', 'hand'): ('hand bearing', 'hand servo', 'M3', 'M2')}


def points(shape, step=STEP):
    v, f = soup(shape, 0.3, 0.3)
    v = v * 1000
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
    n = np.maximum(1, np.ceil(area / (step * step) * 1.6)).astype(int)
    i = np.repeat(np.arange(len(f)), n)
    rng = np.random.default_rng(0)
    r = rng.random((len(i), 2))
    r[r.sum(1) > 1] = 1 - r[r.sum(1) > 1]
    return np.concatenate([a[i] + (b - a)[i] * r[:, :1] + (c - a)[i] * r[:, 1:], v])


CLOUD = {}


def cloud(a):
    if not CLOUD:
        for p in a.parts.values():
            CLOUD.setdefault(p.link, []).append((p.name, points(p.shape)))
    return CLOUD


def gap(C, f, l1, l2, skip=()):
    ok = lambda n: not any(n.startswith(k) or k == n.split('x')[0] for k in skip)
    A_ = [(R, o, p) for R, o, p in [(*f[l1], x) for n, x in C[l1] if ok(n)]]
    B_ = [(R, o, p) for R, o, p in [(*f[l2], x) for n, x in C[l2] if ok(n)]]
    P, Q = np.concatenate([p @ R.T + o for R, o, p in A_]), np.concatenate([p @ R.T + o for R, o, p in B_])
    lo, hi = np.maximum(P.min(0), Q.min(0)) - 8, np.minimum(P.max(0), Q.max(0)) + 8
    P, Q = P[((P > lo) & (P < hi)).all(1)], Q[((Q > lo) & (Q < hi)).all(1)]
    if not len(P) or not len(Q):
        return 9.0, None
    d, i = cKDTree(Q).query(P, distance_upper_bound=9.0)
    k = int(np.argmin(d))
    return (float(min(d[k], 9.0)), P[k])


def grid(i, n):
    return np.linspace(*D.LIMITS[i], n)


def sweeps():
    """(pair, poses) for the neighbors, through everything that changes how they sit."""
    z = np.zeros(6)
    mk = lambda **k: np.array([k.get(f'q{i + 1}', REST[i]) for i in range(6)])
    J23 = [mk(q2=a, q3=b) for a in grid(1, 17) for b in grid(2, 14)]
    return [(('base', 'head'), [mk(q1=a) for a in grid(0, 43)]), (('head', 'upper'), [mk(q2=a) for a in grid(1, 33)]), (('head', 'crank'), J23), (('head', 'link'), J23), (('upper', 'crank'), [mk(q3=b) for b in grid(2, 28)]), (('upper', 'link'), [mk(q3=b) for b in grid(2, 28)]),
            (('crank', 'link'), [mk(q3=b) for b in grid(2, 28)]), (('link', 'fore'), [mk(q3=b) for b in grid(2, 28)]), (('upper', 'fore'), [mk(q3=b) for b in grid(2, 28)]), (('fore', 'roll'), [mk(q4=a) for a in grid(3, 69)]), (('link', 'roll'), [mk(q3=b, q4=a) for b in grid(2, 14) for a in grid(3, 18)]),
            (('roll', 'cradle'), [mk(q5=a) for a in grid(4, 39)]), (('cradle', 'hand'), [mk(q6=a) for a in grid(5, 69)]), (('roll', 'hand'), [mk(q5=a, q6=b) for a in grid(4, 20) for b in grid(5, 35)]), (('cradle', 'finger l'), [mk(q6=a) for a in grid(5, 35)]), (('cradle', 'finger r'), [mk(q6=a) for a in grid(5, 35)]),
            (('roll', 'finger l'), [mk(q5=a, q6=b) for a in grid(4, 20) for b in grid(5, 35)]), (('roll', 'finger r'), [mk(q5=a, q6=b) for a in grid(4, 20) for b in grid(5, 35)])]


def sweep(job):
    (l1, l2), Q = job
    C = cloud(arm())
    best = (9.0, None, None)
    for q in Q:
        for g in (0.0, D.TRAVEL) if 'finger' in l2 else (0.0,):
            d, p = gap(C, frames(q, g), l1, l2, TOUCH.get((l1, l2), ()))
            if d < best[0]:
                best = (d, q, p)
    return (l1, l2), len(Q), best


def rest(seed):
    """Random poses over the whole range: how many have the arm hitting itself, and which links."""
    rng = np.random.default_rng(seed)
    a = arm()
    C = cloud(a)
    n, hit, who = 0, 0, {}
    far = [('base', l) for l in ('upper', 'crank', 'link', 'fore', 'roll', 'cradle', 'hand', 'finger l', 'finger r')] + [('head', l) for l in ('fore', 'roll', 'cradle', 'hand', 'finger l', 'finger r')] + \
          [('upper', l) for l in ('roll', 'cradle', 'hand', 'finger l', 'finger r')] + [('link', l) for l in ('roll', 'cradle', 'hand', 'finger l', 'finger r')] + [('fore', l) for l in ('cradle', 'hand', 'finger l', 'finger r')]
    thin = {k: [(n_, p[::2]) for n_, p in v] for k, v in C.items()}
    for _ in range(60):
        q = rng.uniform(*D.LIMITS.T)
        f = frames(q, 20.0)
        bad = [p for p in far if gap(thin, f, *p)[0] < 1.6]
        n += 1
        hit += bool(bad)
        for p in bad:
            who[p] = who.get(p, 0) + 1
    return n, hit, who


def planted(a):
    """Mistakes put in on purpose. Each has to be caught, or a clean result means nothing."""
    from cadquery import Location, Vector
    S = {s.name: s for s in a.screws}

    def moved(names, v, look):
        old = {n: a.parts[n].shape for n in names}
        for n in names:
            a.parts[n].shape = old[n].moved(Location(Vector(*v)))
        r = look()
        for n in names:
            a.parts[n].shape = old[n]
        return r

    def longer(pick, L):
        s = next(s for s in a.screws if pick(s))
        old, s.L = s.L, float(L)
        r = len(screws(a, [s]))
        s.L = old
        return r

    def local(names):
        P = [p for p in a.parts.values() if p.link in {a.parts[n].link for n in names}]
        return len(hits_of(P, S, set(names)))

    def wide(i, hi, pair, skip=True):
        C, n = cloud(arm()), 0
        for t in np.linspace(D.LIMITS[i][1], np.radians(hi), 12):
            q = np.array(REST)
            q[i] = t
            n += gap(C, frames(q, 0.0), *pair, TOUCH.get(pair, ()))[0] < 0.9
        return n

    sv = lambda n: [s for s in a.screws if n in s.through + [s.into]]
    cases = [('a lift servo 3 mm toward the back', lambda: moved(['lift servo top'], (-3, 0, 0), lambda: len(screws(a, sv('lift servo top'))))), ('a cheek 2 mm in', lambda: moved(['cheek l'], (0, -2, 0), lambda: local(['cheek l']) + len(screws(a, sv('cheek l'))))),
             ('a pinion turned the wrong way round, 4 mm into its plate', lambda: moved(['roll pinion'], (-4, 0, 0), lambda: local(['roll pinion']))), ('a servo screw 12 mm long', lambda: longer(lambda s: s.d == 2, 12)), ('a horn screw 25 mm long', lambda: longer(lambda s: s.d == 3 and s.L == 20, 25)),
             ('a tube bolt 30 mm long', lambda: longer(lambda s: s.into == 'nut' and 'tube' in s.through, 30)), ('the gripper servo 2 mm forward', lambda: moved(['grip servo'], (2, 0, 0), lambda: local(['grip servo']) + len(screws(a, sv('grip servo'))))),
             ('the hand bearing 2 mm back', lambda: moved(['hand bearing'], (-2, 0, 0), lambda: local(['hand bearing']))), ('gear pairs 1 mm too close', lambda: len(teeth(-1.0))), ('gear pairs 1.5 mm too far apart', lambda: len(teeth(1.5))),
             ('the elbow bent to 172 degrees', lambda: wide(2, 172, ('upper', 'fore'))), ('the wrist bent to 130 degrees', lambda: wide(4, 130, ('roll', 'cradle')) + wide(4, 130, ('roll', 'hand'))), ('the upper arm down to 100 degrees', lambda: wide(1, 100, ('head', 'upper'))),
             ('the forearm left without its bearings', lambda: (lambda o: (a.parts.pop('tongue'), len(loose_without(a)), a.parts.__setitem__('tongue', o))[1])(a.parts['tongue']))]
    missed = 0
    for name, look in cases:
        n = look()
        print(f'  planted: {name}: ' + (f'caught, {n} problems' if n else 'MISSED'), flush=True)
        missed += not n
    return missed


def loose_without(a):
    return [s.name for s in a.screws if any(n not in a.parts for n in s.through)]


def main():
    a = arm()
    print(f'{len(a.parts)} parts: {sum(p.kind == "print" for p in a.parts.values())} printed, {sum(p.kind == "bought" for p in a.parts.values())} bought, {sum(p.kind == "cut" for p in a.parts.values())} cut from bar or tube, {len(a.screws)} screws, {sum(p.kind == "nut" for p in a.parts.values())} nuts')
    v = view()
    bad = screws(v)
    print('screws with a problem:', len(bad))
    for b in bad[:60]:
        print('  ', *b)
    print('ALONG THE SHAFTS')
    st = stack()
    print('GEAR TEETH')
    te = teeth()
    total = 0
    poses = [('drawn', LEVEL, 10.0), ('rest', REST, 0.0), ('stretched', np.radians([0, 0, 15, 0, 0, 0]), D.TRAVEL), ('folded', np.array([0, -1.57, D.LIMITS[2][1], 0, 1.05, 0]), 20.0), ('high', np.radians([40, -100, 60, 90, -60, 90]), 20.0), ('low', np.radians([-60, 60, 20, -90, 40, 45]), 5.0)]
    print('PARTS RUNNING INTO EACH OTHER')
    with ProcessPoolExecutor(10) as ex:
        for name, q, g in poses:
            r = sum(ex.map(hits, [(k, 10, q, g) for k in range(10)]), [])
            total += len(r)
            print(f'  {name}: {len(r)}', *r[:40], flush=True)
        print('THE WHOLE RANGE OF EVERY JOINT, smallest space between neighbors, mm (points 1.6 mm apart. under 1.0 counts as a hit, or under 0.35 for the five pairs that share a pin or a bearing)')
        tight = 0
        for pair, n, (d, q, p) in ex.map(sweep, sweeps()):
            lim = 0.35 if pair in (('crank', 'link'), ('link', 'fore'), ('cradle', 'hand'), ('roll', 'cradle'), ('fore', 'roll')) else 1.0
            ok = d >= lim
            tight += not ok
            print(f'  {"ok  " if ok else "FAIL"} {pair[0]} and {pair[1]}: {d:.1f} over {n} poses' + ('' if ok else f' at {np.round(np.degrees(q))} {np.round(p)}'), flush=True)
        n = h = 0
        who = {}
        for m, k, w in ex.map(rest, range(20)):
            n, h = n + m, h + k
            for p, c in w.items():
                who[p] = who.get(p, 0) + c
        print(f'of {n} random poses over the whole range the arm hits itself in {h} ({100 * h / n:.0f}%), all past the neighbors, which the planner keeps clear of:', ', '.join(f'{a_} {b_} {100 * c / n:.0f}%' for (a_, b_), c in sorted(who.items(), key=lambda t: -t[1])[:8]))
    blocked = access(v)
    print('screws a key cannot reach at their turn in the build order:', len(blocked))
    for b in blocked[:40]:
        print('  ', *b)
    free = loose(v)
    print('parts nothing holds:', len(free), *free[:20])
    missed = planted(v)
    counts = dict(screws=len(bad), shafts=len(st), teeth=len(te), overlaps=total, range=tight, tools=len(blocked), loose=len(free), missed=missed)
    print('problems:', counts)
    return sum(counts.values())


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
