"""Does it go together. Parts running into each other, screws that miss their holes, and the whole lift travel."""
import itertools
import sys
from concurrent.futures import ProcessPoolExecutor

import cadquery as cq
import numpy as np

import dims as D
from model import Base, vec

MIN = 0.5  # cubic mm that count as a hit


def bb(s):
    b = s.BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax])


def near(a, b, gap=0.0):
    return (a[:3] < b[3:] + gap).all() and (b[:3] < a[3:] + gap).all()


def allowed(base):
    """Pairs that are meant to overlap: a screw with its own thread, parts of one bought thing."""
    ok = set()
    for s in base.screws:
        for o in (f'nut {s.name}', s.into):
            ok.add(frozenset((s.name, o)))
    return ok


def meant(a, b, ok):
    if frozenset((a.name, b.name)) in ok:
        return True
    n = {a.name, b.name}
    if any(x.startswith('belt') for x in n):  # the belt's teeth sit in the two pulleys, and one run meets the next
        return all(x.startswith('belt') or x in ('front pulley', 'back pulley') for x in n)
    if len(n) == 2 and any('guide' in x for x in n) and any(x.startswith('mast') for x in n):
        return False
    w = [x for x in n if x.endswith('axle') or 'coupler' in x or 'motor' in x or 'spacer' in x or 'hub' in x or 'shaft' in x]
    return len(w) == 2 and any('coupler' in x for x in w)  # shafts clamp inside couplers


def hits(args):
    h, skip_static = args
    return h, hits_in(Base(h), skip_static)


def hits_in(b, skip_static=False):
    P = list(b.parts.values())
    B = [bb(p.shape) for p in P]
    ok, out = allowed(b), []
    mov = ('carriage', 'weight', 'load')
    for i, j in itertools.combinations(range(len(P)), 2):
        a, c = P[i], P[j]
        if skip_static and a.group not in mov and c.group not in mov:
            continue
        if skip_static and a.group == c.group:
            continue
        if not near(B[i], B[j], -1e-3) or meant(a, c, ok):
            continue
        try:
            v = a.shape.intersect(c.shape).Volume()
        except Exception as e:
            v = -1.0
        if v > MIN or v < 0:
            out.append((a.name, c.name, round(v, 1)))
    return out


def screws(b):
    """Under every head there has to be metal, through every part a hole, and at the end enough thread."""
    bad = []
    solids = {n: p for n, p in b.parts.items() if p.kind in ('bar', 'plate', 'bracket', 'bought')}
    for s in b.screws:
        u = np.cross(s.dir, [1, 0, 0] if abs(s.dir[0]) < 0.9 else [0, 1, 0])
        u /= np.linalg.norm(u)
        v = np.cross(s.dir, u)
        need = [b.parts[n] for n in s.through if n in solids]
        if not need:
            continue
        if s.d > 10:  # the two 3/4 in bolts clamp plates with loose holes between big washers
            if s.L - s.grip < 8.0:
                bad.append((s.name, 'too short'))
            continue
        # head seat: ring of points just under the head, in any of the parts it goes through
        r = (s.d / 2 + {3: 2.75, 4: 3.5, 5: 4.25, 8: 7.0}.get(s.d, 14.0)) / 2
        seat = 0
        for t in np.linspace(0, 2 * np.pi, 12, endpoint=False):
            q = s.p + s.dir * 0.15 + r * (np.cos(t) * u + np.sin(t) * v)
            seat += any(p.shape.isInside(vec(q), 1e-4) for p in need + [b.parts[w] for w in [f'washer {s.name}'] if w in b.parts])
        # the hole: the middle must be empty and the rim solid at some depth, for each part
        for p in need:
            depth = np.linspace(0.2, s.L - 0.2, 60)
            rim = [any(p.shape.isInside(vec(s.p + s.dir * z + (s.d / 2 + 0.9) * (np.cos(t) * u + np.sin(t) * v)), 1e-4) for t in np.linspace(0, 2 * np.pi, 8, endpoint=False)) for z in depth]
            core = [any(p.shape.isInside(vec(s.p + s.dir * z + r0 * s.d * (np.cos(t) * u + np.sin(t) * v)), 1e-4) for r0, t in [(0, 0)] + [(0.46, a) for a in np.linspace(0, 2 * np.pi, 6, endpoint=False)]) for z in depth]
            if not any(rim):
                bad.append((s.name, f'does not pass through {p.name}'))
            if any(core):
                bad.append((s.name, f'no hole in {p.name}'))
        if seat < 8:
            bad.append((s.name, f'head seat {seat}/12 on {s.through}'))
        engaged = s.L - s.grip
        least = {3: 2.5, 4: 3.0, 5: 4.0, 8: 5.0}.get(s.d, 8.0)
        if engaged < least:
            bad.append((s.name, f'only {engaged:.1f} mm of thread in {s.into} from {s.through}'))
        if s.into in b.parts and b.parts[s.into].kind == 'bar' and f'nut {s.name}' in b.parts and s.L - s.grip > D.SLOT['deep'] - D.SLOT['lip'] - 0.3:
            bad.append((s.name, 'bottoms in the slot'))
    return bad


STAGES = [('frame', ('side bar', 'front bar', 'middle bar', 'back bar', 'long bar')), ('wheels', ('fl ', 'fr ', 'rl ', 'rr ')), ('axles', tuple(f'{c} {p}' for c in ('fl', 'fr', 'rl', 'rr') for p in ('coupler', 'axle', 'inner spacer', 'stop spacer', 'collar'))), ('wheels on', tuple(f'{c} {p}' for c in ('fl', 'fr', 'rl', 'rr') for p in ('wheel', 'hub', 'outer spacer'))), ('masts', ('mast',)), ('stays', ('back stay', 'side stay', 'chain plate')),
          ('rails', ('rail',)), ('back weights', ('ballast',)), ('carriage plate on the bench', ('carriage plate', 'camera')), ('weight', ('weight', 'belt fold, weight')), ('top', ('top', 'pulley', 'front pulley', 'back pulley', 'lift')), ('carriage', ('block', 'carriage belt', 'belt', 'chain')),
          ('shelves', ('shelf', 'deck')), ('power', ('battery', 'usb', '12 V', '24 V', '5 V', 'relay', 'fuse', 'stop')), ('upper deck', ('upper', 'lift driver', 'wheel driver', 'pi', 'pico')), ('arms', ('arm',)), ('hanging plates', ('disc',))]


def stage(name):
    best = (-1, 0)
    for i, (_, keys) in enumerate(STAGES):
        for k in keys:
            if name.startswith(k) and len(k) > best[1]:
                best = (i, len(k))
    return best[0]


def access(b):
    """Heads an L key can't reach when their turn comes, going through the build in the order of STAGES."""
    out = []
    P = [p for p in b.parts.values() if p.kind not in ('screw', 'nut')]
    B = [bb(p.shape) for p in P]
    for s in b.screws:
        if s.d > 10:  # the big bolts take a wrench from the side
            continue
        hd, hh = {4: (7, 4), 5: (8.5, 5), 8: (14, 4.4)}.get(s.d, (32, 12))
        L = {4: 25, 5: 28, 8: 34}.get(s.d, 20)
        tool = cq.Solid.makeCylinder({4: 2.0, 5: 2.6, 8: 3.4}.get(s.d, 14.0), L, vec(s.p - s.dir * (hh + 0.2)), vec(-s.dir))
        tb = bb(tool)
        if s.into.endswith(' hub'):  # wheel and hub are bolted together on the bench
            continue
        turn = max([stage(n) for n in s.through + [s.into] if n in b.parts] or [99])
        for p, q in zip(P, B):
            if near(tb, q) and p.name not in s.through and stage(p.name) <= turn and p.shape.intersect(tool).Volume() > 1:
                out.append((s.name, s.through[0] if s.through else '', p.name))
                break
    return out


def wrench(b):
    """Plain nuts that no flat wrench can get onto from any side when their turn comes."""
    out = []
    P = [p for p in b.parts.values() if p.kind != 'nut']
    B = [bb(p.shape) for p in P]
    for s in b.screws:
        if f'nut {s.name}' not in b.parts or b.parts[f'nut {s.name}'].sku.startswith('T-nut'):
            continue
        w, t = {4: (7.0, 3.2), 5: (8.0, 4.7), 8: (13.0, 6.5)}.get(s.d, (28.6, 10.7))
        turn = max([stage(n) for n in s.through if n in b.parts] or [99])
        u = np.cross(s.dir, [1, 0, 0] if abs(s.dir[0]) < 0.9 else [0, 1, 0])
        u /= np.linalg.norm(u)
        v = np.cross(s.dir, u)
        free = False
        for a in np.radians(np.arange(0, 360, 15)):
            d = np.cos(a) * u + np.sin(a) * v
            o = s.p + s.dir * (s.grip + 0.5)
            wr = cq.Workplane(cq.Plane(origin=tuple(o + d * 30), xDir=tuple(d), normal=tuple(s.dir))).rect(60, 1.9 * w).extrude(t * 0.6).val()
            q = bb(wr)
            if not any(near(q, e) and p.name != s.name and stage(p.name) <= turn and p.name not in s.through and p.shape.intersect(wr).Volume() > 1 for p, e in zip(P, B)):
                free = True
                break
        if not free:
            out.append((s.name, s.through[0]))
    return out


# parts no screw touches, and what holds each
HELD = {'coupler': 'its own clamp screws', 'collar': 'its own clamp screw', 'axle': 'coupler and collar', 'spacer': 'on the axle', 'shim': 'on the shaft', 'pulley shaft': 'collars and coupler', 'front pulley': 'its set screws', 'back pulley': 'its set screws',
        'belt ': 'the two clamps', 'chain': 'two M4 at each end, drilled to fit', 'bumper': 'stuck on', 'home': 'stuck on', 'battery strap': 'itself', 'battery mat': 'under the battery', 'battery': 'two straps', 'usb hub': 'wood screws and a strap', 'converter': 'two wood screws each',
        'fuse block': 'its own 3/8 in bolt', 'relay': 'wood screws', 'driver': 'M3 standoffs and wood screws', 'pi': 'M3 standoffs and wood screws', 'pico board': 'M3 standoffs and wood screws', 'stop switch': 'its own panel nut'}


def loose(b):
    """Parts nothing holds."""
    touched = {n for s in b.screws for n in s.through + [s.into]}
    return [p.name for p in b.parts.values() if p.kind not in ('screw', 'nut') and p.name not in touched and not any(k == p.name or k in p.name if k != 'pi' else p.name == 'pi' for k in HELD)]


def play(h):
    """The hanging weight pushed to each end of the play its guides have in the mast's slots."""
    from cadquery import Location, Vector
    b = Base(h)
    w = [k for k, p in b.parts.items() if p.group == 'weight' and not k.startswith('belt')]
    dy, dx = D.SLOT['deep'] - (D.SLOT['deep'] - 1.8) - 0.1, (D.SLOT['open'] - D.DEL) / 2 - 0.1
    out = []
    P = [(p, bb(p.shape)) for p in b.parts.values() if p.group != 'weight']
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        for k in w:
            s = b.parts[k].shape.moved(Location(Vector(sx * dx, sy * dy, 0)))
            q = bb(s)
            for p, e in P:
                if near(q, e, -1e-3) and not p.name.startswith('belt') and s.intersect(p.shape).Volume() > MIN:
                    out.append((k, p.name, sx, sy))
    return h, out


def couplers(b):
    """Each shaft has to reach far enough into its half of the coupler, stop before the other shaft, and not enter a bore it doesn't fit."""
    bad = []
    mid = D.CPL_OUT - D.COUPLER['L'] / 2
    motor_tip = D.MOTOR_FACE + D.MOTOR['shaft']
    lift0 = D.PP_IN + D.P + D.FACE8['total'] + 1.2
    lmid, lend = lift0 + D.COUPLER8['L'] / 2, lift0 + D.COUPLER8['L']
    tip = D.PP_IN + D.P + D.LIFT_STANDOFF + D.P - D.LIFTM['shaft']
    out = D.AXLE_IN + D.AXLE['L']
    for what, got, lo, hi in (('axle in its half of the wheel coupler', D.CPL_OUT - D.AXLE_IN, 8.0, D.COUPLER['L'] / 2), ('wheel motor shaft in its half', motor_tip - (D.CPL_OUT - D.COUPLER['L']), 8.0, D.COUPLER['L'] / 2 + 1),
                              ('gap between axle and motor shaft', D.AXLE_IN - motor_tip, 0.5, 4.0), ('axle in the hub', min(out, D.WHEEL_Y + 20) - (D.WHEEL_Y - 2), 18.0, 22.0), ('lift motor shaft in its round half', lend - tip, 7.5, lend - lmid),
                              ('pulley shaft in the other half', D.LIFT_SHAFT_END - lift0, 8.0, lmid - lift0 + 0.3), ('gap between lift shafts', tip - D.LIFT_SHAFT_END, 0.3, 6.0), ('hub screw heads clear the bearing', D.WHEEL_Y - 6 - 4 - D.OUT_BOSS, 1.0, 9.0)):
        ok = lo <= got <= hi
        print(f'  {"ok  " if ok else "FAIL"} {what}: {got:.2f} mm ({lo} to {hi:.2f})')
        bad += [what] if not ok else []
    return bad


def edges(b):
    """Holes too near a plate's edge or each other for the cutter, and screw holes with too little play for cutting error."""
    from shapely.geometry import Point, Polygon
    bad = []
    for p in b.parts.values():
        if not p.flat:
            continue
        poly = Polygon(p.flat['outline'])
        for c in p.flat['cuts']:
            poly = poly.difference(Polygon(c))
        H = p.flat['holes']
        for i, (u, v, d) in enumerate(H):
            e = poly.exterior.distance(Point(u, v)) - d / 2
            if e < 0.6 * p.flat['t'] or not poly.contains(Point(u, v)):
                bad.append((p.name, f'hole {d} at {u:.0f},{v:.0f} is {e:.1f} mm from the edge'))
            for u2, v2, d2 in H[i + 1:]:
                w = np.hypot(u - u2, v - v2) - (d + d2) / 2
                if w < 0.6 * p.flat['t']:
                    bad.append((p.name, f'{w:.1f} mm between holes'))
    for s in b.screws:
        for n in s.through:
            p = b.parts.get(n)
            if p is not None and p.flat and not any(abs(h[2] - s.d) >= 0.29 and h[2] > s.d for h in p.flat['holes']):
                bad.append((n, f'M{s.d} hole too snug'))
    return bad


def gaps(h):
    """The smallest space between what moves and what doesn't, leaving out what is meant to slide or be clamped."""
    b = Base(h)
    mov = ('carriage', 'weight', 'load')
    P = list(b.parts.values())
    B = [bb(p.shape) for p in P]
    ok, out = allowed(b), []
    slide = lambda x, y: ('block' in x and y.startswith('rail')) or ('guide' in x and y.startswith('mast')) or 'belt' in x or 'belt' in y or ('chain plate' in x and y.startswith('chain'))
    for i, j in itertools.combinations(range(len(P)), 2):
        a, c = P[i], P[j]
        if (a.group in mov) == (c.group in mov) and not (a.group in mov and c.group in mov and {a.group, c.group} in ({'carriage', 'weight'}, {'load', 'weight'})):
            continue
        if not near(B[i], B[j], 4.0) or slide(a.name, c.name) or slide(c.name, a.name) or frozenset((a.name, c.name)) in ok:
            continue
        d = a.shape.distance(c.shape)
        if d < 4.0:
            out.append((round(d, 2), a.name, c.name))
    return h, sorted(out)


def planted():
    """Mistakes put in on purpose. Each has to be caught, or a clean result means nothing."""
    from cadquery import Location, Vector

    def moved(b, name, v):
        b.parts[name].shape = b.parts[name].shape.moved(Location(Vector(*v)))

    def case(name, change, look):
        b = Base(1000.0)
        change(b)
        return name, look(b)

    def longer(b):
        s = next(s for s in b.screws if s.through and s.through[0] == 'fl outer plate' and s.d == 8)
        s.L = 30.0
        b.parts[s.name].shape = cq.Solid.makeCylinder(4, 30, vec(s.p), vec(s.dir))

    def big_battery(b):
        x = b.parts['battery']
        q = x.shape.BoundingBox()
        x.shape = cq.Solid.makeBox(q.xlen, q.ylen + 60, q.zlen, vec((q.xmin, q.ymin - 60, q.zmin)))

    some = lambda b, names: hits_in(type('B', (), dict(parts={k: v for k, v in b.parts.items() if any(n in k for n in names)}, screws=[s for s in b.screws if s.name in b.parts]))())
    cases = [('carriage plate slid 3 mm sideways', lambda b: moved(b, 'carriage plate', (0, 3, 0)), lambda b: len(screws(b))),
             ('a wheel plate 3 mm low', lambda b: moved(b, 'fl outer plate', (0, 0, -3)), lambda b: len(screws(b))),
             ('a bracket 4 mm out', lambda b: moved(b, 'middle bar l front bracket', (0, 4, 0)), lambda b: len(screws(b))),
             ('a wheel plate screw 30 mm long', longer, lambda b: len(screws(b))),
             ('a battery 60 mm wider', big_battery, lambda b: len(some(b, ('battery', 'shelf', 'stay', 'usb')))),
             ('the lift motor 10 mm in', lambda b: moved(b, 'lift motor', (0, -10, 0)), lambda b: len(some(b, ('lift', 'pulley')))),
             ('the weight 20 mm forward', lambda b: [moved(b, k, (20, 0, 0)) for k in list(b.parts) if b.parts[k].group == 'weight'], lambda b: len(some(b, ('weight', 'disc', 'mast', 'carriage', 'block', 'rail')))),
             ('a missing nut thread, screw too short', lambda b: setattr(b.screws[0], 'L', 11.0), lambda b: len(screws(b))),
             ('a tie rod 8 mm low, into the belt', lambda b: moved(b, 'pulley tie 2', (0, 0, -8)), lambda b: len(some(b, ('pulley tie', 'belt')))),
             ('no straps on the battery', lambda b: HELD.pop('battery') and [b.parts.pop(k) for k in list(b.parts) if 'strap' in k], lambda b: len(loose(b)))]
    missed = 0
    for c in cases:
        name, n = case(*c)
        print(f'  planted: {name}: ' + (f'caught, {n} problems' if n else 'MISSED'), flush=True)
        missed += n == 0
    return missed


def main(full=True):
    b = Base(1000.0)
    print(f'{len(b.parts)} parts and {len(b.screws)} screws')
    print('weight by group, kg:', {g: round(sum(p.kg for p in b.parts.values() if p.group == g), 2) for g in dict.fromkeys(p.group for p in b.parts.values())})
    bad = screws(b)
    print('screws with a problem:', len(bad))
    seen = set()
    for n, w in bad:
        if (w, n.split('#')[0]) not in seen:
            seen.add((w, n.split('#')[0]))
            print('  ', n, w)
    cp = couplers(b)
    ed = edges(b)
    print('cut plates with a hole too near an edge or another hole:', len(ed), *ed[:12])
    heights = [1000.0] + [float(h) for h in np.linspace(D.H_LO, D.H_HI, 23)]
    total = 0
    with ProcessPoolExecutor(10) as ex:
        for h, out in ex.map(hits, [(h, i > 0) for i, h in enumerate(heights)]):
            total += len(out)
            if out or h == 1000.0:
                print(f'shoulders at {h:.0f} mm, parts running into each other: {len(out)}')
                for o in out[:40]:
                    print('  ', *o)
    with ProcessPoolExecutor(8) as ex:
        for h, out in ex.map(play, [D.H_LO, 600.0, 800.0, 900.0, 1000.0, 1050.0, 1100.0, 1150.0, 1250.0, D.H_HI]):
            total += len(out)
            print(f'shoulders at {h:.0f} mm, weight pushed to the ends of its play, hits: {len(out)}', *out[:4])
        worst = []
        for h, out in ex.map(gaps, [D.H_LO, 550.0, 750.0, 850.0, 950.0, 1150.0, 1300.0, D.H_HI]):
            worst += out[:6]
    seen = set()
    print('smallest gaps between moving and still parts, mm:')
    for d, x, y in sorted(worst):
        if (x, y) not in seen and len(seen) < 8:
            seen.add((x, y))
            print('  ', d, x, '|', y)
    tight = sum(d < 1.5 for d, *_ in worst)
    blocked = access(b)
    print('screws an L key cannot reach at their turn in the build order:', len(blocked))
    seen = set()
    for n, a, c in blocked:
        if (a, c) not in seen:
            seen.add((a, c))
            print('  ', n, a, 'is behind', c)
    nuts, free = wrench(b), loose(b)
    print('plain nuts no wrench can reach at their turn:', len(nuts), *nuts[:10])
    print('parts nothing holds:', len(free), *free[:20])
    missed = planted()
    return len(nuts) + len(free) + len(bad) + len(cp) + len(ed) + total + len(blocked) + tight + missed


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
