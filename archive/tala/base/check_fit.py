"""Does it go together. Parts running into each other, screws that miss their holes or come out of the wood, and the whole lift travel."""
import itertools
import sys
from concurrent.futures import ProcessPoolExecutor

import cadquery as cq
import numpy as np

import dims as D
from dims import PLY
from model import Base, vec

MIN = 0.5  # cubic mm that count as a hit


def bb(s):
    b = s.BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax])


def near(a, b, gap=0.0):
    return (a[:3] < b[3:] + gap).all() and (b[:3] < a[3:] + gap).all()


def allowed(base):
    """Pairs that are meant to overlap: a screw with its own thread, a wood screw with the two pieces it joins."""
    ok = set()
    for s in base.screws:
        for o in (f'nut {s.name}', f'washer2 {s.name}', s.into, *(s.through if s.wood else ())):
            ok.add(frozenset((s.name, o)))
    for k in base.parts:
        if k.startswith('nut ') and base.parts[k].sku.startswith('tee'):
            ok |= {frozenset((k, 'column front')), frozenset((k, 'carriage panel'))}  # its barrel bites into the wood
    return ok


def meant(a, b, ok):
    if frozenset((a.name, b.name)) in ok:
        return True
    n = sorted((a.name, b.name))
    if all(x.startswith('chain') for x in n) or n[0] == 'lift chain' and n[1] == 'sprocket' or n == ['lift chain', 'lift chain inside'] or n[0].startswith('lift chain') and n[1] == 'sprocket' or n == ['chain brace', 'lift chain']:
        return True
    return False


def hits(args):
    h, skip_static = args
    return h, hits_in(Base(h), skip_static)


def hits_in(b, skip_static=False):
    P = list(b.parts.values())
    B = [bb(p.shape) for p in P]
    ok, out = allowed(b), []
    mov = ('carriage', 'load', 'tail')
    for i, j in itertools.combinations(range(len(P)), 2):
        a, c = P[i], P[j]
        if skip_static and a.group not in mov and c.group not in mov:
            continue
        if skip_static and (a.group in ('carriage', 'load')) and (c.group in ('carriage', 'load')):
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


def ring(s):
    u = np.cross(s.dir, [1, 0, 0] if abs(s.dir[0]) < 0.9 else [0, 1, 0])
    u /= np.linalg.norm(u)
    return u, np.cross(s.dir, u)


def screws(b):
    """Under every head there has to be something, through every part a hole, and at the end enough thread or enough wood."""
    bad = []
    for s in b.screws:
        u, v = ring(s)
        inside = lambda p, q: p.shape.isInside(vec(q), 1e-4)
        if s.wood:
            near, far = [b.parts[n] for n in s.through if n in b.parts], b.parts[s.into]
            got = sum(inside(far, s.p + s.dir * z) for z in np.linspace(0.5, s.L - 0.5, 50)) / 50 * s.L
            if any(p.kind == 'wood' for p in near) and not inside(near[0], s.p + s.dir * 2):
                bad.append((s.name, f'misses {near[0].name}'))
            if got < 8.0:  # the shortest are glued as well
                bad.append((s.name, f'only {got:.0f} mm in {far.name}'))
            tip = s.p + s.dir * (s.L + 1.0)
            if not inside(far, tip):
                bad.append((s.name, f'comes out of {far.name}'))
            z = s.L - min(8, 0.3 * s.L)
            if not all(inside(far, s.p + s.dir * z + 4.5 * (np.cos(t) * u + np.sin(t) * v)) for t in np.linspace(0, 2 * np.pi, 8, endpoint=False)):
                bad.append((s.name, f'less than 4.5 mm from the middle to the side of {far.name}'))
            continue
        need = [b.parts[n] for n in s.through if n in b.parts]
        hd = {4: 3.5, 5: 4.25}[s.d]
        r = (s.d / 2 + hd) / 2
        seat = 0
        for t in np.linspace(0, 2 * np.pi, 12, endpoint=False):
            q = s.p + s.dir * 0.15 + r * (np.cos(t) * u + np.sin(t) * v)
            seat += any(inside(p, q) for p in need + [b.parts[w] for w in [f'washer {s.name}'] if w in b.parts])
        for p in need:
            depth = np.linspace(0.2, s.L - 0.2, 60)
            rim = [any(inside(p, s.p + s.dir * z + (s.d / 2 + 1.3) * (np.cos(t) * u + np.sin(t) * v)) for t in np.linspace(0, 2 * np.pi, 8, endpoint=False)) for z in depth]
            core = [any(inside(p, s.p + s.dir * z + r0 * s.d * (np.cos(t) * u + np.sin(t) * v)) for r0, t in [(0, 0)] + [(0.46, a) for a in np.linspace(0, 2 * np.pi, 6, endpoint=False)]) for z in depth]
            if not any(rim):
                bad.append((s.name, f'does not pass through {p.name}'))
            if any(core):
                bad.append((s.name, f'no hole in {p.name}'))
        if seat < 8:
            bad.append((s.name, f'head seat {seat}/12 on {s.through}'))
        engaged = s.L - s.grip
        if engaged < {4: 4.0, 5: 5.0}[s.d]:
            bad.append((s.name, f'only {engaged:.1f} mm of thread in {s.into} from {s.through}'))
        deep = 5.0 if s.into.startswith('block') else 10.0 if s.into.endswith('motor') else 8.0 if s.into.endswith('hub') else 99
        if engaged > deep:
            bad.append((s.name, f'bottoms in {s.into}'))
    return bad


STAGES = [('hoist on the bench', ('lid', 'cheek l', 'lift motor')), ('sprocket', ('sprocket',)), ('other cheek', ('cheek r', 'lift bearing')),
          ('rails under the deck', ('deck', 'inner rail', 'middle strip', 'outer strip', 'rib', 'tie')), ('strips', ('inner strip', 'rib strip', 'corner')), ('column', ('column front', 'column side', 'column strip', 'chain cleat')), ('feet', ('long brace', 'foot block', 'bottom')), ('motors', ('fl motor', 'fr motor', 'rl motor', 'rr motor')),
          ('wheels', tuple(f'{c} {p}' for c in ('fl', 'fr', 'rl', 'rr') for p in ('wheel', 'hub', 'spacer'))), ('outer rails', ('outer rail', 'fl bearing', 'fr bearing', 'rl bearing', 'rr bearing')), ('rails', ('rail',)),
          ('carriage', ('block', 'carriage panel', 'bump', 'top bumper', 'lift chain', 'chain')), ('camera post', ('camera',)), ('back', ('column back', 'stop')), ('boards', ('12 V', '5 V', 'motor driver', 'pico', 'pi', 'usb', 'fuses', 'brake')),
          ('bricks and battery', ('brick', 'battery', 'strap')), ('arms', ('arm',))]


def stage(name):
    best = (-1, 0)
    for i, (_, keys) in enumerate(STAGES):
        for k in keys:
            if name.startswith(k) and len(k) > best[1]:
                best = (i, len(k))
    return best[0]


def access(b):
    """Heads an L key or a screwdriver can't reach when their turn comes, going through the build in the order of STAGES."""
    out = []
    P = [p for p in b.parts.values() if p.kind not in ('screw', 'nut')]
    B = [bb(p.shape) for p in P]
    for s in b.screws:
        if s.into.endswith(' hub') or 'chain brace' in s.through:  # bolted together on the bench
            continue
        hh, r, L = (0.0, 4.0, 90) if s.wood else (4.0, 2.0, 25) if s.d == 4 else (5.0, 2.6, 28)
        tool = cq.Solid.makeCylinder(r, L, vec(s.p - s.dir * (hh + 0.2)), vec(-s.dir))
        tb = bb(tool)
        turn = max([stage(n) for n in s.through + [s.into] if n in b.parts] or [99])
        for p, q in zip(P, B):
            if near(tb, q) and p.name not in s.through and stage(p.name) <= turn and not (p.name, stage(p.name)) == (s.into, turn) and p.shape.intersect(tool).Volume() > 1:
                out.append((s.name, s.through[0] if s.through else '', p.name))
                break
    return out


def wrench(b):
    """Plain nuts that no flat wrench can get onto from any side when their turn comes."""
    out = []
    P = [p for p in b.parts.values() if p.kind != 'nut']
    B = [bb(p.shape) for p in P]
    for s in b.screws:
        if f'nut {s.name}' not in b.parts or b.parts[f'nut {s.name}'].sku.startswith('tee'):
            continue
        w, t = {4: (7.0, 5.0), 5: (8.0, 5.0)}[s.d]
        turn = max([stage(n) for n in s.through if n in b.parts] or [99])
        u, v = ring(s)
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
HELD = {'corner': 'glue', 'spacer': 'on the shaft', 'bearing': 'in its pocket, behind the spacer', 'lift chain': 'a connecting link through the corner brace, and the sprocket', 'chain weight': 'wired to the last link', 'sprocket': 'its own clamp on the shaft', 'chain moving': 'two M4 at each end, drilled to fit', 'chain still': 'two M4 at each end, drilled to fit', 'chain loop': 'the rest of the chain', 'bumper': 'stuck on', 'strap': 'itself',
        'brick': 'construction adhesive, and two straps round the top layer', 'battery': 'two straps', 'usb hub': 'a strap', 'converter': 'two wood screws each', 'fuses': 'wood screws', 'resistor': 'wood screws', 'driver': 'M3 standoffs and wood screws', 'pi': 'M3 standoffs and wood screws', 'pico board': 'M3 standoffs and wood screws', 'stop switch': 'its own panel nut'}


def loose(b):
    """Parts nothing holds."""
    touched = {n for s in b.screws for n in s.through + [s.into]}
    straps = [p for p in b.parts.values() if p.sku == 'strap']
    reach = lambda p, q: p.shape.distance(q.shape) < 0.5
    free = [p.name for p in b.parts.values() if p.name == 'battery' and not (len(straps) == 2 and all(reach(p, q) and reach(b.parts[f'brick {D.ARM["bricks"] - 1 - k}'], q) for k, q in enumerate(straps)))]
    return free + [p.name for p in b.parts.values() if p.kind not in ('screw', 'nut') and p.name not in touched and not any(k == p.name or k in p.name if k != 'pi' else p.name == 'pi' for k in HELD)]


def stack(b):
    """Along each axle: the shaft has to fill the hub and the bearing, and nothing that turns may rub."""
    bad = []
    tip = D.Y_IN + D.MOTOR['shaft']
    for what, got, lo, hi in (('shaft past the wheel bearing', tip - (D.Y_OUT + D.BEARING['t']), 0.3, 12.0), ('shaft inside the outer rail', D.Y_OUT2 - tip, 0.3, 20.0), ('hub clamp clear of the motor screws', D.HUB_BACK - (D.Y_IN2 + 5.0), 0.8, 15.0),
                              ('wheel clear of the inner rail', D.TRACK - D.WHEEL['deep'] - D.Y_IN2, 3.0, 20.0), ('wheel clear of the outer rail', D.Y_OUT - (D.TRACK + D.WHEEL['w'] / 2), 2.5, 12.0), ('play of hub, spacer and bearing', D.Y_OUT - D.TRACK - D.HUB['boss'] - D.SPACER['L'], 0.1, 0.8),
                              ('lift motor shaft past the lift bearing', D.MOTOR['shaft'] - 2 * PLY - 2 * D.CHEEK - D.BEARING['t'], 1.0, 12.0), ('lift chain clear of the column', D.LINK_X - D.LINK['h'] / 2 - D.COL_X1, 3.0, 30.0), ('lift chain clear of the panel', D.CAR_BACK - D.LINK_X - D.LINK['h'] / 2, 3.0, 30.0),
                              ('loose chain clear of the column front, inside', D.COL_X1 - PLY - D.TAIL_X - D.LINK['h'] / 2, 3.0, 30.0), ('sprocket clear of the carriage panel', D.CAR_BACK - D.AX_X - D.SPROCKET['od'] / 2, 3.0, 30.0), ('sprocket clear of the lid', D.AX_Z - D.LID - D.SPROCKET['od'] / 2, 3.0, 30.0),
                              ('under the base, to the floor', D.RAIL_Z0, 20.0, 40.0), ('height of the deck, to slide under a 102 mm toe space', D.TOP, 60.0, 98.0), ('height of the wheels, for the same', D.WHEEL['d'], 60.0, 98.0)):
        ok = lo <= got <= hi
        print(f'  {"ok  " if ok else "FAIL"} {what}: {got:.2f} mm ({lo} to {hi})')
        bad += [what] if not ok else []
    return bad


def edges(b):
    """Holes too near an edge or each other, and screw holes with too little play for drilling by hand."""
    from shapely.geometry import Point, Polygon
    bad = []
    for p in b.parts.values():
        if not p.flat:
            continue
        poly = Polygon(p.flat['outline'])
        H = p.flat['holes']
        for i, (u, v, d) in enumerate(H):
            e = poly.exterior.distance(Point(u, v)) - d / 2
            if e < 5.0 or not poly.contains(Point(u, v)):
                bad.append((p.name, f'hole {d} at {u:.0f},{v:.0f} is {e:.1f} mm from the edge'))
            for u2, v2, d2 in H[i + 1:]:
                w = np.hypot(u - u2, v - v2) - (d + d2) / 2
                if w < 2.5:
                    bad.append((p.name, f'{w:.1f} mm between holes'))
    for s in b.screws:
        for n in s.through if not s.wood else ():
            p = b.parts.get(n)
            if p is not None and p.flat and not any(abs(h[2] - s.d) >= 0.4 and h[2] > s.d for h in p.flat['holes']):
                bad.append((n, f'M{s.d} hole too snug'))
    return bad


def gaps(h):
    """The smallest space between what moves and what doesn't, leaving out what is meant to slide or touch."""
    b = Base(h)
    P = [p for p in b.parts.values()]
    B = [bb(p.shape) for p in P]
    ok, out = allowed(b), []
    mov = ('carriage', 'load', 'tail')
    slide = lambda x, y: ('block' in x and y.startswith('rail')) or (x.startswith('lift chain') and y in ('sprocket', 'lid', 'lift chain', 'lift chain inside')) or (x.startswith('chain') and y.startswith('chain')) or (x.startswith('block') and y.startswith('nut')) or ('bumper' in x and y in ('lid', 'carriage panel'))
    for i, j in itertools.combinations(range(len(P)), 2):
        a, c = P[i], P[j]
        if (a.group in mov) == (c.group in mov):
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

    def sooner(b, pick, L):
        s = next(s for s in b.screws if pick(s))
        s.L = L

    some = lambda b, names: hits_in(type('B', (), dict(parts={k: v for k, v in b.parts.items() if any(n in k for n in names)}, screws=[s for s in b.screws if s.name in b.parts]))())
    cases = [('carriage panel slid 3 mm sideways', lambda b: moved(b, 'carriage panel', (0, 3, 0)), lambda b: len(screws(b))),
             ('an inner rail 3 mm low', lambda b: moved(b, 'inner rail l', (0, 0, -3)), lambda b: len(screws(b))),
             ('a wheel 4 mm out', lambda b: moved(b, 'fl wheel', (0, 4, 0)), lambda b: len(some(b, ('fl ', 'outer rail', 'inner rail'))) + len(screws(b))),
             ('a motor screw 35 mm long', lambda b: sooner(b, lambda s: s.into == 'fl motor', 35.0), lambda b: len(screws(b))),
             ('a wood screw 70 mm long, out through the side', lambda b: sooner(b, lambda s: s.wood and s.into.startswith('inner rail'), 70.0), lambda b: len(screws(b))),
             ('a column side 12 mm in, so its screws miss', lambda b: moved(b, 'column side l', (0, -12, 0)), lambda b: len(screws(b))),
             ('the battery 30 mm forward', lambda b: moved(b, 'battery', (30, 0, 0)), lambda b: len(some(b, ('battery', 'strap')))),
             ('the lift motor 10 mm in', lambda b: moved(b, 'lift motor', (0, -10, 0)), lambda b: len(some(b, ('lift', 'cheek', 'sprocket')))),
             ('the sprocket 10 mm forward, into the carriage', lambda b: moved(b, 'sprocket', (10, 0, 0)), lambda b: len(some(b, ('sprocket', 'cheek', 'carriage panel', 'lift motor')))),
             ('the lift chain 18 mm back, into the column', lambda b: moved(b, 'lift chain', (-18, 0, 0)), lambda b: len(some(b, ('lift chain', 'column')))),
             ('a brace left off the deck', lambda b: moved(b, 'long brace l', (0, 0, 40)), lambda b: len(screws(b))),
             ('no straps on the battery', lambda b: [b.parts.pop(k) for k in list(b.parts) if 'strap' in k], lambda b: len(loose(b)))]
    missed = 0
    for c in cases:
        name, n = case(*c)
        print(f'  planted: {name}: ' + (f'caught, {n} problems' if n else 'MISSED'), flush=True)
        missed += n == 0
    return missed


def main():
    b = Base(1000.0)
    print(f'{len(b.parts)} parts, {sum(not s.wood for s in b.screws)} machine screws and {sum(s.wood for s in b.screws)} wood screws')
    print('weight by group, kg:', {g: round(sum(p.kg for p in b.parts.values() if p.group == g), 2) for g in dict.fromkeys(p.group for p in b.parts.values())})
    bad = screws(b)
    print('screws with a problem:', len(bad))
    seen = set()
    for n, w in bad:
        if (w, n.split('#')[0]) not in seen:
            seen.add((w, n.split('#')[0]))
            print('  ', n, w)
    st = stack(b)
    ed = edges(b)
    print('holes too near an edge or another hole:', len(ed), *ed[:12])
    heights = [1000.0] + [float(h) for h in np.linspace(D.H_LO, D.H_HI, 23)]
    total = 0
    with ProcessPoolExecutor(10) as ex:
        for h, out in ex.map(hits, [(h, i > 0) for i, h in enumerate(heights)]):
            total += len(out)
            if out or h == 1000.0:
                print(f'shoulders at {h:.0f} mm, parts running into each other: {len(out)}')
                for o in out[:40]:
                    print('  ', *o)
        print(f'parts running into each other, all {len(heights)} lift heights: {total}')
        worst = []
        for h, out in ex.map(gaps, [D.H_LO, 550.0, 700.0, 850.0, 1000.0, 1150.0, 1300.0, 1450.0, D.H_HI]):
            worst += out[:8]
    seen = set()
    print('smallest gaps between moving and still parts, mm:')
    for d, x, y in sorted(worst):
        if (x, y) not in seen and len(seen) < 10:
            seen.add((x, y))
            print('  ', d, x, '|', y)
    tight = sum(d < 1.5 for d, *_ in worst)
    blocked = access(b)
    print('screws a key or driver cannot reach at their turn in the build order:', len(blocked))
    seen = set()
    for n, a, c in blocked:
        if (a, c) not in seen:
            seen.add((a, c))
            print('  ', n, a, 'is behind', c)
    nuts, free = wrench(b), loose(b)
    print('plain nuts no wrench can reach at their turn:', len(nuts), *nuts[:10])
    print('parts nothing holds:', len(free), *free[:20])
    missed = planted()
    return len(nuts) + len(free) + len(bad) + len(st) + len(ed) + total + len(blocked) + tight + missed


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
