"""Where hands have to go in a home, as a grid of points in 34 places in six rooms, each place counting the same. For every point: which shoulder heights let one hand, and both hands, get there with the arm clear of the furniture and of the robot."""
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import kitchen as k
from chain import Chain


# boxes are (x0, x1, z0, z1) or with (.., y half width of the opening) handled as side walls. x from the front edge, meters
def grid(x0, x1, z0, z1, dx=0.10, dz=0.10):
    xs = np.linspace(x0, x1, max(2, int(round((x1 - x0) / dx)) + 1)) if x1 > x0 else [x0]
    zs = np.linspace(z0, z1, max(2, int(round((z1 - z0) / dz)) + 1)) if z1 > z0 else [z0]
    return [(float(x), float(z)) for x in xs for z in zs]

W = (0.635, 9, 0, 9)
def shelf_unit(z_shelves, depth, t=0.02, x0=0.0, back=None):
    b = [(x0, x0 + depth, z - t, z) for z in z_shelves]
    b.append((x0 + depth, 9, 0, 9))
    return b

PLACES = {}
def place(name, boxes, pts, how, wall=None, room='kitchen'):
    """wall is half the width of the opening the hand goes into, for things with sides, and from which x it applies."""
    PLACES[name] = dict(boxes=boxes, pts=pts, how=how, wall=wall, room=room)

COUNTER, UPPER = (0, 0.635, 0.10, 0.914), (0.33, 0.635, 1.372, 2.3)
place('floor, open', [], grid(-0.05, 0.45, 0.03, 0.03), ['down', 'slant'], room='any')
place('floor, under a counter front (toe space)', [COUNTER, W], grid(-0.35, -0.05, 0.03, 0.03), ['down', 'slant'])
place('counter top', [COUNTER, UPPER, W], grid(0.05, 0.58, 0.95, 1.15), ['down', 'slant', 'fwd'])
place('over a pot on the stove', [COUNTER, (0.235, 0.635, 1.372, 1.80), W, (0.05, 0.60, 0.914, 0.94)], grid(0.15, 0.50, 1.08, 1.25, 0.10, 0.085), ['down', 'slant'])
place('sink bottom', [(0, 0.10, 0.10, 0.914), (0.53, 0.635, 0.10, 0.914), (0.10, 0.53, 0.10, 0.70), W], grid(0.16, 0.47, 0.73, 0.85), ['down', 'slant'])
place('microwave over the stove', [COUNTER, (0.235, 0.635, 1.372, 1.40), (0.235, 0.635, 1.68, 1.80), (0.60, 0.635, 1.40, 1.68), W], grid(0.28, 0.52, 1.44, 1.56), ['fwd', 'slant'], (0.25, 0.235))
place('microwave on the counter', [COUNTER, UPPER, (0.15, 0.60, 0.914, 0.94), (0.15, 0.60, 1.16, 1.21), W], grid(0.20, 0.50, 0.98, 1.10), ['fwd', 'slant'], (0.18, 0.15))
place('upper cabinet', [COUNTER] + [(0.33, 0.635, z - 0.02, z) for z in (1.39, 1.69, 1.99)] + [(0.33, 0.635, 2.28, 2.3), W], [(x, z) for x in (0.38, 0.46, 0.54) for z in (1.45, 1.55, 1.75, 1.85, 2.05)], ['fwd', 'slant'], (0.30, 0.33))
place('base cabinet, two shelves', [(0, 0.60, 0.08, 0.11), (0, 0.60, 0.45, 0.47), (0, 0.635, 0.86, 0.914), W], [(x, z) for x in (0.05, 0.15, 0.25, 0.35, 0.45) for z in (0.16, 0.26, 0.52, 0.62, 0.72)], ['fwd', 'slant'], (0.28, 0.0))
place('top drawer, open', [COUNTER, (-0.40, 0.0, 0.66, 0.68), (-0.42, -0.40, 0.66, 0.84), W], [(x, z) for x in (-0.33, -0.23, -0.13, -0.05) for z in (0.72, 0.78)], ['down', 'slant'], (0.22, -0.42))
place('bottom drawer, open', [COUNTER, (-0.45, 0.0, 0.14, 0.16), (-0.47, -0.45, 0.14, 0.38), W], [(x, z) for x in (-0.38, -0.28, -0.18, -0.08) for z in (0.20, 0.30)], ['down', 'slant'], (0.28, -0.47))
place('drawer and cabinet handles', [COUNTER, W], [(-0.04, z) for z in (0.20, 0.40, 0.60, 0.80)], ['fwd', 'slant'])
place('dishwasher, lower rack out', [(0, 0.55, 0.10, 0.914), (-0.60, 0.0, 0.14, 0.20), W], [(x, z) for x in (-0.45, -0.35, -0.25, -0.15) for z in (0.28, 0.40)], ['down', 'slant'], (0.27, -0.6))
place('dishwasher, upper rack out', [(0, 0.55, 0.10, 0.914), (-0.60, 0.0, 0.14, 0.20), (-0.50, 0.0, 0.24, 0.40), W], [(x, z) for x in (-0.40, -0.30, -0.20, -0.10) for z in (0.60, 0.70)], ['down', 'slant'], (0.27, -0.6))
place('oven, rack in', [(0, 0.60, 0.10, 0.30), (0, 0.635, 0.80, 0.914), (-0.48, 0.0, 0.18, 0.24), (0.55, 0.635, 0.30, 0.80), W], [(x, z) for x in (0.05, 0.15, 0.25, 0.35) for z in (0.45, 0.60)], ['fwd', 'slant'], (0.29, 0.0))
place('oven, rack pulled out', [(0, 0.635, 0.10, 0.914), (-0.48, 0.0, 0.18, 0.24), (-0.30, 0.0, 0.44, 0.46), W], [(x, z) for x in (-0.22, -0.12) for z in (0.50, 0.60)], ['down', 'slant', 'fwd'], (0.29, -0.3))
place('fridge shelves', [(0, 0.60, z - 0.02, z) for z in (0.28, 0.58, 0.88, 1.18, 1.43)] + [(0, 0.70, 1.72, 1.80), (0.60, 9, 0, 9)], [(x, z) for x in (0.06, 0.16, 0.26, 0.36) for z in (0.34, 0.44, 0.64, 0.74, 0.94, 1.04, 1.24, 1.49, 1.59)], ['fwd', 'slant'], (0.35, 0.0))
place('fridge bottom drawer, open', [(0, 0.7, 0.05, 1.8), (-0.35, 0.0, 0.10, 0.12), (-0.37, -0.35, 0.10, 0.27)], [(x, z) for x in (-0.28, -0.18, -0.08) for z in (0.16, 0.24)], ['down', 'slant'], (0.30, -0.37))
place('table', [(0, 1.5, 0.71, 0.74)], grid(0.05, 0.75, 0.77, 0.97), ['down', 'slant', 'fwd'], room='dining')
place('low table', [(0, 0.6, 0.0, 0.43)], grid(0.05, 0.55, 0.46, 0.56), ['down', 'slant'], room='living')
place('bed', [(0, 1.5, 0.10, 0.60)], grid(0.05, 0.75, 0.63, 0.73), ['down', 'slant'], room='bedroom')
place('sofa seat', [(0, 0.60, 0.08, 0.45), (0.60, 0.85, 0.08, 0.85)], grid(0.05, 0.55, 0.48, 0.58), ['down', 'slant'], room='living')
place('bookcase', shelf_unit((0.10, 0.45, 0.80, 1.15, 1.50, 1.85), 0.30), [(x, z) for x in (0.05, 0.15, 0.23) for z in (0.16, 0.26, 0.51, 0.61, 0.86, 0.96, 1.21, 1.31, 1.56, 1.66, 1.91)], ['fwd', 'slant'], (0.38, 0.0), room='living')
place('front-load washer or dryer', [(0, 0.65, 0.0, 0.42), (0, 0.65, 0.82, 0.98), (0.55, 9, 0, 9)], [(x, z) for x in (0.05, 0.15, 0.25, 0.35, 0.45) for z in (0.50, 0.60)], ['fwd', 'slant'], (0.20, 0.0), room='laundry')
place('top-load washer', [(0, 0.10, 0.0, 0.95), (0.55, 0.65, 0.0, 1.1), (0.10, 0.55, 0.0, 0.40)], [(x, z) for x in (0.18, 0.28, 0.38, 0.47) for z in (0.46, 0.66, 0.86)], ['down', 'slant'], (0.25, 0.0), room='laundry')
place('basket on the floor', [(0.0, 0.02, 0, 0.30), (0.40, 0.42, 0, 0.30), (0.0, 0.42, 0, 0.02)], [(x, z) for x in (0.08, 0.20, 0.32) for z in (0.08, 0.25)], ['down', 'slant'], (0.25, 0.0), room='laundry')
place('trash can', [(0, 0.35, 0, 0.65)], [(0.10, 0.75), (0.25, 0.75)], ['down', 'slant'])
place('door handle, light switch, thermostat', [(0.05, 9, 0, 9)], [(0.0, 0.95), (0.0, 1.05), (0.03, 1.20), (0.03, 1.35), (0.03, 1.50)], ['fwd', 'slant'], room='any')
place('toilet, seat and bowl', [(0, 0.45, 0, 0.40), (0.45, 0.70, 0, 0.75)], [(x, z) for x in (0.10, 0.25, 0.40) for z in (0.44,)] , ['down', 'slant'], room='bath')
place('bathroom sink', [(0, 0.08, 0.10, 0.86), (0.08, 0.45, 0.10, 0.72), (0.45, 0.55, 0.10, 0.86), (0.55, 9, 0, 9)], [(x, z) for x in (0.15, 0.25, 0.38) for z in (0.77, 0.90, 1.0)], ['down', 'slant'], room='bath')
place('closet rod and shelf', [(0.60, 9, 0, 9), (0.0, 0.40, 1.80, 1.82)], [(0.30, 1.65), (0.15, 1.88), (0.30, 1.88)], ['fwd', 'slant'], room='bedroom')
place('dresser drawer, open', [(0, 0.45, 0, 0.8), (-0.30, 0, 0.55, 0.57), (-0.32, -0.30, 0.55, 0.72)], [(x, z) for x in (-0.22, -0.12) for z in (0.62, 0.70)], ['down', 'slant'], (0.35, -0.32), room='bedroom')
place('wall outlet and low switch', [(0.03, 9, 0, 9)], [(0.0, 0.30), (0.0, 0.40)], ['fwd', 'slant'], room='any')
place('tall standing shelf or top of fridge', [(0, 0.7, 0, 1.75)], [(0.10, 1.82), (0.25, 1.82), (0.40, 1.82)], ['fwd', 'slant'])


DIRS = {'down': np.array([0, 0, -1.0]), 'fwd': np.array([1.0, 0, 0]), 'slant': np.array([1, 0, -1.0]) / np.sqrt(2)}
HB = np.arange(0.15, 1.80, 0.05)  # shoulder height bins
NEAR = 0.02  # how near the base drives up to the furniture

# toe spaces and solid backs under the furniture
for n in PLACES:
    d = None
    if any(b[2] == 0.10 and b[0] == 0 for b in PLACES[n]['boxes']) or n.startswith(('base cabinet', 'sink', 'microwave on', 'over a pot', 'upper', 'dishwasher')):
        d = 0.075
    if n.startswith('oven'): d = 0.06
    if n.startswith('fridge'): d = 0.03
    if n in ('bed', 'bookcase'): d = 0.05 if n == 'bookcase' else None
    if n == 'sofa seat': d = 0.05
    if n in ('front-load washer or dryer', 'dresser drawer, open', 'bathroom sink', 'top-load washer'): d = 0.075 if n == 'bathroom sink' else 0.0
    if d is not None:
        PLACES[n]['boxes'] = PLACES[n]['boxes'] + [(d, 0.635, 0.0, 0.10)]
PLACES['floor, under a counter front (toe space)']['boxes'].append((0.075, 0.635, 0, 0.10))


S = {}


def closest(boxes, still):
    """How near the shoulders can come: the base's own boxes stop at the furniture."""
    s = 1.0
    for x0, _, z0, z1 in [b[:4] for b in boxes]:
        for b in still:
            if min(z1, b[3]) - max(z0, b[2]) > 0.002:
                s = min(s, x0 - NEAR - b[1])
    return s


def load(spec, M, n, seed, still, rides, w):
    """Random poses of one arm, kept if the arm doesn't fold into itself or into what rides along with it. Boxes are in meters from the shoulder axis, (x0, x1, z0, z1, half width), still ones with z from the floor."""
    rng = np.random.default_rng(seed)
    c = Chain(spec['urdf'], spec['root'], spec['tip'], spec['offset'], spec.get('limits'), spec.get('extra_mass', 0))
    out = []
    for _ in range(int(np.ceil(n / 250_000))):
        tip, d, pts, axes, coms = c.fk(c.sample(250_000, rng), True)
        P, t = (k.segments(pts) @ M.T).astype(np.float32), (tip @ M.T).astype(np.float32)
        far = np.where(np.linalg.norm(P, axis=2) > 0.10, 0.02, -1.0)  # the arm's own root sits against the panel
        ok = ~k.folds(P, t) & ~k.hits(P + np.array([0, w, 0], np.float32), far, [(*b[:4], -b[4], b[4]) for b in rides])
        out.append((P[ok], t[ok], (d @ M.T)[ok].astype(np.float32)))
    P, T, D = (np.concatenate(x) for x in zip(*out))
    S.update(P=P, T=T, w=w, thick=spec.get('thick', k.R_TIP), still=still, cone={a: D @ v.astype(np.float32) > 0.85 for a, v in DIRS.items()})


def check(job):
    name, (x, z) = job
    pl = PLACES[name]
    smax = closest(pl['boxes'], S['still'])
    boxes = pl['boxes'] + [k.FLOOR]
    one, two = np.zeros(len(HB), bool), np.zeros(len(HB), bool)
    cone = np.zeros(len(S['T']), bool)
    for a in pl['how']:
        cone |= S['cone'][a]
    T = S['T']
    sx, sh = x - T[:, 0], z - T[:, 2]
    i = np.flatnonzero(cone & (sx <= smax) & (sx >= smax - 1.0) & (sh >= HB[0]) & (sh < HB[-1] + 0.05))
    for part in np.array_split(i, max(1, len(i) // 60_000)):
        if not len(part):
            continue
        P, t = S['P'][part], T[part]
        rad = np.where(np.linalg.norm(P - t[:, None], axis=2) < 0.14, S['thick'], k.R_ARM)
        side, o = P + np.array([0, S['w'], 0], np.float32), np.zeros(len(part), np.float32)
        good = ~k.hits(side + np.stack([sx[part], o, sh[part]], 1)[:, None], rad, boxes)
        good &= ~k.hits(side + np.stack([o, o, sh[part]], 1)[:, None], 0.02, [(*b[:4], -b[4], b[4]) for b in S['still']])
        g1 = g2 = good
        if pl['wall']:
            hw, x0 = pl['wall']
            inside = P[..., 0] + sx[part][:, None] > x0
            g1 = good & ~(inside & (np.abs(P[..., 1] - t[:, None, 1]) > hw - 0.04)).any(1)
            g2 = good & ~(inside & (np.abs(side[..., 1]) > hw - 0.04)).any(1)
        b = np.clip(((sh[part] - HB[0]) / 0.05).astype(int), 0, len(HB) - 1)
        np.logical_or.at(one, b[g1], True)
        y = t[:, 1] + S['w']
        g2 = g2 & (y > 0.05) & (y < 0.12) & (side[..., 1].min(1) > 0.03)
        np.logical_or.at(two, b[g2], True)
    return name, x, z, one, two


def coverage(R, lo, hi, hands=1):
    """Share of points reached with shoulder heights between lo and hi, each place weighing the same."""
    m = (HB + 0.025 >= lo) & (HB + 0.025 <= hi)
    by = {}
    for r in R:
        by.setdefault(r[0], []).append(r[2 + hands][m].any())
    return float(np.mean([np.mean(v) for v in by.values()])), {n: float(np.mean(v)) for n, v in by.items()}


def reach(spec, M, still, rides, w, n=2_000_000, seed=1, procs=10):
    load(spec, M, n, seed, still, rides, w)
    jobs = [(n, p) for n, pl in PLACES.items() for p in pl['pts']]
    with ProcessPoolExecutor(procs, mp_context=mp.get_context('fork')) as p:
        return list(p.map(check, jobs, chunksize=2))
