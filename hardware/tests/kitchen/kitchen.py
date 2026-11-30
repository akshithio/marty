"""Which of 16 kitchen jobs each arm can reach, with the arm kept clear of counters, cabinets, the robot's own body and base."""
import itertools
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from arms import ARMS, ROBOTS
from chain import Chain

G, CONE, NEAR = 9.81, 0.85, 0.02
SAMPLES, KEEP = 1_000_000, 1500
BACK, HALF_WIDTH = 0.05, 0.18  # shoulder axis to the base's front edge, and to the robot's middle, for a body of our own
R_ARM, R_TIP = 0.04, 0.025  # half thickness of the arm, and near the gripper
STANDOFF = 0.60  # how much further back than touching the counter the robot may stand
DOWN, FWD = np.array([0, 0, -1.0]), np.array([1.0, 0, 0])

# boxes are (x0, x1, z0, z1), x past the counter's front edge, z above the floor, full width
FLOOR, WALL = (-9, 9, -1, 0.0), (0.635, 9, 0, 9)
COUNTER, UPPER = (0, 0.635, 0.10, 0.914), (0.33, 0.635, 1.372, 2.2)
OVER_STOVE = (0.235, 0.635, 1.372, 1.80)
SINK = [(0, 0.10, 0.10, 0.914), (0.53, 0.635, 0.10, 0.914), (0.10, 0.53, 0.10, 0.70)]
OPEN_MICROWAVE = [(0.235, 0.635, 1.372, 1.40), (0.235, 0.635, 1.68, 1.80), (0.60, 0.635, 1.40, 1.68)]
FRIDGE = [(0, 0.7, 0.10, 1.42), (0, 0.7, 1.80, 1.85)]
SHELVES = [(0.33, 0.635, 1.372, 1.40), (0.33, 0.635, 1.66, 1.68), (0.33, 0.635, 1.94, 1.96), (0.33, 0.635, 2.2, 2.3)]
TASKS = [
    ('pick up off the floor', -0.05, 0.03, 'any', []),
    ('dishwasher rack, pulled out', 0.30, 0.28, 'down', [(0, 0.65, 0, 0.14)]),
    ('drawer handle', -0.03, 0.60, 'fwd', [COUNTER]),
    ('bottom of the sink', 0.30, 0.74, 'down', SINK),
    ('counter, front', 0.15, 0.95, 'down', [COUNTER, UPPER]),
    ('counter, middle', 0.35, 0.95, 'down', [COUNTER, UPPER]),
    ('counter, back', 0.55, 1.00, 'fwd', [COUNTER, UPPER]),
    ('toaster slot, toaster pulled forward', 0.25, 1.22, 'down', [COUNTER, UPPER]),
    ('stir a pot', 0.35, 1.12, 'down', [COUNTER, OVER_STOVE]),
    ('pour into a pot', 0.30, 1.25, 'fwd', [COUNTER, OVER_STOVE]),
    ('back burner', 0.50, 1.08, 'down', [COUNTER, OVER_STOVE]),
    ('microwave over the stove', 0.33, 1.45, 'fwd', [COUNTER] + OPEN_MICROWAVE),
    ('fridge, top shelf', 0.25, 1.50, 'fwd', FRIDGE),
    ('cabinet, bottom shelf', 0.42, 1.46, 'fwd', [COUNTER] + SHELVES),
    ('cabinet, middle shelf', 0.42, 1.74, 'fwd', [COUNTER] + SHELVES),
    ('cabinet, top shelf', 0.42, 2.02, 'fwd', [COUNTER] + SHELVES),
]
# shoulder heights the body can put the arms at, and how far the shoulder sits behind the base's front edge
BODIES = {'AlohaMini2 lift, 0.27 to 0.87 m': (0.274, 0.874, BACK), 'desk column, 0.75 to 1.39 m': (0.75, 1.385, BACK),
          'tall rail, 0.35 to 1.45 m': (0.35, 1.45, BACK)}


def rot(axis, deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return {'x': np.array([[1, 0, 0], [0, c, -s], [0, s, c]]), 'y': np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            'z': np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]


def mounts():
    """The arm base bolted on every square way round, each also tilted 45 degrees forward and 45 outward."""
    square = {}
    for a, b, c in itertools.product((0, 90, 180, 270), repeat=3):
        M = rot('x', a) @ rot('y', b) @ rot('z', c)
        square[tuple(np.round(M).astype(int).ravel())] = np.round(M)
    return [(f'{i}{t}', T @ M) for i, M in enumerate(square.values())
            for t, T in (('', np.eye(3)), (' tilted forward', rot('y', 45)), (' tilted out', rot('x', -45)))]


def hits(P, rad, boxes, y_box=None):
    bad = np.zeros(P.shape[0], bool)
    for b in boxes:
        x0, x1, z0, z1 = b[:4]
        m = (P[..., 0] > x0 - rad) & (P[..., 0] < x1 + rad) & (P[..., 2] > z0 - rad) & (P[..., 2] < z1 + rad)
        if len(b) == 6:
            m &= (P[..., 1] > b[4] - rad) & (P[..., 1] < b[5] + rad)
        bad |= m.any(1)
    return bad


def holds(c, axes, coms, pts, M, rated, sprung=()):
    """Largest mass at the gripper that every joint holds still at its rated torque, per pose. Springs carry the arm at `sprung`."""
    down, tip = M.T @ np.array([0, 0, -1.0]), pts[-1]
    out = np.full(len(tip), 99.0)
    for j, (a, p, kind) in enumerate(axes):
        if kind == 'prismatic':
            continue
        tq = lambda r: (a * np.cross(r - p, down)).sum(1) * G
        g = 0 if j in sprung else sum(m * tq(x) for m, x, i in coms if i > j and m)
        k = tq(tip)
        room = (rated[j] - np.sign(k) * g) / np.maximum(np.abs(k), 1e-6)
        out = np.minimum(out, np.where(np.abs(g) > rated[j], 0, room))
    return np.maximum(out, 0)


def segments(pts):
    P = [a + (b - a) * t for a, b in zip(pts[1:-1], pts[2:]) for t in (0, 0.25, 0.5, 0.75)]
    return np.stack(P, 1)


def folds(P, tip):
    """The arm touching itself, between points more than 20 cm apart along the arm."""
    Q = np.concatenate([P, tip[:, None]], 1)
    along = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(Q, axis=1), axis=2)[0])])
    a, b = np.nonzero(np.subtract.outer(along, along) > 0.20)
    return (np.linalg.norm(Q[:, a] - Q[:, b], axis=2) < 0.06).any(1)


def run(spec, rng, bodies=BODIES, ways=None, half_width=HALF_WIDTH):
    c = Chain(spec['urdf'], spec['root'], spec['tip'], spec['offset'], spec.get('limits'), spec.get('extra_mass', 0))
    q = c.sample(SAMPLES, rng)
    T, D = (np.concatenate(z).astype(np.float32) for z in zip(*(c.fk(x) for x in np.array_split(q, 12))))
    best = {}
    for mname, M in ways or mounts():
        t, d = T @ M.T.astype(np.float32), D @ M.T.astype(np.float32)
        for body, (lo, hi, back) in bodies.items():
            one, both, load = [], [], []
            for tname, x, z, how, boxes in TASKS:
                want = {'down': DOWN, 'fwd': FWD, 'any': None}[how]
                ok = (t[:, 0] >= x + back + NEAR) & (t[:, 0] <= x + back + NEAR + STANDOFF) & (z - t[:, 2] >= lo) & (z - t[:, 2] <= hi)
                if want is not None:
                    ok &= d @ want.astype(np.float32) > CONE
                i = np.flatnonzero(ok)
                if len(i) > KEEP:
                    i = rng.choice(i, KEEP, replace=False)
                if not len(i):
                    one.append(False), both.append(False), load.append(0)
                    continue
                tip, _, pts, axes, coms = c.fk(q[i], True)
                P = segments(pts) @ M.T
                tw = tip @ M.T
                sx, sh = x - tw[:, 0], z - tw[:, 2]  # where the shoulder has to be
                clear = np.linalg.norm(P - tw[:, None], axis=2)
                rad = np.where(clear < 0.14, spec.get('thick', R_TIP), R_ARM)
                W = P + np.stack([sx, np.full_like(sx, half_width), sh], 1)[:, None]
                arm_hit = hits(W, rad, boxes + [FLOOR, WALL])
                B = W - np.stack([sx, np.zeros_like(sx), np.zeros_like(sx)], 1)[:, None]
                arm_hit |= hits(B, 0.02, [(-0.25, -0.04, 0.2, 9, -0.10, 0.10), (-0.50, back, 0.0, 0.22, -0.25, 0.25)])
                arm_hit |= folds(P, tw)
                good = ~arm_hit
                one.append(bool(good.any()))
                h = holds(c, axes, coms, pts, M, spec['rated'], spec.get('sprung', ()))
                load.append(float(min(np.quantile(h[good], 0.9), 5)) if good.any() else 0)
                # both hands at the job 15 cm apart, with one stance and one lift height
                y = tw[good, 1] + half_width
                bins = set(zip((sh[good] // 0.05).astype(int), (sx[good] // 0.05).astype(int), (y // 0.05).astype(int)))
                both.append(any((a, b, 2 - k) in bins for a, b, k in bins))
            score = (sum(both) + sum(one), sum(load))
            if body not in best or score > best[body][0]:
                best[body] = (score, mname, one, both, load)
    return best


def show(name, best):
    for body, (_, mname, one, both, load) in best.items():
        work = [w for w, o, (n, *_r) in zip(load, one, TASKS) if o and ('counter' in n or 'pot' in n)]
        print(f'{name} | {body} | one arm {sum(one)} both {sum(both)} of {len(TASKS)} | can hold all day at the hardest counter or stove job {min(work, default=0):.1f} kg'
              f' | mount {mname} | misses: ' + (', '.join(n for (n, *_), o in zip(TASKS, one) if not o) or 'none'), flush=True)


def whole(name):
    s = ROBOTS[name]
    ways = [('as built', rot('z', s['as_built']))] if 'as_built' in s else None
    return name, run(s, np.random.default_rng(1), {'as built': s['body']}, ways, s['half_width'])


def arm(name):
    return name, run(ARMS[name], np.random.default_rng(1))


if __name__ == '__main__':
    with ProcessPoolExecutor() as pool:
        for name, best in itertools.chain(pool.map(whole, ROBOTS), pool.map(arm, ARMS)):
            show(name, best)
