import numpy as np
import arm
from tasks import TASKS

STARTS, ITERS, W = 150, 40, 0.15
DOWN, FWD = np.array([0.0, 0, -1]), np.array([0.0, -1, 0])
CONE = 0.85  # cosine, the claw points within 32 degrees of the wanted direction
rng = np.random.default_rng(1)


def fk_long(q, extra):
    """The same arm with the upper arm and forearm made longer, in meters."""
    joints = [arm.JOINTS[2], arm.JOINTS[3]]
    old = [j.find('origin').get('xyz') for j in joints]
    for j, s, e in zip(joints, old, extra):
        o = np.array(list(map(float, s.split())))
        j.find('origin').set('xyz', ' '.join(map(str, o * (1 + e / np.linalg.norm(o)))))
    r = arm.fk(q)
    for j, s in zip(joints, old):
        j.find('origin').set('xyz', s)
    return r


def residual(q, target, want, extra):
    p, d = fk_long(q, extra)
    return np.concatenate([target - p] + ([] if want is None else [W * (want - d)]), 1), p, d


def solve(x, y, z, how, extra=(0, 0)):
    """Claw at (x forward, y left, z up) of the arm base, pointing the wanted way. True if any start gets there."""
    target, want = np.array([y, -x, z]), {'down': DOWN, 'fwd': FWD, 'any': None}[how]
    lo, hi = arm.LIMITS[:, 0], arm.LIMITS[:, 1]
    q = rng.uniform(lo, hi, (STARTS, 6))
    for _ in range(ITERS):
        e, p, d = residual(q, target, want, extra)
        J = np.zeros(e.shape + (6,))
        for k in range(6):
            dq = q.copy()
            dq[:, k] += 1e-4
            J[:, :, k] = (e - residual(dq, target, want, extra)[0]) / 1e-4
        JT = J.transpose(0, 2, 1)
        step = JT @ np.linalg.solve(J @ JT + 1e-4 * np.eye(e.shape[1]), e[:, :, None])
        q = np.clip(q + step[:, :, 0].clip(-0.4, 0.4), lo, hi)
    _, p, d = residual(q, target, want, extra)
    ok = np.linalg.norm(target - p, axis=1) < 0.02
    return bool((ok if want is None else ok & (d @ want > CONE)).any())


ROBOTS = [
    ('stock', 0.274, 0.874, 0.19, (0, 0)),
    ('40 cm taller', 0.274, 1.274, 0.19, (0, 0)),
    ('60 cm taller', 0.274, 1.474, 0.19, (0, 0)),
    ('60 cm taller, arms moved forward 9 cm', 0.274, 1.474, 0.10, (0, 0)),
    ('60 cm taller, arms at the front edge', 0.274, 1.474, 0.04, (0, 0)),
    ('60 cm taller, arms at the front edge, links 10 cm longer', 0.274, 1.474, 0.04, (0.05, 0.05)),
]
if __name__ == '__main__':
    for profile, lim in arm.RANGES.items():
        arm.LIMITS = lim
        print(f'\n=== joint ranges: {profile} ===')
        # poses the arm is known to reach, taken from its own forward model, with the wanted direction
        q = rng.uniform(lim[:, 0], lim[:, 1], (200_000, 6))
        p, d = arm.fk(q)
        for how, want in (('down', DOWN), ('fwd', FWD)):
            i = np.flatnonzero(d @ want > 0.97)[:40]
            n = sum(solve(-p[k, 1], p[k, 0], p[k, 2], how) for k in i)
            print('check', how, n, 'of', len(i), 'known poses found', flush=True)
        for name, lo, hi, back, extra in ROBOTS:
            row = []
            for _, x, z, how in TASKS:
                one = both = False
                for h in np.linspace(lo, hi, 13):
                    both = both or solve(x + back, 0.187, z - h, how, extra)
                    one = one or both or solve(x + back, 0.0, z - h, how, extra)
                    if both:
                        break
                row.append('both' if both else 'one' if one else '-')
            print(f'{name}: one arm {sum(r != "-" for r in row)} of {len(TASKS)}, both {sum(r == "both" for r in row)}')
            print('   misses: ' + (', '.join(t[0] for t, r in zip(TASKS, row) if r == '-') or 'none'), flush=True)
