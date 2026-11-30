"""What the hands reach: the 34 places in a home and the 16 kitchen jobs, for AhaRobot as published and for this one."""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE / 'kitchen'))
sys.path.append(str(HERE.parent))
import kitchen as K
import places
import robot as R
from arms import ROBOTS
from chain import Chain

SPEC, M = dict(ROBOTS['AhaRobot, whole robot']), K.rot('z', 90)
places.HB = np.arange(0.15, 2.0, 0.05)
RIDES = [((R.PLATE['ear'] - R.SHOULDER['x']) / 1000, (R.PLATE['x1'] - R.SHOULDER['x']) / 1000, (R.PLATE['z0'] - R.SHOULDER['up']) / 1000, (R.PLATE['z1'] - R.SHOULDER['up']) / 1000, R.FACE_Y / 1000)]  # the carriage plate


def still(stock):
    """Boxes of what doesn't move, (x0, x1, z0, z1, half width), meters from the shoulder axis. The published robot's are read off Astra.STEP."""
    if stock:
        return [(-0.365, 0.0755, 0.15, 0.18, 0.25), (0.0, 0.110, 0.0, 0.142, 0.276), (-0.41, -0.265, 0.0, 0.15, 0.04), (0.0455, 0.0755, 0.18, 0.51, 0.06), (-0.026, 0.026, 0.18, 1.536, 0.08),
                (-0.365, -0.125, 0.18, 0.40, 0.12), (-0.375, -0.075, 0.44, 0.64, 0.12)]
    s, D, mm = R.SHOULDER['x'], R.DECK, 1e-3
    r = R.WHEEL['d'] / 2
    top = R.TOP + R.BAR[2]
    out = [(D['x0'] - s, D['x1'] - s, D['under'], R.TOP, D['w'] / 2), (R.WHEEL['x'] - r - s, R.WHEEL['x'] + r - s, 0, 2 * r, 278), (R.CASTER['x'] - 76 - s, R.CASTER['x'] + 76 - s, 0, D['under'], R.CASTER['y'] + 76),
           (-20 - s, 20 - s, R.TOP, top + 75, R.OUT_Y + R.RAIL['h']), (R.PULLEY['x'] - 8 - s, -20 - s, R.TOP, top, R.BELT_Y + 2), (-165 - s, -20 - s, R.TOP, R.TOP + 68, 75), (D['x0'] - s, -363 - s, R.TOP, R.TOP + 203, 225), (-320 - s, -60 - s, R.TOP, R.TOP + 640, 95)]
    return [tuple(v * mm for v in b) for b in out]


STOCK_SIDE, OUR_SIDE = 0.066, (R.W['x'] + R.W['wall'] + R.W['gap'] + R.FACEW + 1 + R.W['cover'] + R.SERVO['face'] + 28.2 - R.W['yaw'][0]) / 1000  # how far the pitch servo sticks out sideways from the wrist


class Wide(Chain):
    """Their arm with the pitch servo that sticks out beside the wrist."""
    side, spur = STOCK_SIDE, None

    def fk(self, q, full=False):
        out = super().fk(q, full)
        if full:
            a, p, _ = out[3][3]
            Wide.spur = [p + a * Wide.way * r for r in (0.4 * Wide.side, Wide.side - 0.02)]
        return out


K.Chain = places.Chain = Wide
plain = K.segments
K.segments = lambda pts: np.concatenate([plain(pts)] + [s[:, None] for s in Wide.spur], 1)
folds = K.folds
K.folds = lambda P, tip: folds(P[:, :-2], tip)  # the servo's two points are no part of the arm's own line
Wide.way = 1.0
c = Wide(SPEC['urdf'], SPEC['root'], SPEC['tip'], SPEC['offset'], SPEC.get('limits'))
Wide.way = float(np.sign((c.fk(np.zeros((1, c.sample(1, np.random.default_rng(0)).shape[1])), True)[3][3][0] @ M.T)[0, 1]))  # outward, for the left arm


def main():
    out = {}
    for name, lo, hi, back, w, rated, st in (('AhaRobot as published', 0.227, 1.427, 0.110, 0.133, [3.9, 3.9, 1.47, 1.47, 1.47], still(True)),
                                             ('this one', (R.LOW + R.SHOULDER['up']) / 1000, (R.LOW + R.TRAVEL + R.SHOULDER['up']) / 1000, (R.WHEEL['x'] + R.WHEEL['d'] / 2 - R.SHOULDER['x']) / 1000, (R.FACE_Y + R.SHOULDER['out']) / 1000,
                                              [3.9, 3.9, 1.47, 1.47 * R.RATIO[1] / R.RATIO[0] * len(R.PAIR), 1.47], still(False))):
        Wide.side = STOCK_SIDE if name != 'this one' else OUR_SIDE
        g = places.reach(SPEC, M, st, RIDES if name == 'this one' else [(-0.04, 0.04, -0.10, 0.10, 0.085)], w, n=3_000_000)
        (one, o), (two, t) = places.coverage(g, lo, hi, 1), places.coverage(g, lo, hi, 2)
        b = K.run(dict(SPEC, rated=rated), np.random.default_rng(1), {'b': (lo, hi, back)}, [('as built', M)], w)['b']
        jobs = {T[0]: [bool(a), bool(c), round(float(k), 1)] for T, a, c, k in zip(K.TASKS, b[2], b[3], b[4])}
        out[name] = dict(lift=[round(lo, 3), round(hi, 3)], places_one=round(100 * one, 1), places_both=round(100 * two, 1), jobs_one=int(sum(b[2])), jobs_both=int(sum(b[3])), jobs=jobs,
                         short={n: [round(100 * o[n]), round(100 * t[n])] for n in o if min(o[n], t[n]) < 0.995})
        print(name, {k: v for k, v in out[name].items() if k != 'jobs'}, 'misses', [n for n, v in jobs.items() if not v[1]], flush=True)
    (HERE / 'results' / 'reach.json').write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
