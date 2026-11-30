"""Where the hands get with the real base, column, carriage, hoist and camera post in the way: 34 places around a home, then the 16 kitchen jobs with their full arm paths."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[3] / 'hardware' / 'tests' / 'kitchen'))
import dims as D
import kitchen as k
import motion
import places
from arms import ARMS

X0 = D.SHOULDER_X


def part(x0, x1, z0, z1, y):
    return ((x0 - X0) / 1000, (x1 - X0) / 1000, z0 / 1000, z1 / 1000, y / 1000)


# what stays put, z above the floor
STILL = [part(-D.NOSE, D.NOSE, D.RAIL_Z0 - 5, D.TOP, D.Y_OUT2), part(D.WX_F - 48, D.WX_F + 48, 0, 96, D.Y_OUT2), part(D.WX_R - 48, D.WX_R + 48, 0, 96, D.Y_OUT2),
         part(D.COL_X0, D.COL_X1 + D.RAIL['h'], D.TOP, D.COL_TOP, D.COL_W / 2), part(D.GUS_X0, D.COL_X1, D.TOP, D.TOP + D.GUS_Z, D.COL_W / 2 + D.PLY), part(D.GUS_X0, D.GUS_X1, D.TOP, D.TOP + 2 * D.PLY, D.COL_W / 2 + 3 * D.PLY),
         part(-D.NOSE, -D.NOSE + D.BATTERY['size'][1], D.TOP, D.TOP + 197, D.BRICK['size'][1]), part(D.COL_X0 - 85, D.COL_X0, D.TOP, D.TOP + 850, 100),
         part(D.COL_X1 - 84, D.COL_X1 + 23, D.COL_TOP, D.LID + 46, D.MOTOR_Y + D.HOIST['behind']), part(D.COL_X0 + 30, D.COL_X0 + 100, D.CHAIN['z'] - 400, D.CHAIN['z'] + 60, 132)]
# the front edge of the long braces slopes down, so it is four steps
SLOPE = [D.COL_X1 + (D.GUS_X1 - D.COL_X1) * k / 4 for k in range(5)]
STILL += [part(a, c, D.TOP, D.TOP + 30 + (D.GUS_Z - 30) * (D.GUS_X1 - a) / (D.GUS_X1 - D.COL_X1), D.COL_W / 2 + D.PLY) for a, c in zip(SLOPE, SLOPE[1:])]
# what rides with the shoulders, z from the shoulder line
RIDES = [part(D.CAR_BACK, D.CAR_FRONT, -72, 72, D.ARM_Y + 72), part(D.CAR_BACK - 24, D.CAR_FRONT, -D.LIFT - D.BLOCK_DZ - 33, -72, 95), part(D.CAR_FRONT, D.CAR_FRONT + D.PLY, -60, 440, 30)]


def touches(P, tip, sx, h, w, back, boxes):
    both = lambda q: [(*b[:4], -b[4], b[4]) for b in q]
    rad = np.where(np.linalg.norm(P - tip[:, None], axis=2) < 0.14, motion.thick, k.R_ARM)
    Wp = motion.world(P, sx, w, h)
    bad = k.hits(Wp, rad, boxes + [k.FLOOR])
    B = Wp - np.stack([sx, np.zeros_like(sx), np.zeros_like(sx)], 1)[:, None]
    r = np.where(np.linalg.norm(P, axis=2) > 0.10, 0.03, -1.0)  # the arm's own root sits against the panel
    return bad | k.hits(B, r, both(STILL)) | k.hits(P + [0, w, 0], r, both(RIDES))


def main():
    arm, M = ARMS['Maker Arm'], dict(k.mounts())['19 tilted out']
    lo, hi, w = D.H_LO / 1000, D.H_HI / 1000, D.ARM_Y / 1000
    full = places.reach(arm, M, [(-0.3, 0.0, 0.0, 0.05, 0.1)], [], w)
    R = places.reach(arm, M, STILL, RIDES, w)
    most = [places.coverage(full, 0.15, 1.85, n)[0] for n in (1, 2)]
    got = [places.coverage(R, lo, hi, n)[0] for n in (1, 2)]
    print(f'{len(R)} points in {len(places.PLACES)} places. The arms alone, on a base of no size with any shoulder height: {100 * most[0]:.1f}% with one hand, {100 * most[1]:.1f}% with both. With this base: {100 * got[0]:.1f}% and {100 * got[1]:.1f}%')
    print('other lift ranges on the same base, one hand and both, %:')
    for a, b in ((lo, 1.25), (lo, 1.45), (lo, 1.55), (lo, hi), (0.55, hi), (0.65, hi), (0.15, 1.85)):
        print(f'  {a:.2f} to {b:.2f} m: {100 * places.coverage(R, a, b, 1)[0]:.1f} {100 * places.coverage(R, a, b, 2)[0]:.1f}')
    one, two, top = places.coverage(R, lo, hi, 1)[1], places.coverage(R, lo, hi, 2)[1], places.coverage(full, 0.15, 1.85, 1)[1]
    print('places where either falls short, % with one hand, both, and one arm alone on no base:')
    for n in one:
        if min(one[n], two[n]) < 0.995:
            print(f'  {n}: {100 * one[n]:.0f} {100 * two[n]:.0f} {100 * top[n]:.0f}')
    spec, lift, w = ARMS['Maker Arm'], (0.35, 1.45, 0.05), 0.18
    M2 = dict(k.mounts())[next(iter(k.run(spec, np.random.default_rng(1), {'b': lift}, None, w).values()))[1]]
    motion.touches = touches
    _, jobs = motion.plan(spec, M2, lift, w)
    ok = [j for j in jobs if not j['short'] and j['path'] is not None]
    both = sum(bool(j['both']) for j in ok)
    print(f'the 16 kitchen jobs, with the arm moving there and back: {len(ok)} with one hand, {both} with both, misses', [j['job'] for j in jobs if j['short'] or j['path'] is None])
    good = got[0] >= 0.94 and got[1] >= 0.94 and both >= 15
    print('pass' if good else 'FAIL')
    return good


if __name__ == '__main__':
    sys.exit(0 if main() else 1)
