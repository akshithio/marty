"""Where the hands get on Tala's base: 34 places around a home, then the 16 kitchen jobs with the arm moving there and back, for the left arm and for the mirrored one."""
import importlib.util
import sys
import tempfile
from pathlib import Path

import numpy as np

import dims as D
import links
import kitchen as k
import motion
import places

_s = importlib.util.spec_from_file_location('base_dims', Path(__file__).parent.parent / 'base' / 'dims.py')
B = importlib.util.module_from_spec(_s)
_s.loader.exec_module(B)
X0 = B.CAR_FRONT + D.TO_AXIS  # where the arm turns, from the middle of the base
LO, HI, W, BACK = B.H_LO / 1000, B.H_HI / 1000, B.ARM_Y / 1000, (B.NOSE - B.CAR_FRONT - D.TO_AXIS) / 1000


def part(x0, x1, z0, z1, y):
    return ((x0 - X0) / 1000, (x1 - X0) / 1000, z0 / 1000, z1 / 1000, y / 1000)


# the base's own boxes, the same as in tala/base/check_reach.py. first what stays put, z above the floor, then what rides with the arms, z from the middle of their screws
STILL = [part(-B.NOSE, B.NOSE, B.RAIL_Z0 - 5, B.TOP, B.Y_OUT2), part(B.WX_F - 48, B.WX_F + 48, 0, 96, B.Y_OUT2), part(B.WX_R - 48, B.WX_R + 48, 0, 96, B.Y_OUT2),
         part(B.COL_X0, B.COL_X1 + B.RAIL['h'], B.TOP, B.COL_TOP, B.COL_W / 2), part(B.GUS_X0, B.COL_X1, B.TOP, B.TOP + B.GUS_Z, B.COL_W / 2 + B.PLY), part(B.COL_X1, B.GUS_X1, B.TOP, B.TOP + 100, B.COL_W / 2 + 3 * B.PLY),
         part(-B.NOSE, -B.NOSE + B.BATTERY['size'][1], B.TOP, B.TOP + 197, B.BRICK['size'][1]), part(B.COL_X0 - 85, B.COL_X0, B.TOP, B.TOP + 850, 100),
         part(B.COL_X1 - 84, B.COL_X1 + 23, B.COL_TOP, B.LID + 46, B.MOTOR_Y + B.HOIST['behind']), part(B.COL_X0 + 30, B.COL_X0 + 100, B.CHAIN['z'] - 400, B.CHAIN['z'] + 60, 132)]
RIDES = [part(B.CAR_BACK, B.CAR_FRONT, -72, 72, B.ARM_Y + 72), part(B.CAR_BACK - 24, B.CAR_FRONT, -B.LIFT - B.BLOCK_DZ - 33, -72, 95), part(B.CAR_FRONT, B.CAR_FRONT + B.PLY, -60, 440, 30)]


def touches(P, tip, sx, h, w, back, boxes):
    both = lambda q: [(*b[:4], -b[4], b[4]) for b in q]
    rad = np.where(np.linalg.norm(P - tip[:, None], axis=2) < 0.14, motion.thick, k.R_ARM)
    Wp = motion.world(P, sx, w, h)
    bad = k.hits(Wp, rad, boxes + [k.FLOOR])
    S = Wp - np.stack([sx, np.zeros_like(sx), np.zeros_like(sx)], 1)[:, None]
    r = np.where(np.linalg.norm(P, axis=2) > 0.10, 0.03, -1.0)  # the arm's own root sits against the panel
    return bad | k.hits(S, r, both(STILL)) | k.hits(P + [0, w, 0], r, both(RIDES))


def cover(spec, n=1_000_000):
    R = places.reach(spec, np.eye(3), STILL, RIDES, W, n)
    return R, [places.coverage(R, LO, HI, h) for h in (1, 2)]


def length(p):
    """The share of the 34 places another length of arm or another elbow reaches. Runs in its own process."""
    D.UPPER, D.FORE = p['up'], p['fore']
    D.LIMITS[2] = p['elbow']
    with tempfile.TemporaryDirectory() as t:
        s = links.urdf(1, Path(t))
        places.load(s, np.eye(3), 1_000_000, 1, STILL, RIDES, W)
        R = [places.check((n, q)) for n, pl in places.PLACES.items() for q in pl['pts']]
    return [places.coverage(R, LO, HI, h)[0] for h in (1, 2)]


def main():
    print(f'the arms turn {X0:.1f} mm in front of the middle of the base, {1000 * BACK:.1f} mm behind its front edge and {2 * B.ARM_Y} mm apart. Screw middles from {LO:.2f} to {HI:.2f} m, so the lift axes from {LO + D.DROP / 1000:.2f} to {HI + D.DROP / 1000:.2f} m')
    good = True
    for nm, flip in (('left arm', 1), ('right arm, seen in a mirror', -1)):
        R, ((a, one), (b, two)) = cover(links.urdf(flip))
        ok = a >= 0.94 and b >= 0.94
        good &= ok
        print(f'{"ok  " if ok else "FAIL"} {nm}: {len(R)} points in {len(places.PLACES)} places, {100 * a:.1f}% with one hand, {100 * b:.1f}% with both (the base asks for 94)')
        print('  places where either falls short, % with one hand and with both:', ', '.join(f'{n} {100 * one[n]:.0f} and {100 * two[n]:.0f}' for n in one if min(one[n], two[n]) < 0.995))
        spec = links.urdf(flip)
        motion.touches, k.holds = touches, links.Motors().holds
        _, jobs = motion.plan(spec, np.eye(3), (LO, HI, BACK), W)
        ok_ = [j for j in jobs if not j['short'] and j['path'] is not None]
        both = sum(bool(j['both']) for j in ok_)
        ok = both >= 15 and len(ok_) == 16
        good &= ok
        print(f'{"ok  " if ok else "FAIL"} the 16 kitchen jobs, with the arm moving there and back: {len(ok_)} with one hand, {both} with both, misses', [j['job'] for j in jobs if j['short'] or j['path'] is None] or 'none')
    print('pass' if good else 'FAIL')
    return good


if __name__ == '__main__':
    sys.exit(0 if main() else 1)
