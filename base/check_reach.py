"""The 16 kitchen jobs again with two Maker Arms, this time with the real mast, carriage, camera post, stays and wheels in the way."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / 'frame'))
import dims as D
import kitchen as k
import motion
import render

S = D.SHOULDER_X


def box(x0, x1, z0, z1, y):
    return ((x0 - S) / 1000, (x1 - S) / 1000, z0 / 1000, z1 / 1000, -y / 1000, y / 1000)


W = D.WHEEL_Y + D.HUB['flange_to_back']
# what stays put, z above the floor
STILL = [box(D.MX - 20, D.MAST_FRONT + D.RAIL['h'], D.TOP, D.ZT, D.MY + 22), box(D.MX - 20, D.MX + 20, D.TOP, 660, 216), box(-250, D.MX, D.TOP, 900, 112), box(-295, 40, D.TOP, 400, 250),
         box(D.S_X0, D.S_X1, 100, D.TOP, 250), box(D.WX_F - 70, D.WX_F + 70, 0, 140, W), box(D.WX_R - 70, D.WX_R + 70, 0, 140, W), box(D.P2_X - 50, D.P1_X + 23, D.ZT, D.P_Z + 45, 215),
         box(34, 58, 215, 1062, 281)]  # the last is the cable chains' still runs, their plates and the stop switch
# what rides with the shoulders, z from the shoulder line
RIDES = [box(D.CAR_BACK - 25, D.CAR_FRONT, -75, 75, 285), box(D.CAR_BACK - 25, D.CAR_FRONT, -145, 145, 112), box(D.CAR_FRONT, D.CAR_FRONT + 40, -138, 412, 20), box(D.CAR_BACK - 15, D.CAR_BACK, -645, 60, 281)]


def touches(P, tip, sx, h, w, back, boxes):
    rad = np.where(np.linalg.norm(P - tip[:, None], axis=2) < 0.14, motion.thick, k.R_ARM)
    Wp = motion.world(P, sx, w, h)
    bad = k.hits(Wp, rad, boxes + [k.FLOOR])
    B = Wp - np.stack([sx, np.zeros_like(sx), np.zeros_like(sx)], 1)[:, None]
    ride = P + [0, w, 0]
    far = np.linalg.norm(P, axis=2) > 0.10  # the arm's own root sits against the plate
    r = np.where(far, 0.03, -1.0)
    return bad | k.hits(B, r, STILL) | k.hits(ride, r, RIDES)


def main():
    r, M = render.robot('maker-arms')
    out = {}
    for name, f in (('with a thin mast and a 0.5 m box, as before', motion.touches), ('with the real base', touches)):
        motion.touches = f
        carry, jobs = motion.plan(r['spec'], M, r['body'], r['w'])
        ok = [j for j in jobs if not j['short'] and j['path'] is not None]
        out[name] = (len(ok), sum(j['both'] for j in ok))
        print(name, out[name], 'misses', [j['job'] for j in jobs if j['short'] or j['path'] is None], flush=True)
    return out


if __name__ == '__main__':
    n = main()
    sys.exit(0 if n['with the real base'][1] >= 15 else 1)
