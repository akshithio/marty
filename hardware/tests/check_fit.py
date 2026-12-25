"""Nothing runs into anything: every pair of parts, screws and nuts too, with both carriages at five heights, the hand through its pitch and roll, the wrist through its yaw, and the gear through a tooth."""
import json
import multiprocessing as mp
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cadquery as cq
import numpy as np

HERE = Path(__file__).parent
sys.path.append(str(HERE.parent))
import robot as R

SMALL = 4.0  # mm3, what counts as touching


def bb(s):
    b = s.BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax])


def solids(p):
    """A part's solids and their boxes, once."""
    if not hasattr(p, 'boxes'):
        p.solids = p.shape.Solids() or [p.shape]
        p.boxes = np.array([bb(s) for s in p.solids])
    return p.solids, p.boxes


def cross(p, q):
    """How much two parts overlap, in mm3."""
    if (p.kind == q.kind == 'theirs') or q.name.startswith(p.into or '-') or p.name.startswith(q.into or '-'):
        return 0.0
    (s, a), (t, b) = solids(p), solids(q)
    near = ((a[:, None, :3] < b[None, :, 3:] - 0.05) & (b[None, :, :3] < a[:, None, 3:] - 0.05)).all(2)
    return sum(s[i].intersect(t[j]).Volume() for i, j in zip(*np.nonzero(near)))


def hits(pairs):
    out = [(p.name, q.name, round(v)) for p, q in pairs if (v := cross(p, q)) > SMALL]
    return sorted(out)


def turned(p, *turns):
    s = p.shape
    for at, way, deg in turns:
        a = cq.Vector(*at)
        s = s.rotate(a, a + cq.Vector(*way), deg)
    return R.Part(p.name, p.kind, s, 0.0, p.into)


def at_height(lift):
    P = R.build(lift)
    lo, hi = (np.array([f(solids(p)[1]) for p in P]) for f in (lambda b: b[:, :3].min(0), lambda b: b[:, 3:].max(0)))
    near = np.triu(((lo[:, None] < hi[None] - 0.05) & (lo[None] < hi[:, None] - 0.05)).all(2), 1)
    # the gear and pinion are checked tooth by tooth
    return len(P), hits((P[i], P[j]) for i, j in zip(*np.nonzero(near)) if {P[i].name[:11], P[j].name[:11]} != {'wrist gear ', 'wrist pinio'})


def wrist_parts():
    d, scr = R.wrist()
    ours = {n: R.Part('wrist ' + n, 'bought' if n.startswith('servo') else 'print', s) for n, s in d.items()} | {n: R.Part('wrist ' + n, 'screw', s, 0.0, i) for n, (s, i) in scr.items()}
    return ours, [(R.Part(f'their {i}', 'theirs', s), bb(s)) for i, s in R.stock_arm()]


PITCH = ((0, R.W['y'], R.W['z']), (1, 0, 0))
ROLL = ((R.W['yaw'][0], R.W['y'], 0), (0, 0, 1))
moves = lambda n: n == 'gear' or n.startswith('hub')


def hand_at(job):
    """What the roll servo and the gear turn, against what stays on the wrist's yaw axis."""
    roll, a = job
    ours, arm = wrist_parts()
    fixed = [p for n, p in ours.items() if not moves(n)]
    hand = [p for p, b in arm if b[2] > 755 and b[4] < 20]
    rolls = {p.name for p, b in arm if b[2] > 797.9 and b[4] < 20}
    plate = R.Part('hand camera plate', 'print', R.hand_camera())
    cam = R.Part('hand camera', 'bought', R.webcam())
    h = [turned(p, (*ROLL, roll)) if p.name in rolls or p.name.startswith('hand') else p for p in hand + [plate, cam]]
    # each part turned once, so its boxes are worked out once
    h = [turned(p, (*PITCH, a)) for p in h]
    gear = [turned(ours[n], (*PITCH, a)) for n in ours if moves(n)]
    found = hits([(p, f) for p in h for f in fixed] + [(p, f) for p in gear for f in fixed if f.name[:-2] != 'wrist pinion'])
    if found:  # does their own wrist touch there too
        stock = [R.Part(f'their own {i}', 'stock', s) for i, s, pitch in R.whole_arm() if pitch]
        theirs = hits((p, f) for p in h if p.kind == 'theirs' for f in stock)
        if sum(v for *_, v in theirs) >= sum(v for *_, v in found):
            found = [('as theirs', sum(v for *_, v in found), sum(v for *_, v in theirs))]
    return f'pitch {a} roll {roll}', found


def yaw_at(a):
    ours, arm = wrist_parts()
    yaw = ((R.W['yaw'][0], 0, R.W['yaw'][1]), (0, 1, 0), a)
    turning = [turned(p, yaw) for p in ours.values()]
    return f'yaw {a}', hits((p, q) for p in turning for q, b in arm if b[2] > 530 and b[1] > 30)


def tooth(k, n=8):
    ours, _ = wrist_parts()
    t = 360 / R.RATIO[1] * k / n
    g, out = turned(ours['gear'], (*PITCH, t)).shape, []
    for p, a in enumerate(R.PAIR):
        at = (0, R.W['y'] + R.CENTER * np.sin(np.radians(a)), R.W['z'] - R.CENTER * np.cos(np.radians(a)))
        v = g.intersect(turned(ours[f'pinion {p}'], (at, PITCH[1], -t * R.RATIO[1] / R.RATIO[0])).shape).Volume()
        out += [] if v < SMALL else [('gear', f'pinion {p}', round(v))]
    return f'tooth {k}', out


def main():
    bad = {}
    with ProcessPoolExecutor(8, mp_context=mp.get_context('spawn')) as pool:
        heights = [(h, pool.submit(at_height, h)) for h in (0.0, 0.25, 0.5, 0.75, 1.0)]
        rest = [pool.submit(hand_at, (r, a)) for r in (-90, 0, 90) for a in range(-90, 91, 15)] + [pool.submit(yaw_at, a) for a in range(0, 360, 15)] + [pool.submit(tooth, k) for k in range(8)]
        for f in rest:
            n, o = f.result()
            bad[n] = o
            if o:
                print(n, o, flush=True)
        print('wrist done', flush=True)
        for h, f in heights:
            n, bad[f'lift {h}'] = f.result()
            print('lift', h, bad[f'lift {h}'] or 'clear', flush=True)
    same = {a: v[0][1:] for a, v in bad.items() if v and v[0][0] == 'as theirs'}  # mm3 here and on their own wrist
    bad = {a: [] if a in same else v for a, v in bad.items()}
    k = sum(len(v) for v in bad.values())
    (HERE / 'results' / 'fit.json').write_text(json.dumps(dict(parts=n, positions=len(bad), overlaps=k, found={a: v for a, v in bad.items() if v}, touches_where_theirs_does=same), indent=1))
    print(n, 'parts,', len(bad), 'positions checked,', k, 'overlaps, and', len(same), 'where their own wrist touches more')


if __name__ == '__main__':
    main()
