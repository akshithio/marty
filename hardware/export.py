"""The files to make it from: the print files, each lying the way it is printed, the wood pieces as a drawing, the bar cuts and the whole robot as STEP."""
import json
import shutil
from pathlib import Path

import cadquery as cq
import numpy as np

import cuts
import robot as R

HERE = Path(__file__).parent
OUT, PRINTS = HERE / 'out', HERE / 'prints'
THEIR_PRINTS = {'ShoulderMotorMount': 4, 'ShoulderMount': 8, 'ElbowMotorMount': 4, 'WristYaw': 2, 'WristRoll': 1, 'WristRoll_Mirrored': 1, 'Effector': 2, 'Finger': 2, 'FingerOppo': 2, 'Rack': 4, 'Gear': 2}
SOLID = 0.55  # 4 walls and 40% fill weigh about 55% of solid


def volume(f):
    b = f.read_bytes()
    n = int(np.frombuffer(b[80:84], '<u4')[0])
    v = np.frombuffer(b[84:84 + 50 * n], np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v'].reshape(-1, 3, 3).astype(float)
    return abs(np.einsum('ij,ij->i', v[:, 0], np.cross(v[:, 1], v[:, 2])).sum() / 6)


def stand(s, up):
    """Turned so that up points up, on the bed, and how much of it touches the bed."""
    o = cq.Vector(0, 0, 0)
    s = {'z': s, '-z': s.rotate(o, cq.Vector(1, 0, 0), 180), 'y': s.rotate(o, cq.Vector(1, 0, 0), 90), '-y': s.rotate(o, cq.Vector(1, 0, 0), -90), 'x': s.rotate(o, cq.Vector(0, 1, 0), -90), '-x': s.rotate(o, cq.Vector(0, 1, 0), 90)}[up]
    b = s.BoundingBox()
    s = s.translate(cq.Vector(-b.xmin, -b.ymin, -b.zmin))
    return s, sum(f.Area() for f in s.Faces() if f.geomType() == 'PLANE' and f.normalAt().z < -0.99 and f.BoundingBox().zmax < 0.02)


def prints():
    PRINTS.mkdir(parents=True, exist_ok=True)
    P = {p.name: p.shape for p in R.build(0.5, arms=False) if p.kind == 'print'}
    w = R.wrist()[0]
    m = lambda s: s.mirror('YZ')
    ours = {'wrist bracket left': (w['bracket'], 1, '-z'), 'wrist bracket right': (m(w['bracket']), 1, '-z'), 'wrist gear': (w['gear'], 2, '-x'), 'wrist pinion': (w['pinion 0'], 2 * len(R.PAIR), 'x'), 'servo cover left': (w['cover'], 1, 'x'), 'servo cover right': (m(w['cover']), 1, '-x'),
            'hand camera plate': (R.hand_camera(), 2, 'x'), 'axle block top left': (P['axle block top l'], 1, '-z'), 'axle block top right': (P['axle block top r'], 1, '-z'), 'axle block low': (P['axle block low l'], 2, 'z'),
            'belt clamp': (P['belt clamp l'], 2, 'y'), 'belt clamp back': (P['belt clamp back l'], 2, 'y'), 'idler bracket left': (P['idler bracket l'], 1, 'y'), 'idler bracket right': (P['idler bracket r'], 1, '-y'),
            'head bracket left': (P['head bracket l'], 1, 'y'), 'head bracket right': (P['head bracket r'], 1, '-y'), 'switch holder left': (P['switch holder l'], 1, 'z'), 'switch holder right': (P['switch holder r'], 1, 'z'), 'camera mast': (P['camera mast'], 1, 'y'), 'stop shelf': (P['stop shelf'], 1, 'x')}
    rows = []
    for n, (s, k, up) in ours.items():
        s, area = stand(s, up)
        assert area > 100 and len(s.Solids()) == 1, (n, area, len(s.Solids()))
        cq.exporters.export(cq.Workplane(obj=s), str(PRINTS / f'{n}.stl'), tolerance=0.05, angularTolerance=0.1)
        rows.append((n, k, s.Volume(), round(area)))
    for n, k in THEIR_PRINTS.items():
        f = next(f for f in (R.THEIRS / 'STL').iterdir() if f.stem == n)
        shutil.copyfile(f, PRINTS / f'{n}.stl')
        rows.append((f'theirs: {n}', k, volume(f), 0))
    return [(n, k, round(v * R.KG['print'] * 1000 * SOLID), a) for n, k, v, a in rows]


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True)
    pr, wd = prints(), cuts.plywood()
    cuts.alum()
    a = cq.Assembly()
    for p in R.build(0.4):
        if p.kind not in ('theirs', 'screw') and not p.name.startswith('wrist servo'):
            a.add(p.shape, name=p.name)
    a.export(str(OUT / 'robot.step'))
    out = dict(print=[dict(part=n, count=k, grams_each=g, on_the_bed_mm2=z) for n, k, g, z in pr], print_grams=sum(k * g for _, k, g, _ in pr), wood=[dict(piece=n, count=c, layers=l, mm=d) for n, c, l, d in wd], bars=[dict(piece=n, count=c, mm=L, ends=e) for n, c, L, e in cuts.bars()], screws=R.screws())
    (HERE / 'results' / 'make.json').write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps(dict(out, screws=len(out['screws'])), indent=0)[:5000])
    print('bars', sum(c * L for _, c, L, _ in cuts.bars()), 'of 7500 mm')
