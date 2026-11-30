"""The files to make it from: the print files, each lying the way it is printed, the wood pieces as a drawing, the bar cuts and the whole robot as STEP."""
import json
import shutil
import math
import re
from pathlib import Path

import cadquery as cq
import ezdxf
import ezdxf.units
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface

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


def wood():
    """Flat pieces, in millimeters. Two layers are drawn once and cut twice. Round pockets and countersinks are on layers named after the face they are cut from, seen with the piece in place: outside and inside, or top and bottom for the deck."""
    doc, rows, seen, x0 = ezdxf.new(units=ezdxf.units.MM), [], {}, 0.0
    sides = {'deck': ('top', 'bottom')}
    for c, n in ((1, 'cut'), (3, 'outside'), (5, 'inside'), (3, 'top'), (5, 'bottom'), (8, 'note')):
        doc.layers.add(n, color=c)
    m = doc.modelspace()
    for p in R.build(0.0, arms=False):
        if p.kind != 'wood':
            continue
        b = p.shape.BoundingBox()
        lo, d = np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax - b.xmin, b.ymax - b.ymin, b.zmax - b.zmin])
        k = int(d.argmin())
        name, keep = re.sub(r' [lr01]$', '', p.name), [i for i in range(3) if i != k]
        key = (name, tuple(np.round(d, 1)))
        if key in seen:
            seen[key][1] += 1
            continue
        hi_side, lo_side = sides.get(name, ('outside', 'inside') if b.ymax > 0 and b.ymin > -1 else ('inside', 'outside'))
        seen[key] = row = [name, 1, round(d[k] / R.PLY), sorted(np.round(d[keep], 1).tolist(), reverse=True)]
        rows.append(row)
        pts = lambda v: np.array(v.toTuple())[keep] - lo[keep]
        ax = np.eye(3)[k]
        face = max((f for f in p.shape.Faces() if f.geomType() == 'PLANE' and abs(np.dot(f.normalAt().toTuple(), ax)) > 0.99), key=lambda f: f.Area())
        for e in face.outerWire().Edges():
            a, c = pts(e.startPoint()), pts(e.endPoint())
            m.add_line((a[0] + x0, a[1]), (c[0] + x0, c[1]), dxfattribs=dict(layer='cut'))
        rounds = {}
        for f in p.shape.Faces():
            if f.geomType() not in ('CYLINDER', 'CONE'):
                continue
            g = BRepAdaptor_Surface(f.wrapped)
            g = g.Cylinder() if f.geomType() == 'CYLINDER' else g.Cone()
            at = g.Axis().Location()
            fb = f.BoundingBox()
            c = np.round((np.array([at.X(), at.Y(), at.Z()]) - lo)[keep], 2)
            z = np.array([[fb.xmin, fb.ymin, fb.zmin], [fb.xmax, fb.ymax, fb.zmax]])[:, k] - lo[k]
            rounds.setdefault(tuple(c), []).append((g.Radius() if f.geomType() == 'CYLINDER' else (fb.xmax - fb.xmin if k else fb.ymax - fb.ymin) / 2, z[0], z[1], f.geomType()))
        for c, fs in rounds.items():
            r0 = min(r for r, *_ in fs)
            m.add_circle((c[0] + x0, c[1]), r0, dxfattribs=dict(layer='cut'))
            for r, z0, z1, kind in fs:
                if r > r0 + 0.05:
                    side = hi_side if z1 > d[k] - 0.1 else lo_side
                    m.add_circle((c[0] + x0, c[1]), r, dxfattribs=dict(layer=side))
                    m.add_text(f'{2 * r:.1f} x {z1 - z0:.1f}' if kind == 'CYLINDER' else 'sink', height=4, dxfattribs=dict(layer='note')).set_placement((c[0] + x0 + r, c[1]))
        m.add_text(f'{name}, {row[2]} layers', height=10, dxfattribs=dict(layer='note')).set_placement((x0, -20))
        x0 += d[keep][0] + 40
    doc.saveas(OUT / 'wood.dxf')
    return rows


def bars():
    a, u, L, _ = R.stay_line()
    return [('column', 3, 1500, 'both ends square'), ('stay', 1, math.ceil(L + 20 * u[0] / u[1]), f'on its long edge, lower end cut {math.degrees(math.atan(u[0] / u[1])):.0f} degrees'), ('upper arm', 2, 300, 'both ends square'), ('forearm', 2, 200, 'both ends square')]


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True)
    pr, wd = prints(), wood()
    a = cq.Assembly()
    for p in R.build(0.4):
        if p.kind not in ('theirs', 'screw') and not p.name.startswith('wrist servo'):
            a.add(p.shape, name=p.name)
    a.export(str(OUT / 'robot.step'))
    out = dict(print=[dict(part=n, count=k, grams_each=g, on_the_bed_mm2=z) for n, k, g, z in pr], print_grams=sum(k * g for _, k, g, _ in pr), wood=[dict(piece=n, count=c, layers=l, mm=d) for n, c, l, d in wd], bars=[dict(piece=n, count=c, mm=L, ends=e) for n, c, L, e in bars()], screws=R.screws())
    (HERE / 'results' / 'make.json').write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps(dict(out, screws=len(out['screws'])), indent=0)[:5000])
    print('bars', sum(c * L for _, c, L, _ in bars()), 'of 7500 mm')
