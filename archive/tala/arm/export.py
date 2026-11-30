"""The files to build from: the whole arm as STEP, an STL of every printed part turned the way it prints, the tube's drilling file, and what to print and cut."""
import json
import sys
from collections import Counter
from pathlib import Path

import cadquery as cq
import ezdxf
import numpy as np
from OCP.TopLoc import TopLoc_Location

import dims as D
import look
from model import Arm, REST, place

HERE = Path(__file__).parent
OUT = HERE / 'out'
BED = (220.0, 220.0, 250.0)
RATE = 25.0  # g of PETG an hour at 0.2 mm layers, est
X, Y, Z = np.eye(3)
# which way is up on the bed. gears lie flat, so the layers run across their teeth
UP = {'bracket': X, 'pinion': None, 'floor': Z, 'cheek l': Z, 'cheek r': Z, 'cap': None, 'tie': Z, 'hub': -Y, 'tongue': X, 'crank gear': Y, 'eye': Y, 'elbow spacer': Y, 'fork': -X, 'roll gear': X, 'yoke': X, 'collar': X, 'cradle': -Y, 'palm': X, 'cover': Z, 'finger l': Z, 'finger r': Z}
EITHER = ('roll gear', 'cradle', 'eye', 'crank gear', 'finger l', 'finger r', 'palm', 'collar', 'hub')  # may lie on either face, the one that hangs over less is taken
AXIS = {'turn': Z, 'lift': Y, 'elbow': Y, 'roll': X, 'bend': Y, 'grip': Z}


def up(p):
    """Up for one part, from the table or, for a pinion or a cap, along its own axis."""
    if p.sku == 'pinion':
        a = AXIS[p.name.split()[0]]
        return a if p.name.split()[0] != 'lift' else -Y
    if p.sku == 'cap':
        return Y if p.name.endswith('l') else -Y
    return UP[p.sku]


def laid(p, side=1):
    """The part as it lies on the bed."""
    u = up(p) * side
    x = X if abs(u @ X) < 0.5 else Y
    s = p.shape.moved(cq.Location(cq.Plane(origin=(0, 0, 0), xDir=tuple(map(float, x)), normal=tuple(map(float, u)))).inverse)
    b = s.BoundingBox()
    return s.moved(cq.Location(cq.Vector(-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin)))


def hangs(s):
    """Area that prints over air, cm2, and the area on the bed."""
    v, f = look.soup(s, 0.3, 0.3)
    v = v * 1000
    a = v[f]
    n = np.cross(a[:, 1] - a[:, 0], a[:, 2] - a[:, 0])
    A = np.linalg.norm(n, axis=1) / 2
    nz = n[:, 2] / np.maximum(2 * A, 1e-9)
    z = a[:, :, 2].max(1)
    return A[(nz < -0.75) & (z > 0.3)].sum() / 100, A[(nz < -0.99) & (z <= 0.3)].sum() / 100


def dxf():
    """The tube's drilling, both the same on the top and the bottom wall."""
    doc = ezdxf.new('R2010')
    doc.units = ezdxf.units.MM
    ms = doc.modelspace()
    w = D.TUBE['w']
    ms.add_lwpolyline([(0, 0), (242, 0), (242, w), (0, w)], close=True)
    for x in (40, 80, 222, 256):
        ms.add_circle((x - 28, w / 2), 2.6)
    doc.saveas(OUT / 'cut' / 'tube-drill-top-and-bottom.dxf')


def main():
    for d in ('print', 'cut'):
        (OUT / d).mkdir(parents=True, exist_ok=True)
        for old in list((OUT / d).iterdir()):
            old.rename(Path.home() / '.Trash' / f'{old.stem}-{old.stat().st_mtime_ns}{old.suffix}')
    a = Arm()
    parts = list(a.parts.values())
    print('PRINT, PETG, 0.2 mm layers, 4 walls, 33% inside, weighed from the drawing without supports')
    n = Counter(p.sku for p in parts if p.kind == 'print')
    rows, bad, seen = [], [], set()
    for p in parts:
        if p.kind != 'print' or p.sku in seen:
            continue
        seen.add(p.sku)
        s = min((laid(p, 1), laid(p, -1)), key=lambda q: hangs(q)[0]) if p.sku in EITHER else laid(p)
        b = s.BoundingBox()
        size = np.array([b.xlen, b.ylen, b.zlen])
        over, on = hangs(s)
        fits = (np.sort(size[:2]) <= np.sort(BED[:2])).all() and size[2] <= BED[2]
        if not fits or not s.isValid() or len(s.Solids()) != 1:
            bad.append(p.sku)
        cq.exporters.export(cq.Workplane(obj=s), str(OUT / 'print' / f'{p.sku.replace(" ", "-")}-x{n[p.sku]}.stl'), tolerance=0.03, angularTolerance=0.15)
        g = 1000 * p.kg
        rows.append(dict(part=p.sku, count=n[p.sku], grams=round(g, 1), hours=round(g / RATE, 1), mm=size.round().astype(int).tolist(), over_air_cm2=round(over, 1), supports=bool(over > 2.0)))
        print(f'  {n[p.sku]} x {p.sku}: {g:.1f} g and {g / RATE:.1f} h each, {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm tall, {"supports under " + format(over, ".0f") + " cm2" if over > 2 else "no supports"}, {on:.0f} cm2 on the bed')
    g, h = sum(r['count'] * r['grams'] for r in rows), sum(r['count'] * r['grams'] for r in rows) / RATE
    c = sum(r['count'] for r in rows)
    print(f'  {c} pieces of {len(rows)} shapes, {g:.0f} g and about {h:.0f} h for one arm, {2 * g / 1000:.2f} kg and {2 * h:.0f} h for the pair. Both arms print the same parts')
    print(f'  {"ok  " if not bad else "FAIL"} every part is one solid and fits a {BED[0]:.0f} x {BED[1]:.0f} x {BED[2]:.0f} mm printer', *bad)
    print('CUT, for one arm')
    cuts = []
    for p in parts:
        if p.kind == 'cut':
            b = p.shape.BoundingBox()
            L = max(b.xlen, b.ylen, b.zlen)
            cuts.append(dict(part=p.name, stock=p.sku, mm=round(L, 1)))
            print(f'  {p.name}: {L:.1f} mm of {p.sku}')
    print('  tube: 5.2 mm holes 12, 52, 194 and 228 mm from its shoulder end, through both walls. out/cut has it as a drawing')
    dxf()
    kinds = Counter(p.kind for p in parts)
    skus = Counter(p.sku for p in parts if p.kind != 'print')
    print('COUNTS, one arm')
    print('  ' + ', '.join(f'{v} {k}' for k, v in kinds.items()), f'and {8} shims')
    for k in sorted(skus):
        print(f'  {skus[k]} x {k}')
    asm, same = cq.Assembly(name='arm'), {}
    for p in place(a, REST, 10.0):
        r, gg, bl = (float(x) for x in look.color(p).split()[:3])
        still = cq.Shape.cast(p.shape.wrapped.Located(TopLoc_Location()))
        asm.add(same.setdefault(still.hashCode(), still), name=p.name.replace('#', 'n'), loc=cq.Location(p.shape.wrapped.Location()), color=cq.Color(r, gg, bl))
    asm.export(str(OUT / 'arm.step'))
    print('arm.step', round((OUT / 'arm.step').stat().st_size / 1e6, 1), 'MB')
    (HERE / 'results').mkdir(exist_ok=True)
    (HERE / 'results' / 'make.json').write_text(json.dumps(dict(print=rows, printed_pieces=c, printed_grams=round(g), print_hours=round(h), cut=cuts, kinds=dict(kinds), counts={k: skus[k] for k in sorted(skus)}), indent=1))
    return len(bad)


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
