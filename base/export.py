"""The files to build from: the whole base as STEP, a cutting file for every plate, the bar cut list and the count of every part."""
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import cadquery as cq
import ezdxf
import numpy as np

import look
from model import Base

HERE = Path(__file__).parent
OUT = HERE / 'out'
KERF = 3.5


def shape_key(f):
    """The same for a plate and its mirror image, since a cut plate can be turned over."""
    o = np.array(f['outline'])
    c = (o.min(0) + o.max(0)) / 2
    best = None
    for m in (1, -1):
        for r in range(4):
            t = math.pi / 2 * r
            T = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]]) @ np.diag([m, 1])
            pts = sorted(tuple(np.round((np.array(p) - c) @ T.T, 1) + 0.0) for p in f['outline'])
            hs = sorted(tuple(np.round((np.array(h[:2]) - c) @ T.T, 1) + 0.0) + (round(h[2], 2),) for h in f['holes'])
            k = (round(f['t'], 2), f['what'], tuple(pts), tuple(hs))
            best = k if best is None or k < best else best
    return best


def label(ps):
    """One name for plates that are the same piece."""
    name = ps[0].name
    for a in ('fl ', 'fr ', 'rl ', 'rr '):
        name = name.replace(a, 'wheel ')
    for a in (' l ', ' r '):
        name = name.replace(a, ' ')
    name = name.replace('guide top', 'guide')
    return name.removesuffix(' l').removesuffix(' r').replace(' ', '-')


def plates(b):
    groups = defaultdict(list)
    for p in b.parts.values():
        if p.flat:
            groups[shape_key(p.flat)].append(p)
    rows = []
    (OUT / 'cut').mkdir(parents=True, exist_ok=True)
    for old in (OUT / 'cut').glob('*.dxf'):
        old.rename(Path.home() / '.Trash' / f'{old.stem}-{id(old)}.dxf')
    for k, ps in groups.items():
        f = ps[0].flat
        o = np.array(f['outline'])
        lo, size = o.min(0), o.max(0) - o.min(0)
        name = label(ps)
        name = ps[0].name.replace(' ', '-') if name in [r[0] for r in rows] else name
        doc = ezdxf.new('R2010')
        doc.units = ezdxf.units.MM
        ms = doc.modelspace()
        ms.add_lwpolyline([tuple(p - lo) for p in o], close=True)
        for c in f['cuts']:
            ms.add_lwpolyline([tuple(np.array(p) - lo) for p in c], close=True)
        for u, v, d in f['holes']:
            ms.add_circle((u - lo[0], v - lo[1]), d / 2)
        file = f'{name}-{f["what"]}-{f["t"]:g}mm-x{len(ps)}.dxf'
        doc.saveas(OUT / 'cut' / file)
        rows.append((name, f['what'], f['t'], len(ps), size, sum(p.kg for p in ps), file))
    for p in b.parts.values():
        if p.sku == 'plywood':
            q = p.shape.BoundingBox()
            face = cq.Workplane(obj=p.shape.clean()).faces('<Z').val()
            doc = ezdxf.new('R2010')
            doc.units = ezdxf.units.MM
            for w in [face.outerWire()] + face.innerWires():
                E = w.Edges()
                if len(E) == 1:
                    c = E[0].arcCenter()
                    doc.modelspace().add_circle((c.x - q.xmin, c.y - q.ymin), E[0].radius())
                else:
                    pts, es = [E[0].startPoint(), E[0].endPoint()], E[1:]
                    while len(es) > 1:  # walk the edges end to end
                        k = min(range(len(es)), key=lambda k: min((es[k].startPoint() - pts[-1]).Length, (es[k].endPoint() - pts[-1]).Length))
                        a, c = es[k].startPoint(), es[k].endPoint()
                        pts.append(c if (a - pts[-1]).Length < (c - pts[-1]).Length else a)
                        es.pop(k)
                    doc.modelspace().add_lwpolyline([(v.x - q.xmin, v.y - q.ymin) for v in pts], close=True)
            doc.saveas(OUT / 'cut' / f'{p.name.replace(" ", "-")}-plywood-{q.zlen:g}mm.dxf')
    return sorted(rows, key=lambda r: r[0])


def bars(b):
    """What to cut. The mast is two whole 1500 mm bars, the three cross bars come out of a third, the rest out of 1000 mm bars."""
    need = sorted(((round(p.length, 1), p.name) for p in b.parts.values() if p.kind == 'bar'), reverse=True)
    whole = [n for n in need if n[0] == 1500.0]
    rest = [n for n in need if n[0] < 1500.0]
    stock = [(1500.0, [n for n in rest if n[1] in ('front bar', 'middle bar', 'back bar')])]
    for L, name in [n for n in rest if n not in stock[0][1]]:
        for size, s in stock:
            if sum(x + KERF for x, _ in s) + L <= size:
                s.append((L, name))
                break
        else:
            stock.append((1000.0, [(L, name)]))
    return whole, stock


def step(b):
    a = cq.Assembly(name='base')
    for p in b.parts.values():
        r, g, bl = (float(x) for x in look.color(p).split()[:3])
        a.add(cq.Workplane(obj=p.shape), name=p.name.replace('/', ' '), color=cq.Color(r, g, bl))
    a.export(str(OUT / 'base.step'))


def count(b):
    c = Counter()
    for p in b.parts.values():
        c[p.sku] += 1
    return c


def main():
    OUT.mkdir(exist_ok=True)
    b = Base(1000.0)
    rows = plates(b)
    print('CUT PLATES')
    for n, w, t, q, s, kg, f in rows:
        print(f'  {q} x {n}, {w} {t:g} mm, {s[0]:.0f} x {s[1]:.0f} mm, {kg:.2f} kg')
    area = sum(q * s[0] * s[1] for _, w, _, q, s, _, _ in rows) / 100
    print(f'  {sum(r[3] for r in rows)} pieces of {len(rows)} shapes, {sum(r[5] for r in rows):.1f} kg, {area:.0f} cm2 of sheet')
    whole, stock = bars(b)
    print('BARS')
    print('  whole 1500 mm:', [n for _, n in whole])
    for size, s in stock:
        print(f'  from one {size:.0f} mm: {[(L, n) for L, n in s]}, {size - sum(L + KERF for L, _ in s):.0f} mm left')
    print('COUNTS')
    c = count(b)
    for k in sorted(c):
        print(f'  {c[k]} x {k}')
    step(b)
    print('base.step', round((OUT / 'base.step').stat().st_size / 1e6, 1), 'MB')


if __name__ == '__main__':
    sys.exit(main())
