"""The files to build from: the whole base as STEP, a drawing file for every wooden piece, how they come out of one sheet, and the count of every part."""
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import cadquery as cq
import ezdxf
import numpy as np

import dims as D
import look
import simulate
from model import Base

HERE = Path(__file__).parent
OUT = HERE / 'out'
KERF = 3.5
SHEET = (2438.0, 1219.0)  # the face grain runs along the first


def shape_key(f):
    """The same for a piece and its mirror image, since a cut piece can be turned over, as long as the grain ends up the same way."""
    o = np.array(f['outline'])
    c = (o.min(0) + o.max(0)) / 2
    best = None
    for m in (1, -1):
        for r in range(4):
            t = math.pi / 2 * r
            T = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]]) @ np.diag([m, 1])
            q = lambda p: tuple(np.round((np.array(p) - c) @ T.T, 1) + 0.0)
            k = (f['layers'], -1 if f['grain'] is None else (f['grain'] + r) % 2, tuple(sorted(q(p) for p in f['outline'])), tuple(sorted(q(h[:2]) + (round(h[2], 2),) for h in f['holes'])), tuple(sorted(q(h[:2]) for h in f['pockets'])), tuple(sorted(q(h[:2]) for h in f['slots'])))
            best = k if best is None or k < best else best
    return best


def label(p):
    """One name for pieces that are the same."""
    w = [x for x in p.name.split() if x not in ('l', 'r') and not x.isdigit()]
    return '-'.join(x for x in w if w[0] != 'tie' or x == 'tie')


def pieces(b):
    """Every wooden piece once: name, how many, layers, size, flat."""
    groups = defaultdict(list)
    for p in b.parts.values():
        if p.flat:
            groups[shape_key(p.flat)].append(p)
    rows, seen = [], set()
    for ps in groups.values():
        n = label(ps[0])
        n = ps[0].name.replace(' ', '-') if n in seen else n
        seen.add(n)
        o = np.array(ps[0].flat['outline'])
        rows.append(dict(name=n, n=len(ps), layers=ps[0].flat['layers'], size=o.max(0) - o.min(0), lo=o.min(0), flat=ps[0].flat, kg=sum(p.kg for p in ps), part=ps[0]))
    return sorted(rows, key=lambda r: -r['size'][0] * r['size'][1])


def nest(rows, tries=4000, seed=0):
    """Straight saw cuts only, all the way across what is left each time. Returns (name, x, y, w, h) for every piece on one sheet, or None."""
    todo = []
    for r in rows:
        g = r['flat']['grain']
        w, h = r['size'][::-1] if (g == 1 if g is not None else r['size'][1] > r['size'][0]) else r['size']  # w goes along the sheet's grain
        todo += [(r['name'], float(w), float(h), g is not None)] * (r['n'] * r['layers'])
    rng = np.random.default_rng(seed)
    best = None
    for t in range(tries):
        key = [(-w * h if t % 2 else -w) * rng.uniform(0.6, 1.0) if t else -w * h for _, w, h, _ in todo]
        free, out, used = [(0.0, 0.0, *SHEET)], [], 0.0
        for i in np.argsort(key, kind='stable'):
            name, w, h, grain = todo[i]
            fits = [(min(fw - a, fh - c), j, a, c) for j, (_, _, fw, fh) in enumerate(free) for a, c in ((w, h), (h, w))[:1 if grain else 2] if a <= fw + 1e-6 and c <= fh + 1e-6]
            if not fits:
                break
            _, j, a, c = min(fits)
            x, y, fw, fh = free.pop(j)
            out.append((name, x, y, a, c))
            rw, rh = fw - a - KERF, fh - c - KERF
            if (rw > rh) == (rng.random() < 0.8):
                free += [(x + a + KERF, y, rw, fh), (x, y + c + KERF, a, rh)]
            else:
                free += [(x + a + KERF, y, rw, c), (x, y + c + KERF, fw, rh)]
            free = [f for f in free if f[2] > 15 and f[3] > 15]
        else:
            used = max(x + a for _, x, _, a, _ in out)
            if best is None or used < best[0]:
                best = (used, out)
    return best


def step(b):
    a = cq.Assembly(name='base')
    for p in b.parts.values():
        r, g, bl = (float(x) for x in look.color(p).split()[:3])
        a.add(cq.Workplane(obj=p.shape), name=p.name.replace('/', ' '), color=cq.Color(r, g, bl))
    a.export(str(OUT / 'base.step'))


def dxf(r):
    f, lo = r['flat'], r['lo']
    doc = ezdxf.new('R2010')
    doc.units = ezdxf.units.MM
    doc.layers.add('POCKET', color=1)
    ms = doc.modelspace()
    ms.add_lwpolyline([tuple(np.array(p) - lo) for p in f['outline']], close=True)
    for u, v, d in f['holes']:
        ms.add_circle((u - lo[0], v - lo[1]), d / 2)
    for u, v, d, _ in f['pockets']:
        ms.add_circle((u - lo[0], v - lo[1]), d / 2, dxfattribs={'layer': 'POCKET'})
    for u, v, a, c in f['slots']:
        u, v = u - lo[0], v - lo[1]
        ms.add_lwpolyline([(u - a / 2, v - c / 2), (u + a / 2, v - c / 2), (u + a / 2, v + c / 2), (u - a / 2, v + c / 2)], close=True)
    doc.saveas(OUT / 'cut' / f'{r["name"]}-x{r["n"] * r["layers"]}.dxf')


def sizes(b):
    """The sizes that matter, in mm, off the drawn parts."""
    B = lambda f: np.array([[q.xmin, q.ymin, q.zmin, q.xmax, q.ymax, q.zmax] for q in (p.shape.BoundingBox() for p in b.parts.values() if f(p))])
    still, rides = B(lambda p: p.group not in ('load', 'carriage', 'tail')), B(lambda p: p.group == 'carriage' and p.kind == 'wood')
    lo, hi = still[:, :3].min(0), still[:, 3:].max(0)
    return dict(long=round(hi[0] - lo[0]), wide=round(hi[1] - lo[1]), tall=round(hi[2]), camera_post_above_shoulders=round(rides[:, 5].max() - b.h), deck_top=round(D.TOP, 1), under=D.RAIL_Z0, wheelbase=D.WX_F - D.WX_R, wheels_apart=round(2 * D.TRACK, 1),
                shoulders_low=D.H_LO, shoulders_high=D.H_HI, shoulders_apart=2 * D.ARM_Y, shoulders_behind_front=round(D.NOSE - D.SHOULDER_X, 1), column=[D.COL_D, D.COL_W, D.COL_L], lift_mm_s=[1000 * simulate.LIFT_V, 1000 * simulate.HEAVY_V])


def main():
    (OUT / 'cut').mkdir(parents=True, exist_ok=True)
    for old in (OUT / 'cut').glob('*.dxf'):
        old.rename(Path.home() / '.Trash' / f'{old.stem}-{id(old)}.dxf')
    b = Base(1000.0)
    rows = pieces(b)
    print('CUT FROM PLYWOOD')
    for r in rows:
        dxf(r)
        print(f'  {r["n"] * r["layers"]} x {r["name"]}, {r["size"][0]:.1f} x {r["size"][1]:.1f} mm{", glued in twos" if r["layers"] == 2 else ""}, {r["kg"]:.2f} kg')
    print(f'  {sum(r["n"] * r["layers"] for r in rows)} pieces of {len(rows)} shapes, {sum(r["kg"] for r in rows):.1f} kg')
    n = nest(rows)
    print(f'  all of them fit on one {SHEET[0]:.0f} x {SHEET[1]:.0f} mm sheet with straight cuts, using {n[0]:.0f} mm of its length' if n else '  DOES NOT FIT ON ONE SHEET')
    print('COUNTS')
    c = Counter(p.sku for p in b.parts.values())
    for k in sorted(c):
        print(f'  {c[k]} x {k}')
    (HERE / 'results' / 'make.json').write_text(json.dumps(dict(pieces=[dict(piece=r['name'], count=r['n'], layers=r['layers'], mm=r['size'].round(1).tolist(), grain_along=None if r['flat']['grain'] is None else float(r['size'].round(1)[r['flat']['grain']]), kg=round(r['kg'], 2)) for r in rows], sizes_mm=sizes(b), sheet_mm=SHEET, used_mm=n and round(n[0]), counts={k: c[k] for k in sorted(c)}), indent=1))
    step(b)
    print('base.step', round((OUT / 'base.step').stat().st_size / 1e6, 1), 'MB')
    return n is None


if __name__ == '__main__':
    sys.exit(main())
