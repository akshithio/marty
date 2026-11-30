"""Cutting files: one DXF for each plywood piece, and for each aluminum bar a drawing with its lengths, holes and angles, in cuts/plywood and cuts/alum."""
import math
import re
from pathlib import Path

import ezdxf
import ezdxf.units
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface

import robot as R

HERE = Path(__file__).parent
PLY, ALU = HERE / 'cuts' / 'plywood', HERE / 'cuts' / 'alum'
KERF = 3.0  # mm a saw takes off each cut


def plywood():
    """Each wooden piece as its own drawing, in millimeters, seen from the outside of the robot. A piece on the left and its copy on the right come out as mirror images unless they are the same. Round pockets and countersinks are on the layer of the face they are cut from, and layers are named in the drawing's own view."""
    PLY.mkdir(parents=True, exist_ok=True)
    rows, seen, count = [], {}, {}
    for p in R.build(0.0, arms=False):
        if p.kind != 'wood':
            continue
        b = p.shape.BoundingBox()
        lo, d = np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax - b.xmin, b.ymax - b.ymin, b.zmax - b.zmin])
        k = int(d.argmin())
        base = re.sub(r' [lr01]$', '', p.name)
        side = p.name[len(base) :].strip()
        keep = [i for i in range(3) if i != k]
        key = (base, tuple(np.round(d, 1)))
        if key not in seen:
            seen[key] = [base, 0, round(d[k] / R.PLY), sorted(np.round(d[keep], 1).tolist(), reverse=True)]
            rows.append(seen[key])
        seen[key][1] += 1
        # looking at the piece from outside the robot: from above for a deck, from +y or -y for one on the left or right
        s = 1.0 if k == 2 or (lo + d / 2)[1] > 0 else -1.0
        flip = (lambda v: -s * v) if k == 1 else (lambda v: v)
        seen_y = k == 1  # then the first kept axis is x, seen mirrored from the left
        u0 = d[keep][0]
        pts = lambda v: np.array([(flip(v[keep][0] - lo[keep][0]) + (u0 if seen_y and s > 0 else 0.0)) if seen_y else v[keep][0] - lo[keep][0], v[keep][1] - lo[keep][1]])
        doc = ezdxf.new(units=ezdxf.units.MM)
        for c, n in ((1, 'cut'), (3, 'outside'), (5, 'inside'), (3, 'top'), (5, 'bottom'), (8, 'note')):
            doc.layers.add(n, color=c)
        m, shape = doc.modelspace(), []
        ax = np.eye(3)[k]
        face = max((f for f in p.shape.Faces() if f.geomType() == 'PLANE' and abs(np.dot(f.normalAt().toTuple(), ax)) > 0.99), key=lambda f: f.Area())
        for e in face.outerWire().Edges():
            a, c = pts(np.array(e.startPoint().toTuple())), pts(np.array(e.endPoint().toTuple()))
            m.add_line(tuple(a), tuple(c), dxfattribs=dict(layer='cut'))
            shape.append(('line', *sorted([tuple(np.round(a, 2)), tuple(np.round(c, 2))])))
        hi, low = (('top', 'bottom') if k == 2 else (('outside', 'inside') if s > 0 else ('inside', 'outside')))
        rounds = {}
        for f in p.shape.Faces():
            if f.geomType() not in ('CYLINDER', 'CONE'):
                continue
            g = BRepAdaptor_Surface(f.wrapped)
            g = g.Cylinder() if f.geomType() == 'CYLINDER' else g.Cone()
            at = g.Axis().Location()
            fb = f.BoundingBox()
            c = pts(np.array([at.X(), at.Y(), at.Z()]))
            z = np.array([[fb.xmin, fb.ymin, fb.zmin], [fb.xmax, fb.ymax, fb.zmax]])[:, k] - lo[k]
            rounds.setdefault(tuple(np.round(c, 2)), []).append((g.Radius() if f.geomType() == 'CYLINDER' else (fb.xmax - fb.xmin if k else fb.ymax - fb.ymin) / 2, z[0], z[1], f.geomType()))
        for c, fs in rounds.items():
            r0 = min(r for r, *_ in fs)
            m.add_circle(c, r0, dxfattribs=dict(layer='cut'))
            shape.append(('circle', round(c[0], 1), round(c[1], 1), round(r0, 2)))
            for r, z0, z1, kind in fs:
                if r > r0 + 0.05:
                    layer = hi if z1 > d[k] - 0.1 else low
                    m.add_circle(c, r, dxfattribs=dict(layer=layer))
                    m.add_text(f'{2 * r:.1f} x {z1 - z0:.1f}' if kind == 'CYLINDER' else 'sink', height=4, dxfattribs=dict(layer='note')).set_placement((c[0] + r, c[1]))
                    shape.append((layer, round(c[0], 1), round(c[1], 1), round(r, 2)))
        name = f'{base} {dict(l="left", r="right", **{"0": "0", "1": "1"})[side]}' if side else base
        how = f'{seen[key][2]} layers' if seen[key][2] > 1 else '1 layer'
        m.add_text(f'{name}, {how}, seen from the {"top" if k == 2 else "outside of the robot"}', height=8, dxfattribs=dict(layer='note')).set_placement((0, -16))
        same = next((f for f, sh in count.get(key, []) if sorted(map(str, sh)) == sorted(map(str, shape))), None)
        if same is None:
            f = PLY / f'{name if len(count.get(key, [])) or side else base}.dxf'
            count.setdefault(key, []).append((f, shape))
            doc.saveas(f)
    for k, v in list(count.items()):  # a pair that turned out the same is one file without left or right
        if len(v) == 1 and seen[k][1] > 1:
            f = v[0][0]
            g = PLY / f'{seen[k][0]}.dxf'
            if f != g:
                f.rename(g)
    return rows


# ---- aluminum
def bars():
    """Each piece of bar: name, how many, length, what its ends are, and the bars it comes from."""
    a, u, L, _ = R.stay_line()
    t = u[0] / u[1]
    return [('column', 3, int(R.BAR[2]), 'both ends square'), ('stay', 1, math.ceil(L + 20 * t), f'on its long edge, lower end cut {math.degrees(math.atan(t)):.0f} degrees'), ('upper arm', 2, 300, 'both ends square'), ('forearm', 2, 200, 'both ends square')]


def nest():
    """Which 1500 mm bar each piece is cut from, longest first, each bar as full as it gets."""
    left = [(n, l) for n, q, l, _ in bars() for _ in range(q)]
    whole = [x for x in left if x[1] >= R.BAR[2] - 0.5]
    rest = sorted((x for x in left if x not in whole), key=lambda x: -x[1])
    out = [[x] for x in whole]
    for n, l in rest:
        for b in out:
            if any(x[1] >= R.BAR[2] - 0.5 for x in b):
                continue
            if sum(x[1] + KERF for x in b) + l + KERF <= R.BAR[2]:
                b.append((n, l))
                break
        else:
            out.append([(n, l)])
    return out


def svg(w, h, body, name):
    (ALU / name).write_text(f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" font-family="Helvetica, Arial, sans-serif">\n<rect width="{w}" height="{h}" fill="white"/>\n{body}\n</svg>\n')


def dim(x0, x1, y, text, off=0, small=14):
    """A dimension line from x0 to x1 at y, with its text above the line."""
    return f'<g stroke="#b00020" stroke-width="1.2" fill="none"><path d="M{x0} {y}H{x1}M{x0} {y - 6}V{y + 6}M{x1} {y - 6}V{y + 6}"/></g><text x="{(x0 + x1) / 2:.1f}" y="{y - 5 + off}" font-size="{small}" text-anchor="middle" fill="#b00020">{text}</text>'


def vdim(x, y0, y1, text):
    return f'<g stroke="#b00020" stroke-width="1.2" fill="none"><path d="M{x} {y0}V{y1}M{x - 6} {y0}H{x + 6}M{x - 6} {y1}H{x + 6}"/></g><text x="{x + 8}" y="{(y0 + y1) / 2 + 5:.1f}" font-size="14" fill="#b00020">{text}</text>'


def text(x, y, s, size=15, bold=False, color='#111', anchor='start'):
    return f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" text-anchor="{anchor}"{" font-weight=" + chr(34) + "bold" + chr(34) if bold else ""}>{s}</text>'


def end_view(x, y, k, taps, note):
    """The bar's end, 20 by 40 mm, at k pixels a millimeter, with its two bores. Filled circles are tapped M5."""
    o = [f'<rect x="{x}" y="{y}" width="{40 * k}" height="{20 * k}" fill="#e8ebef" stroke="#222" stroke-width="1.6"/>']
    for dx in (10, 30):
        o.append(f'<circle cx="{x + dx * k}" cy="{y + 10 * k}" r="{2.1 * k if not taps else 2.5 * k}" fill="{"#1f77b4" if taps else "white"}" stroke="#222"/>')
    for dx in (10, 30):  # the slots
        o.append(f'<path d="M{x + dx * k - 2.2 * k} {y}V{y + 3 * k}H{x + dx * k + 2.2 * k}V{y}M{x + dx * k - 2.2 * k} {y + 20 * k}V{y + 17 * k}H{x + dx * k + 2.2 * k}V{y + 20 * k}" fill="white" stroke="#555"/>')
    o += [dim(x, x + 40 * k, y - 14, '40', small=12), vdim(x + 40 * k + 14, y, y + 20 * k, '20'), text(x, y + 20 * k + 20, note, 13)]
    return ''.join(o)


def alum():
    """One picture for each piece of bar, the plan of what comes out of which bar, and one page that puts them together."""
    ALU.mkdir(parents=True, exist_ok=True)
    B, (W, H, Len) = bars(), R.BAR
    # column: one side, 40 mm wide, the holes through the slot nearest the back, then the ends
    K, X0, Y0 = 0.55, 60, 120
    bolts = list(R.BOLTS)
    x = lambda z: X0 + z * K
    face = lambda body, ln, holes=(): ''.join([f'<rect x="{X0}" y="{Y0}" width="{ln * K:.1f}" height="{W * 2.6:.1f}" fill="#e8ebef" stroke="#222" stroke-width="1.6"/>', f'<path d="M{X0} {Y0 + 26}H{X0 + ln * K}M{X0} {Y0 + W * 2.6 - 26}H{X0 + ln * K}" stroke="#999" stroke-dasharray="6 4"/>', body])
    holes = ''.join(f'<circle cx="{x(z):.1f}" cy="{Y0 + W * 2.6 - 26:.1f}" r="4.5" fill="white" stroke="#111" stroke-width="1.6"/>' for z in bolts)
    steps = ''.join(f'<path d="M{x(a):.1f} {Y0 + W * 2.6 + 12 + 26 * i}V{Y0 + W * 2.6 - 26}" stroke="#b00020" stroke-dasharray="2 3" fill="none"/>' + dim(x(0), x(a), Y0 + W * 2.6 + 26 + 26 * i, f'{a:.0f}', small=13) for i, a in enumerate(bolts))
    H1 = Y0 + W * 2.6 + 26 * len(bolts) + 60
    body = text(X0, 40, 'Column', 26, True) + text(X0, 66, f'Cut 3. Each one is a whole {Len:.0f} mm bar, so nothing is cut. Drill {len(bolts)} holes, 5.3 mm, through the slot {10:.0f} mm from one edge of the wide face.', 15)
    body += text(X0, 92, f'Holes are measured from the bottom end, all three bars clamped together. Back slot, so they go through all three at once.', 14, color='#444')
    body += face(holes, Len) + steps + text(X0 + Len * K + 12, Y0 + W * 1.4, 'bottom at left, top at right', 12, color='#555')
    body += text(X0, Y0 + W * 2.6 + 26 * len(bolts) + 40, f'40 mm face. Dashed lines are the two slots. The holes go through the one nearest the back.', 13, color='#444')
    svg(X0 + Len * K + 190, H1 + 70, body + text(X0, H1 + 40, 'M5 tap, 25 mm deep: both holes in the bottom of every column bar, and both holes in the top of the middle one.', 15, True), 'column.svg')
    # its ends
    e = text(40, 40, 'Column ends', 22, True) + text(40, 64, 'The bar has two bores 20 mm apart. Run a 4.2 mm drill down them if yours are smaller, then tap M5 at the marks.', 14)
    e += end_view(60, 110, 5.0, True, 'bottom of every column bar, tap both, 25 mm deep') + end_view(420, 110, 5.0, True, 'top of the middle bar only, tap both, 25 mm deep') + end_view(780, 110, 5.0, False, 'top of the two outer bars, leave as they are')
    svg(1100, 300, e, 'column-ends.svg')
    # stay
    name, q, ln, ends = B[1]
    a, u, L, _ = R.stay_line()
    t = u[0] / u[1]
    short = ln - W * t
    k2, X, Y = 0.72, 60, 170
    th = W * 2.6
    body = text(60, 40, 'Stay', 26, True) + text(60, 66, f'Cut 1. Square at the top, {math.degrees(math.atan(t)):.0f} degrees at the bottom. Long edge {ln:.0f} mm, short edge {short:.0f} mm.', 15)
    body += text(60, 92, 'Set the saw to the angle below and lay the bar on its wide face. The cut goes through the corner marked by the long edge.', 14, color='#444')
    S = 0.95
    xL, xS = X + ln * S, X + short * S
    P = f'M{X} {Y}H{X + ln * S}L{X + short * S} {Y + th}H{X}Z'
    body += f'<path d="{P}" fill="#e8ebef" stroke="#222" stroke-width="1.8"/><path d="M{X} {Y + 26}H{X + ln * S}M{X} {Y + th - 26}H{X + short * S}" stroke="#999" stroke-dasharray="6 4"/>'
    body += dim(X, X + ln * S, Y - 16, f'{ln:.0f} long edge', small=15) + dim(X, X + short * S, Y + th + 32, f'{short:.1f} short edge', small=15)
    body += text(X - 6, Y + th + 70, 'top, square', 13) + text(X + short * S - 70, Y + th + 70, 'bottom', 13)
    svg(1100, int(Y + th + 110), body, 'stay.svg')
    # the angle, drawn bigger at the end
    z = 9.0
    cx, cy = 70, 120
    body = text(40, 40, 'Stay, the angled end, bigger', 22, True) + text(40, 64, f'Cut {math.degrees(math.atan(t)):.1f} degrees off square. The far side of the 40 mm face ends {W * t:.1f} mm before the near one.', 14)
    body += f'<path d="M{cx} {cy}H{cx + 34 * z}L{cx + (34 - W * t) * z} {cy + W * z}H{cx}Z" fill="#e8ebef" stroke="#222" stroke-width="1.8"/>'
    body += f'<path d="M{cx} {cy + 10 * z}H{cx + 34 * z}M{cx} {cy + (W - 10) * z}H{cx + (34 - W * t) * z}" stroke="#999" stroke-dasharray="6 4"/>'
    body += dim(cx + (34 - W * t) * z, cx + 34 * z, cy - 14, f'{W * t:.1f}', small=14) + vdim(cx + 34 * z + 16, cy, cy + W * z, '40 mm face')
    svg(820, int(cy + W * z + 40), body, 'stay-end.svg')
    # the two arm bars
    for (n, q, ln, _), f in ((B[2], 'upper-arm.svg'), (B[3], 'forearm.svg')):
        k = 1.6
        body = text(60, 40, n.capitalize(), 26, True) + text(60, 66, f'Cut {q}. Both ends square, {ln:.0f} mm long. No holes and no taps.', 15)
        body += f'<rect x="60" y="110" width="{ln * k}" height="{W * k * 1.5:.0f}" fill="#e8ebef" stroke="#222" stroke-width="1.6"/>' + f'<path d="M60 {110 + 10 * 1.5 * k}H{60 + ln * k}M60 {110 + (W - 10) * 1.5 * k}H{60 + ln * k}" stroke="#999" stroke-dasharray="6 4"/>' + dim(60, 60 + ln * k, 250, f'{ln:.0f}', small=15)
        body += text(60, 290, 'Both ends must be square to within half a millimeter, because the arm bolts to them.', 13, color='#444')
        svg(int(60 + ln * k + 60), 310, body, f)
    # the plan
    bars_ = nest()
    body = text(40, 40, f'What comes out of each {Len:.0f} mm bar', 24, True) + text(40, 64, f'{KERF:.0f} mm is lost to each saw cut. Cut the longest piece first.', 14)
    color = {'column': '#cfd8dc', 'stay': '#ffcc80', 'upper arm': '#a5d6a7', 'forearm': '#90caf9'}
    for i, b in enumerate(bars_):
        y, px = 100 + 70 * i, 60.0
        s = 0.6
        body += text(20, y + 24, str(i + 1), 18, True) + f'<rect x="{px}" y="{y}" width="{Len * s:.1f}" height="40" fill="#f5f5f5" stroke="#888"/>'
        pos = px
        for n, l in b:
            body += f'<rect x="{pos:.1f}" y="{y}" width="{l * s:.1f}" height="40" fill="{color[n]}" stroke="#222"/>' + text(pos + l * s / 2, y + 17, n, 13, True, anchor='middle') + text(pos + l * s / 2, y + 33, f'{l:.0f} mm', 12, anchor='middle')
            pos += l * s + KERF * s
        body += text(px + Len * s + 12, y + 25, f'{Len - sum(l for _, l in b) - KERF * (len(b) - (1 if len(b) == 1 and b[0][1] >= Len else 0)):.0f} mm left' if not (len(b) == 1 and b[0][1] >= Len - 0.5) else 'whole bar', 13)
    svg(int(60 + Len * 0.6 + 170), 100 + 70 * len(bars_) + 20, body, 'plan.svg')
    md = f'''# Cutting the aluminum

The robot needs {sum(q for _, q, *_ in B)} pieces of 2040 bar, cut from the five 1500 mm bars on the parts list. A miter saw with a blade made for aluminum cuts them cleanly. Wear safety glasses, clamp each bar down, and file the burrs off every end.

## What comes out of which bar

![](plan.svg)

| Piece | How many | Length | Ends |
|---|---:|---:|---|
''' + '\n'.join(f'| {n} | {q} | {l:.0f} mm | {e} |' for n, q, l, e in B) + '''

## Column

Three bars, left whole. They stand with their wide faces touching, 60 mm across in all. Clamp them, mark the holes from the bottom end, and drill all three at once so they line up.

![](column.svg)

![](column-ends.svg)

## Stay

One bar with one angled end.

![](stay.svg)

![](stay-end.svg)

## Upper arm

![](upper-arm.svg)

## Forearm

![](forearm.svg)

## Check before you assemble

- Every end is square, apart from the stay's bottom, to within half a millimeter.
- The two upper arm bars are the same length, and the two forearm bars are the same length.
- A 5.3 mm bolt passes through every column hole with all three bars held together.
'''
    (ALU / 'README.md').write_text(md)


if __name__ == '__main__':
    rows = plywood()
    alum()
    print([r[:3] for r in rows], sorted(f.name for f in PLY.iterdir()), sorted(f.name for f in ALU.iterdir()))
