"""Every picture and clip in the README, drawn from the model, into media/base."""
import subprocess
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import cadquery as cq
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import check_fit
import dims as D
import export
import look
from model import Base

OUT = Path(__file__).parent.parent / 'media' / 'base'
INK, BLUE = (40, 40, 44), (20, 80, 170)
FRONT, BACK = 145, 35
# (stages drawn in this step, lookat, azimuth, elevation, distance)
STEPS = [(('frame',), (-0.03, 0, 0.13), FRONT, -28, 1.45), (('wheels',), (-0.03, 0, 0.12), FRONT, -25, 1.5), (('axles',), (0.18, 0.22, 0.085), 188, -8, 0.50), (('wheels on',), (-0.03, 0, 0.12), FRONT, -25, 1.5),
         (('masts',), (-0.03, 0, 0.88), FRONT, -10, 3.1), (('stays',), (-0.03, 0, 0.62), BACK, -14, 2.3), (('rails',), (-0.03, 0, 0.88), FRONT, -10, 3.1), (('back weights',), (-0.1, 0, 0.28), BACK, -20, 1.6),
         (('weight',), (0.0, 0, 0.88), BACK, -10, 1.7), (('top',), (0.04, 0.02, 1.71), FRONT, -16, 0.95), (('carriage plate on the bench', 'carriage'), (0.05, 0, 1.15), FRONT, -10, 2.4), (('shelves',), (-0.1, 0, 0.22), BACK, -32, 1.45),
         (('power',), (-0.1, 0, 0.45), BACK, -24, 2.0), (('upper deck',), (-0.1, -0.06, 0.28), 60, -30, 1.15), (('arms',), (0.05, 0, 0.95), FRONT, -10, 1.8), (('hanging plates',), (0.0, 0, 0.85), BACK, -10, 1.6)]


def font(n):
    return ImageFont.truetype(look.FONT, n)


def steps(b):
    P = list(b.parts.values())
    names = [s for s, _ in check_fit.STAGES]
    (OUT / 'steps').mkdir(exist_ok=True)
    shown = []
    for n, (stages, *v) in enumerate(STEPS):
        new = [p for p in P if p.kind != 'nut' and check_fit.stage(p.name) in [names.index(s) for s in stages]]
        # a screw goes in with the last of the parts it joins
        at = lambda s: max([check_fit.stage(x) for x in s.through + [s.into] if x in b.parts] or [99])
        new += [s.part for s in b.screws if at(s) in [names.index(x) for x in stages]]
        old = [p for p in shown if p.name not in {q.name for q in new}]
        look.shots(old + new, [v], 900, 900, paint=dict.fromkeys((p.name for p in old), '.83 .84 .86 1'))[0].save(OUT / 'steps' / f'{n + 1:02d}.jpg', quality=88)
        shown = old + new


def views(b):
    P = list(b.parts.values())
    V = dict(front=((-0.03, 0, 0.92), FRONT, -10, 3.1), back=((-0.03, 0, 0.92), BACK, -12, 3.1), wheel=((0.16, 0.2, 0.10), 232, -16, 0.95), top=((0.04, 0.06, 1.72), 150, -16, 0.80),
             carriage=((0.08, 0, 1.0), FRONT, -8, 1.35), weight=((0.0, 0, 0.92), BACK, -8, 1.45), electronics=((-0.1, -0.04, 0.27), 48, -32, 1.3), battery=((-0.1, 0.06, 0.25), -40, -24, 1.35))
    for name, im in zip(V, look.shots(P, list(V.values()), 1100, 1100)):
        im.save(OUT / f'{name}.jpg', quality=88)


def ortho(parts, W, H, mid, az, tall, el=0, paint={}):
    """A flat view. tall is how many meters fit in the picture's height."""
    m = look.scene(parts, W, H, floor=False, paint=paint)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    c = mujoco.MjvCamera()
    c.lookat[:], c.azimuth, c.elevation, c.distance, c.orthographic = mid, az, el, 4.0, 1
    m.vis.global_.fovy = tall
    R = mujoco.Renderer(m, H, W)
    R.update_scene(d, c)
    im = Image.fromarray(R.render())
    R.close()
    return im


def drawing(b):
    """Side, front and top views with the sizes that matter, in mm."""
    P = [p for p in b.parts.values() if p.group != 'load']
    B = np.array([check_fit.bb(p.shape) for p in P])
    lo, hi = B[:, :3].min(0), B[:, 3:].max(0)
    H, tall = 1500, 2.16
    k = H / (tall * 1000)  # pixels in a mm
    W = int(1.22 * 1000 * k)
    S = Image.new('RGB', (2 * W + 60, H + 780), (245, 245, 247))
    d = ImageDraw.Draw(S)
    f = font(25)
    zc, xc = 860.0, (lo[0] + hi[0]) / 2

    def view(x0, y0, w, h, mid, az, el, axes, t):
        S.paste(ortho(P, w, h, mid, az, t, el), (x0, y0))
        kk = h / (t * 1000)
        (a, sa), (c, sc) = axes
        return lambda u, v: (x0 + w / 2 + sa * (u - mid[a] * 1000) * kk, y0 + h / 2 - sc * (v - mid[c] * 1000) * kk)

    def dim(p, q, off, text, vert, side=1):
        """A measured line between two points, moved off by off pixels."""
        o = np.array([off, 0]) if vert else np.array([0, off])
        p, q = np.array(p), np.array(q)
        base = p[0 if vert else 1]
        p2, q2 = p.copy(), q.copy()
        ref = (max if off > 0 else min)(p[0 if vert else 1], q[0 if vert else 1]) + off
        p2[0 if vert else 1] = q2[0 if vert else 1] = ref
        for a, c in ((p, p2), (q, q2)):
            d.line([tuple(a), tuple(c)], fill=(150, 165, 190), width=1)
        d.line([tuple(p2), tuple(q2)], fill=BLUE, width=3)
        u = (q2 - p2) / np.linalg.norm(q2 - p2)
        n = np.array([-u[1], u[0]])
        for e, s in ((p2, 1), (q2, -1)):
            d.polygon([tuple(e), tuple(e + s * u * 12 + n * 5), tuple(e + s * u * 12 - n * 5)], fill=BLUE)
        m = (p2 + q2) / 2
        w, h = d.textbbox((0, 0), text, font=f)[2:]
        if vert:
            pos = (m[0] + 8, m[1] - h / 2) if off > 0 else (m[0] - w - 8, m[1] - h / 2)
        else:
            pos = (m[0] - w / 2, m[1] + 6) if off > 0 else (m[0] - w / 2, m[1] - h - 8)
        d.rectangle((pos[0] - 3, pos[1] - 1, pos[0] + w + 3, pos[1] + h + 3), fill=(245, 245, 247))
        d.text(pos, text, font=f, fill=BLUE)

    s = view(0, 0, W, H, ((xc + 110) / 1000, 0, zc / 1000), 90, 0, ((0, 1), (2, 1)), tall)
    dim(s(lo[0], 0), s(lo[0], hi[2]), -40, f'{hi[2]:.0f}', True)
    dim(s(D.MX, D.TOP), s(D.MX, D.ZT), -190, f'mast {D.MAST_L:.0f}', True)
    dim(s(hi[0], 0), s(hi[0], D.H_LO), 36, f'lowest {D.H_LO:.0f}', True)
    dim(s(hi[0], 0), s(hi[0], D.H_HI), 190, f'arms {D.H_HI:.0f}', True)
    dim(s(D.WX_R, 0), s(D.WX_F, 0), 40, f'wheels {D.WX_F - D.WX_R:.0f}', False)
    dim(s(lo[0], 0), s(hi[0], 0), 100, f'{hi[0] - lo[0]:.0f}', False)
    dim(s(D.SHOULDER_X, 1000), s(D.S_X1, 1000), -250, f'{D.S_X1 - D.SHOULDER_X:.0f}', False)
    t = view(W + 60, 0, W, H, (0, 0, zc / 1000), 180, 0, ((1, 1), (2, 1)), tall)
    w = D.WHEEL_Y + D.HUB['flange_to_back']
    dim(t(-D.WHEEL_Y, 0), t(D.WHEEL_Y, 0), 40, f'wheels {2 * D.WHEEL_Y:g}', False)
    dim(t(-w, 0), t(w, 0), 100, f'{2 * w:g}', False)
    dim(t(-D.ARM_Y, 1000), t(D.ARM_Y, 1000), -190, f'arms {2 * D.ARM_Y:.0f}', False)
    dim(t(285, 925), t(285, 1075), 40, '150', True)
    dim(t(-285, 1000), t(285, 1000), 190, '570', False)
    view(0, H, 2 * W + 60, 700, (xc / 1000, 0, 0.5), 90, -90, ((0, 1), (1, 1)), 0.80)
    for text, x, y in (('Side', 24, 20), ('Front', W + 84, 20), ('Top, front of the base on the right', 24, H + 16)):
        d.text((x, y), text, font=font(34), fill=INK)
    S.save(OUT / 'drawing.png')


def axle(b):
    """The front left wheel cut through the middle of its axle."""
    half = cq.Solid.makeBox(400, 400, 400, cq.Vector(D.WX_F - 400, 60, -20))
    P = []
    for p in b.parts.values():
        if p.name.startswith('fl ') or p.name == 'side bar l':
            s = p.shape.intersect(half)
            if s.Volume() > 1:
                P.append(replace(p, shape=s))
    W, H, tall = 1700, 1000, 0.200
    mid = (D.WX_F / 1000, 0.196, 0.082)
    S = Image.new('RGB', (W, H + 190), (245, 245, 247))
    paint = dict(axle='.62 .64 .68 1', coupler='.25 .42 .62 1', collar='.72 .30 .26 1', hub='.36 .58 .42 1')
    paint |= dict.fromkeys(('inner bearing', 'outer bearing'), '.88 .80 .52 1') | dict.fromkeys(('inner spacer', 'outer spacer', 'stop spacer'), '.52 .36 .62 1')
    S.paste(ortho(P, W, H, mid, 180, tall, paint={f'fl {n}': c for n, c in paint.items()}), (0, 95))
    d, f = ImageDraw.Draw(S), font(26)
    k = H / (tall * 1000)
    put = lambda y, z: (W / 2 + (y - mid[1] * 1000) * k, 95 + H / 2 - (z - mid[2] * 1000) * k)
    up = [('motor', 95, 85), ('motor plate', D.MOTOR_FACE + 2, 98), ('coupler', D.CPL_OUT - 10, 82), ('inner bearing', D.Y_IN - 10, 87), ('side bar', D.S_Y, 150), ('outer bearing', D.Y_OUT + 11, 87), ('wheel', D.WHEEL_Y + 8, 128)]
    down = [('43 mm standoff', 183, 46), ('2 mm spacer', D.CPL_OUT + 1, 64), ('6 mm spacer', D.RACE + 3, 64), ('collar', D.RACE + 11, 59), ('axle', 238, 66), ('6 mm spacer ', D.OUT_BOSS + 3, 64), ('hub', D.WHEEL_Y + 12, 59)]
    for labels, y0, s in ((up, 14, 1), (down, H + 130, -1)):
        xs = np.linspace(120, W - 120, len(labels))
        for (text, y, z), x in zip(labels, xs):
            w, h = d.textbbox((0, 0), text.strip(), font=f)[2:]
            d.text((x - w / 2, y0), text.strip(), font=f, fill=BLUE)
            a, c = (x, y0 + h + 6 if s > 0 else y0 - 6), put(y, z)
            d.line([a, c], fill=BLUE, width=2)
            d.ellipse((c[0] - 6, c[1] - 6, c[0] + 6, c[1] + 6), fill=BLUE)
    S.save(OUT / 'axle.png')


def plates(b):
    """Every cut plate to scale, with its name, thickness and how many."""
    rows = {}
    for p in b.parts.values():
        if p.flat:
            rows.setdefault(export.shape_key(p.flat), []).append(p)
    items, names = [], {}
    for ps in rows.values():
        n = export.label(ps)
        names[id(ps)] = ps[0].name.replace(' ', '-') if n in names.values() else n
        o = np.array(ps[0].flat['outline'])
        items.append((ps, o.max(0) - o.min(0), o.min(0)))
    items.sort(key=lambda r: -r[1][1] * r[1][0])
    k, W, x, y, row, place = 1.45, 2000, 30, 30, 0, []
    for ps, size, lo in items:
        w, h = size * k
        cell = max(w, 330)
        if x + cell > W - 20:
            x, y, row = 30, y + row + 40, 0
        place.append((ps, lo, x, y, h))
        x, row = x + cell + 30, max(row, h + 74)
    S = Image.new('RGB', (W, int(y + row + 20)), (250, 250, 251))
    d = ImageDraw.Draw(S)
    for ps, lo, x, y, h in place:
        fl = ps[0].flat
        put = lambda p: (x + (p[0] - lo[0]) * k, y + h - (p[1] - lo[1]) * k)
        d.polygon([put(p) for p in fl['outline']], fill=(222, 170, 105) if fl['what'] == '6061' else (235, 235, 238), outline=INK)
        for u, v, dia in fl['holes']:
            c = put((u, v))
            r = dia / 2 * k
            d.ellipse((c[0] - r, c[1] - r, c[0] + r, c[1] + r), fill=(250, 250, 251), outline=INK)
        o = np.array(fl['outline'])
        s = o.max(0) - o.min(0)
        d.text((x, y + h + 8), f'{len(ps)} x {names[id(ps)]}', font=font(22), fill=INK)
        d.text((x, y + h + 36), f'{"Delrin" if fl["what"] == "Delrin" else "6061"} {fl["t"]:g} mm, {s[0]:.0f} x {s[1]:.0f}', font=font(20), fill=(90, 90, 95))
    S.save(OUT / 'plates.png')


def one(h):
    return look.shots(list(Base(h).parts.values()), [((0.0, 0, 0.93), FRONT, -8, 3.05), ((0.0, 0, 0.93), BACK, -8, 3.05)], 480, 640)


def gif(frames, name, fps):
    w, h = frames[0].size
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{h}', '-r', str(fps), '-i', '-', '-vf', 'split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4', str(OUT / name)], stdin=subprocess.PIPE)
    for im in frames:
        ff.stdin.write(im.tobytes())
    ff.stdin.close()
    ff.wait()


def travel():
    """The whole lift, belts and cable chains included, from both sides."""
    hs = D.H_LO + (D.H_HI - D.H_LO) * (1 - np.cos(np.linspace(0, np.pi, 26))) / 2
    with ProcessPoolExecutor(8) as ex:
        pairs = list(ex.map(one, [float(h) for h in hs]))
    out = []
    for a, b in pairs:
        S = Image.new('RGB', (960, 640))
        S.paste(a, (0, 0))
        S.paste(b, (480, 0))
        out.append(S)
    out = [out[0]] * 5 + out + [out[-1]] * 5 + out[::-1]
    gif(out, 'travel.gif', 12)


def clips():
    """The film cut into its parts."""
    t = 0.0
    for name, T in (('drive', 10.4), ('strip', 7.5), ('lift', 5.6), ('power-cut', 3.0), ('push', 6.6)):
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-ss', f'{t:.2f}', '-t', f'{T - 0.05:.2f}', '-i', str(OUT / 'base.mp4'), '-vf', 'fps=12,scale=640:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4', str(OUT / f'{name}.gif')], check=True)
        t += T


def main():
    OUT.mkdir(exist_ok=True)
    b = Base(1000.0)
    drawing(b)
    axle(b)
    plates(b)
    steps(b)
    views(b)
    travel()
    clips()


if __name__ == '__main__':
    main()
