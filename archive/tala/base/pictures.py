"""Every picture and clip in the README, drawn from the model, into media."""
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
import film
import look
from model import Base

OUT = Path(__file__).parents[3] / 'media' / 'tala' / 'base'
INK, BLUE, WOOD = (40, 40, 44), (20, 80, 170), (226, 190, 140)
FRONT, BACK = 145, 35
BELOW = '<light pos="1.2 .8 -2" dir="-.5 -.35 1" diffuse=".45 .45 .45" castshadow="false"/><light pos="-1.2 -.4 -2" dir=".5 .2 1" diffuse=".25 .25 .25" castshadow="false"/>'  # for looking up at the deck
# (stages drawn in this step, lookat, azimuth, elevation, distance)
STEPS = [(('hoist on the bench', 'sprocket', 'other cheek'), (0.04, 0.05, 1.63), FRONT, -18, 0.85), (('rails under the deck', 'strips'), (0, 0, 0.05), FRONT, 30, 1.5), (('column',), (0, 0, 0.8), BACK, -12, 2.9), (('feet',), (0, 0, 0.2), FRONT, -22, 1.5),
         (('motors', 'wheels', 'outer rails'), (0, 0, 0.06), FRONT, -28, 1.35), (('rails',), (0, 0, 0.85), FRONT, -10, 3.0), (('carriage',), (0.05, 0, 0.85), FRONT, -10, 2.6),
         (('camera post',), (0.05, 0, 1.1), FRONT, -10, 1.8), (('back', 'boards'), (-0.05, 0, 0.75), BACK, -12, 2.6), (('bricks and battery',), (-0.1, 0, 0.3), BACK, -22, 1.6), (('arms',), (0.05, 0, 0.9), FRONT, -10, 2.8)]


def font(n):
    return ImageFont.truetype(look.FONT, n)


def steps(b):
    P = list(b.parts.values())
    names = [s for s, _ in check_fit.STAGES]
    (OUT / 'steps').mkdir(exist_ok=True)
    shown = []
    for n, (stages, *v) in enumerate(STEPS):
        mine = [names.index(s) for s in stages]
        new = [p for p in P if p.kind not in ('nut', 'screw') and check_fit.stage(p.name) in mine]
        at = lambda s: max([check_fit.stage(x) for x in s.through + [s.into] if x in b.parts] or [99])  # a screw goes in with the last of the parts it joins
        for s in b.screws:
            if at(s) in mine:
                new += [p for p in P if p.name == s.name or p.name.endswith(s.name)]
        seen = {q.name for q in new}
        old = [p for p in shown if p.name not in seen] if n else []
        look.shots(old + new, [v], 900, 900, paint=dict.fromkeys((p.name for p in old), '.83 .84 .86 1'), floor=v[2] < 0, extra=BELOW if v[2] > 0 else '')[0].save(OUT / 'steps' / f'{n + 1:02d}.jpg', quality=88)
        shown = old + new


def views(b):
    P = list(b.parts.values())
    V = dict(front=((0, 0, 0.83), FRONT, -10, 3.0), back=((0, 0, 0.83), BACK, -12, 3.0), wheel=((0.2, 0.2, 0.06), 215, -22, 0.75), top=((0.04, 0.04, 1.63), FRONT, -16, 0.80),
             carriage=((0.08, 0, 0.95), FRONT, -8, 1.35), behind=((-0.1, 0, 0.62), BACK, -10, 1.75), under=((0, 0, 0.05), FRONT, 35, 1.35))
    for name, v in V.items():
        look.shots(P, [v], 1100, 1100, floor=False, extra=BELOW if v[2] > 0 else '')[0].save(OUT / f'{name}.jpg', quality=88)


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
    H, tall = 1500, 1.98
    k = H / (tall * 1000)  # pixels in a mm
    W = int(1.22 * 1000 * k)
    S = Image.new('RGB', (2 * W + 60, H + 780), (245, 245, 247))
    d = ImageDraw.Draw(S)
    f = font(25)
    zc, xc = 780.0, (lo[0] + hi[0]) / 2

    def view(x0, y0, w, h, mid, az, el, axes, t):
        S.paste(ortho(P, w, h, mid, az, t, el), (x0, y0))
        kk = h / (t * 1000)
        (a, sa), (c, sc) = axes
        return lambda u, v: (x0 + w / 2 + sa * (u - mid[a] * 1000) * kk, y0 + h / 2 - sc * (v - mid[c] * 1000) * kk)

    def dim(p, q, off, text, vert):
        """A measured line between two points, moved off by off pixels."""
        p, q = np.array(p), np.array(q)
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
    dim(s(hi[0], 0), s(hi[0], D.TOP), 36, f'{D.TOP:.0f}', True)
    dim(s(hi[0], 0), s(hi[0], D.H_LO), 36, f'lowest {D.H_LO:.0f}', True)
    dim(s(hi[0], 0), s(hi[0], D.H_HI), 190, f'arms {D.H_HI:.0f}', True)
    dim(s(D.WX_R, 0), s(D.WX_F, 0), 40, f'wheels {D.WX_F - D.WX_R:.0f}', False)
    dim(s(-D.NOSE, 0), s(D.NOSE, 0), 100, f'{2 * D.NOSE:.0f}', False)
    dim(s(D.SHOULDER_X, 1000), s(D.NOSE, 1000), -250, f'{D.NOSE - D.SHOULDER_X:.0f}', False)
    t = view(W + 60, 0, W, H, (0, 0, zc / 1000), 180, 0, ((1, 1), (2, 1)), tall)
    dim(t(-D.TRACK, 0), t(D.TRACK, 0), 40, f'wheels {2 * D.TRACK:.0f}', False)
    dim(t(-D.Y_OUT2, 0), t(D.Y_OUT2, 0), 100, f'{2 * D.Y_OUT2:.0f}', False)
    dim(t(-D.ARM_Y, 1000), t(D.ARM_Y, 1000), -190, f'arms {2 * D.ARM_Y:.0f}', False)
    dim(t(-D.COL_W / 2, 1350), t(D.COL_W / 2, 1350), -20, f'{D.COL_W:.0f}', False)
    view(0, H, 2 * W + 60, 700, (0, 0, 0.5), 90, -90, ((0, 1), (1, 1)), 0.80)
    for text, x, y in (('Side', 24, 20), ('Front', W + 84, 20), ('Top, front of the base on the right', 24, H + 16)):
        d.text((x, y), text, font=font(34), fill=INK)
    S.save(OUT / 'drawing.png')


def axle(b):
    """The front left wheel cut through the middle of its axle."""
    half = cq.Solid.makeBox(400, 400, 400, cq.Vector(D.WX_F - 400, 90, -20))
    P, held = [], {s.name for s in b.screws if s.into in ('fl motor', 'fl hub')}
    for p in b.parts.values():
        if p.name.startswith('fl ') or p.name in ('inner rail l', 'outer rail l', 'deck') or p.name.removeprefix('washer ') in held:
            s = p.shape.intersect(half)
            if s.Volume() > 1:
                P.append(replace(p, shape=s))
    W, H, tall = 1700, 820, 0.125
    mid = (D.WX_F / 1000, 0.200, 0.048)
    S = Image.new('RGB', (W, H + 190), (245, 245, 247))
    paint = dict(hub='.36 .58 .42 1', bearing='.88 .80 .52 1', spacer='.52 .36 .62 1')
    S.paste(ortho(P, W, H, mid, 180, tall, paint={f'fl {n}': c for n, c in paint.items()}), (0, 95))
    d, f = ImageDraw.Draw(S), font(26)
    k = H / (tall * 1000)
    put = lambda y, z: (W / 2 + (y - mid[1] * 1000) * k, 95 + H / 2 - (z - mid[2] * 1000) * k)
    up = [('motor', 140, 60), ('deck', 205, D.DECK_Z + 6), ('inner rail', D.Y_IN + 6, 66), ('hub', D.TRACK - 10, 54), ('wheel', D.TRACK + 6, 80), ('outer rail', D.Y_OUT + 8, 66)]
    down = [('shaft, 8 mm, part of the motor', 210, 48), ('4 screws', D.Y_IN2 + 3, 40), ('20 mm spacer', D.TRACK + 12, 44), ('608 bearing in its pocket', D.Y_OUT + 3, 40)]
    for labels, y0, s in ((up, 14, 1), (down, H + 130, -1)):
        xs = np.linspace(200, W - 200, len(labels))
        for (text, y, z), x in zip(labels, xs):
            w, h = d.textbbox((0, 0), text, font=f)[2:]
            d.text((x - w / 2, y0), text, font=f, fill=BLUE)
            a, c = (x, y0 + h + 6 if s > 0 else y0 - 6), put(y, z)
            d.line([a, c], fill=BLUE, width=2)
            d.ellipse((c[0] - 6, c[1] - 6, c[0] + 6, c[1] + 6), fill=BLUE)
    S.save(OUT / 'axle.png')


def sheet(b):
    """How every piece comes out of one sheet, with straight cuts."""
    rows = {r['name']: r for r in export.pieces(b)}
    used, cuts = export.nest(list(rows.values()))
    k, L, W = 0.82, *export.SHEET
    S = Image.new('RGB', (int(L * k) + 40, int(W * k) + 90), (250, 250, 251))
    d = ImageDraw.Draw(S)
    d.rectangle((20, 60, 20 + L * k, 60 + W * k), fill=(236, 226, 208), outline=INK, width=2)
    d.text((20, 12), f'One {L:.0f} x {W:.0f} mm sheet of 1/2 in plywood, face grain left to right, sizes in mm', font=font(26), fill=INK)
    for name, x, y, w, h in cuts:
        d.rectangle((20 + x * k, 60 + y * k, 20 + (x + w) * k, 60 + (y + h) * k), fill=WOOD, outline=INK, width=2)
        room = max(w, h) * k - 6, int(min(w, h) * k) - 4
        fits = ((t, n) for t in (f'{name} {w:.0f} x {h:.0f}', name) for n in range(min(20, room[1]), 7, -1) if d.textlength(t, font=font(n)) <= room[0])
        text, n = next(fits, ('', 8))
        f = font(n)
        if w >= h:
            d.text((20 + (x + w / 2) * k, 60 + (y + h / 2) * k), text, font=f, fill=INK, anchor='mm')
        else:
            t = Image.new('RGBA', (int(h * k), n + 6), (0, 0, 0, 0))
            ImageDraw.Draw(t).text((t.width / 2, t.height / 2), text, font=f, fill=INK, anchor='mm')
            t = t.rotate(90, expand=True)
            S.paste(t, (int(20 + (x + w / 2) * k - t.width / 2), int(60 + (y + h / 2) * k - t.height / 2)), t)
    S.save(OUT / 'sheet.png')


def plates(b):
    """Every piece with holes, to scale."""
    items = [r for r in export.pieces(b) if r['flat']['holes'] or len(r['flat']['outline']) > 4]
    k, W, x, y, row, place = 0.95, 2000, 30, 30, 0, []
    for r in items:
        w, h = r['size'] * k
        turn = h > 700
        w, h = (h, w) if turn else (w, h)
        cell = max(w, 300)
        if x + cell > W - 20:
            x, y, row = 30, y + row + 40, 0
        place.append((r, x, y, h, turn))
        x, row = x + cell + 30, max(row, h + 74)
    S = Image.new('RGB', (W, int(y + row + 20)), (250, 250, 251))
    d = ImageDraw.Draw(S)
    for r, x, y, h, turn in place:
        fl, lo, size = r['flat'], r['lo'], r['size']
        put = (lambda p: (x + (p[1] - lo[1]) * k, y + (p[0] - lo[0]) * k)) if turn else (lambda p: (x + (p[0] - lo[0]) * k, y + h - (p[1] - lo[1]) * k))
        d.polygon([put(p) for p in fl['outline']], fill=WOOD, outline=INK)
        for u, v, dia, color in [(*q[:3], (250, 250, 251)) for q in fl['holes']] + [(*q[:3], None) for q in fl['pockets']]:
            c, rr = put((u, v)), dia / 2 * k
            d.ellipse((c[0] - rr, c[1] - rr, c[0] + rr, c[1] + rr), fill=color, outline=INK if color else BLUE, width=1 if color else 3)
        for u, v, a, c in fl['slots']:
            p, q = put((u - a / 2, v - c / 2)), put((u + a / 2, v + c / 2))
            d.rectangle((min(p[0], q[0]), min(p[1], q[1]), max(p[0], q[0]), max(p[1], q[1])), fill=(250, 250, 251), outline=INK)
        d.text((x, y + h + 8), f'{r["n"] * r["layers"]} x {r["name"]}', font=font(22), fill=INK)
        d.text((x, y + h + 36), f'{size[0]:.0f} x {size[1]:.0f} mm{", glued in twos" if r["layers"] == 2 else ""}', font=font(20), fill=(90, 90, 95))
    S.save(OUT / 'plates.png')


def one(h):
    return look.shots(list(Base(h).parts.values()), [((0.0, 0, 1.03), FRONT, -8, 3.5), ((0.0, 0, 1.03), BACK, -8, 3.5)], 480, 640)


def gif(frames, name, fps):
    w, h = frames[0].size
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{h}', '-r', str(fps), '-i', '-', '-vf', 'split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4', str(OUT / name)], stdin=subprocess.PIPE)
    for im in frames:
        ff.stdin.write(im.tobytes())
    ff.stdin.close()
    ff.wait()


def travel():
    """The whole lift, both chains included, from both sides."""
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
    for name, T in film.PARTS:
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-ss', f'{t:.2f}', '-t', f'{T - 0.05:.2f}', '-i', str(OUT / 'base.mp4'), '-vf', 'fps=12,scale=640:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4', str(OUT / f'{name}.gif')], check=True)
        t += T


def main():
    OUT.mkdir(exist_ok=True)
    b = Base(1000.0)
    drawing(b)
    axle(b)
    sheet(b)
    plates(b)
    steps(b)
    views(b)
    travel()
    clips()


if __name__ == '__main__':
    main()
