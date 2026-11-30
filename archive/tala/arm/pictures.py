"""Every picture and clip in the README, drawn from the model, into media."""
import subprocess
from dataclasses import replace
from pathlib import Path

import cadquery as cq
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import check_fit
import dims as D
import look
import simulate as S
from model import Arm, REST, place

OUT = Path(__file__).parents[3] / 'media' / 'tala' / 'arm'
INK, BLUE, PAPER = (40, 40, 44), (20, 80, 170), (245, 245, 247)
LEVEL = np.array([0, 0, D.LIMITS[2][0], 0, -D.LIMITS[2][0], 0])
SHOW = np.radians([0, -35, 85, 0, 35, 0])


def font(n):
    return ImageFont.truetype(look.FONT, n)


def mid(parts):
    B = np.array([check_fit.bb(p.shape) for p in parts])
    lo, hi = B[:, :3].min(0), B[:, 3:].max(0)
    return (lo + hi) / 2000, np.linalg.norm(hi - lo) / 1000


def steps(a):
    """What is on the bench at each step, with the new parts in color and the ones before them pale."""
    P = place(a, SHOW, 15.0)
    names = [s for s, _ in check_fit.STAGES]
    (OUT / 'steps').mkdir(exist_ok=True)
    at = {}
    for p in P:
        if p.kind not in ('screw', 'nut'):
            at[p.name] = names[check_fit.stage(p.name)]
    for s in a.screws:
        t = names[max(check_fit.stage(n) for n in s.through + ([s.into] if s.into in a.parts else []))]
        for p in P:
            if p.name == s.name or p.name.endswith(' ' + s.name):
                at[p.name] = t
    groups = [('bracket', 'turn servos'), ('floor', 'cheeks'), ('crank',), ('roll',), ('fork', 'roll in'), ('wrist servo', 'hand servo', 'wrist'), ('palm', 'gripper'), ('fingers', 'cover'), ('upper arm',), ('elbow',), ('shoulder',), ('on the panel',)]
    far = ('fork', 'roll', 'roll in', 'wrist servo', 'hand servo', 'wrist', 'palm', 'gripper', 'fingers', 'cover')
    arm_ = far + ('upper arm', 'crank', 'elbow')
    bench = [(), (), (), (), ('roll', 'crank'), far, far, far, (), arm_, arm_ + ('floor', 'cheeks'), names]
    views = [(150, -25), (150, -18), (60, -20), (120, -15), (60, -15), (145, -15), (150, -15), (150, -20), (130, -20), (60, -15), (150, -12), (145, -12)]
    for n, (g, (az, el)) in enumerate(zip(groups, views)):
        done = [x for k in groups[:n] for x in k]
        old = [p for p in P if at[p.name] in done and at[p.name] in bench[n]]
        new = [p for p in P if at[p.name] in g]
        if n == len(groups) - 1:
            old, new = [], P
        c, size = mid(old + new)
        look.shots(old + new, [(c, az, el, 1.5 * max(size, 0.12))], 900, 900, paint=dict.fromkeys((p.name for p in old), '.83 .84 .86 1'), floor=False)[0].save(OUT / 'steps' / f'{n + 1:02d}.jpg', quality=88)


def views(a):
    P = place(a, SHOW, 15.0)
    c, _ = mid(P)
    V = dict(arm=(c, 145, -14, 0.92), back=(c, 35, -14, 0.92), shoulder=((0.03, 0, -0.06), 150, -18, 0.42), elbow=((0.36, 0, 0.12), 60, -12, 0.40), hand=((0.46, 0, -0.04), 140, -18, 0.50))
    for name, im in zip(V, look.shots(P, list(V.values()), 1200, 1000, floor=False)):
        im.save(OUT / f'{name}.jpg', quality=88)
    Q = place(a, REST, 0.0)
    Q2 = [replace(p, name='b ' + p.name, shape=p.shape.moved(cq.Location(cq.Vector(0, -280, 0)))) for p in Q]
    look.shots(Q + Q2, [((0.1, -0.14, 0.02), 150, -16, 1.15)], 1200, 1000, floor=False)[0].save(OUT / 'pair.jpg', quality=88)


def exploded(a):
    """The links pulled apart along the arm, each with its own parts pulled apart across it."""
    q = LEVEL * 0
    q[2] = D.LIMITS[2][0]
    P = place(a, np.array([0, 0, q[2], 0, 0, 0]), 15.0)
    shift = dict(base=(-60, 0, -120), head=(0, 0, 0), upper=(170, 0, 170), crank=(60, -190, 90), link=(120, -260, 60), fore=(300, 0, 40), roll=(390, 0, 0), cradle=(480, 0, 0), hand=(560, 0, 0))
    shift['finger l'], shift['finger r'] = (660, 60, 0), (660, -60, 0)
    out = []
    for p in P:
        d = np.array(shift[p.link], float)
        if p.name.startswith('cheek') or p.name.startswith(('lift servo', 'lift pinion', 'elbow servo', 'elbow pinion', 'cap')):
            s = 1 if p.name.startswith(('cheek l', 'lift', 'cap l')) else -1
            d = d + (0, 110 * s * (1.5 if 'servo' in p.name or 'cap' in p.name else 0.6 if 'pinion' in p.name else 1), 0)
        if p.name.startswith(('turn servo', 'turn pinion')):
            d = d + (0, 0, -90 if 'servo' in p.name else 40)
        if p.name.startswith('turn bearing low'):
            d = d + (0, 0, -60)
        if p.name.startswith('turn bearing top'):
            d = d + (90, 0, -30)
        if p.name in ('hub', 'tongue') or p.name.startswith(('hub', 'elbow bearing')):
            d = d + ((-60, 0, 0) if 'hub' in p.name else (60, 0, 0))
        if p.name.startswith(('roll servo', 'roll pinion')):
            d = d + (0, 0, 90)
        if p.name.startswith(('bend servo', 'bend pinion')):
            d = d + (0, 90, 0)
        if p.name.startswith('grip'):
            d = d + (0, 0, 90 if 'rod' not in p.name else -60)
        if p.name == 'cover':
            d = d + (0, 0, 130)
        if p.kind in ('screw', 'nut'):
            continue
        out.append(replace(p, shape=p.shape.moved(cq.Location(cq.Vector(*map(float, d))))))
    c, size = mid(out)
    look.shots(out, [(c - [0.0, 0, 0.02], 135, -22, 0.86 * size)], 1800, 1000, floor=False)[0].save(OUT / 'exploded.jpg', quality=88)


def ortho(parts, W, H, c, az, tall, el=0, paint={}):
    """A flat view. tall is how many meters fit in the picture's height."""
    m = look.scene(parts, W, H, floor=False, paint=paint)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.azimuth, cam.elevation, cam.distance, cam.orthographic = c, az, el, 4.0, 1
    m.vis.global_.fovy = tall
    R = mujoco.Renderer(m, H, W)
    R.update_scene(d, cam)
    im = Image.fromarray(R.render())
    R.close()
    return im


class Sheet:
    def __init__(self, W, H):
        self.im = Image.new('RGB', (W, H), PAPER)
        self.d, self.f = ImageDraw.Draw(self.im), font(24)

    def view(self, parts, box, c, az, el, u, v, tall, paint={}):
        """Draw a flat view in this box. u and v are the model's directions that run right and up on paper."""
        x0, y0, w, h = box
        self.im.paste(ortho(parts, w, h, c, az, tall, el, paint), (x0, y0))
        k, u, v = h / tall / 1000, np.array(u, float), np.array(v, float)
        return lambda *p: np.array([x0 + w / 2 + k * ((np.array(p) - np.array(c) * 1000) @ u), y0 + h / 2 - k * ((np.array(p) - np.array(c) * 1000) @ v)])

    def dim(self, p, q, off, text, vert):
        d, p, q = self.d, np.array(p), np.array(q)
        p2, q2 = p.copy(), q.copy()
        i = 0 if vert else 1
        p2[i] = q2[i] = (max if off > 0 else min)(p[i], q[i]) + off
        for a, c in ((p, p2), (q, q2)):
            d.line([tuple(a), tuple(c)], fill=(150, 165, 190), width=1)
        d.line([tuple(p2), tuple(q2)], fill=BLUE, width=3)
        u = (q2 - p2) / max(np.linalg.norm(q2 - p2), 1)
        n = np.array([-u[1], u[0]])
        for e, s in ((p2, 1), (q2, -1)):
            d.polygon([tuple(e), tuple(e + s * u * 12 + n * 5), tuple(e + s * u * 12 - n * 5)], fill=BLUE)
        m = (p2 + q2) / 2
        w, h = d.textbbox((0, 0), text, font=self.f)[2:]
        pos = ((m[0] + 8, m[1] - h / 2) if off > 0 else (m[0] - w - 8, m[1] - h / 2)) if vert else ((m[0] - w / 2, m[1] + 6) if off > 0 else (m[0] - w / 2, m[1] - h - 8))
        d.rectangle((pos[0] - 3, pos[1] - 1, pos[0] + w + 3, pos[1] + h + 3), fill=PAPER)
        d.text(pos, text, font=self.f, fill=BLUE)

    def tag(self, text, p, q):
        """A name at p with a line to the spot q."""
        w, h = self.d.textbbox((0, 0), text, font=self.f)[2:]
        self.d.line([tuple(p), tuple(q)], fill=BLUE, width=2)
        self.d.ellipse((q[0] - 6, q[1] - 6, q[0] + 6, q[1] + 6), fill=BLUE)
        self.d.rectangle((p[0] - w / 2 - 4, p[1] - h / 2 - 2, p[0] + w / 2 + 4, p[1] + h / 2 + 4), fill=PAPER)
        self.d.text((p[0] - w / 2, p[1] - h / 2), text, font=self.f, fill=BLUE)


def drawing(a):
    """Side, top and front views with the sizes that matter, in mm."""
    q = np.zeros(6)
    P = place(a, q, D.TRAVEL)  # straight, the elbow past its stop, so the lengths read true
    S_ = Sheet(2000, 1500)
    o, e, w = D.OFF, D.OFF + D.UPPER, D.OFF + D.UPPER + D.FORE
    s = S_.view(P, (0, 40, 2000, 800), (0.33, 0, -0.055), 90, 0, (1, 0, 0), (0, 0, 1), 0.46)
    S_.dim(s(-D.TO_AXIS, 0, 100), s(0, 0, 100), -20, f'{D.TO_AXIS:.0f}', False)
    S_.dim(s(0, 0, 100), s(o, 0, 100), -20, f'{D.OFF:.0f}', False)
    S_.dim(s(o, 0, 100), s(e, 0, 100), -20, f'upper arm {D.UPPER:.0f}', False)
    S_.dim(s(e, 0, 100), s(w, 0, 100), -20, f'forearm {D.FORE:.0f}', False)
    S_.dim(s(w, 0, 100), s(w + D.HAND, 0, 100), -20, f'hand {D.HAND:.0f}', False)
    S_.dim(s(-60, 0, -D.DROP), s(-60, 0, 0), -190, f'{D.DROP:.0f}', True)
    S_.dim(s(o + D.UPPER / 2.1, 0, -12.7), s(o + D.UPPER / 2.1, 0, 12.7), 30, '25.4 tube', True)
    t = S_.view(P, (0, 850, 1360, 640), (0.285, 0, 0), 90, -90, (1, 0, 0), (0, 1, 0), 0.455)
    S_.dim(t(w + D.ROD_X, D.Y0 - 76, 0), t(w + D.ROD_X, D.Y0 + 76, 0), 90, '152', True)
    f = S_.view(P, (1400, 850, 600, 640), (0, 0, -0.055), 180, 0, (0, 1, 0), (0, 0, 1), 0.40)
    S_.dim(f(0, -D.PANEL_R, -D.DROP), f(0, D.PANEL_R, -D.DROP), 130, f'panel screws {2 * D.PANEL_R:.1f} across', False)
    for text, x, y in (('Side', 24, 16), ('Top', 24, 860), ('Front', 1410, 860)):
        S_.d.text((x, y), text, font=font(34), fill=INK)
    S_.im.save(OUT / 'drawing.png')


def sliced(P, keep, names=None):
    out = []
    for p in P:
        if names and not names(p):
            continue
        s = p.shape.intersect(keep)
        if s.Volume() > 1:
            out.append(replace(p, shape=s))
    return out


BIG = lambda x0, x1, y0, y1, z0, z1: cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def cuts(a):
    """The four joints cut open through their shafts."""
    q = np.zeros(6)
    P = place(a, q, 10.0)
    o, y0 = D.OFF, D.Y0
    paint = {p.name: '.88 .80 .52 1' for p in P if 'bearing' in p.name or 'slide' in p.name}
    paint.update({n: '.45 .60 .85 1' for n in ('lift shaft', 'elbow shaft', 'turn shaft', 'roll shaft', 'grip rod', 'tube', 'link rod')})
    paint.update({p.name: '.75 .40 .20 1' for p in P if p.name in ('crank gear', 'cradle', 'roll gear')})
    paint['floor'] = '.80 .50 .25 1'
    S_ = Sheet(1500, 900)
    s = S_.view(sliced(P, BIG(o - 300, o, -300, 300, -300, 300), lambda p: p.link in ('head', 'upper', 'crank', 'link')), (0, 60, 1500, 780), (o / 1000, y0 / 1000 - 0.004, -0.01), 180, 0, (0, 1, 0), (0, 0, 1), 0.190, paint)
    for text, px, spot in (('left cheek', (1060, 30), (o, y0 + 35.5, 28)), ('lift gear, part of the hub', (820, 30), (o, y0 + 25, 50)), ('608 bearings', (1280, 380), (o, y0 + 26.5, -9)), ('gear that turns the forearm', (440, 30), (o, y0 - 40, 50)), ('8 mm shaft', (1240, 470), (o, y0 + 8, 0)), ('the other cheek', (300, 860), (o, y0 - 52.5, -50)), ('floor, with the turning gear', (900, 860), (o, y0 + 10, D.FLOOR[1] - 3)), ('cap', (1290, 560), (o, y0 + 40.4, 3))):
        S_.tag(text, px, s(*spot))
    S_.im.save(OUT / 'cut-shoulder.png')
    S_ = Sheet(1500, 900)
    s = S_.view(sliced(P, BIG(-300, 900, 0, 300, -300, 300), lambda p: p.link in ('base', 'head')), (0, 60, 1500, 780), (0.0, 0, -0.115), 90, 0, (1, 0, 0), (0, 0, 1), 0.190, paint)
    for text, px, spot in (('turning gear, 64 teeth', (1050, 30), (30, 0, D.GC[1] - 5)), ('12 mm shaft', (760, 30), (0, 0, D.FLOOR[1] + 10)), ('clamp', (560, 30), (-21, 0, D.FLOOR[1] + 10.2)), ('flange bearing', (1150, 860), (16, 0, D.TOP[0] - D.PAD - 9)), ('flange bearing', (900, 870), (16, 0, D.LOW[0] - 9)), ('bracket', (300, 30), (-60, 0, D.TOP[0] + 3)), ('panel screws', (180, 860), (-92, 0, -D.DROP - D.PANEL_R))):
        S_.tag(text, px, s(*spot))
    S_.im.save(OUT / 'cut-turn.png')
    e = o + D.UPPER
    S_ = Sheet(1500, 900)
    s = S_.view(sliced(P, BIG(-300, 900, -300, 300, -300, 0), lambda p: p.link in ('upper', 'fore', 'link', 'roll')), (0, 60, 1500, 780), (e / 1000 + 0.055, y0 / 1000 - 0.004, 0), 90, -90, (1, 0, 0), (0, 1, 0), 0.125, paint)
    for text, px, spot in (('608 bearings', (560, 30), (e, y0 + 11, 0)), ('8 mm shaft', (330, 30), (e, y0 + 2, 0)), ('fork', (800, 30), (e + 30, y0 + 20, 0)), ('tongue and tube', (140, 30), (e - 35, y0 + 13, 0)), ('link', (170, 870), (e - 32, y0 - 24, 0)), ('its pin and bearing', (520, 870), (e + 39, y0 - 24, 0)), ('688 bearings', (1010, 30), (e + 60, y0 + 6, 0)), ('collar', (780, 870), (e + 51, y0, 0)), ('roll gear', (1330, 30), (e + 127, y0 + 22, 0))):
        S_.tag(text, px, s(*spot))
    S_.im.save(OUT / 'cut-elbow.png')
    w = o + D.UPPER + D.FORE
    S_ = Sheet(1500, 900)
    s = S_.view(sliced(P, BIG(-300, 900, -300, 300, -300, 0), lambda p: p.link in ('roll', 'cradle', 'hand', 'finger l', 'finger r')), (0, 60, 1500, 780), (w / 1000 + 0.02, y0 / 1000, 0), 90, -90, (1, 0, 0), (0, 1, 0), 0.190, paint)
    for text, px, spot in (('yoke', (250, 30), (w - 40, y0 + 38, 0)), ('625 bearings', (520, 30), (w, y0 + 37.5, 0)), ('gear, 52 teeth', (330, 870), (w - 30, y0 + 26, 0)), ('hand servo', (560, 870), (w, y0 + 2, 0)), ('6805 bearing', (760, 30), (w + 22, y0 + 15.5, 0)), ('palm', (950, 30), (w + 30, y0 + 24, 0)), ('slide on an 8 mm rod', (1180, 30), (w + D.ROD_X, y0 + 20, 0)), ('finger', (1330, 870), (w + 105, y0 + 18, 0)), ('rubber pad', (1060, 870), (w + 105, y0 - 11.5, 0))):
        S_.tag(text, px, s(*spot))
    S_.im.save(OUT / 'cut-hand.png')


def skin(a):
    """The drawn shapes, one set for each link, for the simulated arm."""
    assets, geoms = '', {}
    for k in {p.link for p in a.parts.values()}:
        x, g = look.mesh_assets([p for p in a.parts.values() if p.link == k], 'k' + k.replace(' ', ''), 0.5)
        assets += x
        geoms[k] = g
    return assets, geoms


def gif(frames_, name, fps):
    w, h = frames_[0].size
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{h}', '-r', str(fps), '-i', '-', '-vf', 'split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4', str(OUT / name)], stdin=subprocess.PIPE)
    for im in frames_:
        ff.stdin.write(im.tobytes())
    ff.stdin.close()
    ff.wait()


class Film:
    def __init__(self, bot, text, look_at, az, el, dist, size, fps=12):
        self.R, self.c, self.text, self.f, self.n, self.fps = mujoco.Renderer(bot.m, size[1], size[0]), mujoco.MjvCamera(), text, [], 0, fps
        self.c.lookat[:], self.c.azimuth, self.c.elevation, self.c.distance = look_at, az, el, dist

    def __call__(self, b):
        self.n += 1
        if self.n * S.DT * self.fps < len(self.f) + 1:
            return
        self.R.update_scene(b.d, self.c)
        im = Image.fromarray(self.R.render())
        d, f = ImageDraw.Draw(im), font(22)
        x0, y0, x1, y1 = d.textbbox((16, 12), self.text, font=f)
        d.rectangle((x0 - 8, y0 - 5, x1 + 8, y1 + 5), fill=(255, 255, 255))
        d.text((16, 12), self.text, font=f, fill=(30, 30, 30))
        self.f.append(im)


def clips(a):
    sk, size = skin(a), (720, 540)
    p0, up, out = np.array([0.45, 0.0085, -0.25]), np.array([0.45, 0.0085, 0.10]), np.array([D.OFF / 1000 + 0.64, 0.0085, 0.0])
    counter = '<geom type="box" pos="0.62 0 -.32" size=".30 .35 .02" rgba=".80 .78 .74 1" contype="0" conaffinity="0"/>'
    b = S.Bot(S.ik(p0)[0], 1.0, S.load(2.0, size=0.03) + counter, S.WELD.format(x=D.HAND / 1000, on='true'), skin=sk, size=size)
    S.grab(b, 'load')
    b.grip = 0.0239
    F = Film(b, 'Lifting 2 kg and holding it straight out', (0.30, 0, -0.06), 115, -10, 1.25, size)
    b.run(0.5)
    F(b)
    S.line(b, p0, up, hook=F, T=2.6)
    b.run(0.3, F)
    S.line(b, up, out, hook=F, T=2.6)
    b.run(1.0, F)
    S.line(b, out, p0, hook=F, T=3.4)
    gif(F.f, 'lift.gif', F.fps)
    x, z = 0.68, 0.0
    h = np.array([x, 0.0085, z])
    q = S.ik(h)[0]
    b = S.Bot(q, 1.0, S.drawer_world(14.6, z, x) + '<geom type="box" pos="1.06 .0085 -.26" size=".30 .25 .18" rgba=".72 .60 .46 1" contype="0" conaffinity="0"/><geom type="box" pos="1.06 .0085 .12" size=".30 .25 .04" rgba=".72 .60 .46 1" contype="0" conaffinity="0"/>', S.PULL, skin=sk, size=size)
    b.grip = 0.0055
    F = Film(b, 'Opening a drawer that takes 14.6 N', (0.45, 0, -0.05), 125, -22, 1.55, size)
    b.run(0.4)
    F(b)
    S.line(b, h, h - [0.28, 0, 0], hook=F, T=3.0)
    b.run(0.6, F)
    S.line(b, h - [0.28, 0, 0], h, hook=F, T=3.0)
    gif(F.f, 'drawer.gif', F.fps)


def main():
    OUT.mkdir(exist_ok=True)
    a = Arm()
    views(a)
    drawing(a)
    cuts(a)
    exploded(a)
    steps(a)
    clips(a)
    print('pictures:', ', '.join(sorted(p.name for p in OUT.rglob('*') if p.is_file())))


if __name__ == '__main__':
    main()
