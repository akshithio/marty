"""A film of the simulated runs with the CAD shapes on: drive, sideways, spin, a door strip, the lift, a tilted floor and a push."""
import subprocess
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import dims as D
import look
import simulate as S
from model import Base

W, H, FPS = 1280, 720, 30
OUT = Path(__file__).parents[3] / 'media' / 'tala' / 'base' / 'base.mp4'
PARTS = (('drive', 10.4), ('strip', 7.5), ('lift', 9.0), ('tilt', 5.0), ('push', 5.0))  # seconds of each


def skin():
    b = Base(1000.0)
    g = lambda f: [p for p in b.parts.values() if f(p)]
    a1, v1 = look.mesh_assets(g(lambda p: (p.group == 'frame' or p.group.startswith('wheel')) and not p.name.startswith('chain')), 'f', 0.8)
    a2, v2 = look.mesh_assets(g(lambda p: p.group in ('carriage', 'load') and not p.name.startswith(('chain', 'lift chain'))), 'c', 0.8)
    move = lambda v, z: v.replace('<geom ', f'<geom pos="0 0 {z}" ')
    return a1 + a2, move(v1, -S.R), move(v2, -1.0)


class Film:
    def __init__(self, ff):
        self.ff, self.f = ff, ImageFont.truetype(look.FONT, 34)

    def start(self, bot, text, look_at=(0, 0, 0.8), az=140, el=-12, dist=3.0, follow=True):
        self.b, self.text, self.follow = bot, text, follow
        self.R = mujoco.Renderer(bot.m, H, W)
        self.c = mujoco.MjvCamera()
        self.c.lookat[:], self.c.azimuth, self.c.elevation, self.c.distance = look_at, az, el, dist
        self.off = np.array(look_at) - np.r_[bot.pose()[:2], 0]
        self.t = 0.0

    def hook(self, bot, _t):
        self.t += bot.m.opt.timestep
        if self.t >= 1 / FPS:
            self.t -= 1 / FPS
            self.frame()

    def frame(self):
        if self.follow:
            self.c.lookat[:2] = (np.r_[self.b.pose()[:2], 0] + self.off)[:2]
        self.R.update_scene(self.b.d, self.c)
        im = Image.fromarray(self.R.render())
        d = ImageDraw.Draw(im)
        t = self.text if isinstance(self.text, str) else self.text()
        x0, y0, x1, y1 = d.textbbox((28, 24), t, font=self.f)
        d.rectangle((x0 - 12, y0 - 8, x1 + 12, y1 + 8), fill=(255, 255, 255))
        d.text((28, 24), t, font=self.f, fill=(30, 30, 30))
        self.ff.stdin.write(im.tobytes())

    def run(self, T, v, **k):
        self.b.run(T, v, hook=self.hook, **k)

    def steps(self, T, each=None):
        for k in range(int(T / self.b.m.opt.timestep)):
            if each:
                each(k * self.b.m.opt.timestep)
            self.b.step()
            self.hook(self.b, 0)


def main():
    sk, size = skin(), (W, H)
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-crf', '21', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(OUT)], stdin=subprocess.PIPE)
    F = Film(ff)
    b = S.Bot(h=0.9, skin=sk, size=size, dt=0.001)
    F.start(b, 'Forward, sideways, spin')
    for T, v in ((2.0, (0.4, 0, 0)), (1.0, (0, 0, 0)), (1.8, (0, 0.3, 0)), (0.8, (0, 0, 0)), (4.0, (0, 0, 1.0)), (0.8, (0, 0, 0))):
        F.run(T, v)
    h = 0.013
    pts = [(x, y, z) for x, z in ((0.55, 0), (0.55 + 2 * h, h), (0.59 + 2 * h, h), (0.59 + 4 * h, 0)) for y in (-3, 3)]
    strip = f'<mesh name="strip" vertex="{" ".join(str(c) for p in pts for c in p)}"/>'
    floor = f'<geom type="mesh" mesh="strip" contype="2" conaffinity="1" friction=".7 .005 .0001" solref="{S.SOFT}" rgba=".45 .33 .2 1"/>'
    b = S.Bot(h=1.2, skin=sk, size=size, floor=floor, assets=strip)
    F.start(b, 'Over a 13 mm doorway strip at 0.15 m/s, arms up', (0, 0, 0.45), 110, -8, 2.1)
    F.run(7.5, (0.15, 0, 0))
    h0 = D.H_LO / 1000
    b = S.Bot(h=h0, reach=0.4, kg=2.0, skin=sk, size=size)
    F.start(b, lambda: f'Lift with 2 kg in each hand, shoulders at {1000 * (h0 + b.d.qpos[b.ql]):.0f} mm', (0, 0, 0.85), 145, -8, 2.9)
    v = [0.0]

    def climb(t, top=0.95):
        dist, dt = top - b.lift_ref, b.m.opt.timestep
        v[0] += np.clip(np.sign(dist) * min(S.LIFT_V, np.sqrt(0.8 * abs(dist))) - v[0], -0.5 * dt, 0.5 * dt)
        b.lift_v = v[0] if abs(dist) > 1e-4 else 0.0

    F.steps(9.0, climb)
    b = S.Bot(h=S.WORK, reach=0.6, kg=2.0, skin=sk, size=size, dt=0.001, mu=1.2)
    deg = [0.0]
    F.start(b, lambda: f'Floor tilted {deg[0]:.0f} degrees, arms 0.6 m out with 2 kg in each hand', (0.2, 0, 0.8), 90, -4, 3.0, False)

    def lean(t):
        deg[0] = min(10.0, 2.5 * t)
        a = np.radians(deg[0])
        b.m.opt.gravity[:] = np.array([np.sin(a), 0, -np.cos(a)]) * S.G
        F.c.elevation = -4

    F.steps(5.0, lean)
    b = S.Bot(h=S.WORK, reach=0.6, kg=2.0, skin=sk, size=size, dt=0.001)
    force = [0.0]
    F.start(b, lambda: f'Pushed forward at the shoulders, arms out and loaded, {force[0]:.0f} N', (0.3, 0, 0.85), 90, -6, 3.0, False)

    def shove(t):
        force[0] = min(120.0, 16 * t)
        f = np.array([force[0], 0, 0])
        M = b.d.xmat[b.b].reshape(3, 3)
        p = b.d.xpos[b.b] + M @ np.array([D.SHOULDER_X / 1000, 0, S.WORK - S.R])
        b.d.xfrc_applied[b.b, :3] = f
        b.d.xfrc_applied[b.b, 3:] = np.cross(p - b.d.xipos[b.b], f)

    F.steps(5.0, shove)
    ff.stdin.close()
    ff.wait()


if __name__ == '__main__':
    main()
