"""A film of the simulated runs with the CAD shapes on: drive, sideways, spin, a door strip, the lift, power cut, and a push."""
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
OUT = Path(__file__).parent.parent / 'media' / 'base' / 'base.mp4'


def skin():
    b = Base(1000.0)
    g = lambda f: [p for p in b.parts.values() if f(p)]
    a1, v1 = look.mesh_assets(g(lambda p: p.group == 'frame' and p.name not in ('belt top run',)), 'f', 0.8)
    a2, v2 = look.mesh_assets(g(lambda p: p.group in ('carriage', 'load') and 'run' not in p.name and 'chain' not in p.name), 'c', 0.8)
    a3, v3 = look.mesh_assets(g(lambda p: p.group == 'weight' and 'run' not in p.name), 'w', 0.8)
    move = lambda v, z: v.replace('<geom ', f'<geom pos="0 0 {z}" ')
    return a1 + a2 + a3, move(v1, -S.R), move(v2, -1.0), move(v3, -D.weight_z(1000.0) / 1000)


class Film:
    def __init__(self, ff):
        self.ff, self.f = ff, ImageFont.truetype(look.FONT, 34)

    def start(self, bot, text, look_at=(0, 0, 0.85), az=140, el=-12, dist=3.1, follow=True):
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

    def frame(self, note=''):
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
    sk = skin()
    size = (W, H)
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-crf', '21', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(OUT)], stdin=subprocess.PIPE)
    F = Film(ff)
    b = S.Bot(h=0.9, skin=sk, size=size, dt=0.001)
    F.start(b, 'Forward, sideways, spin')
    F.run(2.0, (0.4, 0, 0))
    F.run(1.0, (0, 0, 0))
    F.run(1.8, (0, 0.3, 0))
    F.run(0.8, (0, 0, 0))
    F.run(4.0, (0, 0, 1.0))
    F.run(0.8, (0, 0, 0))
    h = 0.010
    pts = [(x, y, z) for x, z in ((0.55, 0), (0.55 + h, h), (0.61 - h, h), (0.61, 0)) for y in (-3, 3)]
    strip = f'<mesh name="strip" vertex="{" ".join(str(c) for p in pts for c in p)}"/>'
    floor = f'<geom type="mesh" mesh="strip" contype="2" conaffinity="1" friction=".7 .005 .0001" solref="{S.SOFT}" rgba=".45 .33 .2 1"/>'
    b = S.Bot(h=1.2, skin=sk, size=size, floor=floor, assets=strip)
    F.start(b, 'Over a 10 mm door strip at 0.15 m/s, arms up', (0, 0, 0.5), 110, -8, 2.2)
    F.run(7.5, (0.15, 0, 0))
    b = S.Bot(h=0.36, reach=0.4, kg=2.0, skin=sk, size=size)
    F.start(b, lambda: f'Lift with 2 kg in each hand, shoulders at {1000 * (0.36 + b.d.qpos[b.ql]):.0f} mm', (0, 0, 0.92), 145, -8, 3.0)
    v = [0.0]

    def climb(t, top=1.08):
        dist = top - b.lift_ref
        dt = b.m.opt.timestep
        v[0] += np.clip(np.sign(dist) * min(0.25, np.sqrt(0.8 * abs(dist))) - v[0], -0.5 * dt, 0.5 * dt)
        b.lift_v = v[0] if abs(dist) > 1e-4 else 0.0

    F.steps(5.6, climb)
    b.lift_v = 0.0
    F.text = lambda: f'Power cut with 2 kg in each hand, shoulders at {1000 * (0.36 + b.d.qpos[b.ql]):.0f} mm'
    b.power = False
    F.steps(3.0)
    b = S.Bot(h=1.45, reach=0.6, kg=2.0, skin=sk, size=size, dt=0.001)
    force = [0.0]
    F.start(b, lambda: f'Pushed forward at the shoulders, arms out, {force[0]:.0f} N', (0.3, 0, 0.9), 90, -6, 3.2, False)

    def shove(t):
        force[0] = min(150.0, 24 * t)
        f = np.array([force[0], 0, 0])
        M = b.d.xmat[b.b].reshape(3, 3)
        p = b.d.xpos[b.b] + M @ np.array([D.SHOULDER_X / 1000, 0, 1.45 - S.R])
        b.d.xfrc_applied[b.b, :3] = f
        b.d.xfrc_applied[b.b, 3:] = np.cross(p - b.d.xipos[b.b], f)

    F.steps(6.6, shove)
    ff.stdin.close()
    ff.wait()


if __name__ == '__main__':
    main()
