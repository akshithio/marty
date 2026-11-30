"""The pictures and the clip, drawn from the real shapes, with every joint turning where it really turns."""
import shutil
import subprocess
from pathlib import Path

import cadquery as cq
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import robot as R

HERE = Path(__file__).parent
OUT = HERE.parent / 'media' / 'hardware'
FONT = '/System/Library/Fonts/Supplemental/Arial Bold.ttf'
COLOR = dict(wood='.83 .68 .47 1', bar='.24 .26 .30 1', bought='.30 .33 .38 1', print='.42 .52 .58 1', theirs='.78 .80 .83 1', screw='.2 .2 .22 1')
SPECIAL = [('axle block', '.42 .52 .58 1'), ('arm bolt', '.2 .2 .22 1'), ('brick', '.62 .30 .24 1'), ('battery', '.16 .42 .26 1'), ('rail', '.86 .87 .90 1'), ('block', '.22 .45 .75 1'), ('belt', '.10 .10 .11 1'), ('drive wheel', '.13 .13 .15 1'), ('caster', '.13 .13 .15 1'), ('wrist gear', '.85 .25 .20 1'), ('wrist pinion', '.20 .40 .85 1'),
           ('wrist cover', '.90 .74 .22 1'), ('wrist bracket', '.90 .50 .20 1'), ('wrist servo', '.18 .18 .20 1'), ('stop switch', '.85 .10 .10 1'), ('bumper', '.10 .10 .11 1'), ('bottom switch', '.85 .10 .10 1'), ('lift motor', '.22 .23 .26 1'), ('belt clamp', '.42 .52 .58 1'), ('panel block', '.83 .68 .47 1')]
Z0 = R.LOW + R.SHOULDER['up']  # how high the shoulders are drawn


def color(p):
    if p.kind == 'screw':
        return COLOR['screw']
    for key, c in SPECIAL:
        if key in p.name:
            return c
    return COLOR[p.kind]


def soup(shape, tol):
    v, f = shape.tessellate(tol, 0.5)
    return np.array([[a.x, a.y, a.z] for a in v]) / 1000, np.array(f)


def stl(f):
    b = f.read_bytes()
    n = int(np.frombuffer(b[80:84], '<u4')[0])
    v = np.frombuffer(b[84:84 + 50 * n], np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v'].reshape(-1, 3).astype(float)
    return v, np.arange(len(v)).reshape(-1, 3)


def link(b, name):
    """Which link of the arm one of their solids is part of."""
    if b.zmin > 755 and b.ymax < 20:
        return 6 if b.zmin > 797.9 else 5
    if b.zmin < 530 and b.xmax < 145:
        return 1
    if b.xmax < 462 and b.zmax < 522 and b.zmin < 480 and b.xmin > 110:
        return 2
    if b.ymin > 40 and b.zmin > 470:
        return 3
    if b.zmax < 800 and b.zmin > 740:
        return 5
    return 6 if b.zmin > 800 else 3


def ready():
    """Meshes by body: base, then each arm's carriage and links."""
    G = {}
    add = lambda body, col, v, f: G.setdefault((body, col), []).append((v, f))
    for p in R.build(0.0, arms=False):
        moving = p.name.startswith(('block', 'carriage', 'belt clamp', 'clamp', 'arm '))
        body = f'lift {p.name.split()[-1]}' if moving else 'base'
        add(body, color(p), *soup(p.shape, 0.4))
    parts, screws = R.wrist()
    at = lambda n: 5 if n == 'gear' or n.startswith('hub') else 4
    pieces = [(link(s.BoundingBox(), i), COLOR['theirs'] if s.Volume() > 16000 or s.BoundingBox().zmin > 797.9 else '.20 .21 .24 1', *soup(R.to_robot(s, Z0), 0.8)) for i, s in R.stock_arm()]
    pieces += [(at(n), color(R.Part(f'wrist {n}', 'print', None)), *soup(R.to_robot(s, Z0), 0.15)) for n, s in parts.items()]
    pieces += [(at(n), COLOR['screw'], *soup(R.to_robot(s, Z0), 0.3)) for n, (s, _) in screws.items()]
    pieces += [(6, COLOR['print'], *soup(R.to_robot(R.hand_camera(), Z0), 0.3)), (6, '.13 .13 .15 1', *soup(R.to_robot(R.webcam(), Z0), 0.3))]
    for k, c, v, f in pieces:
        add(f'{"lift" if k == 1 else k} l', c, v, f)
        add(f'{"lift" if k == 1 else k} r', c, v * [1, -1, 1], f[:, ::-1])
    return G


def model(G, W, H, extra=''):
    assets, geoms = [], {}
    for n, ((body, col), ms) in enumerate(G.items()):
        V, F, k = [], [], 0
        for v, f in ms:
            V.append(v)
            F.append(f + k)
            k += len(v)
        V, F = np.concatenate(V), np.concatenate(F)
        for j in range(0, len(F), 150_000):
            f = F[j:j + 150_000]
            used, g = np.unique(f, return_inverse=True)
            assets.append(f'<mesh name="m{n}_{j}" inertia="shell" vertex="{" ".join(f"{x:.4f}" for x in V[used].ravel())}" face="{" ".join(map(str, g.reshape(-1)))}"/>')
            geoms.setdefault(body, []).append(f'<geom type="mesh" mesh="m{n}_{j}" rgba="{col}" contype="0" conaffinity="0" mass="0"/>')
    g = lambda b: ''.join(geoms.get(b, []))
    c = lambda y, z, x: f'{(z + R.SHOULDER["x"] - 454.75) / 1000:.5f} {(x + R.FACE_Y - 84.0) / 1000:.5f} {(y + Z0 - 80.0) / 1000:.5f}'
    body = ''
    for s in 'lr':
        m = 1 if s == 'l' else -1
        p = lambda y, z, x: ' '.join(a if i != 1 else f'{float(a) * m:.5f}' for i, a in enumerate(c(y, z, x).split()))
        joint = lambda n, axis, at: f'<joint name="{n} {s}" type="hinge" axis="{axis}" pos="{at}"/><inertial pos="0 0 0" mass="0.1" diaginertia=".01 .01 .01"/>'
        body += (f'<body name="lift {s}"><joint name="lift {s}" type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="1" diaginertia=".1 .1 .1"/>{g(f"lift {s}")}<body>{joint("shoulder", f"0 0 {m}", p(80, 454.75, 133))}{g(f"2 {s}")}'
                 f'<body>{joint("elbow", f"0 0 {m}", p(80, 509.75, 426))}{g(f"3 {s}")}<body>{joint("yaw", f"0 0 {m}", p(0, 774.75, 426))}{g(f"4 {s}")}<body>{joint("pitch", "0 1 0", p(-7, 774.75, 426))}{g(f"5 {s}")}'
                 f'<body>{joint("roll", "1 0 0", p(-7, 774.75, 426))}{g(f"6 {s}")}</body></body></body></body></body></body>')
    return mujoco.MjModel.from_xml_string(
        f'<mujoco><compiler angle="radian"/><asset><texture type="skybox" builtin="flat" rgb1=".96 .96 .97" rgb2=".96 .96 .97" width="32" height="32"/>{"".join(assets)}</asset>'
        f'<visual><global offwidth="{W}" offheight="{H}" fovy="36"/><quality shadowsize="4096"/><headlight ambient=".42 .42 .42" diffuse=".42 .42 .42" specular=".1 .1 .1"/><map znear="0.01"/></visual>'
        f'<worldbody><geom type="plane" size="8 8 .1" rgba=".86 .85 .83 1" contype="0" conaffinity="0"/><light pos="2 1.5 4" dir="-1 -.7 -2" diffuse=".35 .35 .35"/>{extra}{g("base")}{body}</worldbody></mujoco>')


REST = dict(lift=0.45, shoulder=0.0, elbow=0.0, yaw=0.0, pitch=0.0, roll=0.0)
FORWARD = dict(shoulder=-0.65, elbow=0.65 - 0.25, yaw=0.25)


def pose(m, d, left, right=None):
    for s, q in (('l', left), ('r', right or left)):
        for k, v in {**REST, **q}.items():
            d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f'{k} {s}')]] = v
    mujoco.mj_forward(m, d)


def cam(look, az, el, dist):
    c = mujoco.MjvCamera()
    c.lookat[:], c.azimuth, c.elevation, c.distance = look, az, el, dist
    return c


TOPL = (R.HIGH - R.LOW) / 1000
SHOTS = dict(front=(dict(lift=0.62, **FORWARD), None, ((0.05, 0, 0.83), 148, -10, 3.1)), back=(dict(lift=0.62, **FORWARD), None, ((-0.05, 0, 0.83), 32, -12, 3.1)), floor=(dict(lift=0.0, shoulder=-0.6, elbow=0.3, yaw=0.3, pitch=1.4), dict(lift=0.5, **FORWARD), ((0.1, 0, 0.82), 140, -10, 3.2)),
             top=(dict(lift=TOPL, **FORWARD), None, ((0.1, 0, 1.0), 150, -6, 3.2)), wrist=(dict(lift=0.5, pitch=0.35), None, ((0.31, 0.46, 0.72), 205, -14, 0.62)), drive=(dict(lift=0.5, **FORWARD), None, ((-0.1, 0, 0.22), 35, -16, 1.5)), lift=(dict(lift=0.10, **FORWARD), None, ((-0.02, 0.02, 0.33), 60, -14, 1.0)))


def stills(G):
    m = model(G, 1100, 1100)
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, 1100, 1100)
    for n, (a, b, v) in SHOTS.items():
        pose(m, d, a, b)
        r.update_scene(d, cam(*v))
        Image.fromarray(r.render()).save(OUT / f'{n}.jpg', quality=88)
    r.close()


def clip(G):
    """Both arms working at different heights, then down to the floor and up to the top."""
    W, H, fps = 1280, 720, 30
    m = model(G, W, H)
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, H, W)
    keys = [(0.0, dict(lift=0.6), dict(lift=0.6)), (1.5, dict(lift=0.62, **FORWARD), dict(lift=0.45, **FORWARD)), (3.0, dict(lift=0.25, shoulder=-0.9, elbow=0.4, yaw=0.5, pitch=0.6), dict(lift=0.75, shoulder=-0.5, elbow=-0.2, yaw=0.7, roll=0.8)),
            (4.8, dict(lift=0.0, shoulder=-0.6, elbow=0.3, yaw=0.3, pitch=1.4), dict(lift=0.75, shoulder=-0.5, elbow=-0.2, yaw=0.7, roll=-0.8)), (5.6, dict(lift=0.06, shoulder=-0.7, elbow=0.4, yaw=0.3, pitch=1.2), dict(lift=0.9, **FORWARD)),
            (8.6, dict(lift=TOPL - 0.05, **FORWARD), dict(lift=TOPL - 0.05, **FORWARD)), (9.6, dict(lift=TOPL, shoulder=-1.0, elbow=1.0, pitch=-0.3), dict(lift=TOPL, shoulder=-1.0, elbow=1.0, pitch=-0.3)), (11.6, dict(lift=0.6), dict(lift=0.6))]
    tmp = OUT / 'frames'
    tmp.mkdir(exist_ok=True)
    for k in range(int(keys[-1][0] * fps)):
        t = k / fps
        i = max(j for j, x in enumerate(keys[:-1]) if x[0] <= t)
        (t0, l0, r0), (t1, l1, r1) = keys[i], keys[i + 1]
        u = (t - t0) / (t1 - t0)
        u = u * u * (3 - 2 * u)
        mix = lambda a, b: {n: (1 - u) * {**REST, **a}[n] + u * {**REST, **b}[n] for n in REST}
        pose(m, d, mix(l0, l1), mix(r0, r1))
        r.update_scene(d, cam((0.05, 0, 0.85), 150 - 3.5 * t, -9, 3.3))
        Image.fromarray(r.render()).save(tmp / f'{k:04d}.jpg', quality=90)
    r.close()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', str(tmp / '%04d.jpg'), '-c:v', 'libx264', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(OUT / 'robot.mp4')], check=True)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', str(OUT / 'robot.mp4'), '-vf', 'fps=12,scale=640:-1:flags=lanczos,split[a][b];[a]palettegen=96[p];[b][p]paletteuse=dither=bayer:bayer_scale=4', str(OUT / 'robot.gif')], check=True)
    shutil.move(str(tmp), str(Path.home() / '.Trash' / f'aharobot_frames_{np.random.randint(1e9)}'))


STEPS = [(('middle bar', 'post', 'column bolt', 'column nut'), (0, 0, 0.85), 148, -12, 2.9), (('rail',), (0, 0, 0.85), 148, -12, 2.9), (('deck', 'axle block', 'axle bolt', 'drive wheel', 'caster'), (-0.15, 0, 0.12), 148, -24, 1.7), (('stay', 'foot', 'cheek', 'head'), (-0.15, 0, 0.6), 35, -12, 2.4),
         (('lift motor', 'motor bracket', 'bracket screw', 'pulley', 'idler', 'jack', 'bottom switch', 'switch holder', 'bumper'), (-0.02, 0.05, 0.22), 60, -16, 1.0), (('block', 'carriage', 'belt', 'clamp'), (0, 0, 0.38), 118, -14, 1.3), (('board', 'panel', 'lift board', 'computer', 'battery', 'stop', 'shelf', 'camera', 'mast'), (-0.15, 0, 0.55), 35, -14, 2.0), (('brick',), (-0.15, 0, 0.35), 35, -20, 1.8)]


def steps():
    P, shown = R.build(0.12, arms=False), []
    for n, (names, *v) in enumerate(STEPS):
        new = [p for p in P if p.name.startswith(names) and not any(p is q for q in shown)]
        G = {}
        for p in shown if n >= 3 else []:
            G.setdefault(('base', '.80 .81 .83 1'), []).append(soup(p.shape, 0.4))
        for p in new + ([q for q in shown if q.name.startswith(('middle', 'post'))] if n == 1 else []):
            G.setdefault(('base', color(p)), []).append(soup(p.shape, 0.4))
        m = model(G, 800, 800)
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        r = mujoco.Renderer(m, 800, 800)
        r.update_scene(d, cam(*v))
        Image.fromarray(r.render()).save(OUT / 'steps' / f'{n + 1:02d}.jpg', quality=86)
        r.close()
        shown += new


def exploded():
    """The wrist's printed parts, servos and screws pulled apart along the axis they go together on, for the build guide."""
    parts, scr = R.wrist()
    out = {'bracket': 0, 'gear': 42, 'cover': 105, 'pinion': 70, 'servo': 150}
    far = lambda n: next((v for k, v in out.items() if n.startswith(k)), 0)
    G, V = {}, []
    def add(col, s, dx):
        v, f = soup(R.to_robot(s.translate(cq.Vector(dx, 0, 0)), Z0), 0.08)
        G.setdefault(('base', col), []).append((v, f))
        V.append(v)
    for n, s in parts.items():
        add(color(R.Part(f'wrist {n}', 'print', None)), s, far(n))
    for n, (s, _) in scr.items():
        add(COLOR['screw'], s, {'hub': out['gear'], 'pinion': out['pinion'] + 14, 'cover': out['cover'] + 12, 'servo': out['servo'] - 20}.get(n.split()[0], -10))
    v = np.concatenate(V)
    c, size = (v.min(0) + v.max(0)) / 2, np.linalg.norm(v.max(0) - v.min(0))
    m = model(G, 1600, 1000)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, 1000, 1600)
    for name, az, el in (('wrist-exploded', 200, -18), ('wrist-exploded-back', 160, -20)):
        r.update_scene(d, cam(tuple(c), az, el, size * 1.05))
        im = Image.fromarray(r.render())
        im.crop((0, 150, 1600, 850)).save(OUT / f'{name}.jpg', quality=90)
    r.close()


if __name__ == '__main__':
    G = ready()
    stills(G)
    steps()
    exploded()
    clip(G)
