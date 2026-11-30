"""Pictures of the model, drawn from the real shapes."""
import mujoco
import numpy as np
from PIL import Image

COLOR = {'bar': '.74 .76 .80 1', 'plate': '.88 .56 .16 1', 'bracket': '.52 .55 .60 1', 'screw': '.25 .25 .28 1', 'nut': '.45 .42 .25 1', 'bought': '.30 .33 .38 1'}
SPECIAL = [('wheel', 'fl wheel', '.15 .15 .17 1'), ('disc', '', '.22 .22 .25 1'), ('belt', '', '.08 .08 .08 1'), ('battery', '', '.16 .42 .26 1'), ('shelf ', '', '.76 .62 .44 1'), ('rail', '', '.86 .87 .90 1'),
           ('block', '', '.22 .45 .75 1'), ('arm', '', '.93 .70 .30 1'), ('motor', '', '.80 .70 .15 1'), ('guide', '', '.95 .95 .95 1')]
FONT = '/System/Library/Fonts/Supplemental/Arial Bold.ttf'


def color(p):
    if p.kind in ('screw', 'nut', 'bracket', 'bar'):
        return COLOR[p.kind]
    for key, _, c in SPECIAL:
        if key in p.name and not ('plate' in p.name and key != 'guide'):
            return c
    return COLOR[p.kind]


def soup(shape, tol=0.5, ang=0.35):
    v, f = shape.tessellate(tol, ang)
    return np.array([[a.x, a.y, a.z] for a in v]) / 1000, np.array(f)


def mesh_assets(parts, prefix='m', tol=0.5, paint={}):
    """One mesh for each color, kept under MuJoCo's face limit. paint gives some parts their own color."""
    groups = {}
    for p in parts:
        groups.setdefault(paint.get(p.name) or color(p), []).append(soup(p.shape, tol))
    assets, geoms = [], []
    for k, (c, ms) in enumerate(groups.items()):
        V, F, n = [], [], 0
        for v, f in ms:
            V.append(v)
            F.append(f + n)
            n += len(v)
        V, F = np.concatenate(V), np.concatenate(F)
        for j in range(0, len(F), 190_000):
            f = F[j:j + 190_000]
            used, g = np.unique(f, return_inverse=True)
            name = f'{prefix}{k}_{j}'
            assets.append(f'<mesh name="{name}" inertia="shell" vertex="{" ".join(f"{x:.5f}" for x in V[used].ravel())}" face="{" ".join(map(str, g.reshape(-1)))}"/>')
            geoms.append(f'<geom type="mesh" mesh="{name}" rgba="{c}" contype="0" conaffinity="0" mass="0"/>')
    return ''.join(assets), ''.join(geoms)


def scene(parts, W, H, extra='', floor=True, paint={}):
    a, g = mesh_assets(parts, paint=paint)
    fl = '<geom type="plane" size="8 8 .1" rgba=".86 .85 .83 1" contype="0" conaffinity="0"/>' if floor else ''
    return mujoco.MjModel.from_xml_string(
        f'<mujoco><compiler angle="radian"/><asset><texture type="skybox" builtin="flat" rgb1=".96 .96 .97" rgb2=".96 .96 .97" width="32" height="32"/>{a}</asset>'
        f'<visual><global offwidth="{W}" offheight="{H}" fovy="38"/><quality shadowsize="4096"/><headlight ambient=".40 .40 .40" diffuse=".45 .45 .45" specular=".1 .1 .1"/><map znear="0.01"/></visual>'
        f'<worldbody>{fl}<light pos="2 1.5 4" dir="-1 -.7 -2" diffuse=".35 .35 .35"/>{g}{extra}</worldbody></mujoco>')


def shots(parts, views, W=900, H=900, floor=True, extra='', paint={}):
    m = scene(parts, W, H, extra, floor, paint)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    R, out = mujoco.Renderer(m, H, W), []
    for look, az, el, dist in views:
        c = mujoco.MjvCamera()
        c.lookat[:], c.azimuth, c.elevation, c.distance = look, az, el, dist
        R.update_scene(d, c)
        out.append(Image.fromarray(R.render()))
    R.close()
    return out
