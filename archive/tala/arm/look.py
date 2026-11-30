"""Pictures of the model, drawn from the real shapes."""
import cadquery as cq
import mujoco
import numpy as np
from OCP.TopLoc import TopLoc_Location
from PIL import Image

COLOR = {'print': '.93 .55 .18 1', 'screw': '.25 .25 .28 1', 'nut': '.45 .42 .25 1', 'bought': '.62 .64 .68 1', 'cut': '.78 .80 .83 1'}
SPECIAL = [('servo', '.15 .15 .17 1'), ('pinion', '.95 .80 .25 1'), ('eye', '.85 .40 .12 1'), ('crank gear', '.85 .40 .12 1'), ('fork', '.95 .62 .28 1'), ('hub', '.95 .62 .28 1'), ('tongue', '.95 .62 .28 1'), ('yoke', '.98 .72 .42 1'), ('cradle', '.88 .46 .14 1'), ('bracket', '.80 .46 .14 1'), ('pad', '.10 .10 .11 1')]
FONT = '/System/Library/Fonts/Supplemental/Arial Bold.ttf'


def color(p):
    if p.kind in ('screw', 'nut') or 'bearing' in p.name or 'slide' in p.name:
        return COLOR[p.kind]
    for key, c in SPECIAL:
        if key in p.name:
            return c
    return COLOR[p.kind]


SEEN = {}


def soup(shape, tol=0.5, ang=0.35):
    """Corners and triangles. A shape that was only moved is cut into triangles once."""
    w = shape.wrapped
    still = cq.Shape.cast(w.Located(TopLoc_Location()))
    k = (still.hashCode(), tol, ang)
    if k not in SEEN:
        v, f = still.tessellate(tol, ang)
        SEEN[k] = np.array([[a.x, a.y, a.z] for a in v]) / 1000, np.array(f), still
    v, f, _ = SEEN[k]
    t = w.Location().Transformation()
    M = np.array([[t.Value(i, j) for j in (1, 2, 3, 4)] for i in (1, 2, 3)])
    return v @ M[:, :3].T + M[:, 3] / 1000, f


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
