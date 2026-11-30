"""The kitchen and the robots as a MuJoCo picture. Positions come from the reach test, meshes from the makers."""
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

import kitchen as k
from arm import rpy
from chain import MODELS, vec

WOOD, WALL, TOP, STEEL, DARK, WHITE = '.78 .62 .45 1', '.93 .92 .89 1', '.90 .89 .87 1', '.72 .74 .77 1', '.16 .17 .19 1', '.95 .95 .95 1'
# stations along the counter, in the order the robot visits them, with the middle of each in y
Y = {
    'pick up off the floor': 3.35, 'dishwasher rack, pulled out': 0.95, 'drawer handle': 2.55, 'bottom of the sink': 1.75,
    'counter, front': 2.55, 'counter, middle': 2.55, 'counter, back': 2.55, 'toaster slot, toaster pulled forward': 3.35,
    'stir a pot': 0.0, 'pour into a pot': 0.0, 'back burner': 0.0, 'microwave over the stove': 0.0,
    'fridge, top shelf': 4.45, 'cabinet, bottom shelf': 3.35, 'cabinet, middle shelf': 3.35, 'cabinet, top shelf': 3.35,
}


def box(x0, x1, y0, y1, z0, z1, rgba):
    return (f'<geom type="box" contype="0" conaffinity="0" pos="{(x0 + x1) / 2} {(y0 + y1) / 2} {(z0 + z1) / 2}" '
            f'size="{(x1 - x0) / 2} {(y1 - y0) / 2} {(z1 - z0) / 2}" rgba="{rgba}"/>')


def cyl(x, y, z0, z1, r, rgba):
    return f'<geom type="cylinder" contype="0" conaffinity="0" pos="{x} {y} {(z0 + z1) / 2}" size="{r} {(z1 - z0) / 2}" rgba="{rgba}"/>'


def furniture():
    g = [f'<geom type="plane" size="8 8 .1" rgba=".80 .78 .75 1" contype="0" conaffinity="0"/>', box(0.635, 0.70, -1.2, 5.2, 0, 2.5, WALL)]
    runs = [(-0.40, 0.40), (0.55, 1.35), (1.35, 2.15), (2.15, 3.90)]  # stove, dishwasher, sink, counter
    for n, (a, b) in enumerate(runs):
        if n == 2:
            for x0, x1, z0, z1 in k.SINK:
                g.append(box(x0, x1, a, b, z0, z1, TOP if z1 > 0.8 else STEEL))
            g += [box(0.10, 0.53, a, a + 0.06, 0.70, 0.914, STEEL), box(0.10, 0.53, b - 0.06, b, 0.70, 0.914, STEEL)]
        elif n == 1:
            g += [box(0.0, 0.635, a, b, 0.874, 0.914, TOP), box(0.02, 0.635, a, b, 0.10, 0.874, '.55 .57 .60 1')]
        else:
            g += [box(0.02, 0.635, a, b, 0.10, 0.874, DARK if n == 0 else WHITE), box(0, 0.635, a, b, 0.874, 0.914, DARK if n == 0 else TOP)]
        g.append(box(0.076, 0.635, a, b, 0.0, 0.10, '.3 .3 .3 1'))
    # dishwasher door lies open with the rack pulled out
    g += [box(-0.65, 0.0, 0.62, 1.28, 0.10, 0.14, '.55 .57 .60 1')]
    g += [box(-0.60, -0.05, y, y + 0.012, 0.15, 0.17, '.6 .6 .65 1') for y in np.arange(0.66, 1.26, 0.06)]
    g += [cyl(x, 0.95, 0.17, 0.19, 0.10, '.97 .97 .95 1') for x in (-0.35,)]
    # drawer fronts and the handle
    g += [box(-0.012, 0.02, 2.17, 2.93, z, z + 0.2, '.88 .87 .84 1') for z in (0.15, 0.38, 0.62)]
    g += [box(-0.035, -0.012, 2.45, 2.65, 0.59, 0.61, DARK)]
    # stove top, pot, microwave
    g += [cyl(x, y, 0.914, 0.918, 0.10, '.35 .35 .36 1') for x in (0.18, 0.48) for y in (-0.2, 0.2)]
    g += [cyl(0.35, 0, 0.918, 1.05, 0.11, '.55 .56 .58 .55')]
    g += [box(x0, x1, -0.38, 0.38, z0, z1, '.25 .25 .27 1') for x0, x1, z0, z1 in k.OPEN_MICROWAVE]
    g += [box(0.235, 0.635, y, y + 0.02, 1.372, 1.80, '.25 .25 .27 1') for y in (-0.40, 0.38)]
    # open cabinets over the counter
    for a, b in ((2.15, 3.90), (0.55, 2.15)):
        g += [box(x0, x1, a, b, z0, z1, WOOD) for x0, x1, z0, z1 in k.SHELVES]
        g += [box(0.33, 0.635, y, y + 0.02, 1.372, 2.2, WOOD) for y in (a, b - 0.02)]
    g += [cyl(0.50, y, z, z + 0.12, 0.04, c) for y, z, c in ((2.3, 1.40, '.8 .3 .2 1'), (2.5, 1.40, '.3 .5 .8 1'), (2.4, 1.68, '.9 .8 .3 1'), (3.75, 1.96, '.4 .6 .4 1'), (3.6, 1.68, '.8 .5 .3 1'))]
    # toaster at the front of the counter, bowl and board on it
    g += [box(0.18, 0.32, 3.22, 3.48, 0.914, 1.10, '.75 .2 .2 1'), box(0.235, 0.265, 3.27, 3.43, 1.095, 1.102, DARK)]
    g += [box(0.25, 0.45, 2.40, 2.70, 0.914, 0.925, '.72 .52 .32 1')]
    # fridge, door open
    g += [box(0, 0.7, 4.0, 4.9, 0.0, 1.42, '.88 .89 .90 1'), box(0, 0.7, 4.0, 4.9, 1.80, 1.85, '.88 .89 .90 1'), box(0.62, 0.7, 4.0, 4.9, 1.42, 1.80, '.97 .97 1 1')]
    g += [box(0, 0.7, y, y + 0.03, 1.42, 1.80, '.88 .89 .90 1') for y in (4.0, 4.87)] + [box(-0.75, -0.02, 4.92, 4.97, 0.3, 1.85, '.88 .89 .90 1')]
    g += [cyl(0.25, 4.45, 1.42, 1.50, 0.04, '.95 .95 .95 1'), cyl(0.0 - 0.05, 3.35, 0, 0.06, 0.035, '.85 .3 .2 1')]
    return '\n'.join(g)


def body_parts(rail_top, plates=True, back=0.05, color='.30 .33 .38 1'):
    """Our base and rail. Front edge of the base is `back` ahead of the shoulders, the shoulders are at x=0."""
    f = back
    g = [box(f - 0.5, f, -0.25, 0.25, 0.09, 0.20, color)]
    for x in (f - 0.08, f - 0.42):
        for y in (-0.22, 0.22):
            g.append(f'<geom type="cylinder" contype="0" conaffinity="0" pos="{x} {y} 0.07" size="0.07 0.025" euler="1.5708 0 0" rgba="{DARK}"/>')
    if plates:
        g += [box(f - 0.49, f - 0.35, -0.20, 0.20, 0.20, 0.30, '.22 .22 .24 1')]
    g += [box(f - 0.33, f - 0.23, -0.16, 0.16, 0.20, 0.34, '.15 .35 .25 1')]  # battery
    g += [box(-0.165, -0.125, y - 0.02, y + 0.02, 0.20, rail_top, STEEL) for y in (-0.07, 0.07)]
    g += [box(-0.165, -0.125, -0.09, 0.09, rail_top - 0.04, rail_top, STEEL)]
    return '\n'.join(g)


# the plate the arms bolt to, and a head with two cameras
CARRIAGE = '\n'.join([box(-0.125, -0.105, -0.26, 0.26, -0.07, 0.07, '.85 .55 .15 1'), box(-0.125, -0.105, -0.10, 0.10, -0.14, 0.14, '.85 .55 .15 1'),
                      box(-0.125, -0.105, -0.02, 0.02, 0.14, 0.40, STEEL), box(-0.13, -0.07, -0.07, 0.07, 0.40, 0.46, DARK),
                      box(-0.07, -0.062, -0.045, -0.015, 0.415, 0.445, '.2 .5 .9 1'), box(-0.07, -0.062, 0.015, 0.045, 0.415, 0.445, '.2 .5 .9 1')])


def visuals(urdf, root, meshdir):
    """Every mesh of the arm with its place in its link, and the tree of joints."""
    r = ET.parse(MODELS / f'{urdf}.urdf').getroot()
    vis = []
    for l in r.findall('link'):
        for v in l.findall('visual'):
            m = v.find('geometry/mesh')
            f = MODELS / 'meshes' / meshdir / m.get('filename').split('/')[-1]
            if f.exists():
                o = v.find('origin')
                vis.append((l.get('name'), f, float((m.get('scale') or '1').split()[0]), vec(o.get('xyz')) if o is not None else np.zeros(3),
                            rpy(o.get('rpy')) if o is not None else np.eye(3)))
    kids = {}
    for j in r.findall('joint'):
        kids.setdefault(j.find('parent').get('link'), []).append(j)
    return vis, kids, root


def place(tree, q, grip):
    """Where each link is, with the first joint at the origin. `grip` opens the sliding fingers or the jaw, 0 to 1."""
    vis, kids, root = tree
    first = kids[root][0]
    out, i = {}, [0]

    def go(link, R, p):
        out[link] = (R, p)
        for j in kids.get(link, []):
            o, a, t = j.find('origin'), j.find('axis'), j.get('type')
            R2 = R @ rpy(o.get('rpy') if o is not None else None)
            p2 = p + R @ vec(o.get('xyz') if o is not None else None)
            if t in ('revolute', 'continuous', 'prismatic'):
                ax = vec(a.get('xyz'))
                if i[0] < len(q):
                    v = q[i[0]]
                    i[0] += 1
                else:
                    lo, hi = float(j.find('limit').get('lower')), float(j.find('limit').get('upper'))
                    v = -0.6 * grip if t == 'revolute' else lo + (hi - lo) * grip if lo >= 0 else lo + (hi - lo) * grip
                if t == 'prismatic':
                    p2 = p2 + R2 @ ax * v
                else:
                    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                    R2 = R2 @ (np.eye(3) + np.sin(v) * K + (1 - np.cos(v)) * (K @ K))
            go(j.find('child').get('link'), R2, p2)

    o = vec(first.find('origin').get('xyz'))
    go(root, np.eye(3), -o)
    return out


def read_stl(f):
    b = f.read_bytes()
    n = int.from_bytes(b[80:84], 'little')
    d = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return d['v'].reshape(-1, 3, 3).astype(float)


class Robot:
    def __init__(self, name, tree, mount, half_width, static, carriage, arm_color, arms=2):
        self.name, self.tree, self.M, self.w = name, tree, mount, half_width
        self.static, self.carriage, self.color, self.sides = static, carriage, arm_color, 'lr'[:arms]

    def xml(self):
        assets, bodies = [], []
        for n, (link, f, scale, xyz, R) in enumerate(self.tree[0]):
            V = read_stl(f) * scale
            V = V @ R.T + xyz
            for side in self.sides:
                W = V
                if side == 'r':
                    W = V @ np.diag([1.0, -1.0, 1.0])
                    W = W[:, ::-1]
                verts, idx = np.unique(np.round(W.reshape(-1, 3), 6), axis=0, return_inverse=True)
                F = idx.reshape(-1, 3)
                F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
                mid = f'{self.name}_{side}{n}'
                assets.append(f'<mesh name="{mid}" inertia="shell" vertex="{" ".join(f"{x:.5f}" for x in verts.ravel())}" face="{" ".join(map(str, F.ravel()))}"/>')
                tint = DARK if n % 2 and len(self.tree[0]) < 20 else self.color
                bodies.append(f'<body name="{mid}" mocap="true"><geom type="mesh" mesh="{mid}" rgba="{tint}" contype="0" conaffinity="0"/></body>')
        bodies.append(f'<body name="{self.name}_base" mocap="true">{self.static}</body>')
        bodies.append(f'<body name="{self.name}_car" mocap="true">{self.carriage}</body>')
        return '\n'.join(assets), '\n'.join(bodies)

    def pose(self, m, d, x, y, h, ql, qr, grip=0.6, lean=None):
        """Shoulders at x past the counter edge and height h, robot middle at y. `lean` is a turn and a move of the whole robot."""
        L, at0 = (np.eye(3), np.zeros(3)) if lean is None else lean

        def put(b, R, p):
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, (L @ R).ravel())
            d.mocap_pos[b], d.mocap_quat[b] = L @ p + at0, quat

        for side, q in zip(self.sides, (ql, qr)):
            at = place(self.tree, q, grip)
            for n, (link, *_r) in enumerate(self.tree[0]):
                R, p = at[link]
                R, p = self.M @ R, self.M @ p + np.array([0, self.w, 0])
                if side == 'r':
                    S = np.diag([1.0, -1.0, 1.0])
                    R, p = S @ R @ S, S @ p
                b = m.body(f'{self.name}_{side}{n}').mocapid[0]
                put(b, R, p + np.array([x, y, h]))
        for part, z in (('base', 0), ('car', h)):
            put(m.body(f'{self.name}_{part}').mocapid[0], np.eye(3), np.array([x, y, z], float))


def build(robots, scene=None, extra=''):
    parts = [r.xml() for r in robots]
    return mujoco.MjModel.from_xml_string(f'''<mujoco><compiler angle="radian"/><visual><global offwidth="1600" offheight="1000" fovy="42"/>
    <quality shadowsize="4096"/><headlight ambient=".42 .42 .42" diffuse=".45 .45 .45" specular=".1 .1 .1"/><map znear="0.02"/></visual>
    <asset><texture type="skybox" builtin="gradient" rgb1=".96 .97 .99" rgb2=".86 .89 .93" width="64" height="64"/>{''.join(a for a, _ in parts)}</asset>
    <worldbody><light pos="-2 2 4" dir=".4 -.1 -1" directional="true" diffuse=".35 .35 .35" castshadow="true"/>
    {furniture() if scene is None else scene}{extra}{''.join(b for _, b in parts)}</worldbody></mujoco>''')
