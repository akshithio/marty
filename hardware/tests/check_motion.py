"""Marty moving, in MuJoCo: stops, turning in place, an arm swinging fast, the lift at full speed and door sills. The masses and how they are spread come from the drawing, the arms from AhaRobot's own model, and every motor gives no more than it can. Also films it."""
import json
import math
import subprocess
import sys
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE, G = Path(__file__).parent, 9.81
sys.path.insert(0, str(HERE / 'kitchen'))
sys.path.append(str(HERE.parent))
import check_parts as C
import robot as R
from arm import rpy

URDF = HERE / 'kitchen' / 'models' / 'astra.urdf'
FILM = HERE.parent.parent / 'media' / 'hardware' / 'motion.mp4'
W0 = 45 / 60 * 2 * math.pi  # rad/s, an STS3215 turning freely at 12 V
MU = 0.6  # rubber on a kitchen floor, as in the arm comparison's balance test
SILL = 0.0127  # m, a 1/2 in sill, the most a US threshold may rise, with square edges or beveled 1 in 2 as the ADA asks
LIFTED = ('block', 'carriage', 'belt clamp', 'clamp', 'arm bolt', 'arm nut')
SHOULDER = np.array([R.SHOULDER['x'], R.FACE_Y + R.SHOULDER['out'], R.LOW + R.SHOULDER['up']]) / 1000  # the left shoulder's axis with the lift at the bottom
TRAVEL, LIFT_N = R.TRAVEL / 1000, C.MOTOR_NM / (R.PULLEY_R / 1000)  # m, and N the lift motor pulls at its speed
WHEEL_R, CASTER_R = R.WHEEL['d'] / 2000, R.CASTER['d'] / 2000
RAMP = 2 * math.pi * WHEEL_R  # m/s each second. AhaRobot's motor board setup lets each wheel speed up or slow down by 1 turn a second each second (trap_traj accel_limit and decel_limit = 1)
AVG = 0.02  # s. Wheel loads are averaged over this, so a tire hopping for a few milliseconds when a motor's push changes at once does not count as tipping
FRONT, BACK = R.WHEEL['x'] / 1000 + WHEEL_R, R.CASTER['x'] / 1000 - R.CASTER['trail'] / 1000 - CASTER_R  # m, the front of the drive wheels and the back of the casters
# each joint: servos on it, the torque each may give, and the gear between them and the joint
SERVOS = {2: (4, C.SHORT, 1), 3: (4, C.SHORT, 1), 4: (1, 0.8 * C.STALL, 1), 5: (len(R.PAIR), C.CAP * C.STALL, R.RATIO[1] / R.RATIO[0]), 6: (1, 0.8 * C.STALL, 1)}
REACH, HOME = (0, 0), (90, 0)  # the way the upper arm and the forearm point, degrees round from straight ahead toward the arm's own side: both ahead, and the upper arm out with the forearm ahead
PAINT = [('wheel', '.15 .15 .17 1'), ('brick', '.62 .30 .24 1'), ('battery', '.16 .42 .26 1'), ('rail', '.45 .58 .74 1'), ('block', '.22 .45 .75 1'), ('motor', '.80 .70 .15 1'), ('stop switch', '.85 .10 .10 1'), ('board', '.20 .45 .25 1')]
KIND = {'wood': '.83 .68 .47 1', 'screw': '.25 .25 .28 1', 'nut': '.45 .42 .25 1', 'print': '.18 .18 .20 1', 'bar': '.72 .74 .77 1'}


def heavy(parts):
    """Mass, center and inertia about that center, from each part's own solid and mass."""
    M, mc, out = 0.0, np.zeros(3), []
    for p in parts:
        V = p.shape.Volume()
        if p.kg <= 0 or V <= 0:
            continue
        c = np.array(cq.Shape.centerOfMass(p.shape).toTuple()) / 1000
        out.append((p.kg, c, np.array(cq.Shape.matrixOfInertia(p.shape)) * p.kg / V * 1e-6))
        M, mc = M + p.kg, mc + p.kg * c
    com, I = mc / M, np.zeros((3, 3))
    for m, c, i in out:
        d = c - com
        I += i + m * (d @ d * np.eye(3) - np.outer(d, d))
    return M, com, I


def inertial(M, com, I):
    return f'<inertial pos="{com[0]:.6f} {com[1]:.6f} {com[2]:.6f}" mass="{M:.5f}" fullinertia="{I[0, 0]:.7f} {I[1, 1]:.7f} {I[2, 2]:.7f} {I[0, 1]:.7f} {I[0, 2]:.7f} {I[1, 2]:.7f}"/>'


def quat(m):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, m.flatten())
    return ' '.join(f'{v:.7f}' for v in q)


def meshes(parts, name, at=np.zeros(3)):
    """The parts as one mesh for each color, for the film only, at their places less `at`."""
    groups = {}
    for p in parts:
        c = next((c for k, c in PAINT if k in p.name), KIND.get(p.kind, '.30 .33 .38 1'))
        v, f = p.shape.tessellate(0.8, 0.4)
        groups.setdefault(c, []).append((np.array([[a.x, a.y, a.z] for a in v]) / 1000 - at, np.array(f)))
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
            assets.append(f'<mesh name="{name}{k}_{j}" inertia="shell" vertex="{" ".join(f"{x:.5f}" for x in V[used].ravel())}" face="{" ".join(map(str, g.reshape(-1)))}"/>')
            geoms.append(f'<geom type="mesh" mesh="{name}{k}_{j}" rgba="{c}" contype="0" conaffinity="0" mass="0"/>')
    return ''.join(assets), ''.join(geoms)


def arm(side):
    """One arm from AhaRobot's URDF, from the part that bolts to the carriage out to the fingers, with our wrist's second servo and the hand camera."""
    r = ET.parse(URDF).getroot()
    links = {x.get('name'): x for x in r.findall('link')}
    kids = {}
    for j in r.findall('joint'):
        kids.setdefault(j.find('parent').get('link'), []).append(j)
    s = 'l' if side > 0 else 'r'
    first = next(j for j in r.findall('joint') if j.get('name') == f'joint_{s}1')
    R1 = rpy(first.find('origin').get('rpy'))
    p1 = SHOULDER * [1, side, 1] - R1 @ np.array(list(map(float, kids[f'link_{s}1'][0].find('origin').get('xyz').split())))
    paint = 'rgba=".93 .70 .30 1" contype="0" conaffinity="0" mass="0"'

    def body(link, pos, rot, joint):
        L = links[link]
        i, o = L.find('inertial/inertia'), L.find('inertial/origin')
        Ri = rpy(o.get('rpy'))
        I = Ri @ np.array([[float(i.get(a)) for a in row] for row in (('ixx', 'ixy', 'ixz'), ('ixy', 'iyy', 'iyz'), ('ixz', 'iyz', 'izz'))]) @ Ri.T
        m, c = float(L.find('inertial/mass').get('value')), np.array(list(map(float, o.get('xyz').split())))
        n = int(link[-1]) if link[-1].isdigit() else 0
        extra = {4: 0.21, 6: 0.12}.get(n, 0.0)  # what the two-servo wrist adds, and the webcam on its plate
        I, m = I + extra * 0.02**2 * np.eye(3), m + extra
        x = f'<body name="{s}{n if n else link[-2:]}" pos="{pos[0]:.6f} {pos[1]:.6f} {pos[2]:.6f}" quat="{quat(rot)}">{inertial(m, c, I)}'
        if joint is not None:
            N, each, gear = SERVOS[n]
            lim = joint.find('limit')
            x += f'<joint name="{s}{n}" axis="0 0 1" range="{lim.get("lower")} {lim.get("upper")}" damping="{N * gear**2 * C.STALL / W0:.4f}" armature="{0.002 * N * gear**2:.4f}"/>'
        for j in kids.get(link, []):
            o = j.find('origin')
            at = np.array(list(map(float, o.get('xyz').split())))
            if np.linalg.norm(at) > 0.01 and n:
                x += f'<geom type="capsule" fromto="0 0 0 {at[0]:.4f} {at[1]:.4f} {at[2]:.4f}" size="0.022" {paint}/>'
            x += body(j.find('child').get('link'), at, rpy(o.get('rpy')), j if j.get('type') == 'revolute' else None)
        if n == 6:
            x += f'<geom type="box" pos="0 0 0.1" size="0.03 0.04 0.1" {paint}/>'
            x += f'<body name="load_{s}" pos="0 0 0.195"><inertial pos="0 0 0" mass="0.001" diaginertia="1e-6 1e-6 1e-6"/><site name="hand_{s}" size="0.01"/><geom type="box" size="0.05 0.05 0.05" rgba=".2 .5 .9 1" contype="0" conaffinity="0" mass="0"/></body>'
        return x + '</body>'

    return body(f'link_{s}1', p1, R1, None)


@lru_cache(None)
def xml(sill=None, look=False):
    """sill is None, or (square or bevel, where its near edge is, which way it is met)."""
    P = R.build(0.0, arms=False)
    wheel = {k: [p for p in P if p.name == f'drive wheel {k}'] for k in 'lr'}
    lifted = {k: [p for p in P if p.name.startswith(LIFTED) and (cq.Shape.centerOfMass(p.shape).y > 0) == (k == 'l')] for k in 'lr'}
    used = {id(p) for v in list(wheel.values()) + list(lifted.values()) for p in v}
    base = [p for p in P if id(p) not in used]
    swivel = 0.30  # kg of each caster that turns with it, its fork and wheel
    M, com, I = heavy(base)
    assets, look_base = meshes(base, 'b') if look else ('', '')
    rows = [f'<body name="base"><freejoint/>{inertial(M - 2 * swivel, com, I)}{look_base}']
    for k, s in (('l', 1), ('r', -1)):
        m, c, i = heavy(wheel[k])
        at = np.array([R.WHEEL['x'] / 1000, s * R.WHEEL['mid'] / 1000, WHEEL_R])
        a, g = meshes(wheel[k], f'w{k}', at) if look else ('', '')
        assets += a
        rows.append(f'<body name="wheel_{k}" pos="{at[0]} {at[1]} {at[2]}"><joint name="wheel_{k}" axis="0 1 0" damping="0.02"/>'
                    f'<inertial pos="0 0 0" mass="{m}" diaginertia="{m * (3 * WHEEL_R**2 + 0.047**2) / 12:.6f} {m * WHEEL_R**2 / 2:.6f} {m * (3 * WHEEL_R**2 + 0.047**2) / 12:.6f}"/>'
                    f'<geom name="wheel_{k}" type="cylinder" euler="1.5708 0 0" size="{WHEEL_R} {R.WHEEL["w"] / 2000}" friction="{MU} 0.005 0.0001" rgba=".15 .15 .17 {0 if look else 1}"/>{g}'
                    f'<geom type="box" pos="0 {s * 0.025} 0" size="0.05 0.002 0.01" rgba=".85 .85 .85 1" contype="0" conaffinity="0" mass="0"/></body>')
        cx, cy, top = R.CASTER['x'] / 1000, s * R.CASTER['y'] / 1000, R.DECK['under'] / 1000
        rows.append(f'<body name="caster_{k}" pos="{cx} {cy} {top}"><joint name="swivel_{k}" axis="0 0 1" damping="0.003" frictionloss="0.02"/>'
                    f'<inertial pos="-0.02 0 -0.04" mass="{swivel - 0.15}" diaginertia="2e-4 2e-4 1e-4"/>'
                    f'<geom type="box" pos="{-R.CASTER["trail"] / 2000} 0 {(CASTER_R - top) / 2}" size="{R.CASTER["trail"] / 2000 + 0.01} 0.022 {(top - CASTER_R) / 2}" rgba=".55 .55 .58 1" contype="0" conaffinity="0" mass="0"/>'
                    f'<body name="caster_wheel_{k}" pos="{-R.CASTER["trail"] / 1000} 0 {CASTER_R - top}"><joint name="caster_wheel_{k}" axis="0 1 0" damping="0.001"/>'
                    f'<inertial pos="0 0 0" mass="0.15" diaginertia="6e-5 1.1e-4 6e-5"/>'
                    f'<geom name="caster_{k}" type="cylinder" euler="1.5708 0 0" size="{CASTER_R} {R.CASTER["w"] / 2000}" friction="{MU} 0.005 0.0001" rgba=".25 .25 .28 1"/></body></body>')
        m, c, i = heavy(lifted[k])
        a, g = meshes(lifted[k], f'c{k}') if look else ('', '')
        assets += a
        rows.append(f'<body name="carriage_{k}"><joint name="lift_{k}" type="slide" axis="0 0 1" range="0 {TRAVEL}" frictionloss="8" damping="5" armature="0.5"/>{inertial(m, c, i)}{g}{arm(s)}</body>')
    rows.append('</body>')
    floor = f'<geom name="floor" type="plane" size="20 20 0.1" material="grid" friction="{MU} 0.005 0.0001"/>'
    if sill:
        kind, at, way = sill
        L, x0 = 0.0908, (at if way > 0 else at - 0.0908)
        if kind == 'square':
            floor += f'<geom name="sill" type="box" pos="{x0 + L / 2} 0 {SILL / 2}" size="{L / 2} 1.5 {SILL / 2}" friction="{MU} 0.005 0.0001" rgba=".55 .45 .35 1"/>'
        else:
            xs = (0, 2 * SILL, L - 2 * SILL, L)
            v = ' '.join(f'{x0 + x} {y} {z}' for x, z in zip(xs, (0, SILL, SILL, 0)) for y in (-1.5, 1.5))
            assets += f'<mesh name="sill" vertex="{v}"/>'
            floor += f'<geom name="sill" type="mesh" mesh="sill" friction="{MU} 0.005 0.0001" rgba=".55 .45 .35 1"/>'
    acts = []
    for s in 'lr':
        acts.append(f'<velocity name="wheel_{s}" joint="wheel_{s}" kv="8" forcerange="-{C.WHEEL_NM} {C.WHEEL_NM}"/>')
        acts.append(f'<position name="lift_{s}" joint="lift_{s}" kp="40000" dampratio="1" forcerange="-{LIFT_N:.1f} {LIFT_N:.1f}"/>')
        for n, (N, each, gear) in SERVOS.items():
            acts.append(f'<position name="{s}{n}" joint="{s}{n}" kp="{60 * N * gear:.1f}" dampratio="1" forcerange="-{N * each * gear:.3f} {N * each * gear:.3f}"/>')
    return (f'<mujoco><compiler angle="radian"/><option timestep="0.0005" integrator="implicitfast" cone="elliptic"/>'
            f'<visual><global offwidth="1280" offheight="720" fovy="40"/><quality shadowsize="4096"/><headlight ambient=".4 .4 .4" diffuse=".45 .45 .45" specular=".1 .1 .1"/></visual>'
            f'<asset><texture type="skybox" builtin="flat" rgb1=".96 .96 .97" rgb2=".96 .96 .97" width="32" height="32"/>'
            f'<texture name="grid" type="2d" builtin="checker" rgb1=".93 .93 .94" rgb2=".84 .84 .86" width="512" height="512"/><material name="grid" texture="grid" texrepeat="40 40"/>{assets}</asset>'
            f'<worldbody><light pos="2 1.5 4" dir="-1 -.7 -2" diffuse=".35 .35 .35"/>{floor}{"".join(rows)}</worldbody><actuator>{"".join(acts)}</actuator></mujoco>')


class Sim:
    def __init__(self, sill=None, look=False):
        self.m = mujoco.MjModel.from_xml_string(xml(sill, look))
        self.d = mujoco.MjData(self.m)
        self.wheels = {n: self.m.geom(n).id for n in ('wheel_l', 'wheel_r', 'caster_l', 'caster_r')}
        self.act = {self.m.actuator(i).name: i for i in range(self.m.nu)}
        self.film = None

    def pose(self, lift, heads, load):
        """lift 0 to 1, heads as in REACH and HOME, load kg in each hand. Stands it still for a second."""
        m, d = self.m, self.d
        for s in 'lr':  # first, since mj_setConst puts the joints back to zero
            i = m.body(f'load_{s}').id
            m.body_mass[i] = max(load, 0.001)
            m.body_inertia[i] = 0.4 * max(load, 0.001) * 0.03**2
        mujoco.mj_setConst(m, d)
        mujoco.mj_resetData(m, d)
        a, b = heads
        for s, k in (('l', 1), ('r', -1)):
            q2 = math.radians(a - 79.37)  # their shoulder points the upper arm 79.37 degrees round from ahead at zero, and the elbow puts the forearm back along the shoulder's zero
            for n, v in ((2, q2), (3, math.radians(b) - q2)):
                d.qpos[m.joint(f'{s}{n}').qposadr[0]] = k * v
            d.qpos[m.joint(f'lift_{s}').qposadr[0]] = lift * TRAVEL
        mujoco.mj_forward(m, d)
        self.level()
        for i in range(m.nu):
            d.ctrl[i] = 0.0 if m.actuator(i).name.startswith('wheel') else d.qpos[m.jnt_qposadr[m.actuator_trnid[i, 0]]]
        self.watch(1.0, lambda s, t: None)
        self.standing = self.loads()

    def level(self):
        """Turn the wrist's yaw and pitch so the hand points level, on along the forearm."""
        m, d = self.m, self.d
        for s in 'lr':
            y, p = m.joint(f'{s}4').qposadr[0], m.joint(f'{s}5').qposadr[0]
            d.qpos[y], d.qpos[p] = max(((a, b) for a in np.linspace(-3.1, 3.1, 63) for b in np.linspace(-1.5, 1.5, 31)), key=lambda q: self._tip(s, y, p, q))
        mujoco.mj_forward(m, d)

    def _tip(self, s, y, p, q):
        self.d.qpos[y], self.d.qpos[p] = q
        mujoco.mj_kinematics(self.m, self.d)
        x, b = self.d.xpos, lambda n: self.m.body(n).id
        a = self.d.site_xpos[self.m.site(f'hand_{s}').id] - x[b(f'{s}6')]
        f = (x[b(f'{s}4')] - x[b(f'{s}3')]) * [1, 1, 0]
        return a @ f / np.linalg.norm(a) / np.linalg.norm(f) - abs(a[2]) / np.linalg.norm(a)

    def loads(self):
        out, f = dict.fromkeys(self.wheels, 0.0), np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            for n, g in self.wheels.items():
                if g in (c.geom1, c.geom2):
                    mujoco.mj_contactForce(self.m, self.d, i, f)
                    out[n] += f[0]
        return out

    def tilt(self):
        return math.degrees(math.acos(min(1.0, self.d.xmat[self.m.body('base').id][8])))

    def drive(self, left, right):
        self.d.ctrl[self.act['wheel_l']], self.d.ctrl[self.act['wheel_r']] = left / WHEEL_R, right / WHEEL_R

    def watch(self, t, control):
        """Run for t seconds, calling control(sim, time) each step. Gives each wheel's least load averaged over AVG, how long each was off the floor at most, and the most tilt."""
        n = int(round(AVG / self.m.opt.timestep))
        ring, k = np.zeros((n, 4)), 0
        least, off, run, most, t0 = np.full(4, 1e9), np.zeros(4), np.zeros(4), 0.0, self.d.time
        while self.d.time - t0 < t:
            control(self, self.d.time - t0)
            mujoco.mj_step(self.m, self.d)
            ring[k % n] = list(self.loads().values())
            k += 1
            if k >= n:
                least = np.minimum(least, ring.mean(0))
            run = np.where(ring[(k - 1) % n] < 1.0, run + self.m.opt.timestep, 0.0)
            off = np.maximum(off, run)
            most = max(most, self.tilt())
            if self.film:
                self.film(self)
            if most > 25:
                break
        return dict(zip(self.wheels, least)), dict(zip(self.wheels, off)), most


def ramp(v0, v1, t, rate=RAMP):
    """Speed at time t, going from v0 to v1 at rate m/s each second, or at once if rate is None."""
    return v1 if rate is None else v0 + math.copysign(min(abs(v1 - v0), rate * t), v1 - v0)


def both(a, b):
    return {k: min(a[0][k], b[0][k]) for k in a[0]}, {k: max(a[1][k], b[1][k]) for k in a[1]}, max(a[2], b[2])


def stop(sim, v, rate=RAMP):
    """Up to v m/s at the motor board's rate, a second at that speed, then a stop at `rate`."""
    a = sim.watch(abs(v) / RAMP + 1.0, lambda s, t: s.drive(*[ramp(0, v, t)] * 2))
    return both(a, sim.watch(abs(v) / (rate or 1e9) + 2.0, lambda s, t: s.drive(*[ramp(v, 0, t, rate)] * 2)))


def turn(sim, rim):
    a = sim.watch(rim / RAMP + 2.0, lambda s, t: s.drive(-ramp(0, rim, t), ramp(0, rim, t)))
    return both(a, sim.watch(rim / RAMP + 1.5, lambda s, t: s.drive(-ramp(rim, 0, t), ramp(rim, 0, t))))


def swing(sim):
    """The left arm from straight ahead to out to its side and back, as fast as its servos go, the right one held."""
    i, q0 = sim.act['l2'], sim.d.ctrl[sim.act['l2']]

    def go(s, t):
        s.drive(0, 0)
        s.d.ctrl[i] = q0 + (math.radians(90) if t < 1.5 else 0.0)

    return sim.watch(3.0, go)


def lifting(sim, worst):
    """Both lifts from the bottom to the top and back, at the 0.3 m/s and 1 m/s each second the strength check gives their firmware."""
    v, a = 0.3, 1.0
    T, t1 = TRAVEL / v + v / a, v / a

    def at(t):
        return 0.5 * a * t * t if t < t1 else 0.5 * a * t1 * t1 + v * (t - t1) if t < T - t1 else TRAVEL - 0.5 * a * max(T - t, 0) ** 2

    def go(s, t):
        s.drive(0, 0)
        x = at(min(t, T)) if t < T + 0.5 else at(max(0.0, 2 * T + 0.5 - t))
        for k in 'lr':
            i = s.act[f'lift_{k}']
            s.d.ctrl[i] = x
            worst[0] = max(worst[0], abs(s.d.actuator_force[i]))
            worst[1] = max(worst[1], abs(s.d.qpos[s.m.joint(f'lift_{k}').qposadr[0]] - x))

    return sim.watch(2 * T + 1.0, go)


SILL_AT = {1: FRONT + 0.3, -1: BACK - 0.3}  # the sill's near edge, 0.3 m ahead of the drive wheels or behind the casters


def sill(sim, v, way):
    """Drive at v toward a sill and on until the robot should be past it. Gives the watch, whether it got past, and where it ended."""
    far = 0.3 + 0.0908 + (FRONT - BACK) + 0.05
    a = sim.watch(v / RAMP + far / v + 2.0, lambda s, t: s.drive(*[ramp(0, way * v, t)] * 2))
    x = float(sim.d.qpos[0])
    past = x + BACK > SILL_AT[1] + 0.0908 if way > 0 else x + FRONT < SILL_AT[-1] - 0.0908
    return a, bool(past), x


def run():
    out = []

    def add(name, least, off, most, standing, wheels, ok=True, extra=None):
        good = most < 10 and ok and (all(least[k] > 0.1 * standing[k] for k in least) if wheels else True)
        w = min(least, key=least.get)
        out.append(dict(name=name, lightest_wheel_N=round(float(least[w]), 1), which=w, standing_N=round(float(standing[w]), 1), longest_off_floor_ms=round(1000 * max(off.values()), 1), most_tilt_deg=round(most, 2), ok=bool(good), **(extra or {})))
        print(f'{"ok  " if good else "FAIL"} {name}: lightest wheel {least[w]:.0f} N of {standing[w]:.0f} standing ({w}), longest off the floor {1000 * max(off.values()):.0f} ms, most tilt {most:.1f} deg {extra or ""}', flush=True)

    # the same pull the standing check makes, to see the two agree: wheels held, a pull ahead at 1.05 m, growing slowly
    from check_stand import lay, pushed
    h, reach = 1.2, 0.4
    sim = Sim()
    sim.pose((h - SHOULDER[2]) / TRAVEL, (0, -math.degrees(math.acos((reach - 0.298) / 0.46))), 0.0)
    m, c = lay(h, reach, 0, 0)
    want, base, f = pushed(m, c, (1, 0), 1.05), sim.m.body('base').id, 0.0
    for n in ('wheel_l', 'wheel_r'):
        q = sim.d.qpos[sim.m.joint(n).qposadr[0]]
        sim.m.jnt_range[sim.m.joint(n).id], sim.m.jnt_limited[sim.m.joint(n).id] = (q - 1e-4, q + 1e-4), 1
    t0 = sim.d.time
    while f < 400:
        f, com = 25 * (sim.d.time - t0), sim.d.xipos[base]
        sim.d.xfrc_applied[base] = (f, 0, 0, *np.cross(np.array([com[0], 0, 1.05]) - com, (f, 0, 0)))
        mujoco.mj_step(sim.m, sim.d)
        l = sim.loads()
        if min(l['caster_l'], l['caster_r']) <= 1.0:
            break
    out.append(dict(name='pull ahead at 1.05 m that lifts the casters, shoulders at 1.2 m, against the standing check', got_N=round(f, 1), standing_check_N=round(want, 1)))
    print(f'pull that lifts the casters: {f:.1f} N here, {want:.1f} N in the standing check', flush=True)

    for v in (0.5, 1.0, 1.5):
        for pose, what in (((1.0, REACH, 1.5), 'arms ahead with 1.5 kg each'), ((1.0, HOME, 0.0), 'arms home')):
            s = Sim()
            s.pose(*pose)
            add(f'stopping from {v} m/s, lift up, {what}', *stop(s, v), s.standing, True)
    s = Sim()
    s.pose(1.0, HOME, 0.0)
    add('stopping from 1.0 m/s backing up, lift up, arms home', *stop(s, -1.0), s.standing, True)
    for rim in (0.3, 0.5):
        s = Sim()
        s.pose(1.0, REACH, 1.5)
        add(f'turning in place, wheels at {rim} m/s, lift up, arms ahead with 1.5 kg each', *turn(s, rim), s.standing, True)
    s = Sim()
    s.pose(1.0, REACH, 1.5)
    add('left arm swinging 90 degrees out and back as fast as it goes, lift up, 1.5 kg in each hand', *swing(s), s.standing, True)
    s, worst = Sim(), [0.0, 0.0]
    s.pose(0.0, HOME, 4.0)
    add('the lift all the way up and back down at 0.3 m/s, 4 kg in each hand', *lifting(s, worst), s.standing, True, worst[0] < LIFT_N,
        dict(lift_N=round(worst[0], 1), lift_can_N=round(LIFT_N, 1), lag_mm=round(1000 * worst[1], 1)))
    for kind in ('bevel', 'square'):
        for way in (1, -1):
            for v in (0.2, 0.5):
                s = Sim((kind, SILL_AT[way], way))
                s.pose(1.0, HOME, 0.0)
                a, past, x = sill(s, v, way)
                add(f'a 1/2 in sill{" beveled 1 in 2" if kind == "bevel" else " with square edges"} at {v} m/s, {"drive wheels first" if way > 0 else "backing up, casters first"}, lift up, arms home',
                    *a, s.standing, False, past, dict(got_past=past, ended_at_m=round(x, 3)))

    # what the motor board's limit saves it from: the same stop with all the wheel motors give
    s = Sim()
    s.pose(1.0, REACH, 1.5)
    l, o, mt = stop(s, 1.0, None)
    w = min(l, key=l.get)
    out.append(dict(name="stopping from 1.0 m/s with all the wheel motors give, past the motor board's limit, lift up, arms ahead with 1.5 kg each",
                    lightest_wheel_N=round(float(l[w]), 1), which=w, longest_off_floor_ms=round(1000 * max(o.values()), 1), most_tilt_deg=round(mt, 2)))
    print("without the motor board's limit:", out[-1], flush=True)
    return out


def film(path=FILM):
    """A clip of the cases, for the README."""
    W, H, fps = 1280, 720, 30
    try:
        font = ImageFont.truetype('Arial Bold.ttf', 30)
    except OSError:
        font = ImageFont.load_default(30)
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(fps), '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '24', str(path)], stdin=subprocess.PIPE)
    shots = [('Stopping from 1.5 m/s, 1.5 kg in each hand', None, (1.0, REACH, 1.5), lambda s: stop(s, 1.5), 135),
             ('Turning in place, 1.5 kg in each hand', None, (1.0, REACH, 1.5), lambda s: turn(s, 0.5), 135),
             ('An arm swinging out as fast as it goes', None, (1.0, REACH, 1.5), swing, 160),
             ('The lift at full speed, 4 kg in each hand', None, (0.0, HOME, 4.0), lambda s: lifting(s, [0, 0]), 135),
             ('A 1/2 in beveled sill at 0.5 m/s', ('bevel', SILL_AT[1], 1), (1.0, HOME, 0.0), lambda s: sill(s, 0.5, 1), 90),
             ('Backing into a 1/2 in square sill at 0.5 m/s: the 3 in casters stop it', ('square', SILL_AT[-1], -1), (1.0, HOME, 0.0), lambda s: sill(s, 0.5, -1), 90)]
    for text, where, pose, do, az in shots:
        s = Sim(where, look=True)
        s.pose(*pose)
        r, cam, nxt = mujoco.Renderer(s.m, H, W), mujoco.MjvCamera(), [s.d.time]
        cam.azimuth, cam.elevation, cam.distance = az, -8, 3.1

        def frame(s, r=r, cam=cam, nxt=nxt, text=text):
            if s.d.time + 1e-9 < nxt[0]:
                return
            nxt[0] += 1 / fps
            cam.lookat[:] = s.d.qpos[0], s.d.qpos[1], 0.95
            r.update_scene(s.d, cam)
            im = Image.fromarray(r.render())
            draw = ImageDraw.Draw(im, 'RGBA')
            box = draw.textbbox((40, H - 70), text, font=font)
            draw.rectangle((box[0] - 14, box[1] - 10, box[2] + 14, box[3] + 10), fill=(255, 255, 255, 215))
            draw.text((40, H - 70), text, fill=(30, 30, 35), font=font)
            ff.stdin.write(im.tobytes())

        s.film = frame
        do(s)
        r.close()
    ff.stdin.close()
    ff.wait()


if __name__ == '__main__':
    res = run()
    (HERE / 'results' / 'motion.json').write_text(json.dumps(res, indent=1))
    graded = [r for r in res if 'ok' in r]
    print(len(graded), 'checks,', sum(not r['ok'] for r in graded), 'failed')
    film()
