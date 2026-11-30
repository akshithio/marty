"""The base driving, spinning, lifting, losing power and being pushed, with every mass, size and motor curve from the CAD and the parts' own numbers."""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cadquery as cq
import mujoco
import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

import dims as D
from mecanum import SIGN, body_speed, wheel_speeds
from model import Base

HERE = Path(__file__).parent
CACHE = HERE / 'out' / 'masses.json'
R, LX, LY = D.WHEEL['d'] / 2000, (D.WX_F - D.WX_R) / 2000, D.TRACK / 1000
X0 = (D.WX_F + D.WX_R) / 2000  # middle between the axles
G = 9.81
MU = 0.7  # rubber rollers on tile or wood, assumed. the runs repeat at 0.5 and 0.9
KT_OUT, W_FREE = D.MOTOR['stall_nm'], D.MOTOR['rpm'] * 2 * np.pi / 60
ROLL = 0.012  # rolling resistance of the wheel as a share of its load, assumed
RUBBER = 5.0e5  # N/m of one wheel on the floor, est
SOFT = f'-{RUBBER / 70.0:.0f} -45'  # the same as a spring and damper per kg on one wheel, checked by how far the base settles


def inertia(parts):
    """Weight, middle and turning weight (kg, m) of a set of parts, each part's shape at its own real weight."""
    m, c, I = 0.0, np.zeros(3), np.zeros((3, 3))
    for p in parts:
        g = GProp_GProps()
        BRepGProp.VolumeProperties_s(p.shape.wrapped, g)
        v = g.Mass()
        q = g.CentreOfMass()
        x = np.array([q.X(), q.Y(), q.Z()]) / 1000
        k = p.kg / v
        M = g.MatrixOfInertia()
        J = np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]) * k * 1e-6
        m += p.kg
        c += p.kg * x
        I += J + p.kg * ((x @ x) * np.eye(3) - np.outer(x, x))
    c /= m
    return m, c, I - m * ((c @ c) * np.eye(3) - np.outer(c, c))


def masses():
    key = str(sorted((k, str(v)) for k, v in vars(D).items() if k.isupper() or k[0].isupper())) + (HERE / 'model.py').read_text()
    if CACHE.exists():
        d = json.loads(CACHE.read_text())
        if d['key'] == hash_(key):
            return d
    b = Base(1000.0)
    out = {'key': hash_(key)}
    for g in ('frame', 'carriage', 'weight', 'load'):
        m, c, I = inertia([p for p in b.parts.values() if p.group == g])
        out[g] = dict(m=m, c=c.tolist(), I=I.tolist())
    CACHE.parent.mkdir(exist_ok=True)
    CACHE.write_text(json.dumps(out))
    return out


def hash_(s):
    import hashlib
    return hashlib.sha1(s.encode()).hexdigest()


def body(m, c, I, at=(0, 0, 0)):
    I = np.array(I)
    c = np.array(c) - at
    return f'<inertial pos="{c[0]:.6f} {c[1]:.6f} {c[2]:.6f}" mass="{m:.5f}" fullinertia="{I[0, 0]:.6f} {I[1, 1]:.6f} {I[2, 2]:.6f} {I[0, 1]:.6f} {I[0, 2]:.6f} {I[1, 2]:.6f}"/>'


class Bot:
    """reach is how far in front of the shoulders the hands are, side is how far both are to the left, kg what each hand holds."""

    def __init__(self, h=1.0, reach=0.25, side=0.0, kg=1.0, mu=MU, floor='', disc=None, arm_kg=None, shorted=True, dt=0.0005, assets='', size=(640, 480), skin=None, battery=0.0, worst=False):
        M = masses()
        visual, cskin, wskin = ('', '', '')
        if skin:
            assets, visual, cskin, wskin = assets + skin[0], skin[1], skin[2], skin[3]
        self.arm_kg = D.ARM['kg'] if arm_kg is None else arm_kg
        self.h0 = h
        # carriage and weight were drawn with the shoulders at 1 m
        wheels = ''.join(self.wheel(n, *SIGN[n], mu) for n in SIGN)
        car, wgt, fr = M['carriage'], M['weight'], M['frame']
        sh = D.SHOULDER_X / 1000
        arm = ''
        for s in (1, -1):
            y = s * D.ARM_Y / 1000
            t = side + y * (0.4 if reach > 0.15 or side else 1.0)
            arm += (f'<geom type="sphere" size=".05" pos="{sh + 0.45 * reach} {y + 0.45 * (t - y)} 0" mass="{self.arm_kg}" contype="0" conaffinity="0" rgba=".9 .6 .2 .4"/>'
                    f'<geom type="sphere" size=".04" pos="{sh + reach} {t} 0" mass="{max(kg, 1e-4)}" contype="0" conaffinity="0" rgba=".8 .2 .2 1"/>')
        wkg = wgt['m'] if disc is None else wgt['m'] + D.DISC['n'] * (disc - D.DISC['kg'])
        imb = car['m'] + 2 * (self.arm_kg + kg) - wkg
        self.xml = f'''<mujoco><compiler angle="radian"/><option timestep="{dt}" integrator="implicitfast" cone="elliptic" impratio="10"/>
        <visual><global offwidth="{size[0]}" offheight="{size[1]}" fovy="38"/><headlight ambient=".42 .42 .42" diffuse=".45 .45 .45"/><map znear="0.01"/></visual>
        <asset><texture type="skybox" builtin="flat" rgb1=".96 .96 .97" rgb2=".96 .96 .97" width="32" height="32"/><texture name="t" type="2d" builtin="checker" rgb1=".86 .85 .83" rgb2=".80 .79 .77" width="300" height="300"/><material name="t" texture="t" texrepeat="3 3" texuniform="true"/>{assets}</asset>
        <default><geom solref="0.004 1"/></default>
        <worldbody><light pos="2 2 4" dir="-1 -1 -2" diffuse=".35 .35 .35"/><geom name="floor" type="plane" size="30 30 .1" material="t" contype="2" conaffinity="1" friction="{mu} .005 .0001" solref="{SOFT}"/>{floor}
        <body name="base" pos="0 0 {R}"><freejoint name="free"/>{body(fr['m'], fr['c'], fr['I'], (0, 0, R))}{f'<body pos="-.1 .21 .21"><geom type="box" size=".14 .04 .07" mass="{battery}" contype="0" conaffinity="0" rgba="0 0 0 0"/></body>' if battery else ''}{visual}{wheels}
          <site name="hip" pos="0 0 0"/>
          <body name="car" pos="0 0 {h - R}"><joint name="lift" type="slide" axis="0 0 1" damping="4" frictionloss="{4 if worst else 12}" armature="0.02"/>
            <inertial pos="{car['c'][0]} {car['c'][1]} {car['c'][2] - 1.0}" mass="{car['m']}" fullinertia="{car['I'][0][0]} {car['I'][1][1]} {car['I'][2][2]} {car['I'][0][1]} {car['I'][0][2]} {car['I'][1][2]}"/>
            <site name="shoulder" pos="{sh} 0 0"/>{cskin}<body name="arms">{arm}</body></body>
          <body name="weight" pos="0 0 {D.weight_z(1000.0 * h) / 1000 - R}"><joint name="weight" type="slide" axis="0 0 1" damping="1" frictionloss="{1 if worst else 3}"/>
            <inertial pos="{wgt['c'][0]} {wgt['c'][1]} {wgt['c'][2] - D.weight_z(1000.0) / 1000}" mass="{wkg}" fullinertia="{wgt['I'][0][0]} {wgt['I'][1][1]} {wgt['I'][2][2]} {wgt['I'][0][1]} {wgt['I'][0][2]} {wgt['I'][1][2]}"/>{wskin}</body>
        </body></worldbody>
        <equality><joint name="belt" joint1="lift" joint2="weight" polycoef="0 -1 0 0 0" solref="0.004 1"/></equality>
        <actuator>{''.join(f'<motor name="{n}" joint="{n}" gear="1"/>' for n in SIGN)}<motor name="lift" joint="lift" gear="1"/></actuator></mujoco>'''
        self.imb, self.shorted, self.worst = imb, shorted, worst
        self.m = mujoco.MjModel.from_xml_string(self.xml)
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.b = m.body('base').id
        self.jw = [m.joint(n).dofadr[0] for n in SIGN]
        self.jl, self.ql = m.joint('lift').dofadr[0], m.joint('lift').qposadr[0]
        self.wc = np.zeros(4)
        self.ei = np.zeros(4)
        self.lift_ref, self.lift_v = 0.0, 0.0
        self.power = True
        self.log = []
        self.amps = np.zeros(4)
        self.settle()

    def wheel(self, name, sx, sy, mu):
        from mecanum import wheel
        hand = {'fl': 1, 'fr': -1, 'rl': -1, 'rr': 1}[name]
        x = D.axle_x(sx) / 1000
        return wheel(name, (x, sy * LY, 0.0), hand, R, D.WHEEL['w'] / 1000, D.WHEEL['rollers'], np.pi / 4, D.WHEEL['kg'] + 0.15, mu, 2e-5, sy)

    def settle(self):
        self.drive((0, 0, 0))
        for _ in range(int(1.0 / self.m.opt.timestep)):
            self.step()
        self.x0 = self.pose()
        self.log.clear()

    def drive(self, v):
        w = wheel_speeds(*v, R, LX, LY)
        self.want = np.array([w[n] for n in SIGN])

    def step(self):
        """One tick. The wheel loop is what the Pico runs at 1 kHz, the motor is its own torque and speed line."""
        m, d, dt = self.m, self.d, self.m.opt.timestep
        w = d.qvel[self.jw]
        if self.power:
            e = self.want - w
            self.ei = np.clip(self.ei + e * dt * 6.0, -1, 1)
            duty = np.clip(self.want / W_FREE + 0.35 * e + self.ei, -1, 1)
            tau = KT_OUT * (duty - w / W_FREE)
        else:
            duty = np.zeros(4)
            tau = KT_OUT * (0 - w / W_FREE) * 0.0  # drivers off, only drag
        self.amps = np.abs(tau) / KT_OUT * D.MOTOR['stall_a'] + D.MOTOR['idle_a']
        # gear drag and rolling resistance
        load = self.wheel_loads()
        drag = 0.25 + ROLL * load * R
        tau = tau - drag * np.tanh(w / 0.05)
        d.ctrl[:4] = tau
        # lift: a stepper follows its steps until the load beats its pull, then it slips and the driver stops it
        v, q = d.qvel[self.jl], d.qpos[self.ql]
        rp = D.R_P / 1000
        if self.power:
            self.lift_ref += self.lift_v * dt
            f = 60000 * (self.lift_ref - q) + 600 * (self.lift_v - v)
            rpm = abs(v) / rp * 60 / (2 * np.pi)
            most = np.interp(rpm, (0, 180, 600), (D.LIFTM['worst']['hold'], 2.1, 0.8)) / rp  # the pull it has at 24 V, est
            f = float(np.clip(f, -most, most))
            self.lift_f = f
        elif self.shorted:  # relay shorts the windings. Kt 0.36 N m/A per phase (3.0 N m at 4.2 A peak, two phases), 0.82 ohm
            om = v / rp
            M = D.LIFTM['worst'] if self.worst else D.LIFTM
            k = M['hold'] / (np.sqrt(2) * D.LIFTM['amps'])
            we, L = 50 * om, M['mH'] / 1000
            f = -(k**2 * M['ohm'] / (M['ohm'] ** 2 + (we * L) ** 2) * om) / rp - 0.06 / rp * np.tanh(om / 0.2)
        else:
            f = -0.06 / rp * np.tanh(v / rp / 0.2)
        d.ctrl[4] = f
        mujoco.mj_step(m, d)

    def wheel_loads(self):
        out = np.zeros(4)
        d, m = self.d, self.m
        f = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            g = c.geom2 if m.geom_type[c.geom1] == mujoco.mjtGeom.mjGEOM_PLANE or m.geom_bodyid[c.geom1] == 0 else c.geom1
            b = m.geom_bodyid[g]
            while m.body_parentid[b] != self.b and b:
                b = m.body_parentid[b]
            n = m.body(b).name
            if n in SIGN:
                mujoco.mj_contactForce(m, d, i, f)
                out[list(SIGN).index(n)] += f[0] * abs(c.frame[2])
        return out

    def pose(self):
        d = self.d
        yaw = np.arctan2(*(lambda M: (M[1, 0], M[0, 0]))(d.xmat[self.b].reshape(3, 3)))
        p = d.xpos[self.b] + d.xmat[self.b].reshape(3, 3) @ np.array([X0, 0, 0])
        return np.array([p[0], p[1], yaw])

    def tilt(self):
        return np.degrees(np.arccos(np.clip(self.d.xmat[self.b].reshape(3, 3)[2, 2], -1, 1)))

    def vel(self):
        M = self.d.xmat[self.b].reshape(3, 3)
        v = self.d.qvel[:3] + np.cross(M @ self.d.qvel[3:6], M @ np.array([X0, 0, 0]))
        return np.r_[(M.T @ v)[:2], self.d.qvel[5]]

    def run(self, T, v=None, acc=0.5, wacc=1.5, hook=None):
        """Drive toward speed v for T seconds, speeding up no faster than acc."""
        dt = self.m.opt.timestep
        cur = np.array(getattr(self, 'cur', np.zeros(3)), float)
        v = cur if v is None else np.array(v, float)
        peak = dict(load=0.0, least=1e9, amps=0.0, tilt=0.0)
        for k in range(int(T / dt)):
            lim = np.array([acc, acc, wacc]) * dt
            cur = cur + np.clip(v - cur, -lim, lim)
            self.drive(cur)
            if hook:
                hook(self, k * dt)
            self.step()
            L = self.last_loads = self.wheel_loads() if k % 2 == 0 else self.last_loads
            peak['load'], peak['least'] = max(peak['load'], L.max()), min(peak['least'], L.min())
            peak['amps'] = max(peak['amps'], self.amps.sum())
            peak['tilt'] = max(peak['tilt'], self.tilt())
        self.cur = cur
        return peak


# ------------------------------------------------------------------ the tests
def speeds(mu):
    """Does it go where it is told, forward, sideways, turning and all at once, and how far off it ends up."""
    out = []
    for name, v in (('forward 0.4 m/s', (0.4, 0, 0)), ('sideways 0.3 m/s', (0, 0.3, 0)), ('spin 0.8 rad/s', (0, 0, 0.8)), ('all three', (0.2, 0.2, 0.4)), ('forward 0.7 m/s', (0.7, 0, 0))):
        b = Bot(h=0.9, mu=mu)
        pk = b.run(1.6, v)
        p = b.pose()
        s = []
        for _ in range(1000):
            b.step()
            s.append(b.vel())
        got = np.mean(s, 0)
        pk2 = b.run(1.8, (0, 0, 0))
        out.append((name, v, got.round(3).tolist(), round(pk['amps'], 1), round(pk['tilt'], 2)))
    return 'speeds', mu, out


def spin(mu):
    """Ten full turns in place: how far the middle wanders and how wrong the wheels' own count of the turn is."""
    b = Bot(h=0.9, mu=mu)
    p0, w0, yaw, last = b.pose(), b.d.qpos[[b.m.joint(n).qposadr[0] for n in SIGN]].copy(), 0.0, b.pose()[2]
    b.cur = np.zeros(3)
    n = int(2 * np.pi * 10 / 1.2 / b.m.opt.timestep)
    b.run(1.0, (0, 0, 1.2))
    for k in range(n // 2000):
        b.run(2000 * b.m.opt.timestep, (0, 0, 1.2))
        y = b.pose()[2]
        yaw += (y - last + np.pi) % (2 * np.pi) - np.pi
        last = y
    b.run(1.5, (0, 0, 0))
    y = b.pose()[2]
    yaw += (y - last + np.pi) % (2 * np.pi) - np.pi
    dw = b.d.qpos[[b.m.joint(n).qposadr[0] for n in SIGN]] - w0
    odo = body_speed(dict(zip(SIGN, dw)), R, LX, LY)
    return 'spin', mu, dict(turned=float(np.degrees(yaw)), counted=float(np.degrees(odo[2])), wander_mm=float(1000 * np.linalg.norm(b.pose()[:2] - p0[:2])))


def square(mu):
    """A 2 m square without turning, and how far from the start it ends by its own wheel count."""
    b = Bot(h=0.9, mu=mu)
    p0 = b.pose()
    w0 = b.d.qpos[[b.m.joint(n).qposadr[0] for n in SIGN]].copy()
    for v in ((0.35, 0, 0), (0, 0.35, 0), (-0.35, 0, 0), (0, -0.35, 0)):
        b.run(2.0 / 0.35, v)
        b.run(0.9, (0, 0, 0))
    q = b.pose()
    dw = b.d.qpos[[b.m.joint(n).qposadr[0] for n in SIGN]] - w0
    odo = body_speed(dict(zip(SIGN, dw)), R, LX, LY)
    return 'square', mu, dict(end_mm=(1000 * (q - p0)[:2]).round(1).tolist(), turned_deg=float(np.degrees(q[2] - p0[2])), wheels_say_mm=(1000 * odo[:2]).round(1).tolist())


def bump(a):
    """Over a door strip, and off a tile edge, forward and sideways."""
    kind, height, v = a
    if kind == 'strip':  # a 60 mm strip with its edges beveled at 45 degrees
        L = 0.06
        pts = [(x, y, z) for x, z in ((0.55, 0), (0.55 + height / 1000, height / 1000), (0.55 + L - height / 1000, height / 1000), (0.55 + L, 0)) for y in (-3, 3)] if v[0] else [(x, y, z) for y, z in ((0.55, 0), (0.55 + height / 1000, height / 1000), (0.55 + L - height / 1000, height / 1000), (0.55 + L, 0)) for x in (-3, 3)]
        mesh = f'<mesh name="strip" vertex="{" ".join(f"{c}" for p in pts for c in p)}"/>'
        floor = f'<geom type="mesh" mesh="strip" contype="2" conaffinity="1" friction="{MU} .005 .0001" solref="{SOFT}" rgba=".5 .4 .3 1"/>'
    else:  # one wheel's path is a raised tile with a square edge
        mesh = ''
        floor = f'<geom type="box" pos="1.5 {LY} {height / 2000 - 0.02}" size="1.0 0.15 {height / 2000 + 0.02}" contype="2" conaffinity="1" friction="{MU} .005 .0001" solref="{SOFT}" rgba=".7 .6 .5 1"/>'
    b = Bot(h=1.45, reach=0.25, floor=floor, assets=mesh)
    n0 = b.wheel_loads()
    pk = b.run(1.4 / max(np.abs(v)) if kind == 'strip' else 3.2, v)
    d = b.pose() - b.x0
    return 'bump', a, dict(went_m=d[:2].round(2).tolist(), peak_load=round(pk['load']), standing=n0.round().tolist(), tilt=round(pk['tilt'], 2), amps=round(pk['amps'], 1), fell=bool(b.tilt() > 10))


def lift(a):
    """Up and down the whole way at speed, with a light and a heavy load, reading the belt."""
    kg, arm = a
    b = Bot(h=0.36, reach=0.4, kg=kg, arm_kg=arm, disc=4.54 if arm and arm > 5 else None)
    dt, v, pkf, pkb, err = b.m.opt.timestep, 0.0, 0.0, 0.0, 0.0
    belt = b.m.equality('belt').id
    for target in (1.08, 0.0):
        while abs(target - b.lift_ref) > 1e-4:
            dist = target - b.lift_ref
            vmax = min(0.25, np.sqrt(2 * 0.4 * abs(dist)))
            v += np.clip(np.sign(dist) * vmax - v, -0.5 * dt, 0.5 * dt)
            b.lift_v = v
            b.step()
            pkf = max(pkf, abs(b.lift_f)) if abs(b.lift_ref) > 2e-3 else pkf
            acc = b.d.qacc[b.jl]
            T1 = (masses()['carriage']['m'] + 2 * (b.arm_kg + kg)) * (G + acc)
            pkb = max(pkb, T1)
            err = max(err, abs(b.d.qpos[b.ql] - b.lift_ref))
            if abs(dist) < 2e-3 and abs(v) < 0.02 or err > 0.02:
                break
        if err > 0.02:
            break
        b.lift_v, v = 0.0, 0.0
        for _ in range(600):
            b.step()
    return 'lift', a, dict(motor_nm=round(pkf * D.R_P / 1000, 2), belt_n=round(pkb), off_mm=round(1000 * err, 2), tilt=round(b.tilt(), 2), imbalance_kg=round(b.imb, 2), seconds=None)


def powercut(a):
    """Power goes while the arms hold a load. How fast do they come down."""
    kg, h, shorted, arm, disc, worst = a
    b = Bot(h=h, reach=0.4, kg=kg, shorted=shorted, arm_kg=arm, disc=disc, worst=worst)
    b.power = False
    q0, vm = b.d.qpos[b.ql], 0.0
    dt = b.m.opt.timestep
    for k in range(int(4.0 / dt)):
        b.step()
        vm = max(vm, abs(b.d.qvel[b.jl]))
        if abs(b.d.qpos[b.ql] - q0) > 0.45:
            break
    return 'powercut', a, dict(moved_mm=round(1000 * (b.d.qpos[b.ql] - q0)), fastest_mm_s=round(1000 * vm), after_s=round(k * dt, 1), imbalance_kg=round(b.imb, 2))


def push(a):
    """A steady push that grows until a wheel leaves the floor and the base leans 2 degrees, or it slides."""
    name, h, reach, side, kg, vec, z, arm, mu = a
    b = Bot(h=h, reach=reach, side=side, kg=kg, arm_kg=arm, mu=mu, disc=4.54 if arm and arm > 5 else None, dt=0.001)
    F, dt = 0.0, b.m.opt.timestep
    p0 = b.pose()
    t0 = b.tilt()
    while F < 500:
        F += 12 * dt
        f = F * np.array(vec, float)
        M = b.d.xmat[b.b].reshape(3, 3)
        point = b.d.xpos[b.b] + M @ np.array([D.SHOULDER_X / 1000, 0, z - R])
        b.d.xfrc_applied[b.b, :3] = f
        b.d.xfrc_applied[b.b, 3:] = np.cross(point - b.d.xipos[b.b], f)
        b.step()
        if b.tilt() - t0 > 2.0:
            return 'push', a, f'tips at {F:.0f} N'
        if np.linalg.norm((b.pose() - p0)[:2]) > 0.05:
            return 'push', a, f'slides at {F:.0f} N'
    return 'push', a, 'stays at 500 N'


def brake(a):
    """Full speed, then a hard stop, with the arms up and loaded."""
    v, acc = a
    b = Bot(h=1.45, reach=0.45, kg=2.0)
    b.run(2.2, v)
    pk = b.run(2.0, (0, 0, 0), acc=acc, wacc=acc * 4)
    return 'brake', a, dict(tilt=round(pk['tilt'], 2), least_wheel=round(pk['least']), amps=round(pk['amps'], 1))


def slope(a):
    """Standing and driving on a tilted floor."""
    deg, way = a
    b = Bot(h=1.45, reach=0.3, kg=1.0)
    t = np.radians(deg)
    b.m.opt.gravity[:] = (np.array([-np.sin(t), 0, -np.cos(t)]) if way == 'up' else np.array([0, -np.sin(t), -np.cos(t)])) * G
    pk = b.run(3.0, (0.2, 0, 0))
    return 'slope', a, dict(went=(b.pose() - b.x0)[:2].round(2).tolist(), tilt=round(pk['tilt'], 2), amps=round(pk['amps'], 1), least=round(pk['least']))


def cases():
    J = [(speeds, m) for m in (0.5, 0.7, 0.9)] + [(spin, 0.7), (square, 0.7)]
    J += [(bump, ('strip', h, (v, 0, 0))) for h in (6, 10, 14) for v in (0.15, 0.3)] + [(bump, ('strip', h, (0, 0.3, 0))) for h in (2, 4)] + [(bump, ('tile', h, (0.3, 0, 0))) for h in (2, 4)]
    J += [(lift, (kg, arm)) for kg, arm in ((0.0, None), (1.0, None), (3.0, None), (0.0, 6.2), (2.0, 6.2))]
    # the motor at its seller's numbers, then at its worst, with little friction. The last ones are what the rules on the robot are there to stop
    J += [(powercut, (kg, 0.9 if kg == 0 else 1.4, True, arm, disc, w)) for kg, arm, disc in ((0.0, None, None), (2.0, None, None), (2.0, 6.2, 4.54)) for w in (False, True)]
    J += [(powercut, a) for a in ((3.0, 1.4, True, None, None, True), (2.0, 1.4, True, 6.2, None, True), (0.0, 0.6, True, 1e-3, None, True), (0.0, 0.9, False, None, None, False), (3.0, 1.4, False, None, None, False))]
    for arm in (D.ARM['kg'], 6.2):
        for h in (1.45, 0.9):
            for mu in (0.7, 0.9):
                J += [(push, (n, h, r, s, k, v, z, arm, mu)) for n, r, s, k, v, z in (
                    ('forward, arms out', 0.6, 0.0, 2.0, (1, 0, 0), h), ('backward, arms tucked', 0.1, 0.0, 0.0, (-1, 0, 0), h), ('sideways', 0.25, 0.0, 1.0, (0, 1, 0), h), ('other side', 0.25, 0.0, 1.0, (0, -1, 0), h),
                    ('sideways, both arms that way', 0.2, 0.45, 1.0, (0, 1, 0), h), ('door pull', 0.3, 0.0, 0.0, (1, 0, 0), 0.9))]
    J += [(brake, a) for a in (((0.7, 0, 0), 0.5), ((0.7, 0, 0), 2.0), ((-0.7, 0, 0), 2.0), ((0, 0.5, 0), 2.0))]
    J += [(slope, a) for a in ((2, 'up'), (4, 'up'), (4, 'side'))]
    return J


def judge(kind, a, r):
    """Pass, fail, or only for information (None)."""
    if kind == 'speeds':
        return all(np.abs(np.array(got) - v).max() < 0.03 * np.abs(v).max() + 0.002 and t < 0.5 for _, v, got, _, t in r)
    if kind == 'spin':
        return abs(r['turned'] / r['counted'] - 1) < 0.01 and r['wander_mm'] < 20
    if kind == 'square':
        return np.linalg.norm(r['end_mm']) < 20 and abs(r['turned_deg']) < 1
    if kind == 'bump':
        if a[0] == 'strip' and a[2][0]:
            return None if a[1] > 10 else r['went_m'][0] > 0.95 and not r['fell']
        if a[0] == 'strip':
            return None if a[1] > 2 else r['went_m'][1] > 1.0
        return r['went_m'][0] > 0.7
    if kind == 'lift':
        return r['motor_nm'] < 1.65 and r['off_mm'] < 3 and r['belt_n'] < 300
    if kind == 'powercut':
        return r['fastest_mm_s'] < 60 if a[2] and (a[0] == 2.0 and (a[3] is None or a[4]) or a[0] == 0.0 and a[3] is None) else None
    if kind == 'push':
        n = [int(w) for w in r.split() if w.isdigit()]
        return n[0] >= 110
    if kind == 'brake':
        return r['tilt'] < 1.0
    return r['tilt'] < 0.5 and r['went'][0] > 0.45


def go(j):
    return j[0](j[1])


def main():
    M = masses()
    print('weights from the CAD, kg:', {g: round(M[g]['m'], 2) for g in ('frame', 'carriage', 'weight', 'load')}, 'frame middle, m:', np.round(M['frame']['c'], 3).tolist())
    b = Bot(h=0.9)
    print(f'whole robot with 1 kg in each hand {b.wheel_loads().sum() / G:.1f} kg, on the wheels {dict(zip(SIGN, b.wheel_loads().round().tolist()))} N, rubber settles {1000 * (R - b.d.qpos[2]):.2f} mm')
    b = Bot(h=0.9, battery=8.0 - D.BATTERY['kg'])
    print(f'if the battery is 8 kg as its page also says: {dict(zip(SIGN, b.wheel_loads().round().tolist()))} N')
    bad = n = 0
    r = lift((30.0, None))[2]
    print('planted: 30 kg in each hand, more than the motor can lift:', 'caught' if not judge('lift', None, r) else 'MISSED', r)
    bad += bool(judge('lift', None, r))
    with ProcessPoolExecutor(10) as ex:
        for kind, a, r in ex.map(go, cases()):
            j = judge(kind, a, r)
            bad += j is False
            n += j is not None
            print('ok  ' if j else 'info' if j is None else 'FAIL', kind, a, r if isinstance(r, str) else json.loads(json.dumps(r, default=float)), flush=True)
    print(f'{n} judged, {bad} failed')
    return bad


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
