"""The base driving, spinning, lifting, tilted and being pushed, with every mass, size and motor curve from the CAD and the parts' own numbers."""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

import dims as D
from mecanum import SIGN, body_speed, wheel, wheel_speeds
from model import Base

HERE = Path(__file__).parent
CACHE, LOADS = HERE / 'out' / 'masses.json', HERE / 'out' / 'loads.json'
R, LX, LY = D.WHEEL['d'] / 2000, (D.WX_F - D.WX_R) / 2000, D.TRACK / 1000
X0 = (D.WX_F + D.WX_R) / 2000  # middle between the axles
G = 9.81
MU = 0.7  # rubber rollers on tile or wood, assumed. the runs repeat at 0.5 and 0.9
KT_OUT, W_FREE = D.MOTOR['stall_nm'], D.MOTOR['rpm'] * 2 * np.pi / 60
LIFT_T, LIFT_W = D.HOIST['stall_nm'], D.HOIST['rpm'] * 2 * np.pi / 60
R_LIFT = D.SPROCKET['pd'] / 2000
JAM = 0.25  # share of the lift motor's stall torque its software allows
CAP = 0.65  # share of full voltage a stopped wheel gets at most
FEEL, LATE = 0.6, 0.04  # the wheels have met a strip when they turn slower than this share of what they were told, for this many seconds
SLOW, CREEP = 0.75, 0.15  # then the base takes the next meters at no more than this many m/s
STUCK, BACK, RUN_UP = 0.5, 1.0, 0.3  # standing still for this many seconds, it backs up for this many at CREEP and takes the next meters at full speed
LIFT_V, HEAVY_V = 0.11, 0.095  # m/s, the second with arms over 5 kg
HOLD_A = D.HOIST['rated_a'] * np.sqrt(D.HOIST['duty'])  # amps the motor can hold all day, from its rated amps for a quarter of the time
GEARS = D.HOIST['stall_nm'] / (D.HOIST['stall_a'] * 12 / (D.HOIST['rpm'] * 2 * np.pi / 60))  # its printed stall torque against what its amps and speed would give with no friction, 0.56
KE = 12 / LIFT_W  # volts the lift motor makes for each rad/s of its output
GRIP = 0.75  # share of the load the motor has to hold, the gears' own friction holding the rest. the line above says it could be 0.56
HOT = 1.75  # the motor's wires 40% more resistance when hot, and 0.1 ohm of wire and board on its 0.4 ohm
ROLL = 0.012  # rolling resistance of the wheel as a share of its load, assumed
DRAG = 0.15  # N m of gear and bearing drag at each wheel, est
RUBBER = 4.0e5  # N/m of one wheel's rubber, est
GIVE = 2.6e5  # N/m of one wheel with its rubber, its shaft and the wood around it, checked in check_strength.py
M_WHEEL = 11.0  # kg on one wheel
SOFT = f'-{GIVE / M_WHEEL:.0f} -45'  # the same as a spring and damper per kg on one wheel, checked by how far the base settles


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


def kind(p):
    """The bricks and the battery on them change with the arms, so they are a lump of their own."""
    return 'stack' if p.sku in ('brick', 'battery', 'foam', 'strap') else 'frame' if p.group == 'tail' else p.group


def masses():
    key = str(sorted((k, str(v)) for k, v in vars(D).items() if k.isupper() or k[0].isupper())) + (HERE / 'model.py').read_text() + 'by kind'
    if CACHE.exists():
        d = json.loads(CACHE.read_text())
        if d['key'] == hash_(key):
            return d
    b = Base(1000.0)
    out = {'key': hash_(key)}
    for g in ('frame', 'carriage', 'load', 'stack'):
        m, c, I = inertia([p for p in b.parts.values() if kind(p) == g])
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
    """reach is how far in front of the shoulders the hands are, side is how far both are to the left, kg what each hand holds. h is the shoulders' height."""

    def __init__(self, h=1.0, reach=0.25, side=0.0, kg=1.0, mu=MU, floor='', arm_kg=None, shorted=True, dt=0.0005, assets='', size=(640, 480), skin=None, worst=False, bricks=None):
        M = masses()
        visual, cskin = ('', '')
        if skin:
            assets, visual, cskin = assets + skin[0], skin[1], skin[2]
        self.arm_kg = D.ARM['kg'] if arm_kg is None else arm_kg
        self.h0 = h
        # the carriage was drawn with the shoulders at 1 m
        wheels = ''.join(self.wheel(n, *SIGN[n], mu) for n in SIGN)
        car, fr = M['carriage'], dict(M['frame'])
        n = bricks if bricks is not None else D.HEAVY['bricks'] if self.arm_kg > 5 else D.ARM['bricks']
        x, zt = (-D.NOSE + D.BRICK['size'][0] / 2) / 1000, (D.TOP + (n + 1) // 2 * D.BRICK['size'][2]) / 1000
        lumps = [(n * D.BRICK['kg'], (x, 0, (D.TOP / 1000 + zt) / 2)), (D.BATTERY['kg'] + 0.1, ((-D.NOSE + D.BATTERY['size'][1] / 2) / 1000, 0, zt + 0.04))]
        m0, c0, I0 = fr['m'], np.array(fr['c']), np.array(fr['I'])
        mt = m0 + sum(k for k, _ in lumps)
        ct = (m0 * c0 + sum(k * np.array(p) for k, p in lumps)) / mt
        I0 = I0 + sum(k * ((np.array(p) - ct) @ (np.array(p) - ct) * np.eye(3) - np.outer(np.array(p) - ct, np.array(p) - ct)) for k, p in lumps + [(m0, c0)])
        fr = dict(m=mt, c=ct.tolist(), I=I0.tolist())
        sh = D.SHOULDER_X / 1000
        arm = ''
        for s in (1, -1):
            y = s * D.ARM_Y / 1000
            t = side + y * (0.4 if reach > 0.15 or side else 1.0)
            arm += (f'<geom type="sphere" size=".05" pos="{sh + 0.45 * reach} {y + 0.45 * (t - y)} 0" mass="{max(self.arm_kg, 1e-4)}" contype="0" conaffinity="0" rgba=".9 .6 .2 .4"/>'
                    f'<geom type="sphere" size=".04" pos="{sh + reach} {t} 0" mass="{max(kg, 1e-4)}" contype="0" conaffinity="0" rgba=".8 .2 .2 1"/>')
        self.hang = car['m'] + 2 * (self.arm_kg + kg)
        self.xml = f'''<mujoco><compiler angle="radian"/><option timestep="{dt}" integrator="implicitfast" cone="elliptic" impratio="10"/>
        <visual><global offwidth="{size[0]}" offheight="{size[1]}" fovy="38"/><headlight ambient=".42 .42 .42" diffuse=".45 .45 .45"/><map znear="0.01"/></visual>
        <asset><texture type="skybox" builtin="flat" rgb1=".96 .96 .97" rgb2=".96 .96 .97" width="32" height="32"/><texture name="t" type="2d" builtin="checker" rgb1=".86 .85 .83" rgb2=".80 .79 .77" width="300" height="300"/><material name="t" texture="t" texrepeat="3 3" texuniform="true"/>{assets}</asset>
        <default><geom solref="0.004 1"/></default>
        <worldbody><light pos="2 2 4" dir="-1 -1 -2" diffuse=".35 .35 .35"/><geom name="floor" type="plane" size="30 30 .1" material="t" contype="2" conaffinity="1" friction="{mu} .005 .0001" solref="{SOFT}"/>{floor}
        <body name="base" pos="0 0 {R}"><freejoint name="free"/>{body(fr['m'], fr['c'], fr['I'], (0, 0, R))}{visual}{wheels}
          <site name="hip" pos="0 0 0"/>
          <body name="car" pos="0 0 {h - R}"><joint name="lift" type="slide" axis="0 0 1" damping="{1 if worst else 4}" frictionloss="{4 if worst else 12}" armature="0.02"/>
            <inertial pos="{car['c'][0]} {car['c'][1]} {car['c'][2] - 1.0}" mass="{car['m']}" fullinertia="{car['I'][0][0]} {car['I'][1][1]} {car['I'][2][2]} {car['I'][0][1]} {car['I'][0][2]} {car['I'][1][2]}"/>
            <site name="shoulder" pos="{sh} 0 0"/>{cskin}<body name="arms">{arm}</body></body>
        </body></worldbody>
        <actuator>{''.join(f'<motor name="{n}" joint="{n}" gear="1"/>' for n in SIGN)}<motor name="lift" joint="lift" gear="1"/></actuator></mujoco>'''
        self.shorted, self.worst = shorted, worst
        self.m = mujoco.MjModel.from_xml_string(self.xml)
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.b = m.body('base').id
        self.jw = [m.joint(n).dofadr[0] for n in SIGN]
        self.jl, self.ql = m.joint('lift').dofadr[0], m.joint('lift').qposadr[0]
        self.ei = np.zeros(4)
        self.lift_ref, self.lift_v, self.lift_i, self.lift_f, self.lift_duty = 0.0, 0.0, 0.0, 0.0, 0.0
        self.lift_i = (self.hang * G - 12) * R_LIFT / LIFT_T
        self.power, self.back_w = True, 0.0
        self.log = []
        self.amps = np.zeros(4)
        self.settle()

    def wheel(self, name, sx, sy, mu):
        hand = {'fl': 1, 'fr': -1, 'rl': -1, 'rr': 1}[name]
        x = D.axle_x(sx) / 1000
        return wheel(name, (x, sy * LY, 0.0), hand, R, D.WHEEL['w'] / 1000, D.WHEEL['rollers'], np.pi / 4, D.WHEEL['kg'] + 0.05, mu, 2e-5, sy)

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
            cap = CAP + np.abs(w) / W_FREE
            raw = self.want / W_FREE + 0.35 * e + self.ei
            held = (np.abs(raw) >= np.minimum(cap, 1.0)) & (np.sign(e) == np.sign(raw))  # a wheel that is already getting all it may have stops adding up
            self.ei = np.clip(self.ei + np.where(held, 0.0, e * dt * 20.0), -1, 1)  # so it holds its place, not only its speed
            duty = np.clip(np.clip(self.want / W_FREE + 0.35 * e + self.ei, -1, 1), -cap, cap)
            tau = KT_OUT * (duty - w / W_FREE)
        else:
            tau = 0.0 * w  # drivers off, only drag
        self.amps = np.abs(tau) / KT_OUT * D.MOTOR['stall_a'] + D.MOTOR['idle_a']
        # gear drag and rolling resistance
        load = self.wheel_loads()
        tau = tau - (DRAG + ROLL * load * R) * np.tanh(w / 0.05)
        d.ctrl[:4] = tau
        # lift: a brushed motor on its own torque and speed line, on a chain that can only pull
        v, q = d.qvel[self.jl], d.qpos[self.ql]
        om = v / R_LIFT
        if self.power:
            self.lift_ref += self.lift_v * dt
            e = self.lift_ref - q
            self.lift_i = float(np.clip(self.lift_i + e * dt * 60.0, -1, 1))
            duty = float(np.clip(self.lift_v / R_LIFT / LIFT_W + 25.0 * e + 0.6 * (self.lift_v - v) + self.lift_i, -1, 1))
            duty = float(np.clip(duty, om / LIFT_W - JAM, om / LIFT_W + JAM))  # never more than a quarter of stall, so a jam can't pull harder
            T = LIFT_T * (duty - om / LIFT_W)
            self.back_w = max(self.back_w, -T * om - (T / KE) ** 2 * 12 / D.HOIST['stall_a'])  # as if the gears took none of it
            self.lift_duty = duty
        elif self.shorted:  # the board joins the motor's two wires, so the motor brakes itself
            T = -LIFT_T * om / LIFT_W / (HOT if self.worst else 1.0)
        else:
            T = 0.0
        self.lift_f = max(T, 0.0) / R_LIFT
        d.ctrl[4] = self.lift_f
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
        """Drive toward speed v for T seconds, speeding up no faster than acc. It feels a strip by its wheels falling behind, as the Pico can, slows down for it, and backs up for another try if it stops dead."""
        dt = self.m.opt.timestep
        cur = np.array(getattr(self, 'cur', np.zeros(3)), float)
        v = cur if v is None else np.array(v, float)
        peak = dict(load=0.0, least=1e9, amps=0.0, tilt=0.0)
        late = still = slow = back = run_up = 0.0
        fast = np.linalg.norm(v[:2])
        for k in range(int(T / dt)):
            lim, goal = np.array([acc, acc, wacc]) * dt, v
            if fast > 0.05:
                along, told = float(body_speed(dict(zip(SIGN, self.d.qvel[self.jw])), R, LX, LY)[:2] @ v[:2]) / fast, np.linalg.norm(cur[:2])
                late = late + dt if along < FEEL * told and told > 0.08 else 0.0
                still = still + dt if along < 0.02 and back <= 0 and told > 0.08 else 0.0
                if late > LATE and run_up <= 0:
                    slow = SLOW
                if still > STUCK:
                    back, still, slow, run_up = BACK, 0.0, 0.0, RUN_UP
                slow, run_up = (max(0.0, q - max(along, 0.0) * dt) for q in (slow, run_up))
                if back > 0:
                    back, goal = back - dt, -v / fast * CREEP
                elif slow > 0 and fast > CREEP:
                    goal = v * CREEP / fast
                    if told > CREEP:
                        lim = lim * 6
            cur = cur + np.clip(goal - cur, -lim, lim)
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


def turn(b, wz, turns):
    """Turn in place and come to rest. The real turn and the wheels' own count of it, degrees."""
    q = [b.m.joint(n).qposadr[0] for n in SIGN]
    w0, yaw, last = b.d.qpos[q].copy(), 0.0, b.pose()[2]
    wrap = lambda x: (x + np.pi) % (2 * np.pi) - np.pi
    for T, v in [(1.0, wz)] * int(2 * np.pi * turns / abs(wz)) + [(1.5, 0)]:
        b.run(T, (0, 0, v))
        yaw, last = yaw + wrap(b.pose()[2] - last), b.pose()[2]
    return np.degrees(yaw), np.degrees(body_speed(dict(zip(SIGN, b.d.qpos[q] - w0)), R, LX, LY)[2])


def spin(mu):
    """Three turns left to measure the turning scale once, as on the real robot, then ten turns right at another speed, how wrong the scaled count is and how far the middle wanders."""
    b = Bot(h=0.9, mu=mu)
    b.cur = np.zeros(3)
    a, c = turn(b, 0.8, 3)
    p0 = b.pose()
    a2, c2 = turn(b, -1.2, 10)
    return 'spin', mu, dict(scale=float(a / c), turned=float(a2), counted=float(c2 * a / c), wander_mm=float(1000 * np.linalg.norm(b.pose()[:2] - p0[:2])))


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


def place(a):
    """How far off its usual place the strip is. A roller's pitch is 30 mm, and which roller meets the strip changes what happens."""
    return a[7] if len(a) > 7 else 0.0


def over(a):
    """How far the middle of the base has to go for the last wheel to be past the strip, or well onto the tile."""
    kind, height, v, bevel, *_ = a
    return 0.55 + place(a) + (2 * height / 1000 / bevel + 0.04 if bevel else 0.0) + (LX if v[0] else LY) + 0.01 if kind == 'strip' else 0.7


def bump(a):
    """Over a door strip, and onto a tile with a square edge under one side. slope is the bevel, rise over run."""
    kind, height, v, bevel, reach, kg, arm = a[:7]
    z, run, x0 = height / 1000, height / 1000 / bevel if bevel else 0.0, 0.55 + place(a)
    if kind == 'strip':
        L, sign = 2 * run + 0.04, -1 if min(v) < 0 else 1
        edge = [(x0, 0), (x0 + run, z), (x0 + L - run, z), (x0 + L, 0)]
        pts = [(sign * q, o, zz) for q, zz in edge for o in (-3, 3)] if v[0] else [(o, sign * q, zz) for q, zz in edge for o in (-3, 3)]
        mesh = f'<mesh name="strip" vertex="{" ".join(f"{c}" for p in pts for c in p)}"/>'
        floor = f'<geom type="mesh" mesh="strip" contype="2" conaffinity="1" friction="{MU} .005 .0001" solref="{SOFT}" rgba=".5 .4 .3 1"/>'
    else:
        mesh = ''
        floor = f'<geom type="box" pos="{x0 + 0.95} {LY} {z / 2 - 0.02}" size="1.0 0.15 {z / 2 + 0.02}" contype="2" conaffinity="1" friction="{MU} .005 .0001" solref="{SOFT}" rgba=".7 .6 .5 1"/>'
    b = Bot(h=1.45, reach=reach, kg=kg, floor=floor, assets=mesh, arm_kg=arm)
    n0 = b.wheel_loads()
    pk = b.run(16.0 if kind == 'strip' else 7.0, v)
    d = b.pose() - b.x0
    return 'bump', a, dict(went_m=d[:2].round(2).tolist(), peak_load=round(pk['load']), standing=n0.round().tolist(), tilt=round(pk['tilt'], 2), amps=round(pk['amps'], 1), fell=bool(b.tilt() > 10))


def lift(a):
    """Up and down the whole way at speed, with a light and a heavy load."""
    kg, arm = a
    b = Bot(h=D.H_LO / 1000, reach=0.4, kg=kg, arm_kg=arm)
    top = HEAVY_V if b.arm_kg > 5 else LIFT_V
    dt, v, pk, err, amps = b.m.opt.timestep, 0.0, 0.0, 0.0, 0.0
    up = (D.H_HI - D.H_LO) / 1000
    worst = 0.0
    for target in (up, 0.0):
        while abs(target - b.lift_ref) > 1e-4:
            dist = target - b.lift_ref
            vmax = min(top, np.sqrt(2 * 0.4 * abs(dist)))
            v += np.clip(np.sign(dist) * vmax - v, -0.5 * dt, 0.5 * dt)
            b.lift_v = v
            b.step()
            pk = max(pk, b.lift_f)
            amps = max(amps, b.lift_f * R_LIFT / LIFT_T * D.HOIST['stall_a'] + D.HOIST['idle_a'])
            err = max(err, abs(b.d.qpos[b.ql] - b.lift_ref))
            worst = max(worst, abs(b.lift_duty))
            if abs(dist) < 2e-3 and abs(v) < 0.02 or err > 0.05:
                break
        if err > 0.05:
            break
        b.lift_v, v = 0.0, 0.0
        for _ in range(1000):
            b.step()
    hold = b.hang * G * R_LIFT
    return 'lift', a, dict(motor_nm=round(pk * R_LIFT, 2), chain_n=round(pk), off_mm=round(1000 * err, 1), duty=round(worst, 2), amps=round(amps, 1), tilt=round(b.tilt(), 2), hangs_kg=round(b.hang, 2), hold_a=round(hold / LIFT_T * D.HOIST['stall_a'], 2), back_w=round(b.back_w, 1))


def powercut(a):
    """Power goes while the arms hold a load, the lift motor's wires joined or open. How fast do they come down."""
    kg, h, shorted, arm, worst = a
    b = Bot(h=h, reach=0.4, kg=kg, shorted=shorted, arm_kg=arm, worst=worst)
    b.power = False
    q0, vm = b.d.qpos[b.ql], 0.0
    dt = b.m.opt.timestep
    for k in range(int(4.0 / dt)):
        b.step()
        vm = max(vm, abs(b.d.qvel[b.jl]))
        if abs(b.d.qpos[b.ql] - q0) > 0.45:
            break
    return 'powercut', a, dict(moved_mm=round(1000 * (b.d.qpos[b.ql] - q0)), fastest_mm_s=round(1000 * vm), after_s=round(k * dt, 1), hangs_kg=round(b.hang, 2))


def push(a):
    """A steady push that grows until a wheel leaves the floor and the base leans 2 degrees, or it slides. z is where it is pushed."""
    name, h, reach, side, kg, vec, z, arm, mu, need = a
    b = Bot(h=h, reach=reach, side=side, kg=kg, arm_kg=arm, mu=mu, dt=0.001)
    F, dt = 0.0, b.m.opt.timestep
    p0 = b.pose()
    t0 = b.tilt()
    weight = b.wheel_loads().sum()
    while F < 400:
        F += 12 * dt
        f = F * np.array(vec, float)
        M = b.d.xmat[b.b].reshape(3, 3)
        point = b.d.xpos[b.b] + M @ np.array([D.SHOULDER_X / 1000, 0, z - R])
        b.d.xfrc_applied[b.b, :3] = f
        b.d.xfrc_applied[b.b, 3:] = np.cross(point - b.d.xipos[b.b], f)
        b.step()
        if b.tilt() - t0 > 2.0:
            return 'push', a, dict(what='tips', n=round(F), share=round(F / weight, 3))
        if np.linalg.norm((b.pose() - p0)[:2]) > 0.05:
            return 'push', a, dict(what='slides', n=round(F), share=round(F / weight, 3))
    return 'push', a, dict(what='stays', n=400, share=round(400 / weight, 3))


def tilted(a):
    """Standing still on a floor tilted the given way, arms where they are worst for it."""
    deg, az, h, reach, side, kg, arm = a
    b = Bot(h=h, reach=reach, side=side, kg=kg, mu=1.2, dt=0.001, arm_kg=arm)
    t, z = np.radians(deg), np.radians(az)
    for k in range(600):
        f = min(1.0, k / 500)
        b.m.opt.gravity[:] = np.array([np.sin(t * f) * np.cos(z), np.sin(t * f) * np.sin(z), -np.cos(t * f)]) * G
        b.step()
    for _ in range(1500):
        b.step()
        if b.tilt() > 8:
            break
    return 'tilted', a, dict(lean=round(b.tilt(), 1), least_wheel=round(b.wheel_loads().min()))


def nudge(a):
    """Leaning on it with 50 N at 1 m for two seconds while it stands still with its wheels holding."""
    (fx, fy), arm = a
    b = Bot(h=1.2, reach=0.25, kg=0.5, arm_kg=arm, dt=0.001)
    p0, far = b.pose(), 0.0
    for k in range(2000):
        M = b.d.xmat[b.b].reshape(3, 3)
        point = b.d.xpos[b.b] + M @ np.array([D.COL_X1 / 1000, 0, 1.0 - R])
        f = np.array([fx, fy, 0.0]) * min(1.0, k / 300)
        b.d.xfrc_applied[b.b, :3] = f
        b.d.xfrc_applied[b.b, 3:] = np.cross(point - b.d.xipos[b.b], f)
        b.step()
        far = max(far, np.linalg.norm((b.pose() - p0)[:2]))
    return 'nudge', a, dict(moved_mm=round(1000 * far, 1))


def stop(a):
    """The stop switch pressed on the steepest level floor the ADA allows, 1 in 48. The wheels are only held by their own drag."""
    way, arm = a
    b = Bot(h=1.2, reach=0.25, kg=0.5, arm_kg=arm, dt=0.001)
    t = np.arctan(1 / 48)
    b.m.opt.gravity[:] = (np.array([-np.sin(t), 0, -np.cos(t)]) if way == 'up' else np.array([0, -np.sin(t), -np.cos(t)])) * G
    p0 = b.pose()
    b.power = False
    for _ in range(3000):
        b.step()
    return 'stop', a, dict(rolled_mm=round(1000 * float(np.linalg.norm((b.pose() - p0)[:2])), 1))


def brake(a):
    """Full speed, then a hard stop, with the arms up, out and loaded."""
    v, acc, h = a
    b = Bot(h=h, reach=0.45, kg=2.0)
    b.run(2.2, v)
    pk = b.run(2.0, (0, 0, 0), acc=acc, wacc=acc * 4)
    return 'brake', a, dict(tilt=round(pk['tilt'], 2), least_wheel=round(pk['least']), amps=round(pk['amps'], 1))


def slope(a):
    """Driving up, or across, a ramp. 2.9 degrees is the steepest floor and 4.8 the steepest ramp the ADA allows."""
    deg, way = a
    b = Bot(h=1.45, reach=0.3, kg=1.0)
    t = np.radians(deg)
    b.m.opt.gravity[:] = (np.array([-np.sin(t), 0, -np.cos(t)]) if way == 'up' else np.array([0, -np.sin(t), -np.cos(t)])) * G
    pk = b.run(3.0, (0.2, 0, 0))
    return 'slope', a, dict(went=(b.pose() - b.x0)[:2].round(2).tolist(), tilt=round(pk['tilt'], 2), amps=round(pk['amps'], 1), least=round(pk['least']))


TOP, WORK = D.H_HI / 1000, 1.45
DOOR, FRIDGE = 57.5, 35.0  # N, the hardest spring-closed door and the hardest fridge of 31 measured in homes (Jain and others, BioRob 2010)
SHARE = 0.13  # of the weight, sideways at up to 1.5 m, IEC 62368-1


def cases():
    J = [(speeds, m) for m in (0.5, 0.7, 0.9)] + [(spin, 0.7), (square, 0.7)]
    # the biggest doorway strips the ADA allows, then a steep strip, a square edge, and the same with the arms out and loaded
    A, B = None, D.HEAVY['kg']
    J += [(bump, ('strip', h, (v, 0, 0), 0.5, 0.25, 1.0, arm)) for arm in (A, B) for h in (13, 19) for v in (0.15, 0.3)] + [(bump, ('strip', h, (v, 0, 0), 1.0, 0.25, 1.0, A)) for h in (10, 13) for v in (0.15, 0.3)]
    J += [(bump, ('strip', 13, (v, 0, 0), 0.5, 0.6, 2.0, arm)) for arm in (A, B) for v in (0.15, 0.3)] + [(bump, ('strip', 13, (-0.3, 0, 0), 0.5, 0.25, 1.0, arm)) for arm in (A, B)]
    J += [(bump, ('strip', h, (0, v, 0), 0.5, 0.25, 1.0, A)) for h, v in ((6, 0.15), (6, 0.3), (13, 0.15))] + [(bump, ('tile', h, (0.3, 0, 0), 0, 0.25, 1.0, A)) for h in (2, 4, 6)]
    J += [(nudge, (f, arm)) for f in ((50, 0), (-50, 0), (0, 50)) for arm in (A, B)] + [(stop, (d, arm)) for d in ('up', 'side') for arm in (A, B)]
    J += [(lift, (kg, arm)) for kg, arm in ((0.0, A), (1.0, A), (2.0, A), (3.0, A), (0.0, B), (1.0, B), (2.0, B))]
    # for information only: the motor at its printed numbers, then hot, with little friction and long wires, then with its wires open and no friction in its gears
    J += [(powercut, (kg, 1.4, True, arm, w)) for kg, arm in ((0.0, A), (2.0, A), (3.0, A), (2.0, B)) for w in (False, True)] + [(powercut, (2.0, 1.4, False, arm, False)) for arm in (A, B)]
    for arm in (D.ARM['kg'], B):
        for n, h, r, s, k, v, z, need in (
                ('opening a stiff door, 1.05 m', 1.2, 0.4, 0.0, 0.0, (1, 0, 0), 1.05, 1.3 * DOOR), ('pushing a stiff door, 1.05 m', 1.2, 0.4, 0.0, 0.0, (-1, 0, 0), 1.05, 1.3 * DOOR),
                ('opening a fridge, 1.4 m', WORK, 0.4, 0.0, 0.0, (1, 0, 0), 1.4, 1.3 * FRIDGE),
                ('shoved forward at 1.5 m, arms folded', TOP, 0.1, 0.0, 0.0, (1, 0, 0), 1.5, SHARE), ('shoved back', TOP, 0.1, 0.0, 0.0, (-1, 0, 0), 1.5, SHARE), ('shoved left', TOP, 0.1, 0.0, 0.0, (0, 1, 0), 1.5, SHARE), ('shoved right', TOP, 0.1, 0.0, 0.0, (0, -1, 0), 1.5, SHARE),
                ('shoved forward, arms 0.6 m out with 2 kg each', WORK, 0.6, 0.0, 2.0, (1, 0, 0), WORK, None), ('shoved left, both arms 0.45 m left with 1 kg each', WORK, 0.2, 0.45, 1.0, (0, 1, 0), WORK, None)):
            J += [(push, (n, h, r, s, k, v, z, arm, 0.7, need))]
        J += [(tilted, (10, az, TOP, 0.1, 0.0, 0.0, arm)) for az in range(0, 360, 45)]
        J += [(tilted, (10, az, h, 0.6, 0.0, 2.0, arm)) for h in (WORK, TOP) for az in (0, 45, -45)] + [(tilted, (10, 90, WORK, 0.2, 0.45, 1.0, arm))]
    J += [(brake, a) for a in (((0.7, 0, 0), 1.0, WORK), ((-0.7, 0, 0), 1.0, WORK), ((0, 0.5, 0), 1.0, WORK), ((0.7, 0, 0), 2.0, 1.0))]
    J += [(slope, a) for a in ((2.9, 'up'), (4.8, 'up'), (2.9, 'side'))]
    return J


def must(a):
    """Strips it has to cross: every ADA strip forward, back and, up to 6 mm, sideways, a square 6 mm edge, and a 10 mm steep strip taken slowly. With the heavier arms the 19 mm ones slowly, and no strips with their arms out. The rest is for information."""
    _, high, v, bevel, reach, *_ = a
    slow, light = abs(v[0]) < 0.2, a[6] is None
    return bevel == 0.5 and high <= (19 if v[0] else 6) and (reach < 0.5 or slow and light) and (light or slow or high <= 13) or not bevel or high <= 10 and slow


def judge(kind, a, r):
    """Pass, fail, or only for information (None)."""
    if kind == 'speeds':
        return all(np.abs(np.array(got) - v).max() < 0.03 * np.abs(v).max() + 0.002 and t < 0.5 for _, v, got, _, t in r)
    if kind == 'spin':
        return abs(r['turned'] / r['counted'] - 1) < 0.01 and r['wander_mm'] < 20
    if kind == 'square':
        return np.linalg.norm(r['end_mm']) < 20 and abs(r['turned_deg']) < 1
    if kind == 'bump':
        went = abs(r['went_m'][0 if a[2][0] else 1]) > over(a) and not r['fell']
        return bool(went) if must(a) else True if went else None
    if kind == 'nudge':
        return r['moved_mm'] < 5
    if kind == 'stop':
        return r['rolled_mm'] < 10  # it creeps 2 mm/s here, because the drag is drawn as a steep slope through zero speed. free to roll it would be 0.5 m away
    if kind == 'lift':
        return r['duty'] < 0.97 and r['off_mm'] < 20 and r['chain_n'] < D.LINK['work'] / 3 and r['hold_a'] * GRIP < HOLD_A
    if kind == 'powercut':
        return None
    if kind == 'push':
        need = a[-1]
        return None if need is None else r['share'] >= need if need < 1 else r['n'] >= need
    if kind == 'tilted':
        return r['lean'] < 4
    if kind == 'brake':
        return r['tilt'] < 1.5
    return r['tilt'] < 0.5 and r['went'][0] > 0.45


def go(j):
    return j[0](j[1])


def main():
    M = masses()
    print('weights from the CAD, kg:', {g: round(M[g]['m'], 2) for g in ('frame', 'carriage', 'load')}, 'frame middle, m:', np.round(M['frame']['c'], 3).tolist())
    b = Bot(h=0.9)
    print(f'whole robot with 1 kg in each hand {b.wheel_loads().sum() / G:.1f} kg, on the wheels {dict(zip(SIGN, b.wheel_loads().round().tolist()))} N, rubber settles {1000 * (R - b.d.qpos[2]):.2f} mm')
    for name, arm in (('two Maker Arms', None), ('two 6.7 kg arms', D.HEAVY['kg'])):
        q = Bot(h=0.9, kg=0.0, arm_kg=arm)
        print(f'weight with {name}, {q.arm_kg} kg each, and {D.HEAVY["bricks"] if q.arm_kg > 5 else D.ARM["bricks"]} bricks, hands empty: {q.wheel_loads().sum() / G:.1f} kg, without the arms {q.wheel_loads().sum() / G - 2 * q.arm_kg:.1f} kg')
    print(f'taken as given: floor grip {MU}, {RUBBER / 1000:.0f} N/mm of rubber at a wheel, {DRAG} N m of drag at a wheel, rolling takes {100 * ROLL:.1f}% of the load, the lift motor holds {100 * GRIP:.0f}% of what hangs on it and the friction in its gears the rest')
    print(f'driving software: a stopped wheel gets {100 * CAP:.0f}% of full voltage at most. wheels that fall below {100 * FEEL:.0f}% of what they were told have met a strip, and the next {SLOW} m are taken at no more than {CREEP} m/s. after {STUCK} s of standing still it backs up for {BACK:.0f} s and takes the next {RUN_UP} m at full speed')
    print(f'lift speed {1000 * LIFT_V:.0f} mm/s, {1000 * HEAVY_V:.0f} mm/s with arms over 5 kg, the motor allowed {100 * JAM:.0f}% of its stall torque')
    bad = n = 0
    loads = dict(wheel=0.0, amps=0.0)
    r = json.loads(json.dumps(lift((25.0, None))[2], default=float))
    print('planted: 25 kg in each hand, more than the motor can lift:', 'caught' if not judge('lift', None, r) else 'MISSED', r)
    bad += bool(judge('lift', None, r))
    r = json.loads(json.dumps(tilted((25, 0, WORK, 0.6, 0.0, 2.0, None))[2], default=float))
    print('planted: a floor tilted 25 degrees:', 'caught' if not judge('tilted', None, r) else 'MISSED', r)
    bad += bool(judge('tilted', None, r))
    with ProcessPoolExecutor(10) as ex:
        for kind, a, r in ex.map(go, cases()):
            j = judge(kind, a, r)
            j = None if j is None else bool(j)
            bad += j is False
            n += j is not None
            print('ok  ' if j else 'info' if j is None else 'FAIL', kind, a, r if isinstance(r, str) else json.loads(json.dumps(r, default=float)), flush=True)
        pitch = 2 * np.pi * R / D.WHEEL['rollers']
        spread = {a: [ex.submit(bump, (*a, pitch * k / 8)) for k in range(8)] for f, a in cases() if f is bump and must(a)}
        print('every strip it has to cross, laid in eight places over one roller pitch:')
        got, hits = [], []
        for a, q in spread.items():
            r = [f.result() for f in q]
            over_it, hit = [abs(x['went_m'][0 if a[2][0] else 1]) > over(b) and not x['fell'] for _, b, x in r], [x['peak_load'] for *_, x in r]
            got, hits = got + over_it, hits + hit
            loads = dict(wheel=max(loads['wheel'], *hit), amps=float(max(loads['amps'], *(x['amps'] for *_, x in r))))
            bad += not all(over_it)
            n += 1
            print('ok  ' if all(over_it) else 'FAIL', 'places', a, f'crossed {sum(over_it)} of 8, hardest hit {max(hit)} N', flush=True)
        print(f'in all {sum(got)} of {len(got)} crossed, hardest hit {max(hits)} N, {np.median(hits):.0f} N in the middle of them')
    LOADS.write_text(json.dumps(loads))
    print('hardest wheel load and amps over the strips it has to cross:', loads)
    print(f'{n} judged, {bad} failed')
    return bad


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
