"""The arm moving under its own servos: lifting, straight lines, a drawer, a door, a power cut and a broken link."""
import sys

import mujoco
import numpy as np

import dims as D
import links
from model import REST, frames

G, DT = 9.81, 0.0005
P_FULL = np.radians(3.0)  # how far off a servo is when it pushes with all it has, est
FRICTION, ROTOR = 0.052, 0.028  # N m and kg m2 of one servo at its own horn, from published fits of the STS3215, est
SPEED = 0.15  # m/s the hand is asked to move at
results = []


def say(what, got, limit, unit, low=False):
    ok = got >= limit if low else got <= limit
    results.append(bool(ok))
    print(f'  {"ok  " if ok else "FAIL"} {what}: {got:.3g} {unit} ({"at least" if low else "at most"} {limit:g})', flush=True)


def inertial(m, c, I):
    c = np.asarray(c) / 1000
    I = np.asarray(I) / 1e6 + 1e-6 * np.eye(3)
    return f'<inertial pos="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" mass="{m:.4f}" fullinertia="{I[0, 0]:.7f} {I[1, 1]:.7f} {I[2, 2]:.7f} {I[0, 1]:.7f} {I[0, 2]:.7f} {I[1, 2]:.7f}"/>'


class Bot:
    """One arm on a wall. heavy scales its weight, kg is in the hand, world adds bodies, eq adds what joins them."""

    def __init__(self, q=REST, heavy=1.0, world='', eq='', skin=None, size=(640, 480)):
        L, l = links.links(), D.LIMITS
        n = np.array([D.COUNT[j] for j in D.JOINTS])
        r = np.array([D.RATIO[j] for j in D.JOINTS])
        fr, arm = FRICTION * n * r, ROTOR * n * r**2
        iner = lambda k: inertial(heavy * L[k][0], L[k][1], heavy * L[k][2])
        g = (lambda k: skin[1].get(k, '')) if skin else (lambda k: '')
        j = lambda i, ax, extra='': f'<joint name="{D.JOINTS[i]}" axis="{ax}" range="{l[i][0]:.4f} {l[i][1]:.4f}" limited="true" armature="{arm[i] if i != 2 else 1e-4}" frictionloss="{fr[i] if i != 2 else 0}"/>'
        body = f'<body name="head">{j(0, "0 0 1")}{iner("head")}{g("head")}<body name="upper" pos="{D.OFF / 1000} {D.Y0 / 1000} 0">{j(1, "0 1 0")}{iner("upper")}{g("upper")}'
        body += f'<body name="linkbody" pos="{D.UPPER / 2000} 0 0">{inertial(heavy * L["link"][0], (0, -24, -8), L["link"][2])}</body>'
        body += f'<body name="fore" pos="{D.UPPER / 1000} 0 0">{j(2, "0 1 0")}{iner("fore")}{g("fore")}<body name="roll">{j(3, "1 0 0")}{iner("roll")}{g("roll")}'
        body += f'<body name="cradle" pos="{D.FORE / 1000} 0 0">{j(4, "0 1 0")}{iner("cradle")}{g("cradle")}<body name="hand">{j(5, "1 0 0")}{iner("hand")}{g("hand")}<site name="tip" pos="{D.HAND / 1000} 0 0"/>'
        for f, s in (('finger l', 1), ('finger r', -1)):
            body += f'<body name="{f}"><joint name="{f}" type="slide" axis="0 {s} 0" range="0 {D.TRAVEL / 1000}" limited="true" damping="20" armature="0.05"/>{iner(f)}{g(f)}</body>'
        body += '</body></body></body></body></body></body>'
        act = ''.join(f'<motor name="{x}" joint="{x}"/>' if x != 'elbow' else '<motor name="elbow" tendon="fore"/>' for x in D.JOINTS) + ''.join(f'<position name="{f}" joint="{f}" kp="2000"/>' for f in ('finger l', 'finger r'))
        xml = (f'<mujoco><compiler angle="radian" autolimits="true"/><option timestep="{DT}" integrator="implicitfast" gravity="0 0 -{G}"/><size memory="64M"/>'
               f'<asset><texture type="skybox" builtin="flat" rgb1=".96 .96 .97" rgb2=".96 .96 .97" width="32" height="32"/>{skin[0] if skin else ""}</asset><visual><global offwidth="{size[0]}" offheight="{size[1]}" fovy="38"/><quality shadowsize="4096"/><headlight ambient=".40 .40 .40" diffuse=".45 .45 .45" specular=".1 .1 .1"/><map znear="0.01"/></visual>'
               f'<worldbody><light pos="2 1.5 4" dir="-1 -.7 -2" diffuse=".35 .35 .35"/>{g("base")}{body}{world}</worldbody>'
               f'<tendon><fixed name="fore" armature="{arm[2]}" frictionloss="{fr[2]}"><joint joint="lift" coef="1"/><joint joint="elbow" coef="1"/></fixed></tendon><equality>{eq}</equality><actuator>{act}</actuator></mujoco>')
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.qa = [self.m.joint(x).qposadr[0] for x in D.JOINTS]
        self.va = [self.m.joint(x).dofadr[0] for x in D.JOINTS]
        self.tip = self.m.site('tip').id
        self.d.qpos[self.qa] = q
        self.ref, self.bias, self.tau, self.t, self.on, self.cut = np.array(q, float), np.zeros(6), np.zeros(6), 0.0, True, False
        self.K = D.STALL / (P_FULL / r)
        self.B = 0.06 * self.K  # s, the servo's own damping, est
        self.tick = np.radians(360 / 4096) / r  # the servo reads its horn in 4096 steps a turn
        self.grip = 0.02
        mujoco.mj_forward(self.m, self.d)

    def motors(self, q):
        """Joint angles as the motors see them: the elbow's turn the forearm against the head."""
        return np.array([q[0], q[1], q[1] + q[2], q[3], q[4], q[5]])

    def pos(self):
        return self.d.site_xpos[self.tip].copy()

    def step(self):
        d = self.d
        if self.on:
            q, w = np.round(self.motors(d.qpos[self.qa]) / self.tick) * self.tick, self.motors(d.qvel[self.va])
            e = self.motors(self.ref) - q
            self.bias += 4.0 * e * DT  # the host's own loop, which adds back what the load takes
            self.bias = np.clip(self.bias, -P_FULL / np.array([D.RATIO[j] for j in D.JOINTS]), P_FULL / np.array([D.RATIO[j] for j in D.JOINTS]))
            t = self.K * (e + self.bias) - self.B * (w - self.motors(self.wref) if hasattr(self, 'wref') else w) * 0.2
            hi = np.minimum(D.PEAK, D.STALL * (1 - w / D.FREE))
            lo = np.maximum(-D.PEAK, -D.STALL * (1 + w / D.FREE))
            self.tau = np.clip(t, lo, hi)
        else:
            self.tau = np.zeros(6)
        if self.cut:
            self.tau[2] = 0
        d.ctrl[:6] = self.tau
        d.ctrl[6:] = self.grip
        mujoco.mj_step(self.m, d)
        self.t += DT

    def run(self, T, hook=None):
        for _ in range(int(T / DT)):
            self.step()
            if hook:
                hook(self)


def ik(p, down=None, q0=REST, iters=200, yaw=0.0):
    """Joints that put the hand at p, m from the turning axis at lift height, pointing along the direction given."""
    b = ik.bot = getattr(ik, 'bot', None) or Bot()
    d = mujoco.MjData(b.m)
    d.qpos[b.qa] = q0
    want = np.array([1.0, 0, 0] if down is None else down, float)
    q = np.array(q0, float)
    for _ in range(iters):
        d.qpos[b.qa] = q
        mujoco.mj_forward(b.m, d)
        J, Jr = np.zeros((3, b.m.nv)), np.zeros((3, b.m.nv))
        mujoco.mj_jacSite(b.m, d, J, Jr, b.tip)
        x = d.site_xmat[b.tip].reshape(3, 3)
        e = np.r_[p - d.site_xpos[b.tip], 0.4 * np.cross(x[:, 0], want), 0.2 * (np.cross(x[:, 1], [0, 1, 0]) @ x[:, 0])]
        A = np.r_[J[:, b.va], 0.4 * Jr[:, b.va], 0.2 * (x[:, 0] @ Jr[:, b.va])[None]]
        dq = A.T @ np.linalg.solve(A @ A.T + 1e-5 * np.eye(len(e)), e)
        q = np.clip(q + np.clip(dq, -0.2, 0.2), D.LIMITS[:, 0] + 0.01, D.LIMITS[:, 1] - 0.01)
        if np.abs(dq).max() < 1e-5:
            break
    return q, float(np.linalg.norm(e[:3]))


def line(b, a, c, v=SPEED, down=None, hook=None, T=None):
    """Move the hand along a straight line with a gentle start and stop."""
    a, c = np.array(a, float), np.array(c, float)
    L = np.linalg.norm(c - a)
    T = T or max(1.5 * L / v, 0.4)
    n = max(8, int(T / 0.05))
    s = np.linspace(0, 1, n + 1)
    s = 3 * s**2 - 2 * s**3
    qs, q = [], b.ref.copy()
    for x in s:
        q, e = ik(a + (c - a) * x, down, q)
        assert e < 2e-3, f'cannot reach {a + (c - a) * x}'
        qs.append(q)
    follow(b, np.array(qs), T, hook)
    return np.array(qs)


def follow(b, qs, T, hook=None):
    from scipy.interpolate import CubicSpline
    t = np.linspace(0, T, len(qs))
    sp = CubicSpline(t, qs, bc_type='clamped')
    ve = sp.derivative()
    t0 = b.t
    while b.t - t0 < T:
        x = b.t - t0
        b.ref, b.wref = sp(x), ve(x)
        b.step()
        if hook:
            hook(b)
    b.ref, b.wref = qs[-1], np.zeros(6)


def load(kg, p=(D.HAND / 1000, 0, 0), name='load', size=0.04, rgba='.35 .45 .6 1'):
    """A box held in the hand."""
    return f'<body name="{name}" pos="0 0 0"><freejoint/><geom type="box" size="{size} {size * .8} {size}" mass="{kg}" rgba="{rgba}" contype="0" conaffinity="0"/></body>'


def grab(b, name):
    """Put the box in the hand and fix it there."""
    i = b.m.body(name).id
    a = b.m.jnt_qposadr[b.m.body_jntadr[i]]
    b.d.qpos[a:a + 3] = b.pos()
    mujoco.mju_mat2Quat(b.d.qpos[a + 3:a + 7], b.d.site_xmat[b.tip])
    mujoco.mj_forward(b.m, b.d)


WELD = '<weld name="hold" body1="hand" body2="load" relpose="{x} 0 0 1 0 0 0" solref="0.004 1" active="{on}"/>'


def lifter(kg, q, heavy=1.0, **k):
    b = Bot(q, heavy, load(kg), WELD.format(x=D.HAND / 1000, on='true'), **k)
    grab(b, 'load')
    return b


class Watch:
    """Keeps the worst of what happened."""

    def __init__(self, ref=None):
        self.err, self.use, self.v, self.path, self.k, self.z = 0.0, np.zeros(6), 0.0, [], 0, []
        self.ref, self.last = ref, None

    def __call__(self, b):
        self.k += 1
        if self.k % 10:
            return
        p = b.pos()
        self.use = np.maximum(self.use, np.abs(b.tau) / D.PEAK)
        if self.last is not None:
            self.v = max(self.v, np.linalg.norm(p - self.last) / (10 * DT))
        self.last = p
        if self.ref is not None:
            a, c = self.ref
            u = (c - a) / np.linalg.norm(c - a)
            self.err = max(self.err, np.linalg.norm(p - a - u * ((p - a) @ u)))
        self.path.append(p)


SHARE = lambda u: ', '.join(f'{j} {100 * x:.0f}%' for j, x in zip(D.JOINTS, u))


def lift_test(kg, heavy):
    """Pick a weight up off a counter 0.40 m out, lift it 0.45 m, carry it straight out and hold it."""
    a, up, out = np.array([0.45, 0.0085, -0.25]), np.array([0.45, 0.0085, 0.20]), np.array([D.OFF / 1000 + 0.64, 0.0085, 0.0])
    q, e = ik(a, None, REST)
    b = lifter(kg, q, heavy)
    b.run(1.0)
    w = Watch((a, up))
    line(b, a, up, hook=w)
    b.run(0.6)
    still = np.linalg.norm(b.pos() - up)
    w2 = Watch()
    line(b, up, out, hook=w2, T=4.0)
    b.run(2.0)
    hold = np.abs(b.tau) / D.HOLD
    end = np.linalg.norm(b.pos() - out)
    print(f'LIFTING {kg:g} kg, the arm {heavy:g} times as heavy as drawn: up 0.45 m at {SPEED} m/s, then straight out and held')
    print(f'  shares of what the servos are set to: up {SHARE(w.use)}; out {SHARE(w2.use)}')
    print(f'  holding it out, shares of the rating: {SHARE(hold)}')
    say('off the straight line at the worst moment', 1000 * w.err, 12.0, 'mm')
    say('off the target when it stops', 1000 * still, 2.0, 'mm')
    say('off the target at full stretch', 1000 * end, 2.0, 'mm')
    if kg <= 2.0:
        say('most of a rating used at full stretch', hold.max(), 1.0, 'of 1')


def speed_test():
    """How fast the hand goes when asked for more than it has."""
    print('FASTEST STRAIGHT MOVES with 1 kg, 6 mm off the line allowed')
    for n, a, c in (('up', (0.50, 0.0085, -0.15), (0.50, 0.0085, 0.20)), ('out', (0.40, 0.0085, 0.0), (0.68, 0.0085, 0.0)), ('sideways', (0.50, -0.17, 0.0), (0.50, 0.18, 0.0))):
        a, c, best = np.array(a), np.array(c), None
        for v in (0.12, 0.15, 0.18, 0.21, 0.25, 0.30, 0.36):
            b = lifter(1.0, ik(a, None, REST)[0])
            b.run(0.4)
            w = Watch((a, c))
            line(b, a, c, v=v, hook=w)
            T = 1.5 * np.linalg.norm(c - a) / v
            b.run(0.1)
            late = np.linalg.norm(b.pos() - c)
            if w.err > 0.006 or late > 0.006:
                break
            best = (v, T, w.err)
        print(f'  {n}: {best[0]:.2f} m/s at its fastest point, {np.linalg.norm(c - a):.2f} m in {best[1]:.1f} s, {1000 * best[2]:.1f} mm off the line')
        say(f'fastest {n}', best[0], 0.15, 'm/s', low=True)


PULL = '<connect name="pull" site1="tip" site2="handle" solref="0.004 1"/>'


def drawer_world(force, z=0.0, x=0.68):
    return (f'<body name="drawer" pos="{x} 0.0085 {z}"><joint name="drawer" type="slide" axis="-1 0 0" range="0 0.34" damping="3" frictionloss="{force}"/><site name="handle"/><geom type="box" pos="0.04 0 0" size=".004 .2 .07" rgba=".86 .80 .70 1" mass="1.0" contype="0" conaffinity="0"/>'
            f'<geom type="box" pos="0.24 0 -.05" size=".2 .18 .01" rgba=".80 .72 .60 1" mass="2.0" contype="0" conaffinity="0"/><geom type="capsule" fromto="0 -.06 0 0 .06 0" size=".006" rgba=".3 .3 .32 1" mass=".1" contype="0" conaffinity="0"/></body>')


def drawer_test(force):
    x, z = 0.68, 0.0
    a = np.array([x, 0.0085, z])
    q, _ = ik(a, None, REST)
    eq = PULL
    b = Bot(q, 1.0, drawer_world(force, z, x), eq)
    b.run(0.3)
    w = Watch()
    c = a - [0.28, 0, 0]
    line(b, a, c, hook=w)
    b.run(0.5)
    out = b.d.qpos[b.m.joint('drawer').qposadr[0]]
    print(f'DRAWER that needs {force:g} N, pulled 0.28 m at {SPEED} m/s: shares of what the servos are set to {SHARE(w.use)}')
    say('the drawer came out', 1000 * out, 270.0, 'mm', low=True)
    say('most of what a servo is set to', w.use.max(), 0.9, 'of 1')


def door_test(force, R=0.60):
    """A door hinged to the right whose seal needs this force at the handle for the first 3 degrees, then a tenth of it."""
    x0 = np.array([0.66, 0.0085 + 0.10, 0.0])
    hinge = x0 - [0, R, 0]
    q, _ = ik(x0, None, REST)
    w_ = f'<body name="door" pos="{hinge[0]} {hinge[1]} {hinge[2]}"><joint name="door" axis="0 0 1" range="0 1.4" damping="1.0" frictionloss="{0.1 * force * R}"/><site name="handle" pos="0 {R} 0"/><geom type="box" pos="0.12 {R / 2} 0" size=".01 {R / 2} .3" mass="15" contype="0" conaffinity="0"/></body>'
    eq = PULL
    b = Bot(q, 1.0, w_, eq)
    v = b.m.joint('door').dofadr[0]
    a = b.m.joint('door').qposadr[0]
    b.run(0.3)
    w = Watch()
    qs, qq = [], q
    n = 40
    for s in np.linspace(0, 1, n + 1):
        s = 3 * s**2 - 2 * s**3
        t = np.radians(25) * s
        p = hinge + np.array([-R * np.sin(t), R * np.cos(t), 0])
        qq, e = ik(p, None, qq)
        assert e < 2e-3, 'door path out of reach'
        qs.append(qq)
    qs = np.array(qs)

    def hook(b):
        b.d.qfrc_applied[v] = -0.9 * force * R if b.d.qpos[a] < np.radians(3) else 0.0  # the seal

    follow(b, qs, 4.0, lambda b: (hook(b), w(b)))
    b.run(0.5, hook)
    deg = np.degrees(b.d.qpos[a])
    print(f'DOOR with a seal that takes {force:g} N at its handle: shares of what the servos are set to {SHARE(w.use)}')
    say('the door opened', deg, 23.0, 'deg', low=True)
    say('most of what a servo is set to', w.use.max(), 1.0, 'of 1')


def cut_test(kg, broken=False):
    """The power goes, or the link to the elbow comes apart, with the arm straight out."""
    q = np.array([0, 0, D.LIMITS[2][0], 0, -D.LIMITS[2][0], 0])
    b = lifter(kg, q)
    b.run(1.0)
    z0 = b.pos()[2]
    if broken:
        b.cut = True
        b.m.tendon_frictionloss[0] = 0
        b.m.tendon_armature[0] = 0
    else:
        b.on = False
    w, t = Watch(), [None]

    def hook(b):
        w(b)
        if t[0] is None and z0 - b.pos()[2] > 0.30:
            t[0] = b.t - 1.0
    b.run(1.6, hook)
    what = 'LINK BROKEN, the forearm hangs free' if broken else 'POWER OFF'
    print(f'{what}, straight out with {kg:.0f} kg: the hand takes {t[0]:.2f} s to drop 0.30 m and reaches {w.v:.2f} m/s' if t[0] else f'{what}, straight out with {kg:.0f} kg: the hand drops {1000 * (z0 - b.pos()[2]):.0f} mm in 1.6 s, {w.v:.2f} m/s at most')
    return w.v


def push_test():
    q = np.array([0, np.radians(-20), np.radians(70), 0, np.radians(-50), 0])
    for n, f in (('sideways', (0, 1, 0)), ('down', (0, 0, -1)), ('backward', (-1, 0, 0))):
        b = Bot(q)
        b.run(0.5)
        p0 = b.pos()
        h = b.m.body('hand').id
        b.d.xfrc_applied[h, :3] = 20 * np.array(f, float)
        worst = [0.0]
        b.run(0.5, lambda b: worst.__setitem__(0, max(worst[0], np.linalg.norm(b.pos() - p0))))
        say(f'pushed {n} with 20 N for half a second, the servos alone give', 1000 * worst[0], 15.0, 'mm')


def main():
    print('every part here is stiff and no tooth has play. How far the arm bends and how much play it has are in check_strength')
    for kg, heavy in ((1.0, 1.0), (2.0, 1.0), (2.0, 1.15)):
        lift_test(kg, heavy)
    speed_test()
    for f in (14.6, 26.9):
        drawer_test(f)
    for f in (13.2, 41.8, 54.5, 68.8):
        door_test(f)
    push_test()
    v = [cut_test(kg) for kg in (0.0001, 1.0, 2.0)]
    say('power off with 2 kg, the hand reaches', v[2], 2.5, 'm/s')
    cut_test(0.0001, True)
    cut_test(2.0, True)
    print(f'{len(results)} checks, {results.count(False)} failed')
    return results.count(False)


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
