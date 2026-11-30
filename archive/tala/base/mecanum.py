"""A mecanum wheel whose rollers each turn freely, as MuJoCo bodies, and the four-wheel speed sums."""
import mujoco
import numpy as np

import dims as D


def wheel(name, pos, hand, R, width, rollers, angle, mass, mu, roller_drag, outward):
    """hand is +1 or -1, the way the rollers lean. The wheel turns about y. R is the rolling radius in m."""
    half = width / 2
    s, c = np.sin(angle), np.cos(angle)
    rmax = ROLLER_R
    Rc = R - rmax
    L = (half - 0.0015) / s  # half length of a roller along its own axis
    ts = np.linspace(-L, L, 21)
    r = R - np.hypot(Rc, ts * c)
    ts, r = ts[r > 0.002], r[r > 0.002]
    mr = 0.35 * mass / rollers
    ir = 0.5 * mr * rmax**2
    out = [f'<body name="{name}" pos="{pos[0]} {pos[1]} {pos[2]}"><joint name="{name}" type="hinge" axis="0 1 0" damping="0.002" armature="0.0"/>'
           f'<inertial pos="0 0 0" mass="{0.65 * mass}" diaginertia="{0.2 * mass * R**2} {0.4 * mass * R**2} {0.2 * mass * R**2}"/>'
           f'<geom type="cylinder" size="{Rc} {half * 0.9}" euler="1.5707963 0 0" contype="0" conaffinity="0" rgba=".2 .2 .22 1"/>']
    for k in range(rollers):
        a = 2 * np.pi * k / rollers
        rad, tan = np.array([np.sin(a), 0, np.cos(a)]), np.array([np.cos(a), 0, -np.sin(a)])
        ax = c * tan + hand * s * np.array([0, 1, 0])
        p = Rc * rad
        balls = ''.join(f'<geom type="sphere" size="{ri:.5f}" pos="{t * ax[0]:.5f} {t * ax[1]:.5f} {t * ax[2]:.5f}" contype="1" conaffinity="2" '
                        f'friction="{mu} 0.005 0.0001" rgba=".35 .35 .38 1" mass="0"/>' for t, ri in zip(ts, r))
        out.append(f'<body pos="{p[0]:.5f} {p[1]:.5f} {p[2]:.5f}"><joint type="hinge" axis="{ax[0]:.6f} {ax[1]:.6f} {ax[2]:.6f}" damping="{roller_drag}" armature="1e-6"/>'
                   f'<inertial pos="0 0 0" mass="{mr}" diaginertia="{ir} {ir} {ir}"/>{balls}</body>')
    out.append('</body>')
    return ''.join(out)


ROLLER_R = D.WHEEL['roller_d'] / 2000
SIGN = {'fl': (1, 1), 'fr': (1, -1), 'rl': (-1, 1), 'rr': (-1, -1)}


def wheel_speeds(vx, vy, wz, R, lx, ly):
    """Wheel turning speeds, rad/s, for an X seen from above. x forward, y left, wz turning left."""
    k = lx + ly
    return {'fl': (vx - vy - k * wz) / R, 'fr': (vx + vy + k * wz) / R, 'rl': (vx + vy - k * wz) / R, 'rr': (vx - vy + k * wz) / R}


def body_speed(w, R, lx, ly):
    k = lx + ly
    return np.array([w['fl'] + w['fr'] + w['rl'] + w['rr'], -w['fl'] + w['fr'] + w['rl'] - w['rr'], (-w['fl'] + w['fr'] - w['rl'] + w['rr']) / k]) * R / 4


def check():
    """A bare 45 kg box on four wheels has to go where the sums say, forward, sideways and turning."""
    R, lx, ly, width = D.WHEEL['d'] / 2000, D.WX_F / 1000, D.TRACK / 1000, D.WHEEL['w'] / 1000
    hand = {'fl': 1, 'fr': -1, 'rl': -1, 'rr': 1}
    ws = ''.join(wheel(n, (sx * lx, sy * ly, 0.0), hand[n], R, width, D.WHEEL['rollers'], np.pi / 4, D.WHEEL['kg'], 0.7, 1e-5, sy) for n, (sx, sy) in SIGN.items())
    xml = f'''<mujoco><option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="10"/><worldbody><geom type="plane" size="20 20 .1" contype="2" conaffinity="1" friction="0.7 .005 .0001"/>
    <body name="b" pos="0 0 {R}"><freejoint/><geom type="box" size=".25 .22 .1" pos="0 0 .4" mass="44" contype="0" conaffinity="0"/>{ws}</body></worldbody>
    <actuator>{''.join(f'<velocity joint="{n}" kv="8" forcerange="-6.7 6.7"/>' for n in SIGN)}</actuator></mujoco>'''
    m = mujoco.MjModel.from_xml_string(xml)
    for want in ((0.4, 0, 0), (0, 0.3, 0), (0, 0, 0.8), (0.25, 0.2, 0.3)):
        d = mujoco.MjData(m)
        w = wheel_speeds(*want, R, lx, ly)
        for _ in range(500):
            mujoco.mj_step(m, d)
        for i, n in enumerate(SIGN):
            d.ctrl[i] = w[n]
        for _ in range(1500):
            mujoco.mj_step(m, d)
        p0, t0 = d.qpos[:7].copy(), d.time
        yaw0 = 2 * np.arctan2(p0[6], p0[3])
        v = []
        for _ in range(2000):
            mujoco.mj_step(m, d)
            yaw = 2 * np.arctan2(d.qpos[6], d.qpos[3])
            c, s = np.cos(yaw), np.sin(yaw)
            v.append([c * d.qvel[0] + s * d.qvel[1], -s * d.qvel[0] + c * d.qvel[1], d.qvel[5]])
        v = np.array(v)
        print('asked', want, 'got', v.mean(0).round(3), 'bounce mm', round(1000 * np.ptp(d.qpos[2:3]), 2), 'contacts', d.ncon)


if __name__ == '__main__':
    check()
