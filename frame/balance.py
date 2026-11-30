import mujoco
import numpy as np

G, ARM, CARRIAGE, LOAD = 9.81, 1.147, 1.234, 1.0  # kg, arm and carriage from the URDF, load is the 1 kg the maker claims
MU = 0.6  # wheel on tile, assumed
TRI = [(0.195 * np.sin(a), 0.195 * np.cos(a)) for a in np.radians([0, 120, 240])]  # (left, forward) contacts
SQUARE = [(x, y) for x in (-0.22, 0.22) for y in (-0.22, 0.22)]
WIDE = [(x, y) for x in (-0.25, 0.25) for y in (-0.25, 0.25)]
# name, wheels, low mass kg at 0.185 m (body), ballast kg at 0.08 m, tower kg, shoulder height m, arm plane ahead of centre m, ballast behind centre m
# the designs with 7-joint arms add the weight of one arm with its gripper
DESIGNS = [
    ('stock', TRI, 8.0, 0.0, 1.97, 1.02, 0.06, 0.0),
    ('60 cm taller, stock base', TRI, 8.0, 0.0, 3.2, 1.62, 0.06, 0.0),
    ('60 cm taller, 4 wheels', WIDE, 8.5, 0.0, 3.2, 1.62, 0.21, 0.0),
    ('60 cm taller, 4 wheels, 18 kg plates at the back, arms at the front edge', WIDE, 8.5, 18.0, 4.5, 1.62, 0.21, 0.15),
    ('tall rail, two R1-7a arms, no plates', WIDE, 16.0, 0.0, 9.0, 1.45, 0.20, 0.15, 6.63),
    ('tall rail, two R1-7a arms, 20 kg plates at the back', WIDE, 16.0, 20.0, 9.0, 1.45, 0.20, 0.15, 6.63),
    ('tall rail, two R1-7a arms, 20 kg plates, arms lowered to 1.05 m', WIDE, 16.0, 20.0, 9.0, 1.05, 0.20, 0.15, 6.63),
    ('tall rail, two Maker Arms, 20 kg plates at the back', WIDE, 16.0, 20.0, 9.0, 1.45, 0.20, 0.15, 3.87),
]


def build(wheels, body, ballast, tower, h, ahead, rear, arm, arms_out, side):
    # arms_out: how far in front the claws are, side: how far to the left both claws are
    sph = ''.join(
        f'<geom type="sphere" size="0.02" pos="{y} {x} 0.02" mass="0.001" friction="{MU} 0.01 0.001"/>' for x, y in wheels
    )
    tip = f'{ahead + arms_out} {side} {h}'
    return f'''
    <mujoco><option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="20" noslip_iterations="10"/><worldbody>
    <geom type="plane" size="5 5 .1" friction="{MU} 0.01 0.001"/>
    <body name="r" pos="0 0 0.001"><freejoint/>{sph}
      <geom type="box" size=".2 .2 .06" pos="0 0 0.185" mass="{body}" contype="0" conaffinity="0"/>
      <geom type="box" size=".2 .2 .02" pos="{-rear} 0 0.08" mass="{ballast + 1e-6}" contype="0" conaffinity="0"/>
      <geom type="box" size=".03 .03 {h / 2 - 0.1}" pos="{ahead - 0.06} 0 {h / 2}" mass="{tower}" contype="0" conaffinity="0"/>
      <geom type="sphere" size=".05" pos="{ahead} 0 {h - 0.1}" mass="{CARRIAGE}" contype="0" conaffinity="0"/>
      <geom type="sphere" size=".04" pos="{ahead + arms_out / 2} {side / 2} {h}" mass="{2 * arm}" contype="0" conaffinity="0"/>
      <geom type="sphere" size=".03" pos="{tip}" mass="{2 * LOAD}" contype="0" conaffinity="0"/>
      <site name="hand" pos="{tip}"/></body></worldbody></mujoco>'''


def tip_force(args, direction, z):
    """Slowest steady push at height z that lifts a wheel 2 degrees, or the friction limit if it slides first."""
    m = mujoco.MjModel.from_xml_string(build(*args))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    b, mass = m.body('r').id, m.body_subtreemass[0]
    for _ in range(1500):
        mujoco.mj_step(m, d)
    if d.xmat[b].reshape(3, 3)[2, 2] < np.cos(np.radians(2)):
        return 'tips on its own', mass
    x0, F = d.xpos[b][:2].copy(), 0.0
    while F < 400:
        F += 0.002  # 1 N a second, slow enough that the answer matches the sum by hand
        f = F * np.array(direction, float)
        d.xfrc_applied[b, :3] = f
        d.xfrc_applied[b, 3:] = np.cross([0, 0, z - d.xipos[b][2]], f)
        mujoco.mj_step(m, d)
        if d.xmat[b].reshape(3, 3)[2, 2] < np.cos(np.radians(2)):
            return f'tips at {F:.0f} N', mass
        if np.linalg.norm(d.xpos[b][:2] - x0) > 0.05:
            return f'slides at {F:.0f} N', mass
    return '>400 N', mass


if __name__ == '__main__':
    for name, wheels, body, ballast, tower, h, ahead, rear, *arm in DESIGNS:
        base = (wheels, body, ballast, tower, h, ahead, rear, *(arm or [ARM]))
        r = {}
        r['arms tucked, side push at shoulder height'] = tip_force(base + (0.1, 0.0), (0, 1, 0), h)
        r['arms out front with 1 kg each, forward push at shoulder height'] = tip_force(base + (0.45, 0.0), (1, 0, 0), h)
        r['both arms out to one side with 1 kg each'] = tip_force(base + (0.1, 0.45), (0, 1, 0), h)
        r['pulled forward by a handle at 0.85 m'] = tip_force(base + (0.25, 0.0), (1, 0, 0), 0.85)
        print(f'\n{name}, {r["arms tucked, side push at shoulder height"][1]:.1f} kg with loads')
        for k, v in r.items():
            print('  ', k, '->', v[0])

    print('\nholding 1 kg with the arm straight out, torque at the shoulder joint')
    L, m = np.array([0.135, 0.198, 0.09, 0.10]), np.array([0.264, 0.270, 0.145, 0.102])
    x, t = 0.0, 0.0
    for li, mi in zip(L, m):
        t += mi * G * (x + li / 2)
        x += li
    print(f'   arm alone {t:.1f} N m, with 1 kg at {x:.2f} m {t + G * LOAD * x:.1f} N m, motor rated 2.2, stall 9.3, software cutoff 4.2')
