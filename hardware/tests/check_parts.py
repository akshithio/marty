"""How strong everything is, what each hand holds and pulls, and whether the lift motors are big enough. Each line is what it gets, what it can take, and how many times over."""
import json
import math
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

HERE, G = Path(__file__).parent, 9.81
sys.path.insert(0, str(HERE / 'kitchen'))
sys.path.append(str(HERE.parent))
import kitchen as K
import robot as R
from arms import ROBOTS
from chain import Chain
from fea import Solid

STALL, STEADY, RATED = 2.94, 1.47, 0.98  # N m, one STS3215 at 12 V: stall, the torque one was measured holding still for an hour at a steady 48 C (robonine.com), and Feetech's rating
SHORT = 0.62 * STALL  # what our firmware patch lets each shoulder and elbow servo give, for a second or two, so both arms at once stay inside the battery, converter and fuses. AhaRobot's own lets 0.8
OVEN, COLD = 48.6, 41.8  # N, what the middle oven and fridge door take to open (arXiv 2611.32967, table 16)
MOTOR_NM = 1.5  # what a 3 N m NEMA 23 gives at 260 turns a minute on 36 V
WHEEL_NM = 5.2  # a hoverboard motor at 10 A, 0.52 N m an amp
CAP = 0.7  # the most torque the firmware is told to let each pitch servo use
PETG, CREEP = 42.0, 15.0  # MPa, printed PETG-CF along its layers, and what it may hold for hours
FRICTION = 0.15 * 4000.0  # N, what one tight M5 through the bars holds between two of them
PLY = dict(E=6000.0, bend=30.0, shear=2.0, glue=1.0)  # MPa, 1/2 in plywood, two layers, half the grain each way
ALU = dict(E=69e3, yield_=145.0, strong=4.0e4, weak=1.1e4)  # one 2040 bar, mm^4, taken low for a 0.79 kg/m bar
HOLD_KG, REACH = 4.0, 0.70  # kg in each hand, m out, the most it is asked to carry, hand pointing down
DOOR, FRIDGE = 57.5, 35.0
OUT = []


def line(name, got, can, least=1.5, unit=''):
    m = can / got
    OUT.append(dict(name=name, gets=round(float(got), 3), takes=round(float(can), 3), times=round(float(m), 1), least=least, ok=bool(m >= least), unit=unit))
    print(f'{"ok  " if m >= least else "FAIL"} {name}: {got:.3g} of {can:.3g} {unit}, {m:.1f} times (needs {least})')


def bars(nodes, members, loads, fixed, pins=()):
    """A flat frame of bars. nodes (x, z) mm, members (a, b, EA, EI), loads {node: (Fx, Fz, M)}, fixed {node: motions}. Pinned members carry no bending. Gives motions and each member's end moments and pull."""
    n = 3 * len(nodes)
    K, f, parts = np.zeros((n, n)), np.zeros(n), []
    for k, (a, b, EA, EI) in enumerate(members):
        d = np.subtract(nodes[b], nodes[a])
        L = np.linalg.norm(d)
        c, s = d / L
        EI = 0.0 if k in pins else EI
        k_ = np.zeros((6, 6))
        k_[np.ix_([0, 3], [0, 3])] = EA / L * np.array([[1, -1], [-1, 1]])
        k_[np.ix_([1, 2, 4, 5], [1, 2, 4, 5])] = EI / L**3 * np.array([[12, 6 * L, -12, 6 * L], [6 * L, 4 * L * L, -6 * L, 2 * L * L], [-12, -6 * L, 12, -6 * L], [6 * L, 2 * L * L, -6 * L, 4 * L * L]])
        T = np.kron(np.eye(2), np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]))
        dof = np.r_[3 * a:3 * a + 3, 3 * b:3 * b + 3]
        K[np.ix_(dof, dof)] += T.T @ k_ @ T
        parts.append((k_, T, dof))
    for i, v in loads.items():
        f[3 * i:3 * i + 3] += v
    free = np.setdiff1d(np.arange(n), [3 * i + m for i, ms in fixed.items() for m in ms])
    u = np.zeros(n)
    u[free] = np.linalg.solve(K[np.ix_(free, free)], f[free])
    return u.reshape(-1, 3), [k_ @ T @ u[dof] for k_, T, dof in parts]


def frame():
    still = 2 * G * (R.ARM_KG * 0.365 * REACH + HOLD_KG * REACH)  # N m, both arms out and full
    F = 1.3 * FRIDGE
    EA, EI = 3 * 293 * ALU['E'], 3 * ALU['E'] * ALU['strong']
    foot, u, L, _ = R.stay_line()
    up = u[1] * (L - 45)  # where the head brackets take hold
    tall = R.LOW + R.TRAVEL + R.SHOULDER['up'] - R.TOP
    N = [(0, 0), (0, up), (0, 1400 - R.TOP), (0, tall), (foot[0], 0)]
    put, pins = [(0, 1, EA, EI), (1, 2, EA, EI), (2, 3, EA, EI), (4, 1, EA / 3, 1.0)], (3,)
    hold = {0: (0, 1, 2), 4: (0, 1, 2)}
    m, q = bars(N, put, {2: (F, 0, 0), 3: (0, 0, -still * 1000)}, hold, pins)
    M = max(abs(x) for e in q[:3] for x in (e[2], e[5]))
    line('column, both arms out with 4 kg each while pulling a fridge', M * 20 / (3 * ALU['strong']), ALU['yield_'], 3, 'MPa')
    line('how far the top leans for that', abs(m[3, 0]), 15.0, 1.5, 'mm')
    pull = abs(q[3][0])
    line('stay, screws through each head bracket', pull / 2 / 4, 600.0, 2, 'N each, four M5 in T-nuts by friction')
    line('head bracket, its wall', pull / 2 / (36 * 5 - 5 * 10.6), CREEP, 2, 'MPa')
    top = 2 * (R.ARM_KG + 1.2) + 3  # kg, the top half of the column and both arms up high
    m, _ = bars(N, put, {3: (1, 0, 0)}, hold, pins)
    line('slowest sway, front to back', 4.0, math.sqrt(1 / m[3, 0] * 1000 / top) / 2 / math.pi, 1.0, 'Hz')
    # from the side: three bars, tied together only where a bolt goes through all of them, on a deck that bends between the axle blocks
    hs = [0.0] + R.BOLTS + [1400 - R.TOP, tall]
    hs.sort()
    edge = R.WHEEL['mid'] - R.WHEEL['w'] / 2 - 48
    N = [(x, h) for h in hs for x in (-20.0, 0.0, 20.0)] + [(-edge, 0.0), (edge, 0.0)]
    I = lambda k, i: 3 * k + i
    weak, one = ALU['E'] * ALU['weak'], ALU['E'] * 293
    side = [(I(k, i), I(k + 1, i), one, weak) for k in range(len(hs) - 1) for i in range(3)]
    tied = [k for k, h in enumerate(hs) if h in R.BOLTS]
    links = [(I(k, i), I(k, i + 1), 1e9, 1e11) for k in tied for i in (0, 1)]
    deck = PLY['E'] * 200 * R.TWO**3 / 12
    n = len(N)
    floor = [(n - 2, 0, 1e9, deck), (0, 1, 1e9, deck), (1, 2, 1e9, deck), (2, n - 1, 1e9, deck)]
    allm, hold = side + links + floor, {n - 2: (0, 1), n - 1: (1,)}
    k14 = hs.index(1400 - R.TOP)
    m, q = bars(N, allm, {I(k14, i): (F / 3, 0, 0) for i in range(3)}, hold)
    s = max(abs(e[0]) / 293 + max(abs(e[2]), abs(e[5])) * 10 / ALU['weak'] for e in q[:len(side)])
    line('column, the same pull from the side', s, ALU['yield_'], 3, 'MPa')
    line('how far it leans sideways at 1.4 m', abs(m[I(k14, 1), 0]), 15.0, 1.5, 'mm')
    line('bolts through the bars, sliding', max(abs(e[1]) for e in q[len(side):len(side) + len(links)]), FRICTION, 1.5, 'N each')
    line('screws in the bars’ ends, sideways pull', max(abs(side_[0]) for side_ in q[:3]) / 2, 2200.0, 2, 'N each, M5 in the bars’ own 4.2 mm bores, tapped')
    line('deck under the column, sideways pull', max(abs(x) for e in q[len(side) + len(links):] for x in (e[2], e[5])) / (200 * R.TWO**2 / 6), PLY['bend'] / 2, 3, 'MPa')
    m, _ = bars(N, allm, {I(len(hs) - 1, i): (1 / 3, 0, 0) for i in range(3)}, hold)
    line('slowest sway, side to side', 3.0, math.sqrt(1 / m[I(len(hs) - 1, 1), 0] * 1000 / top) / 2 / math.pi, 1.0, 'Hz')
    line('deck, bending between the wheels', (30 * G / 2 * 210) / (250 * R.TWO**2 / 6), PLY['bend'] / 2, 3, 'MPa')


def lift():
    moving = R.ARM_KG + 0.33 + 2 * 0.18 + 0.1
    v, a = 0.3, 1.0  # m/s as their firmware drives it, and ten times its gentle start
    F, T0 = (moving + HOLD_KG) * (G + a) + 8.0, 100.0  # N, the pull with the blocks' drag, and what the belt is tightened to
    r = R.PULLEY_R / 1000
    t, rpm = F * r, v / (2 * math.pi * r) * 60
    line('lift motor, lifting one arm with 4 kg', t, MOTOR_NM, 1.5, f'N m at {rpm:.0f} rpm')
    line('lift motor, holding that still', (moving + HOLD_KG) * G * r, 3.0 * 0.5, 1.5, 'N m at half current')
    line('belt', F + T0, 720.0, 2, 'N, 5M 15 mm glass cord belt breaks at about 2200 N, works at a third')
    line('belt teeth on the pulley', F, R.PULLEY['teeth'] / 2 * 40.0, 2, 'N, 40 N a tooth, half the teeth in mesh')
    shaft = (R.PULLEY['x'] - R.MOTOR['face']) * (2 * T0 + F)
    line('lift motor’s shaft, bent by the belt', shaft / (math.pi * 8**3 / 32), 250.0, 2, 'MPa')
    line('lift motor’s front bearing, turns before it wears out', 20e6, (3300 / ((2 * T0 + F) * 1.2)) ** 3 * 1e6, 5, 'turns, 20 million is 2,000 hours of lifting')
    up, hold = 2 * (T0 + F), 2 * T0 + (moving + HOLD_KG) * G  # N on the idler, at most and at rest
    line('idler bolt, held at both ends', up * R.IDLER['w'] / 4 / (math.pi * 4.13**3 / 32), 640.0, 2, 'MPa')
    line('idler bracket, its block', hold * 27 / ((24 - 5.3) * 35**2 / 6), CREEP, 2, 'MPa, held for months')
    line('idler bracket, the lip over the bar', hold * 12 / (19 * 14**2 / 6), CREEP, 2, 'MPa, held for months')
    line('idler bracket, its cheeks', hold / 2 / (7.5 * (22 - 5.2)), CREEP, 2, 'MPa, held for months')
    line('idler bracket’s screws, twisted by the belt', up * (R.IDLER_Y - R.POST_Y - 10) / 32, 1000.0, 2, 'N each')
    line('idler bracket’s screws, tipped by the belt', up * 27 / 53, 1000.0, 2, 'N each')
    line('motor bracket’s screws', (2 * T0 + F) * 79 / 45 / 2, 1000.0, 2, 'N each, M4 through the deck')
    tip = G * (R.ARM_KG * 0.365 * REACH + HOLD_KG * REACH) + 45 * 0.15
    line('rail blocks, arm out and full', tip / (2 * R.BLOCK_Z / 1000) + 45 * 2, 11380 / 3, 3, 'N, a 15 mm block is rated 11.4 kN')
    line('rail screws, M4 every 120 mm', tip / (2 * R.BLOCK_Z / 1000) / 2, 1500.0, 3, 'N')
    low = R.SHOULDER['up'] - 40  # the arm's lowest bolts, where the plate bends most
    line('carriage plate', tip * 1000 * (R.BLOCK_Z + low) / (2 * R.BLOCK_Z) / ((R.PLATE['x1'] - R.PLATE['x0'] - 2 * R.SINK['arm'][0]) * R.TWO**2 / 6), PLY['bend'] / 2, 2, 'MPa, across its pockets')
    w = R.SINK['arm'][0]
    line('arm nuts, pressed into the wood', tip * 1000 / 80 / 3 / (math.pi / 4 * (w**2 - 5.5**2)), 12.0, 1.5, 'MPa')


def wheels():
    w = R.WHEEL
    load = 30 * G / 2
    M = load * 2 * (w['w'] / 2 + 24)  # a 2 times bump, N mm
    line('axle in its block, wheel bump', 6 * M / (40**2 * w['axle']), PETG / 2, 2, 'MPa')
    line('axle block, standing still', 6 * M / 2 / (40**2 * w['axle']), CREEP, 2, 'MPa, held for months')
    line('axle block screws, wheel bump', M / 24 / 2, 4000.0, 3, 'N each, M6')
    chord = 2 * math.sqrt((w['axle'] / 2) ** 2 - (w['flat'] - w['axle'] / 2) ** 2)
    line('axle flat against the motor’s turning force', 10000 / (chord**2 / 6 * 44), PETG / 2, 2, 'MPa at 10 N m')
    line('casters', 27 * G / 2 * 2, 275 * 4.45, 1.5, 'N, rated 275 lb each')
    W = 52.5
    F = W * G * math.sin(math.radians(4.8)) + W * 0.5 + W * G * 0.015
    line('wheel motors, up a 1 in 12 ramp', F * w['d'] / 2000 / 2, WHEEL_NM, 1.5, 'N m each at 10 A')
    line('grip, up a 1 in 12 ramp', F, 0.6 * 26 * G, 1.3, 'N')


BOTH = len(R.PAIR)  # servos on the wrist gear
FINGERS, HAND = 0.195, (0.076944 + 0.13935 + 2 * 0.046957 + 0.12, 0.09)  # m from the wrist's pitch axis to the fingertips, and what the hand itself weighs, kg, and how far out, m
STIFF = 2500.0  # MPa, how stiff printed PETG-CF is with 4 walls and 40% fill, est
AXK = 46500.0  # N, what an AXK2035 thrust bearing stands still under, INA's as RS lists it


def carried(s, where, p):
    """How a point moves that is fixed to some faces of a meshed part."""
    v = np.unique(s.mesh.facets[:, s.faces(where)])
    A = np.concatenate([np.hstack([np.eye(3), np.cross(np.eye(3), x - p).T]) for x in s.mesh.p[:, v].T])
    return np.linalg.lstsq(A, s.u[s.basis.nodal_dofs[:, v]].T.ravel(), rcond=None)[0][:3]


def wrist():
    z1, z2 = R.RATIO
    face, r, Y = R.FACEW - 1.0, R.MODULE * z1 / 2 / 1000, 0.320  # the pinion's teeth have nothing cut out under them
    peak, held = STALL * CAP / r, STEADY / r
    line('wrist pinion tooth, at the most torque allowed', peak / (face * R.MODULE * Y), PETG, 1.5, 'MPa')
    line('wrist pinion tooth, holding', held / (face * R.MODULE * Y), CREEP, 1.0, 'MPa, held for hours')
    most, heavy = STALL * CAP * BOTH * z2 / z1, G * (3.0 * FINGERS + HAND[0] * HAND[1])  # N m on the gear, both servos at the most torque allowed, and 3 kg at the fingertips
    line('gear hub, four M3 screws', most / 0.007 / 4, 1500.0, 2, 'N each')
    line('gear’s hub, twisted by both servos', most * 9500 / (math.pi / 2 * 9.5**4 - 4 * math.pi * 1.6**2 * (1.6**2 / 2 + R.HUB['circle'] ** 2)), PETG / 3, 1.5, 'MPa between its layers')
    line('wrist servo, 3 kg at the fingertips', heavy * z1 / z2 / BOTH, STALL * CAP, 1.2, 'N m each, for a second or two')
    d, scr = R.wrist()
    x0, x1, xc, ya, za, yaw = R.W['x'], R.W['x'] + R.W['wall'], d['cover'].BoundingBox().xmin, R.W['y'], R.W['z'], R.W['yaw']
    xs, xm, xw = xc + R.W['cover'], d['gear'].BoundingBox().xmax - R.FACEW / 2, x1 + R.W['pad'] + 0.01
    # what the gear pushes each pinion with for 1 N m on it, lifting the hand or pushing it down, and where, in their frame
    cos, sin = math.cos(math.radians(20)), math.sin(math.radians(20))
    away = [np.array([0, math.sin(a), -math.cos(a)]) for a in np.radians(R.PAIR)]
    at = [np.array([xm, ya, za]) + R.MODULE * z2 / 2 * n for n in away]
    push = lambda way: [(way * np.array([0, -n[2], n[1]]) + sin / cos * n) / BOTH / (R.MODULE * z2 / 2000) for n in away]
    # how far a pinion may move out before only one tooth at a time carries, and in before the gap between the teeth is gone
    far = math.hypot(sum(math.sqrt((R.MODULE * (z / 2 + 1)) ** 2 - (R.MODULE * z / 2 * cos) ** 2) for z in R.RATIO) - math.pi * R.MODULE * cos, R.CENTER * cos) - R.CENTER
    near = 0.10 * cos / sin  # each tooth is drawn 0.10 mm thinner than half the pitch
    # the cover's screws, as a stiff plate on them
    q = np.array([s.Center().toTuple()[1:] for n, (s, _) in scr.items() if n.startswith(('cover screw', 'through'))])
    c = q.mean(0)
    q = q - c
    hold = 0.0
    for f in (push(1), push(-1)):
        F, turn = sum(f)[1:], sum(np.cross(p - [0, *c], v)[0] for p, v in zip(at, f)) / (q**2).sum()
        hold = max(hold, (np.linalg.norm(F / len(q) + turn * np.c_[-q[:, 1], q[:, 0]], axis=1) + np.abs(q @ np.linalg.solve(q.T @ q, F * ((xc + xs) / 2 - xm)))).max())
    line('servo cover screws, at the most torque allowed', most * hold, 600.0, 2, f'N each, {len(q)} M3, 11 mm into printed posts or through to a nut')
    # the bracket and its cover with a block for each servo, held by the yaw servo's horn and the half of the thrust bearing that gets pressed
    mid = [d[f'servo {k}'].BoundingBox().center for k in range(BOTH)]
    s = Solid(d['bracket'].fuse(d['cover'], *[cq.Solid.makeBox(30, 24.6, 45.2, cq.Vector(xs - 0.01, v.y - 12.3, v.z - 22.6)) for v in mid]).clean(), 5.0, STIFF)
    ring = lambda a, b: np.hypot(a, b) < 17.5  # what the bearings press on
    s.hold(lambda x, y, z: (y > 52.7) | ((abs(y - 48) < 0.05) & ring(x - yaw[0], z - yaw[1]) & (z < yaw[1])))
    hub = lambda x, y, z: ring(y - ya, z - za) & ((abs(x - x0) < 0.05) | (abs(x - x1) < 0.05) | (np.hypot(y - ya, z - za) < 9.9))
    backs = [lambda x, y, z, v=v: (x > xs + 29.9) & (abs(y - v.y) < 12.4) & (abs(z - v.z) < 22.7) for v in mid]
    sharp = lambda x, y, z: (y > 46) & (np.hypot(x - yaw[0], z - yaw[1]) < 19.5)  # points touching what holds it, where the math blows up
    for what, M, ways, can, least, unit in (('3 kg at the fingertips', heavy, (1,), CREEP, 1.5, 'MPa, held for hours'), ('both servos at the most torque allowed', most, (1, -1), PETG, 2, 'MPa')):
        got = []
        for way in ways:
            s.f[:] = 0
            for w, f, p in zip(backs, push(way), at):
                s.push(w, M * f, about=p)
            s.push(hub, -M * sum(push(way)), about=(xm, ya, za))  # the gear's turning force goes to the hand, and the hand's weight hangs under the yaw axis
            s.push(hub, (0, -way * M / FINGERS, 0), about=(yaw[0], ya, za))
            s.solve()
            x, out = s.at[0], [float((carried(s, w, p) - carried(s, hub, p)) @ n) for w, p, n in zip(backs, at, away)]
            got.append([s.vm[(x < xw) & ~sharp(*s.at)].max(), s.vm[(x > xw) & (x < xc - 0.01)].max(), s.vm[(x > xc - 0.01) & (x < xs + 0.01)].max(), max(out), -min(out)])
        wall, posts, cover, apart, closer = np.max(got, 0)
        line(f'wrist bracket, {what}', wall, can, least, unit)
        line(f'servo cover, {what}', cover, can, least, unit)
        if M == heavy:
            line(f'cover posts, {what}', posts, can, least, unit)
        else:
            line('cover posts, bending', posts, PETG, 2, 'MPa')
            line('cover posts, bending while holding', posts * STEADY / (STALL * CAP), CREEP, 1.5, 'MPa, held for hours')
        line(f'a pinion pushed away from the gear, {what}', apart, far, 1.5, 'mm before only one tooth at a time carries')
        if closer > 0:
            line(f'a pinion pushed into the gear, {what}', closer, near, 1.5, 'mm, the gap between their teeth')


def joints():
    """What 3 kg held straight out bends each joint with. The shoulder and the elbow turn in their servos' own ball bearings, on four horns one above the other, and the wrist's yaw on one thrust bearing and one horn."""
    s = dict(ROBOTS['AhaRobot, whole robot'])
    c = Chain(s['urdf'], s['root'], s['tip'], s['offset'], s.get('limits'), 0.12)
    tip, d, pts, axes, coms = c.fk(c.sample(400_000, np.random.default_rng(2)), True)
    up = K.rot('z', 90).T @ np.array([0, 0, 1.0])
    far = int(np.argmax(np.linalg.norm(np.cross(tip - axes[0][1], up), axis=1) - 9 * (np.abs(d @ up) > 0.03)))
    horns = [b for _, p, pitch in R.whole_arm() if not pitch and abs((b := p.BoundingBox()).ylen - 4.5) < 0.1 and abs(b.xlen - b.zlen) < 0.1]
    out = {}
    for j, what in enumerate(('shoulder', 'elbow', 'wrist yaw')):
        arm = lambda x: float(np.linalg.norm(np.cross((x - axes[j][1])[far], up)))
        hang = [(m, arm(x)) for m, x, i in coms if i > j and m]
        bend, weight = G * (3.0 * arm(tip) + sum(m * a for m, a in hang)), G * (3.0 + sum(m for m, _ in hang))
        out[what] = dict(out_m=round(arm(tip), 3), bend_Nm=round(bend, 1), weight_N=round(weight, 1))
        if j < 2:
            x = [(133.0, 454.8), (426.0, 510.0)][j]
            y = np.array([b.center.y for b in horns if math.dist((b.center.x, b.center.z), x) < 1])
            push = 1000 * bend * np.abs(y - y.mean()).max() / ((y - y.mean()) ** 2).sum()
            out[what] |= dict(horns=len(y), sideways_on_one_shaft_N=round(push))
            line(f'{what} horns’ screws, 3 kg straight out', math.hypot(push, weight / len(y)) / 4, 1500.0, 2, 'N each')
            # the upper one of the two printed mounts that the horns turn and the bar is clamped in
            mount, b = next((p, b) for _, p, _ in R.whole_arm() if abs((b := p.BoundingBox()).ymin - 80) < 0.1 and abs(b.ymax - 175) < 0.1 and b.xmin < x[0] < b.xmax and b.zmin < x[1] < b.zmax)
            m, along = Solid(mount, 5.0, STIFF), 0 if b.xlen > b.zlen else 2
            a0, a1 = x[along // 2], x[1 - along // 2]
            m.hold(lambda *p: (p[along] > a0 + 28) & (abs(p[2 - along] - a1) < 10.3) & (p[1] < 100.5))
            for h in y[y > y.mean()]:
                f, at = np.array([0, -weight / len(y), 0]), np.array([0, h, 0])
                f[along], at[along], at[2 - along] = push * (h - y.mean()) / np.abs(y - y.mean()).max(), a0, a1
                m.push(lambda *p: (np.hypot(p[along] - a0, p[2 - along] - a1) < 9.6) & (abs(p[1] - h) < 4), f, about=at)
            most = m.solve().worst()[0]
            line(f'their {what} mount, 3 kg straight out', most, PETG, 1.5, 'MPa, for minutes')
            line(f'their {what} mount, 3 kg straight out, held for hours', most, CREEP, 1.0, 'MPa')
            out[what] |= dict(mount_MPa=round(most, 1), kg_held_for_hours=round((bend * CREEP / most - (bend - 3.0 * G * arm(tip))) / G / arm(tip), 2))
        else:
            ring, r = math.pi * (17.5**2 - 10**2), R.HUB['circle']
            press = 1000 * bend / 13.75
            out[what] |= dict(pull_on_its_shaft_N=round(press + weight))
            line('wrist yaw’s thrust bearing, 3 kg straight out', press, AXK, 3, 'N, an AXK2035 standing still')
            line('its washer, pressed into the print', 2 * press / (ring / 2), CREEP, 1.5, 'MPa, held for hours')
            line('wrist yaw horn’s screws, the same', 1000 * bend * (13.75 + r) / ((13.75 + r) ** 2 + 2 * 13.75**2 + (13.75 - r) ** 2), 1500.0, 2, 'N each')
    print('joints with 3 kg straight out, no load rating is published for a servo’s shaft:', out)
    return out


def screws():
    for s in R.screws():
        OUT.append(dict(name=f'screw: {s["name"]}, {s["count"]} M{s["d"]}x{s["L"]:.0f} in {s["into"]}', gets=s['engaged'], takes=[s['least'], s['most']], ok=s['least'] <= s['engaged'] <= s['most']))
        if not OUT[-1]['ok']:
            print('FAIL', OUT[-1])


def hands():
    """Steady kg at the gripper with the hand flat, pointing forward, and the steady pull on a handle. Half the poses in reach do better than the first number, a tenth than the second."""
    s = dict(ROBOTS['AhaRobot, whole robot'])
    c = Chain(s['urdf'], s['root'], s['tip'], s['offset'], s.get('limits'), 0.12)  # a webcam on each hand
    M = K.rot('z', 90)
    q = c.sample(400_000, np.random.default_rng(2))
    tip, d, pts, axes, coms = c.fk(q, True)
    t, dd = tip @ M.T, d @ M.T
    down = M.T @ np.array([0, 0, -1.0])
    ok = (dd[:, 0] > 0.97) & (t[:, 0] > 0.25) & (np.abs(t[:, 1]) < 0.35)
    res = {}
    g = R.RATIO[1] / R.RATIO[0] * BOTH
    joint = 4 * STEADY  # four servos on each of the first two joints, as their CAD and firmware have it
    for name, rated in (('as published', [joint, joint, STEADY, STEADY, STEADY]), ('with the wrist gear', [joint, joint, STEADY, STEADY * g, STEADY]), ('with the wrist gear, at Feetech’s rating', [4 * RATED, 4 * RATED, RATED, RATED * g, RATED]), ('with the wrist gear, for a second or two', [4 * SHORT, 4 * SHORT, SHORT, 0.7 * STALL * g, SHORT])):
        kg = K.holds(c, axes, coms, pts, M, rated)
        pull = np.full(len(q), 1e9)
        f = M.T @ np.array([1.0, 0, 0])
        for j, (a, p, _) in enumerate(axes):
            J = (a * np.cross(tip - p, f)).sum(1)
            g0 = sum(m * (a * np.cross(x - p, down)).sum(1) * G for m, x, i in coms if i > j and m) + np.zeros(len(q))
            pull = np.minimum(pull, np.where(np.abs(g0) > rated[j], 0, (rated[j] - np.sign(J) * g0) / np.maximum(np.abs(J), 1e-6)))
        res[name] = dict(hold_kg=round(float(np.median(kg[ok])), 2), pull_N=round(float(np.median(pull[ok]))), pull_best_N=round(float(np.quantile(pull[ok], 0.9))))
    dn = (dd[:, 2] < -0.97) & (t[:, 0] > 0.25)
    res['hand pointing down, with the gear'] = dict(hold_kg=round(float(np.median(np.minimum(K.holds(c, axes, coms, pts, M, [joint, joint, STEADY, STEADY * g, STEADY])[dn], 20))), 1), note='the wrist is not what limits it there')
    print(res)
    line('holding a 1 kg thing level in one hand, steady', 1.0, res['with the wrist gear']['hold_kg'], 1.0, 'kg')
    short = res['with the wrist gear, for a second or two']
    line('pulling a fridge open, arm nearly straight, base pulling', COLD, short['pull_best_N'], 1.0, 'N for a second or two, a typical pose gives less, see hands')
    line('pulling an oven open, arm nearly straight, base pulling', OVEN, short['pull_best_N'], 1.0, 'N for a second or two, a typical pose gives less, see hands')
    most = MOTOR_NM / 1.5 / (R.PULLEY_R / 1000)  # N at the belt with 1.5 times to spare
    res['lift'] = dict(most_kg=round((most - 8) / (G + 1) - (R.ARM_KG + 0.33 + 0.36 + 0.1), 1))
    print(res['lift'])
    return res


if __name__ == '__main__':
    frame(), lift(), wheels(), wrist(), screws()
    J, h = joints(), hands()
    bad = [o for o in OUT if not o['ok']]
    (HERE / 'results' / 'parts.json').write_text(json.dumps(dict(checks=OUT, hands=h, joints=J), indent=1, ensure_ascii=False))
    print(len(OUT), 'checks,', len(bad), 'failed')
