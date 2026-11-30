"""Will it hold: teeth, link, shafts, bearings, screws and every loaded printed part, then how far the hand sinks and how much play it has."""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import dims as D
import links
import model
from fea import Solid

G = 9.81
LOAD = 2.0  # kg in the hand
CAP = {k: v * D.SERVO['stall'] for k, v in D.SET.items()}  # N m, what each servo is set to at most
TOP = max(CAP.values())
INFILL = 1.5  # printed with four walls and 40% inside instead of solid: this much weaker and softer, est
IN, ACROSS = D.SIG_IN, D.SIG_ACROSS
results = []


def say(what, got, limit, unit, need=1.5):
    r = limit / got if got else 99.0
    ok = r >= need
    results.append((bool(ok), what))
    print(f'  {"ok  " if ok else "FAIL"} {what}: {got:.3g} {unit}, limit {limit:.3g}, margin {r:.1f}x (need {need}x)', flush=True)


def statics(load=LOAD, pose=(0.0, None), heavy=1.15):
    """Forces in the arm with the hand straight out. pose is how far up the upper arm is and how far the elbow is bent."""
    th, b = pose[0], D.LIMITS[2][0] if pose[1] is None else pose[1]
    q = np.array([[0, -th, b, 0, th - b, 0]])
    import chain
    s = links.urdf()
    c = chain.Chain(s['urdf'], s['root'], s['tip'], s['offset'])
    _, _, pts, axes, coms = c.fk(q, True)
    tau, ld, _ = links.Motors(heavy=heavy).terms(axes, coms, pts)
    T = tau[:, 0] + load * ld[:, 0]
    L = links.links()
    beyond = heavy * sum(L[k][0] for k in ('fore', 'roll', 'cradle', 'hand', 'finger l', 'finger r')) + load  # weight carried by the elbow
    al = b - D.GAMMA
    N = T[2] * 1000 / (D.CRANK * np.sin(al))
    return dict(T=T, N=N, W=beyond * G, load=load, al=al, hand=float((pts[-1] - axes[1][1])[0, 0]))


def gears():
    print('GEAR TEETH, printed flat so the layers lie across the teeth. Lewis, 16 teeth, Y 0.296')
    b = dict(turn=12.5, lift=13.5, elbow=13.5, roll=14.0, bend=13.4, grip=12.0)
    for n, w in b.items():
        for what, T, need in (('rated', D.SERVO['rated'], 2.5), ('as hard as the servo is set to push', CAP[n], 1.2)):
            F = T * 1000 / D.R1
            say(f'{n} pinion tooth, {what}', F / (w * D.M * 0.296), IN, 'MPa', need)
    print(f'  at full stall ({D.SERVO["stall"]} N m) the worst tooth is at {D.SERVO["stall"] * 1000 / D.R1 / (12.0 * D.M * 0.296):.0f} MPa, so the {100 * max(D.SET.values()):.0f}% limit has to be set in every servo')
    say('pinion on the horn, four M3 at 7 mm, shear at stall', D.SERVO['stall'] * 1000 / 4 / 7.0, 600.0, 'N')
    say('servo case, four M2 in plastic, turning at the set limit', TOP * 1000 / (4 * 14.5), 60.0, 'N a screw', 1.2)
    say('servo output bearing, tooth force 13.6 mm out, at the rated load, limit est', D.SERVO['rated'] * 1000 / D.R1 * (13.6 + 8) / 8, 480.0, 'N', 1.5)


def link():
    print('THE LINK to the elbow and the parts it pulls on')
    worst = max((statics(LOAD, (t, b)) for t in np.radians(range(-58, 101, 8)) for b in np.radians(range(15, 141, 5)) if abs(t - b) < np.radians(120)), key=lambda s: abs(s['N']))
    s0 = statics(LOAD)
    N = abs(worst['N'])
    cap = D.PEAK[2] * 1000 / (D.CRANK * min(np.sin(D.LIMITS[2][0] - D.GAMMA), np.sin(D.LIMITS[2][1] - D.GAMMA)))
    print(f'  force along the link: {abs(s0["N"]):.0f} N stretched with {LOAD:g} kg and the arm 15% heavier, {N:.0f} N in the worst pose, {cap:.0f} N if both elbow servos push as hard as they are set to, {100 * D.SET["elbow"]:.0f}% of stall, at the end of the travel')
    I = np.pi * 6.47 ** 4 / 64
    Le = D.UPPER - 28
    say('M8 rod buckling, as hard as the servos push', cap, np.pi**2 * 205000 * I / Le**2, 'N', 1.2)
    say('thread the rod cuts in an eye, 13 mm deep, across the layers', cap / (np.pi * 8 * 13 * 0.5), ACROSS * 0.6, 'MPa', 1.0)
    say('eye bearing, worst pose', N, D.B608['stat'], 'N', 2.0)
    say('eye bearing, as hard as the servos push', cap, D.B608['stat'], 'N', 1.0)
    e = 3.5 + 1.3
    say('M8 pin, bent by the link', cap * e / (np.pi * 6.47**3 / 32), 640.0, 'MPa')
    say('eye, the ring round its bearing', cap / (2 * 3.5 * 10), IN / INFILL, 'MPa', 1.5)
    say('M8 nut pulling through the crank gear', cap * e / 13 / (np.pi * 13 * 5.7), ACROSS, 'MPa')
    return N, cap


def shafts(N, cap):
    print('SHAFTS AND BEARINGS, worst pose with 2 kg, then as hard as the servos push')
    s = statics(LOAD)
    tooth = 2 * D.SERVO['rated'] * 1000 / D.R1
    # lift shaft, y from the arm's middle plane: cheeks at 35.5 and -52.5, hub bearings 26.5 and -12.5, crank bearings -21.5 and -43.5
    for what, F, t in (('worst pose', N, tooth), ('servos at their limit', cap, tooth * CAP['lift'] / D.SERVO['rated'])):
        def two(y1, y2, loads):
            R2 = sum(f * (y - y1) for y, f in loads) / (y2 - y1)
            return sum(f for _, f in loads) - R2, R2
        hub = two(26.5, -12.5, [(-24.0, F), (0.0, 0.0), (23.0, t)])
        crank = two(-21.5, -43.5, [(-24.0, -F), (-40.0, t)])
        P = list(zip((26.5, -12.5, -21.5, -43.5), (*hub, *crank)))
        Rl, Rr = two(35.5, -52.5, P)
        ys = np.linspace(-52.5, 35.5, 400)
        M = np.array([Rl * (35.5 - y) - sum(f * (a - y) for a, f in P if a > y) for y in ys])
        say(f'lift shaft bending, {what}, 8 mm stainless', np.abs(M).max() / (np.pi * 512 / 32), 415.0, 'MPa', 1.5 if 'pose' in what else 1.0)
        say(f'hub bearing, {what}', max(abs(h) for h in hub), D.B608['stat'], 'N', 1.5 if 'pose' in what else 1.0)
        say(f'crank bearing, {what}', max(abs(h) for h in crank), D.B608['stat'], 'N', 1.5 if 'pose' in what else 1.0)
        say(f'cheek round the lift shaft, {what}', max(abs(Rl), abs(Rr)) / (8 * 7), IN / INFILL, 'MPa', 1.5)
        el = two(11.5, -11.5, [(-24.0, F)])
        say(f'elbow bearing, {what}', max(abs(x) for x in el), D.B608['stat'], 'N', 1.5 if 'pose' in what else 1.0)
        Pe = [(11.5, -el[0]), (-11.5, -el[1])]
        Re = two(20.5, -34.5, Pe)
        Me = max(abs(Re[0] * 9.0), abs(Re[1] * 23.0))
        say(f'elbow shaft bending, {what}', Me / (np.pi * 512 / 32), 415.0, 'MPa', 1.5 if 'pose' in what else 1.0)
    L = links.links()
    m = 1.15 * sum(L[k][0] for k in ('roll', 'cradle', 'hand', 'finger l', 'finger r'))
    Mr = LOAD * G * (D.FORE + D.HAND - 115) + m * G * 110
    say('roll shaft, the moment at the front bearing', Mr / (np.pi * 512 / 32), 415.0, 'MPa')
    say('roll bearing', Mr / 51 + 60, D.B688['stat'], 'N', 2.0)
    say('roll shaft in its printed hole, 32 mm deep', 6 * Mr / (8 * 32**2), IN / INFILL, 'MPa')
    head = 1.15 * sum(v[0] for k, v in L.items() if k != 'base')
    Mt = s['hand'] * 1000 * LOAD * G + 1.15 * sum(L[k][0] * x for k, x in (('upper', 100), ('link', 150), ('fore', 372), ('roll', 455), ('cradle', 541), ('hand', 594), ('finger l', 620), ('finger r', 620))) * G + (LOAD + links.moving()) * G * D.OFF
    print(f'  tipping moment at the turning shaft {Mt / 1000:.1f} N m, {head + LOAD:.1f} kg on it')
    say('turn shaft bending, 12 mm stainless', Mt / (np.pi * 12**3 / 32), 415.0, 'MPa')
    say('turn bearing', Mt / (D.TOP[0] - D.PAD - D.KFL['mid'] - D.LOW[0] + D.KFL['mid']) , D.KFL['stat'], 'N')
    deep = D.FLOOR[1] + 16 - D.GC[0]
    say(f'turn shaft in the floor, {deep:g} mm deep', 6 * Mt / (12 * deep**2), IN / INFILL, 'MPa')
    say('wrist bearing, 2 kg and 20 N sideways at the fingers', LOAD * G / 2 + 20 * 112 / 66, D.B625['stat'], 'N')
    say('wrist screw M5, bent', (LOAD * G / 2 + 20 * 112 / 66) * 4 / (np.pi * 4.13**3 / 32), 640.0, 'MPa')
    Mh = LOAD * G * (D.HAND - 22) + 0.3 * G * 40
    say('hand bearing, its moment as two forces on its balls', Mh / (0.5 * 31), D.B6805['stat'], 'N', 2.0)
    F = D.SERVO['rated'] * 1000 / (2 * D.R1)
    print(f'  grip force {F:.0f} N at each finger all day, {F * CAP["grip"] / D.SERVO["rated"]:.0f} N at the set limit. With rubber (0.8) it holds {2 * 0.8 * F / G:.1f} kg by friction alone')
    say('weight held by friction alone, against 2 kg', LOAD, 2 * 0.8 * F / G, 'kg', 1.2)
    say('finger slide, moment of the grip on a 24 mm bearing, at the set limit', F * CAP['grip'] / D.SERVO['rated'] * (D.HAND - D.ROD_X) / 24, D.LM8['stat'], 'N', 1.5)
    say('grip rod bending', F * CAP['grip'] / D.SERVO['rated'] * (D.HAND - D.ROD_X) / 24 * 12 / (np.pi * 512 / 32), 415.0, 'MPa')
    say('finger root', F * CAP['grip'] / D.SERVO['rated'] * (D.HAND - D.ROD_X - 10.5) / (21 * 11.1**2 / 6), IN / INFILL, 'MPa')
    say('rack tooth', F * CAP['grip'] / D.SERVO['rated'] / (12 * D.M * 0.45), IN, 'MPa')


def screws(N, cap):
    print('SCREWS AND TUBE')
    L = links.links()
    I = (25.4**4 - 22.2**4) / 12
    s = statics(LOAD)
    side = cap * 24
    say('tube, bent sideways by the link and down by 2 kg', (side + s['W'] * 240) * 12.7 / I, 240.0, 'MPa', 2.0)
    say('tube bolts M5, two 40 mm apart, shear in the tube wall (6061)', (s['W'] * 240 / 40 + cap / 2) / (2 * 5 * 1.6), 380.0, 'MPa')
    say('tube bolts in the printed socket', (s['W'] * 240 / 40 + cap / 2) / (2 * 5 * 4.5), IN / INFILL, 'MPa', 1.2)
    Mt = (LOAD + 1.15 * links.moving()) * G * 450
    say('bracket screws M5 to the panel, pull', (LOAD * G * 0.75 + 1.15 * 3.2 * G * 0.2) * 1000 / (2 * D.PANEL_R), 1800.0, 'N')
    say('bearing bolts M5 through the bracket, 43 mm apart', Mt / 43 / 2, 1500.0, 'N')
    say('cheek screws M4, three along each foot, nuts pulling through 4 mm of print', Mt / 70 / 3, np.pi * 8 * 4 * ACROSS * 0.6, 'N')
    say('roll gear screws M4 at 20 mm, shear at the set limit', CAP['roll'] * D.RATIO['roll'] * 1000 / (4 * 20), 1500.0, 'N')
    say('set screw on the roll shaft, pulled along with 100 N', 100.0, 400.0, 'N')
    say('clamp on the turn shaft, weight pulled straight up with 100 N', 100.0, 0.2 * 2 * 1500.0, 'N')


# --- printed parts, meshed
def ring(cx, cz, r, y0=-999, y1=999, t=0.35):
    return lambda x, y, z: (np.abs(np.hypot(x - cx, z - cz) - r) < t) & (y > y0) & (y < y1)


def mesh(name):
    """Stress in one printed part, and how its far side moves with the load on it. Loads are 2 kg stretched with the arm 15% heavier."""
    model.SMOOTH = True
    A = model.Arm()
    s = statics(LOAD)
    T, N, W = s['T'], s['N'], s['W']
    P = lambda n: A.parts[n].shape
    E = D.E_PETG / INFILL
    q = D.PANEL_R
    if name == 'bracket':
        S = Solid(P('bracket'), 7.0, E)
        zc = -D.DROP
        S.hold(lambda x, y, z: (x < -D.TO_AXIS + 0.1) & (np.minimum.reduce([np.hypot(y - a, z - zc - b) for a, b in ((q, 0), (-q, 0), (0, q), (0, -q))]) < 14))
        M = T[1] * 1000 + abs(T[2]) * 1000 + W * D.OFF
        zp = D.TOP[0] - D.PAD
        H = M / (zp - 9 - D.LOW[0] + 9)
        S.push(lambda x, y, z: (np.abs(z - zp) < 0.1) & (np.hypot(x, y) < 33), (H, 0, -10), about=(0, 0, zp - 9))
        S.push(lambda x, y, z: (np.abs(z - D.LOW[0]) < 0.1) & (np.hypot(x, y) < 33), (-H, 0, -W - 30), about=(0, 0, D.LOW[0] - 9))
        S.solve()
        u1, u2 = S.moved(lambda x, y, z: (np.abs(z - zp) < 0.1) & (np.hypot(x, y) < 33)), S.moved(lambda x, y, z: (np.abs(z - D.LOW[0]) < 0.1) & (np.hypot(x, y) < 33))
        tilt = (u1[0] - u2[0]) / (zp - D.LOW[0])
        drop = -u2[2] + tilt * (s['hand'] * 1000 + D.OFF)
        skip = lambda x, y, z: x < -D.TO_AXIS + 6
    elif name == 'head':
        sh = P('floor').fuse(P('cheek l'), P('cheek r'), P('tie')).clean()
        S = Solid(sh, 8.0, E)
        S.hold(lambda x, y, z: np.abs(np.hypot(x, y) - 6.05) < 0.3)
        o, y0 = D.OFF, D.Y0
        bores = [ring(o, 0, 4.05, a + y0, b + y0) for a, b in ((D.CL[0], D.CL[1]), (D.CR[0], D.CR[1]))]
        for b in bores:
            S.push(b, (0, 0, -W / 2 - 10))
        for yo, t in ((D.CL[1] + y0, T[1]), (D.CR[0] + y0, T[2])):
            S.push(lambda x, y, z, yo=yo: (np.abs(y - yo) < 0.1) & (np.abs(x - o + 70) < 20) & (np.abs(np.abs(z) - 45) < 25), moment=(0, t * 1000, 0))
        S.solve()
        u = [S.moved(b) for b in bores]
        tops = S.moved(lambda x, y, z: (np.abs(z - 60) < 8) & (x < 10))
        tilt = (S.moved(bores[0])[0] - S.moved(lambda x, y, z: (np.abs(z - D.FLOOR[1]) < 0.2) & (np.abs(x - o) < 14))[0]) / (0 - D.FLOOR[1])
        drop = -np.mean([v[2] for v in u]) + max(tilt, 0) * s['hand'] * 1000
        skip = lambda x, y, z: np.hypot(x, y) < 9
    elif name == 'hub':
        S = Solid(P('hub'), 5.0, E)
        S.hold(lambda x, y, z: (np.abs(np.hypot(x, z) - 11) < 0.3) & (np.abs(y) < 31))
        rim = D.R[D.N_LIFT] - 1.25 * D.M
        S.hold(lambda x, y, z: (np.abs(np.hypot(x, z) - rim) < 0.3) & (y > 15) & ((np.abs(np.arctan2(z, x) - np.radians(155)) < 0.14) | (np.abs(np.arctan2(z, x) + np.radians(155)) < 0.14)))
        sock = lambda x, y, z: (x > 28) & (x < 91) & (np.maximum(np.abs(y), np.abs(z)) < 12.9) & (np.maximum(np.abs(y), np.abs(z)) > 12.7)
        S.push(sock, (N, 0, -W), moment=(0, 0, 0), about=(D.UPPER, -24 * 1.0, 0))
        S.solve()
        a, b = S.moved(lambda x, y, z: sock(x, y, z) & (x > 75)), S.moved(lambda x, y, z: sock(x, y, z) & (x < 45))
        drop = -b[2] + (b[2] - a[2]) / 47 * (D.UPPER - 36)  # the link keeps the forearm's angle
        skip = lambda x, y, z: (np.hypot(x, z) < 13) | (np.hypot(x, z) > rim - 3) & (x < 20)
    elif name == 'tongue':
        S = Solid(P('tongue'), 5.0, E)
        w = D.TUBE['w'] / 2 + 0.1
        S.hold(lambda x, y, z: (x < 270) & (np.abs(np.maximum(np.abs(y), np.abs(z)) - w) < 0.08))
        e = D.UPPER
        seat = lambda x, y, z: np.abs(np.hypot(x - e, z) - 11) < 0.3
        S.push(seat, (N, 0, -W), about=(e, -24, 0))
        S.solve()
        a = S.moved(seat)
        drop = -a[2] * 1.5
        skip = lambda x, y, z: (x < 270) & (np.maximum(np.abs(y), np.abs(z)) < w + 1.5)
    elif name == 'fork':
        S = Solid(P('fork'), 5.0, E)
        pin = D.CRANK * np.array([np.cos(D.GAMMA), np.sin(D.GAMMA)])
        S.hold(ring(0, 0, 4.05))
        S.hold(ring(*pin, 4.1))
        seats = lambda x, y, z: (np.abs(np.hypot(y, z) - 8) < 0.3) & (x > 55)
        far = D.FORE + D.HAND
        S.push(seats, (0, 0, -(W - 0.222 * G)), about=(far - 60, 0, 0))
        S.solve()
        f = lambda x, y, z: seats(x, y, z) & (x > 110)
        b = lambda x, y, z: seats(x, y, z) & (x < 65)
        ua, ub = S.moved(f), S.moved(b)
        drop = -ub[2] + (ub[2] - ua[2]) / 53 * (far - 60)
        skip = lambda x, y, z: (np.hypot(x, z) < 6.5) | (np.hypot(x - pin[0], z - pin[1]) < 7)
    elif name == 'yoke':
        S = Solid(P('yoke'), 4.0, E)
        S.hold(lambda x, y, z: (np.abs(np.hypot(y, z) - 4.02) < 0.2) & (x < 153))
        S.hold(lambda x, y, z: x < D.GD[1] + 0.1)
        w = D.FORE
        seats = lambda x, y, z: (np.abs(np.hypot(x - w, z) - 8) < 0.3)
        F = LOAD * G + 0.47 * 1.15 * G
        S.push(seats, (0, 0, -F))
        S.push(lambda x, y, z: (np.abs(y - 12) < 0.1) & (x < 192), moment=(0, T[4] * 1000, 0))
        S.solve()
        a = S.moved(seats)
        m = S.moved(lambda x, y, z: (np.abs(y - 12) < 0.1) & (x > 190))
        drop = -a[2] + max(0, (m[2] - a[2]) / 45) * D.HAND
        skip = lambda x, y, z: (x < 138) | (np.hypot(y, z) < 6) & (x < 154)
    elif name == 'cradle':
        S = Solid(P('cradle'), 5.0, E)
        S.hold(ring(0, 0, 2.7, -30, 40, 0.3))
        rr = D.R[D.N_BEND] - 1.25 * D.M
        S.hold(lambda x, y, z: (np.abs(np.hypot(x, z) - rr) < 0.4) & (x < -rr * 0.95) & (y > 19))
        seat = lambda x, y, z: (np.abs(np.hypot(y, z) - D.B6805['od'] / 2) < 0.3) & (x > 18)
        S.push(seat, (0, 0, -LOAD * G - 3), about=(D.HAND, 0, 0))
        S.solve()
        a = S.moved(seat)
        drop = -a[2] * D.HAND / 22
        skip = lambda x, y, z: (np.hypot(x, z) < 5) | (np.hypot(x, z) > rr - 2.5) & (x < 0)
    elif name == 'crank gear':
        S = Solid(P('crank gear'), 5.0, E)
        S.hold(lambda x, y, z: (np.abs(np.hypot(x, z) - 11) < 0.3))
        rim = D.R[D.N_ELBOW] - 1.25 * D.M
        S.hold(lambda x, y, z: (np.abs(np.hypot(x, z) - rim) < 0.3) & ((np.abs(np.arctan2(z, x) - np.radians(155)) < 0.14) | (np.abs(np.arctan2(z, x) + np.radians(155)) < 0.14)))
        pin = D.CRANK * np.array([np.cos(D.GAMMA), np.sin(D.GAMMA)])
        hole = ring(*pin, 4.1)
        t = D.GAMMA + s['al']
        S.push(hole, (-N * np.cos(t), 0, -N * np.sin(t)), about=(pin[0], -24, pin[1]))
        S.solve()
        u = S.moved(hole)
        turn = abs(-u[0] * np.sin(D.GAMMA) + u[2] * np.cos(D.GAMMA)) / D.CRANK
        drop = turn * (D.FORE + D.HAND)
        skip = lambda x, y, z: (np.hypot(x, z) < 13) | (np.hypot(x, z) > rim - 3) | (np.hypot(x - pin[0], z - pin[1]) < 6.5)
    elif name == 'palm':
        S = Solid(P('palm'), 5.0, E)
        S.hold(lambda x, y, z: x < D.HORN_X + 0.1)
        ends = lambda x, y, z: (np.abs(np.hypot(x - D.ROD_X, z) - 4.05) < 0.25)
        S.push(ends, (0, 0, -LOAD * G), about=(D.HAND, 0, 0))
        S.solve()
        drop = -S.moved(ends)[2] * 1.6
        skip = lambda x, y, z: x < D.HORN_X + 3
    v, at = S.worst(skip)
    return name, float(np.quantile(S.vm[~skip(*S.at)], 0.9995)), v, at, float(drop), len(S.at[0])


def sideways(name):
    """Stress with the hand pushed to the side as hard as the turn servos can resist, and how far the hand gives for it. For the bracket and the head also with the arm straight up."""
    name, up = name.split(', up')[0], name.endswith(', up')
    model.SMOOTH = True
    A = model.Arm()
    P = lambda n: A.parts[n].shape
    E, o, y0 = D.E_PETG / INFILL, D.OFF, D.Y0
    r = statics()['hand'] * 1000
    F = D.PEAK[0] * 1000 / (r + o)
    far, give = D.FORE + D.HAND, 0.0
    if name == 'bracket':
        S = Solid(P('bracket'), 7.0, E)
        q, zc, zp = D.PANEL_R, -D.DROP, D.TOP[0] - D.PAD
        S.hold(lambda x, y, z: (x < -D.TO_AXIS + 0.1) & (np.minimum.reduce([np.hypot(y - a, z - zc - b) for a, b in ((q, 0), (-q, 0), (0, q), (0, -q))]) < 14))
        H = F * (r if up else 0) / (zp - D.LOW[0])
        for z0, f in ((zp, F + H), (D.LOW[0], -H)):
            S.push(lambda x, y, z, z0=z0: (np.abs(z - z0) < 0.1) & (np.hypot(x, y) < 33), (0, f, 0), about=(0, 0, z0 - 9))
        if not up:  # the turn servos push back on the top plate
            S.push(lambda x, y, z: (np.abs(z - D.TOP[0]) < 0.1) & (np.abs(x + 25) < 30) & (np.abs(y) > 42), moment=(0, 0, F * (r + o)))
        S.solve()
        skip = lambda x, y, z: x < -D.TO_AXIS + 6
    elif name == 'head':
        S = Solid(P('floor').fuse(P('cheek l'), P('cheek r'), P('tie')).clean(), 8.0, E)
        S.hold(lambda x, y, z: np.abs(np.hypot(x, y) - 6.05) < 0.3)
        if not up:  # the turn servos hold the gear
            g = D.R[D.N_TURN] - 1.25 * D.M
            S.hold(lambda x, y, z: (np.abs(np.hypot(x, y) - g) < 0.4) & (z < D.GC[1]) & (x < -0.2 * g) & (np.abs(y) > 0.6 * g))
        bores = [ring(o, 0, 4.05, a + y0, b + y0) for a, b in (D.CL, D.CR)]
        C = F * r / 88.0
        for b, k in zip(bores, (-1, 1)):
            S.push(b, (0, F / 2, k * -C) if up else (k * C, F / 2, 0))
        S.solve()
        u = [S.moved(b) for b in bores]
        give = 0 if up else abs(u[1][0] - u[0][0]) / 88.0 * r + abs(u[0][1])
        skip = lambda x, y, z: (np.hypot(x, y) < 9) | (np.hypot(x, y) > D.R[D.N_TURN] - 4) & (z < D.GC[1])
    elif name == 'hub':
        S = Solid(P('hub'), 5.0, E)
        S.hold(lambda x, y, z: (np.abs(np.hypot(x, z) - 11) < 0.3) & (np.abs(y) < 31))
        sock = lambda x, y, z: (x > 28) & (x < 91) & (np.maximum(np.abs(y), np.abs(z)) < 12.9) & (np.maximum(np.abs(y), np.abs(z)) > 12.7)
        S.push(sock, (0, F, 0), about=(r, 0, 0))
        S.solve()
        a, b = S.moved(lambda x, y, z: sock(x, y, z) & (x > 75)), S.moved(lambda x, y, z: sock(x, y, z) & (x < 45))
        give = abs(b[1]) + abs(a[1] - b[1]) / 47 * (r - 36)
        skip = lambda x, y, z: (np.hypot(x, z) < 13)
    elif name == 'fork':
        S = Solid(P('fork'), 5.0, E)
        S.hold(ring(0, 0, 4.05))
        S.hold(ring(D.CRANK * np.cos(D.GAMMA), D.CRANK * np.sin(D.GAMMA), 4.1), (0, 2))
        seats = lambda x, y, z: (np.abs(np.hypot(y, z) - 8) < 0.3) & (x > 55)
        S.push(seats, (0, F, 0), about=(far, 0, 0))
        S.solve()
        a, b = S.moved(lambda x, y, z: seats(x, y, z) & (x > 110)), S.moved(lambda x, y, z: seats(x, y, z) & (x < 65))
        give = abs(b[1]) + abs(a[1] - b[1]) / 53 * (far - 60)
        skip = lambda x, y, z: np.hypot(x, z) < 6.5
    elif name == 'yoke':
        S = Solid(P('yoke'), 4.0, E)
        S.hold(lambda x, y, z: (np.abs(np.hypot(y, z) - 4.02) < 0.2) & (x < 153))
        S.hold(lambda x, y, z: x < D.GD[1] + 0.1)
        w = D.FORE
        seat = lambda s: (lambda x, y, z: (np.abs(np.hypot(x - w, z) - 8) < 0.3) & (s * y > 0))
        for k in (1, -1):
            S.push(seat(k), (-k * F * D.HAND / 68, F / 2, 0))
        S.solve()
        u = [S.moved(seat(k)) for k in (1, -1)]
        give = abs(u[0][1]) + abs(u[0][0] - u[1][0]) / 68 * D.HAND
        skip = lambda x, y, z: (x < 138) | (np.hypot(y, z) < 6) & (x < 154)
    v, at = S.worst(skip)
    return name + (' with the arm straight up' if up else ''), float(np.quantile(S.vm[~skip(*S.at)], 0.9995)), v, at, float(give), F


SIDE = ['bracket', 'bracket, up', 'head', 'head, up', 'hub', 'fork', 'yoke']
PARTS = ['bracket', 'head', 'hub', 'tongue', 'crank gear', 'fork', 'yoke', 'cradle', 'palm']


def printed():
    print(f'PRINTED PARTS, 2 kg with everything level and the arm 15% heavier, mesh stress times {INFILL} for the infill, against {ACROSS:g} MPa across the layers')
    sink = {}
    with ProcessPoolExecutor(5) as ex:
        for n, q, v, at, drop, k in ex.map(mesh, PARTS):
            print(f'  {n}: {k} points, highest {v * INFILL:.1f} MPa at {at}, hand sinks {drop:.2f} mm from it')
            say(n, q * INFILL, ACROSS, 'MPa', 1.5)
            sink[n] = drop
    return sink


def side():
    print('PUSHED SIDEWAYS at the hand, everything level unless it says, as hard as the turn servos are set to push back, the same stress and limit')
    tot = 0.0
    with ProcessPoolExecutor(5) as ex:
        for n, q, v, at, give, F in ex.map(sideways, SIDE):
            tot += give
            print(f'  {n}: {F:.0f} N, highest {v * INFILL:.1f} MPa at {at}' + (f', hand gives {give:.2f} mm' if give else ''))
            say(f'{n}, sideways', q * INFILL, ACROSS, 'MPa', 1.5)
    print(f'  {tot:.1f} mm in all from the printed parts, so about {F / tot:.1f} N/mm sideways before the shafts and servos')


def droop(sink):
    print('HOW FAR THE HAND SINKS, 2 kg, everything level (the weight of the arm itself is already in where it rests)')
    s, s0 = statics(LOAD, heavy=1.0), statics(0.0, heavy=1.0)
    d = {k: s[k] - s0[k] for k in ('N', 'W')}
    T, r = s['T'] - s0['T'], s['hand'] * 1000
    part = LOAD * G / (s['W'])  # the share of the load cases above that the 2 kg causes
    rows = {f'{k} (print)': v * part for k, v in sink.items()}
    E, Es = 69000.0, 200000.0
    I = (25.4**4 - 22.2**4) / 12
    rows['tube, bending'] = d['W'] * 200**3 / (3 * E * I) + d['W'] * 200**2 / (2 * E * I) * 0
    rows['link rod, squeezed'] = d['N'] * 272 / (Es * np.pi * 6.47**2 / 4) / (D.CRANK * np.sin(s['al'])) * (D.FORE + D.HAND)
    rows['link eyes and bearings'] = 2 * d['N'] / 8000 / (D.CRANK * np.sin(s['al'])) * (D.FORE + D.HAND)  # 8 kN/mm each, est
    i8, i12 = np.pi * 8**4 / 64, np.pi * 12**4 / 64
    Mt = (T[1] + T[2]) * 1000 + LOAD * G * D.OFF
    rows['turn shaft'] = Mt * (49 / 3 + 12) / (Es * i12) * (r + D.OFF)
    rows['turn bearings, 0.02 mm each'] = 0.04 / 49 * (r + D.OFF)
    Mr = LOAD * G * (D.FORE + D.HAND - 115)
    rows['roll shaft'] = Mr * (51 / 3 + 6) / (Es * i8) * (D.FORE + D.HAND - 115)
    k_tooth = 1.0 / (2 * 2.4 / (D.E_PETG * 13.5) + 2 * 1.0 / (D.E_PETG * 13.5))  # two teeth bending, est
    for j, n, R, arm in (('lift', 2, D.R[D.N_LIFT], r), ('elbow', 2, D.R[D.N_ELBOW], D.FORE + D.HAND), ('bend', 1, D.R[D.N_BEND], D.HAND)):
        i = D.JOINTS.index(j)
        rows[f'{j} teeth'] = abs(T[i]) * 1000 / R / n / k_tooth / R * arm
        rows[f'{j} servo gears and its own error, 0.25 deg at rated (est)'] = np.radians(0.25) * abs(T[i]) / D.HOLD[i] / D.RATIO[j] * arm
    for k, v in sorted(rows.items(), key=lambda t: -t[1]):
        print(f'  {v:.2f} mm {k}')
    tot = sum(rows.values())
    print(f'  {tot:.1f} mm in all, so about {LOAD * G / tot:.1f} N/mm at the hand. It is the same every time and can be added to the target, since the servos report their load')
    results.append((tot < 20, 'hand sinks'))
    print(f'  {"ok  " if tot < 20 else "FAIL"} hand sinks less than 20 mm under 2 kg at full stretch')
    return tot


def play():
    """What the hand can wander by with the joints held."""
    S = D.SERVO
    print(f'PLAY AT THE HAND, everything level. At its horn one STS3215 has {S["play"]:.2f} deg under load, two coupled {S["pair"]:.2f} (measured, HardwareX e00767). One servo also has the gap of the teeth, a pair pushing apart takes that up')
    gap = np.degrees(2 * D.BACKLASH * 1.06 / D.R1)
    r = np.array([np.hypot(705, D.Y0), 650, D.FORE + D.HAND, 0.0, D.HAND, 40.0])
    side = ['sideways', 'up and down', 'up and down', 'rolls', 'up and down', 'rolls']
    pin = 2 * 0.015 / (D.CRANK * np.sin(D.LIMITS[2][0] - D.GAMMA)) * (D.FORE + D.HAND)
    tot = {}
    for nm, use in (('as drawn, pairs pushing against each other', True), ('the same, pairs not pushing', False)):
        print(f'  {nm}:')
        out = {}
        for j, rr, d in zip(D.JOINTS, r, side):
            g = gap if D.RATIO[j] > 1 else 0
            a = (S['pair'] if use and D.COUNT[j] > 1 else S['play'] + g) / D.RATIO[j]
            mm = np.radians(a) * (rr if d != 'rolls' else 40.0)
            out.setdefault(d, []).append(mm)
            print(f'    {j}: {a:.3f} deg, {mm:.2f} mm {d}{" at the finger tips, 40 mm off the middle" if d == "rolls" else ""}')
        out['up and down'].append(pin)
        print(f'    the two pins of the link, 0.015 mm in each bearing (est): {pin:.2f} mm up and down')
        res = {k: (sum(v), float(np.hypot.reduce(v))) for k, v in out.items()}
        print('    together: ' + ', '.join(f'{k} {v[1]:.1f} mm likely, {v[0]:.1f} at most' for k, v in res.items()))
        tot[nm] = res
    best = tot['as drawn, pairs pushing against each other']
    for what, got, lim in (('sideways', best['sideways'][0], 2.5), ('up and down, all added', best['up and down'][0], 5.0)):
        results.append((got < lim, f'play {what}'))
        print(f'  {"ok  " if got < lim else "FAIL"} play {what}: {got:.1f} mm, limit {lim:g}')
    print(f'  a weight in the hand keeps the wrist, the link and the teeth on one side of their play, which leaves about {np.radians(0.47 / D.RATIO["lift"]) * 650:.1f} mm up and down from the lift. AhaRobot measured 0.7 mm repeat with two STS3215 on each joint at 2:1')
    print('  each servo stops 0.3 to 2.6 deg short of its target under load (so101-core and Robonine, both on their own pages). Gears divide that by the ratio and the computer has to add the rest back, as simulate.py does')


def planted():
    """Loads that must fail, so a pass means something."""
    cases = [('teeth a third as wide at the servo limit', TOP * 1000 / D.R1 / (4.5 * D.M * 0.296), IN, 1.2), ('an M4 rod in the link', 900.0, np.pi**2 * 205000 * np.pi * 3.14**4 / 64 / 272**2, 1.2), ('a 6 mm turn shaft', 19000 / (np.pi * 6**3 / 32), 415.0, 1.5), ('a roll shaft in a 8 mm deep hole', 6 * 6000 / (8 * 8**2), IN / INFILL, 1.5)]
    bad = 0
    for n, got, lim, need in cases:
        caught = lim / got < need
        bad += not caught
        print(f'  planted: {n}: ' + ('caught' if caught else 'MISSED'))
    return bad


def main():
    s = statics(LOAD)
    print(f'stretched with {LOAD:g} kg, arm 15% heavier: motors {dict(zip(D.JOINTS, np.round(s["T"], 2)))} N m')
    gears()
    N, cap = link()
    shafts(N, cap)
    screws(N, cap)
    sink = printed()
    side()
    droop(sink)
    play()
    missed = planted()
    bad = [w for ok, w in results if not ok]
    print(f'{len(results)} checks, {len(bad)} failed', *bad)
    return len(bad) + missed


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
