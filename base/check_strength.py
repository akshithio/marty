"""Does it hold. The whole frame as bars, the cut plates as meshed solids, and the shafts, bearings, belt and screws by hand sums."""
import sys

import numpy as np

import dims as D
import simulate
from dims import P, SIDES
from fea import Frame, Solid
from model import Base, flat_plate

G = 9.81
E_AL, G_AL = 69000.0, 26000.0
Y_BAR, Y_PLATE, Y_STEEL, Y_DELRIN = 110.0, 276.0, 205.0, 60.0  # 6063-T5 least, 6061-T6, 303 stainless least, MPa
BUMP = 4.3  # wheel load over a 10 mm door strip at 0.3 m/s against standing still, measured in simulate.py
BELT_N = 255.0  # hardest belt pull in simulate.py, homemade arms with 2 kg in each hand
LOAD = 2.0  # kg in each hand
_m = simulate.masses()
CAR, WGT = _m['carriage']['m'], _m['weight']['m']
BAR = dict(E=E_AL, G=G_AL, A=D.SLOT['area'], Iy=D.SLOT['I'], Iz=D.SLOT['I'], J=2.0e4, rho=2.7e-6)
# the mast with its rail. Bolted together they bend 4.5 times as stiffly as the bar alone fore and aft if nothing slips. Half of what the bolting adds is counted
_Ar, _Ir, _gap = (D.RAIL['w'] * D.RAIL['h'] - D.RAIL['cb'] * D.RAIL['cb_deep']) * 2.9, D.RAIL['w'] * D.RAIL['h'] ** 3 / 12 * 2.9, 20 + D.RAIL['h'] / 2
MAST = dict(BAR, Iy=D.SLOT['I'] + 7000 * 2.9, Iz=D.SLOT['I'] + _Ir + 0.5 * _Ar * D.SLOT['area'] / (_Ar + D.SLOT['area']) * _gap**2, rho=2.7e-6 + D.RAIL['kg_m'] / 1000 / D.SLOT['area'])
results = []


def say(what, got, limit, unit, higher_is_bad=True, need=1.5):
    ratio = limit / got if higher_is_bad else got / limit
    ok = ratio >= need
    results.append(ok)
    print(f'  {"ok  " if ok else "FAIL"} {what}: {got:.3g} {unit}, limit {limit:.3g}, margin {ratio:.1f}x (need {need}x)')


# ---------------------------------------------------------------- the frame
class Robot(Frame):
    """Every bar of the base. Brackets are springs, and the screws' loads are read back from them."""

    KT, KR = 1.5e4, 1.0e7  # one corner bracket, N/mm and N mm/rad
    KP = 2.5e4  # a stay's plate joint

    def __init__(self, h, arms_kg, load_kg, reach, twist=False, stays=True):
        super().__init__()
        self.joint = []
        n = {}
        for s, m in ((1, 'l'), (-1, 'r')):
            xs = sorted({D.S_X0, D.X_R, D.WX_R, D.X_C, D.X_F, D.WX_F, D.S_X1})
            prev = None
            for x in xs:
                n['S', m, x] = self.node((x, s * D.S_Y, D.S_Z))
                if prev is not None:
                    self.bar(prev, n['S', m, x], BAR, 2, f'side bar {m}')
                prev = n['S', m, x]
        for nm, x in (('F', D.X_F), ('C', D.X_C), ('R', D.X_R)):
            ys = {'F': (-D.S_Y, 0, D.S_Y), 'C': (-D.S_Y, -162.0, -D.MY, 0, D.MY, 162.0, D.S_Y), 'R': (-D.S_Y, -178.0, -D.MY, 0, D.MY, 178.0, D.S_Y)}[nm]
            prev = None
            for y in ys:
                n[nm, y] = self.node((x, y, D.C_Z))
                if prev is not None:
                    self.bar(prev, n[nm, y], BAR, 2, {'F': 'front bar', 'C': 'middle bar', 'R': 'back bar'}[nm])
                prev = n[nm, y]
            for s, m in ((1, 'l'), (-1, 'r')):
                self.join(n['S', m, x], n[nm, s * D.S_Y], 2, f'{nm} bar on side bar {m}')
        for s, m in ((1, 'l'), (-1, 'r')):
            y = s * D.MY
            a = self.node((D.L_X0, y, D.C_Z))
            foot = self.node((-153.0, y, D.C_Z))
            b = self.node((D.L_X1, y, D.C_Z))
            self.bar(a, foot, BAR, 2, f'long bar {m}')
            self.bar(foot, b, BAR, 2, f'long bar {m}')
            self.join(n['R', y], a, 1, f'long bar {m} at the back bar')
            self.join(n['C', y], b, 1, f'long bar {m} at the middle bar')
            zs = sorted({D.TOP, 600.0, 838.0, h - D.BLOCK_DZ, h + D.BLOCK_DZ, D.ZT - 20})
            prev = None
            for z in zs:
                n['M', m, z] = self.node((D.MX, y, z))
                if prev is not None:
                    self.bar(prev, n['M', m, z], MAST, 3, f'mast {m}')
                prev = n['M', m, z]
            self.join(n['C', y], n['M', m, D.TOP], 2, f'mast {m} foot', seat=True)
            if stays:
                for kind, (lo, hi), root, head in (('back', D.BACK_STAY, foot, n['M', m, 838.0]), ('side', D.SIDE_STAY, n['C', s * 162.0], n['M', m, 600.0])):
                    w = (lambda p: (p[0], y, p[1])) if kind == 'back' else (lambda p: (D.MX, s * p[0], p[1]))
                    e, f = self.node(w(lo)), self.node(w(hi))
                    self.bar(e, f, BAR, 2, f'{kind} stay {m}')
                    self.spring(root, e, self.KP, 2e7)
                    self.spring(head, f, self.KP, 2e7)
        t = {s: self.node((D.MX, s * (D.MY - 20), D.ZT - 20)) for s in (-1, 1)}
        self.bar(t[-1], t[1], BAR, 2, 'top bar')
        for s, m in ((1, 'l'), (-1, 'r')):
            self.spring(n['M', m, D.ZT - 20], t[s], 5e4, 8e7)
        # carriage: stiff, slides on the rails, pulled up by the belt
        c = self.node((D.CAR_FRONT, 0, h))
        for m in 'lr':
            for dz in (-D.BLOCK_DZ, D.BLOCK_DZ):
                self.spring(n['M', m, h + dz], c, [2e4, 2e4, 1e-2], [1e6, 1e6, 1e6])
        arms = {s: self.node((D.SHOULDER_X, s * D.ARM_Y, h)) for s in (-1, 1)}
        for s in (-1, 1):
            self.spring(c, arms[s], 3e4, 6e7)
        self.c, self.arms, self.n, self.t = c, arms, n, t
        # gravity and the things bolted on
        self.load = {}
        rise = 2 * G * (arms_kg + load_kg) + G * CAR  # what the belt carries in front
        for s in (-1, 1):
            f = G * (arms_kg + load_kg)
            self.push(arms[s], (0, 0, -f), (0, f * reach * (load_kg * 1.0 + arms_kg * 0.45) / (arms_kg + load_kg), 0))
        self.push(c, (0, 0, rise - G * CAR))
        self.push(t[1], (0, 0, -rise / 2 - WGT * G / 2 - 2.5 * G), (0, rise / 2 * (D.BELT_X - D.MX) - WGT * G / 2 * (D.MX - D.W_X), 0))
        self.push(t[-1], (0, 0, -rise / 2 - WGT * G / 2), (0, rise / 2 * (D.BELT_X - D.MX) - WGT * G / 2 * (D.MX - D.W_X), 0))
        self.push(n['R', 0], (0, 0, -2 * D.DISC25['kg'] * G), (0, -2 * D.DISC25['kg'] * G * 55, 0))
        fr = simulate.masses()['frame']
        left = fr['m'] - 2 * D.DISC25['kg'] - 2.5
        mx = fr['m'] * fr['c'][0] * 1000 - 2 * D.DISC25['kg'] * (D.X_R - 57) - 2.5 * D.MX
        cx = mx / left
        share = (cx - D.X_R) / (D.X_F - D.X_R)
        for s, m in ((1, 'l'), (-1, 'r')):
            self.push(n['S', m, D.X_R], (0, 0, -left * G * (1 - share) / 2))
            self.push(n['S', m, D.X_F], (0, 0, -left * G * share / 2))
        self.wheels = {}
        for k, (sx, sy) in SIDES.items():
            w = self.node((D.axle_x(sx), sy * D.TRACK, 0))
            self.spring(n['S', 'l' if sy > 0 else 'r', D.axle_x(sx)], w, [2e3, 2e3, 440.0], [3e7, 3e7, 3e7])  # 500 N/mm of rubber on 4000 N/mm of plates and axle
            self.wheels[k] = w
        self.mass(c, CAR + 2 * (arms_kg + load_kg))
        self.mass(t[1], 4.0)
        self.mass(t[-1], 2.0)
        self.mass(n['R', 0], 2 * D.DISC25['kg'])
        for m in 'lr':
            self.mass(n['M', m, 600.0], WGT / 2)  # the hanging weight moves sideways with the mast
            for x in (D.X_R, D.X_F):
                self.mass(n['S', m, x], (left - 2 * D.RAIL['kg_m'] * D.RAIL['length'] / 1000 - 2 * 1.5 * D.SLOT['area'] * 2.7e-3) / 4 * (2 * (1 - share) if x == D.X_R else 2 * share))

    def join(self, a, b, brackets, name, seat=False):
        R = None
        self.spring(a, b, self.KT * brackets, self.KR * brackets * (1.5 if seat else 1.0))
        self.joint.append((name, a, b, brackets, seat))

    def push(self, a, f, m=(0, 0, 0)):
        self.load[a] = self.load.get(a, np.zeros(6)) + np.r_[f, m]

    def run(self, extra=(), up=(), off=()):
        L = {k: v.copy() for k, v in self.load.items()}
        for a, f, m in extra:
            L[a] = L.get(a, np.zeros(6)) + np.r_[f, m]
        fixed = [(w, (0, 1, 2)) for k, w in self.wheels.items() if k not in off]
        for k, dz in up:  # a wheel standing on something
            L[self.wheels[k]] = L.get(self.wheels[k], np.zeros(6))
        return self.solve(L, fixed)

    def joints(self, u):
        """Force and moment through every bracket joint."""
        out = {}
        for name, a, b, k, seat in self.joint:
            g = self.p[b] - self.p[a]
            rel = u[b][:3] - u[a][:3] - np.cross(u[a][3:], g)
            f = self.KT * k * rel
            m = self.KR * k * (1.5 if seat else 1.0) * (u[b][3:] - u[a][3:])
            fa, ma = np.abs(f), np.abs(m)
            if 'bar on side bar' in name:  # two brackets on top of the side bar, one nut each, 80 mm apart along it and 18 mm from its edge
                pull = fa[2] / 2 + ma[0] / 18 / 2 + ma[1] / 60
            else:
                pull = np.linalg.norm(f) / k / 2 + np.linalg.norm(m) / k / D.BRACKET2['at']
            out[name] = (np.linalg.norm(f), np.linalg.norm(m), pull)
        return out


def frame():
    print('THE FRAME, with two Maker Arms, 2 kg in each hand, arms straight out 0.6 m')
    h = D.H_HI
    cases = {'standing': (), 'pushed forward 150 N at the shoulders': (150, 0), 'pushed backward 120 N': (-120, 0), 'pushed sideways 150 N': (0, 150), 'pulled by a door, 200 N at 0.85 m': None}
    worst_bar, worst_joint = {}, {}
    stay = 0
    for name, f in cases.items():
        hh = 850.0 if f is None else h
        r = Robot(hh, D.ARM['kg'], LOAD, 600.0)
        ext = [] if f == () else [(r.c, (200, 0, 0), (0, 0, 0))] if f is None else [(r.c, (f[0], f[1], 0), (0, 0, 0))]
        u = r.run(ext)
        st = r.stress()
        top = max(st, key=st.get)
        j = r.joints(u)
        jw = max(j, key=lambda k: j[k][2])
        base = Robot(hh, D.ARM['kg'], LOAD, 600.0)
        u0 = base.run()
        move = np.linalg.norm((u[r.c] - u0[base.c])[:3])
        wf = {k: r.R[6 * w + 2] for k, w in r.wheels.items()}
        print(f'  {name}: highest stress {st[top]:.0f} MPa in the {top}; shoulders move {move:.1f} mm; hardest joint {jw}, {j[jw][0]:.0f} N and {j[jw][1] / 1000:.0f} N m a nut pulled {j[jw][2]:.0f} N; wheels carry {", ".join(f"{k} {v:.0f}" for k, v in wf.items())} N')
        for k, v in st.items():
            worst_bar[k] = max(worst_bar.get(k, 0), v)
        for k, (f1, m1, nb) in j.items():
            if nb > worst_joint.get(k, (0, 0, 0))[2]:
                worst_joint[k] = (f1, m1, nb)
        for nm in ('back stay l', 'back stay r', 'side stay l', 'side stay r'):
            stay = max(stay, max(abs(q[0]) for q in r.ends(nm)))
    # one front wheel hitting a door strip, then the same with the base shoved out over that wheel
    for what, push in (('a front wheel hits a 10 mm strip', 0.0), ('the same, shoved sideways until the wheel slides', 0.7)):
        r = Robot(h, D.ARM['kg'], LOAD, 600.0)
        still = r.run()
        w = r.R[6 * r.wheels['fl'] + 2]
        u = still + r.jolt({r.wheels['fl']: np.array([-0.5 * BUMP * w, push * w, (BUMP - 1) * w, 0, 0, 0])}, r.n['R', 0])
        r.u = u.ravel()
        st, j = r.stress(), r.joints(u)
        top, jw = max(st, key=st.get), max(j, key=lambda k: j[k][2])
        print(f'  {what}: highest stress {st[top]:.0f} MPa in the {top}; hardest joint {jw}, {j[jw][0]:.0f} N and {j[jw][1] / 1000:.0f} N m, a nut pulled {j[jw][2]:.0f} N')
        worst_bar[top] = max(worst_bar.get(top, 0), st[top])
        for k, v in j.items():
            if v[2] > worst_joint.get(k, (0, 0, 0))[2]:
                worst_joint[k] = v
    for nm, (f1, m1, pull) in sorted(worst_joint.items(), key=lambda kv: -kv[1][2])[:6]:
        say(f'{nm}, pull on one nut ({f1:.0f} N, {m1 / 1000:.0f} N m)', pull, D.NUT_PULL, 'N', need=1.2)
    k = max(worst_bar, key=worst_bar.get)
    say(f'highest bar stress, {k}', worst_bar[k], Y_BAR, 'MPa')
    say('a stay along its slot, two screws at each end', stay, 2 * D.SLIP, 'N', need=1.5)
    r = Robot(h, D.ARM['kg'], LOAD, 600.0)
    for d, nm in (((50, 0, 0), 'fore and aft'), ((0, 50, 0), 'sideways')):
        u0 = r.run()
        u1 = r.run([(r.c, d, (0, 0, 0))])
        m = np.linalg.norm((u1 - u0)[r.c][:3])
        say(f'shoulders at the top move under 50 N {nm}', m, 2.5, 'mm', need=1.0)
    u0 = r.run()
    u1 = r.run([(r.arms[1], (0, 0, -20), (0, 20 * 600, 0)), (r.c, (0, 0, 20), (0, 0, 0))])
    du = (u1 - u0)[r.arms[1]] - (u1 - u0)[r.c] * np.array([1, 1, 1, 0, 0, 0])
    say('2 kg more in one hand 600 mm out, the frame lets that hand drop', abs(du[2] - du[4] * 600), 8.0, 'mm', need=1.0)
    for arm in (D.ARM['kg'], 6.2):
        q = Robot(h, arm, LOAD, 600.0)
        f = q.modes([(w, (0, 1, 2)) for w in q.wheels.values()], 4)
        print(f'  with {arm:g} kg arms it shakes at, Hz: {f[f > 0.6].round(1)} (6.7 for the slowest if the wheels were rigid, so the rubber sets it)')
        if arm > 5:  # the arms this base is drawn for are the 3.87 kg ones
            continue
        say(f'slowest shake with {arm:g} kg arms at the top', float(f[f > 0.6][0]), 4.0, 'Hz', higher_is_bad=False, need=1.0)
    # one wheel on a bump: how far the frame has to twist before a wheel hangs
    r = Robot(1000.0, D.ARM['kg'], LOAD, 300.0)
    u = r.run()
    n0 = {k: r.R[6 * w + 2] for k, w in r.wheels.items()}
    fixed = [(w, (0, 1, 2)) for w in r.wheels.values()]
    # push one wheel up 1 mm by a stiff spring from the ground
    K = r._mat(r.K).tolil()
    w = 6 * r.wheels['fl'] + 2
    K[w, w] += 1e7
    import scipy.sparse.linalg as spl
    f_ = np.zeros(6 * len(r.p))
    f_[w] = 1e7 * 1.0
    fx = [6 * a + m for a, ms in fixed for m in ms if 6 * a + m != w]
    free = np.setdiff1d(np.arange(len(f_)), fx)
    ub = np.zeros(len(f_))
    ub[free] = spl.spsolve(K.tocsc()[np.ix_(free, free)], f_[free])
    dn = {k: (r._mat(r.K) @ ub)[6 * a + 2] for k, a in r.wheels.items()}
    print('  standing on', {k: round(v) for k, v in n0.items()}, 'N; a 1 mm bump under one wheel changes them by', {k: round(v) for k, v in dn.items()}, 'N')
    lift = min(n0[k] / -dn[k] for k in n0 if dn[k] < 0)
    say('bump under one wheel before another hangs', lift, 1.5, 'mm', higher_is_bad=False, need=1.0)
    return n0, stay


# ---------------------------------------------------------------- plates
def near_hole(u, v, d, pad=0.25):
    return lambda x, y, z: (np.hypot(x - u, y - v) < d / 2 + pad)


def plate(b, name, held, loads, E=E_AL, size=None, skip_r=2.5):
    """held: holes that can't move. loads: (hole, force, moment) in the plate's own directions (along it, up it, out of it)."""
    f = b.parts[name].flat
    s = Solid(flat_plate(f['outline'], f['holes'], f['t'], f['cuts']), size or max(f['t'] * 0.9, 4), E)
    for u, v, d in held:
        s.hold(near_hole(u, v, d))
    for (u, v, d), F, M in loads:
        s.push(near_hole(u, v, d), F, M, about=(u, v, f['t'] / 2))
    s.solve()
    skip = lambda x, y, z: np.any([np.hypot(x - u, y - v) < d / 2 + skip_r for u, v, d in held], axis=0)
    st, where = s.worst(skip)
    return st, where, s


def plates(b, n0, stay):
    print('THE CUT PLATES')
    W = max(n0.values()) * BUMP
    w0 = max(n0.values())
    side = 0.7 * w0  # sideways grip of the wheel at the floor
    over = D.WHEEL_Y - (D.OUT_BOSS - 5.0)
    span = (D.OUT_BOSS - 5.0) - (D.Y_IN - P - 5.5)
    for nm, sgn, down, out in (('fl outer plate', -1, W * (1 + over / span) + side * D.ZW / span, 0.0), ('fl inner plate', 1, -(W * over / span + side * D.ZW / span), side), ('fl inner plate', 1, -(W * over / span), 2.0 * side)):
        f = b.parts[nm].flat
        tops = [h for h in f['holes'] if h[2] == 8.6]
        pillow = [h for h in f['holes'] if h[2] == 4.4][:4]
        load = [(p, (0.25 * 0.7 * W, 0.25 * down, 0.25 * out), (0, 0, 0)) for p in pillow]
        st, at, s = plate(b, nm, tops, load)
        say(f'{nm}, {BUMP}x wheel load {W:.0f} N up, {out:.0f} N sideways and back, at {at[:2]}', st, Y_PLATE, 'MPa')
        print(f'       bends {s.most():.2f} mm')
    # its three screws in the side bar
    xs = np.array([h[0] for h in b.parts['fl outer plate'].flat['holes'] if h[2] == 8.6])
    V, H = W * (1 + over / span), 0.7 * W
    up = np.abs(V / 4 + (V * -xs.mean() + H * (D.S_Z - D.ZW)) * (xs - xs.mean()) / ((xs - xs.mean()) ** 2).sum())
    say('wheel plate screws sliding on the side bar, the worst of four', np.hypot(up, H / 4).max(), D.SLIP, 'N', need=1.2)
    # carriage plate: arms straight out with 2 kg each, moving twice as hard
    f = b.parts['carriage plate'].flat
    g2 = 2.0
    bl = [h for h in f['holes'] if h[2] == 5.6 and abs(abs(h[0]) - D.MY) < 20 and abs(abs(h[1]) - D.BLOCK_DZ) < 25]
    M = g2 * G * (D.ARM['kg'] * 270 + LOAD * 600)
    Fz = g2 * G * (D.ARM['kg'] + LOAD)
    loads = []
    for s in (-1, 1):
        r = D.ARM['bolts'] * np.sqrt(2)
        for du, dv in ((r, 0), (-r, 0), (0, r), (0, -r)):
            fn = M * dv / (2 * r * r) if dv else 0.0
            loads.append(((s * D.ARM_Y + du, dv, 5.6), (0, -Fz / 4, fn), (0, 0, 0)))
    st, at, s = plate(b, 'carriage plate', bl, loads, size=9)
    say(f'carriage plate, both arms out with 2 kg at twice their weight, at {at[:2]}', st, Y_PLATE, 'MPa')
    r = D.ARM['bolts'] * np.sqrt(2)
    a, c = s.moved(near_hole(D.ARM_Y, r, 5.6)), s.moved(near_hole(D.ARM_Y, -r, 5.6))
    tilt = (a - c)[2] / (2 * r)
    say('carriage plate tilt, drop at a hand 600 mm out', abs(tilt) * 600, 6.0, 'mm', need=1.0)
    say('arm screw pull, M5 in the plate', M / (2 * r) , 4000, 'N')
    # pulley plate: belt pulls on both shafts, half on each plate
    T = 2.0 * G * (CAR + 2 * (D.ARM['kg'] + LOAD))
    f = b.parts['pulley plate r'].flat
    hold = [h for h in f['holes'] if h[2] == 8.6]
    u1, u2 = D.P1_X, D.P2_X
    loads = [((u1, D.P_Z, 12.0), (-T / 2, -T / 2, 0), (0, 0, 0)), ((u2, D.P_Z, 12.0), (T / 2, -T / 2, 0), (0, 0, 0))]
    f2 = dict(f)
    s = Solid(flat_plate(f['outline'], f['holes'], f['t'], f['cuts']), 6, E_AL)
    u0, v0 = hold[0][:2]
    s.hold(lambda x, y, z: (np.abs(y - (D.ZT + P)) < 0.5) & (np.abs(x - u0) < 19))
    s.hold(near_hole(*hold[0]))
    for (u, v, d), F, m in loads:
        s.push(near_hole(u, v, d), F, m, about=(u, v, P / 2))
    s.solve()
    st, at = s.worst(lambda x, y, z: (np.abs(y - (D.ZT + P)) < 4) | (np.hypot(x - u0, y - v0) < 8))
    say(f'pulley plate, belt at twice the load ({T:.0f} N), at {at[:2]}', st, Y_PLATE, 'MPa')
    # weight plate hanging from its flange bolt
    f = b.parts['weight plate'].flat
    Wt = 2.0 * G * WGT
    c0 = f['holes'][0]
    h0 = f['holes'][1]
    st, at, s = plate(b, 'weight plate', [h0], [(c0, (0, -Wt, 0), (0, 0, 0))])
    say(f'weight plate, at twice its weight ({Wt:.0f} N), at {at[:2]}', st, Y_PLATE, 'MPa')
    # ballast plate, 2.5 g on a bump, weights overhanging
    f = b.parts['ballast plate'].flat
    Wb = BUMP * G * 2 * D.DISC25['kg']
    hold = [h for h in f['holes'] if h[2] == 8.6]
    c0 = [h for h in f['holes'] if h[2] > 15][0]
    st, at, s = plate(b, 'ballast plate', hold, [(c0, (0, -Wb, 0), (Wb * D.DISC25['t'], 0, 0))])
    say(f'ballast plate, {BUMP}x, at {at[:2]}', st, Y_PLATE, 'MPa')
    say('ballast plate screws sliding, each', Wb / 4, D.SLIP, 'N', need=1.2)
    say('ballast plate screws pulling, each', Wb * (D.DISC25['t'] + D.P_BAL) / 18 / 4, D.NUT_PULL, 'N')
    # stay plates
    for kind in ('back', 'side'):
        for end in ('foot', 'head'):
            nm = f'{kind} stay l {end} plate'
            f = b.parts[nm].flat
            hs = f['holes']
            hold, on = hs[:3], hs[3:5]
            d = np.array(on[0][:2]) - np.array(on[1][:2])
            d /= np.linalg.norm(d)
            F = 1.5 * stay / 2
            st, at, s = plate(b, nm, hold, [(h, (F * d[0], F * d[1], 0), (0, 0, 0)) for h in on])
            say(f'{nm}, 1.5x the hardest stay pull ({1.5 * stay:.0f} N)', st, Y_PLATE, 'MPa')
    f = b.parts['top back plate'].flat
    # guides: the weight leaning 5 degrees in a turn
    Fg = 0.35 * WGT * G / 2
    I = 40 * D.DEL**3 / 12
    say('weight guide tab, robot braking at 0.35 g', Fg / 2 * 12 * D.DEL / 2 / I, Y_DELRIN, 'MPa')
    say('weight guide bending between its brackets', Fg / 2 * (70 - 20) * D.DEL / 2 / I, Y_DELRIN, 'MPa')


# ---------------------------------------------------------------- sums by hand
def sums(n0):
    print('SHAFTS, BEARINGS, BELT, SCREWS')
    W = max(n0.values()) * BUMP
    over = D.WHEEL_Y - (D.OUT_BOSS - 5.0)
    span = (D.OUT_BOSS - 5.0) - (D.Y_IN - P - 5.5)
    I = np.pi * (D.AXLE['flat'] + 0.5) ** 4 / 64
    w0 = max(n0.values())
    say(f'axle bending on a bump ({W * over / 1000:.0f} N m)', W * over * 5.75 / I, Y_STEEL, 'MPa')
    say(f'axle bending shoved sideways until it slides ({(w0 * over + 0.7 * w0 * D.ZW) / 1000:.0f} N m)', (w0 * over + 0.7 * w0 * D.ZW) * 5.75 / I, Y_STEEL, 'MPa', need=1.2)
    say('outer wheel bearing load', W * (1 + over / span), 3050, 'N')  # 12x32x10 is a 6201, static 3.05 kN
    say('axle twist from a stalled motor', D.MOTOR['stall_nm'] * 1000 * 16 / np.pi / 11**3, Y_STEEL / np.sqrt(3), 'MPa')
    say('motor shaft twist (8 mm REX) at stall', D.MOTOR['stall_nm'] * 1000 * 16 / np.pi / 7.2**3, Y_STEEL / np.sqrt(3), 'MPa', need=1.2)
    # hub screws: 4 M4 on a 22.6 mm circle carry the wheel's twist and the side load
    say('hub screws pulling, each (side load at the floor)', 0.7 * w0 * D.ZW / (2 * 16.0), 3700, 'N')
    mov = CAR + 2 * (D.ARM['kg'] + LOAD)
    T = BELT_N / 1.0
    say('belt pull, caught at twice the hardest pull', T * 2.0, D.BELT['allow'], 'N')
    say('belt teeth in mesh on the drive pulley (a quarter turn), difference in pull over 15 N/tooth/mm', abs(mov - WGT) * G + 60, 5 * 4.0 * 15, 'N')
    Ish = np.pi * 7.3**4 / 64
    Fp = np.sqrt(2) * T
    L = 2 * (D.PP_IN + P + 2.5)
    say('pulley shaft bending, 8 mm, at the hardest pull', Fp * L / 4 * 3.65 / Ish, Y_STEEL, 'MPa')
    stop = (D.LIFTM['hold'] + 0.06) / D.R_P * 1000  # the most the motor can pull the two sides apart by
    a = stop / (mov + WGT)
    say(f'pulley shaft bending when the motor stops the lift dead ({a:.1f} m/s2)', np.sqrt(2) * mov * (G + a) * L / 4 * 3.65 / Ish, Y_STEEL, 'MPa', need=1.2)
    say('pulley bearing load, each (8x14x5)', Fp / 2, 390, 'N')
    need = (abs(mov - WGT) * G + 12 + 10 + (mov + WGT) * 0.5) * D.R_P / 1000
    say(f'lift motor torque going up at 0.5 m/s2 with 2 kg in each hand', need, 2.1, 'N m', need=1.3)
    worst_imb = max(abs(CAR + 2 * D.ARM['kg'] - WGT), abs(CAR + 2 * (D.ARM['kg'] + 3.0) - WGT))
    say('lift motor torque, 3 kg in each hand', (worst_imb * G + 22 + 18) * D.R_P / 1000, 2.1, 'N m', need=1.3)
    Mp = 2.0 * 2 * G * (D.ARM['kg'] * (270 + 64) + LOAD * (600 + 64)) / 1000
    say('rail block load from the arms tipping forward, each', Mp * 1000 / (2 * D.BLOCK_DZ) / 2, D.BLOCK['stat'] / 5, 'N')
    say('block screw pull, M5 in the block', Mp * 1000 / (2 * D.BLOCK_DZ) / 2 / 2, 2500, 'N')
    say('coupler grip, two M4 clamps on the pulley shaft', 2.1, 8.0, 'N m')
    say('pulley set screws (2 x M4) holding torque', need, 3.0, 'N m')
    grip, Zc = 4 * 3.0 / (0.2 * 0.005), 46 * D.P_CAR**2 / 6
    say('belt clamp, four M5 at 3 N m, bending the clamp plate', grip / 2 * (27 - 7.5 / 2) / Zc, Y_PLATE, 'MPa', need=1.2)
    say('belt clamp, four M5 at 3 N m, grip on the belt', 2 * T, 2 * 0.2 * grip, 'N')
    say('weight bolt 3/4 in bending', 2 * WGT * G * 45 / (np.pi * 19**3 / 32), 250, 'MPa')


def main():
    b = Base(1000.0)
    n0, stay = frame()
    sums(n0)
    plates(b, n0, stay)
    bad = results.count(False)
    print(f'{len(results)} checks, {bad} failed')
    return bad


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
