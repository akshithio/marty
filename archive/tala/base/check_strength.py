"""Does it hold. Every wooden panel as a meshed plate in one model with the rails, axles and carriage, then shafts, bearings, chain, screws and glue by hand sums."""
import json
import sys

import numpy as np
import scipy.sparse.linalg as spl

import dims as D
import simulate
from dims import PLY, SIDES
from fea import Shells

G = 9.81
Y_PLY, Y_GLUE, Y_STEEL = 25.0, 1.0, 450.0  # MPa. plywood bending across the grain at the low end, a glued edge joint at the low end, and a hardened motor shaft, est
SHORT = 1.6  # wood and glue hold this much more for a few seconds than for years
BUMP = json.loads(simulate.LOADS.read_text())['wheel']  # N, the hardest wheel load over every strip and edge it has to cross, left by simulate.py
SHOVE = 120.0  # N at the shoulders. the robot tips or slides before this
LOAD = 2.0  # kg in each hand
OFF = 0.1  # mm the outer bearing may end up off the shaft's line after being set in epoxy with the shaft in it
HALF = PLY / 2
_m = simulate.masses()
CAR = _m['carriage']['m']
STEEL, AL = dict(E=200000.0, G=77000.0, rho=7.85e-6), dict(E=69000.0, G=26000.0, rho=2.7e-6)
RAIL = dict(STEEL, A=D.RAIL['kg_m'] / 7.85e-3, Iy=3.2e3, Iz=3.0e3, J=6.0e3)
AXLE = dict(STEEL, A=47.0, Iy=175.0, Iz=175.0, J=350.0)
results = []


def say(what, got, limit, unit, higher_is_bad=True, need=1.5):
    ratio = limit / got if higher_is_bad else got / limit
    ok = ratio >= need
    results.append(ok)
    print(f'  {"ok  " if ok else "FAIL"} {what}: {got:.3g} {unit}, limit {limit:.3g}, margin {ratio:.1f}x (need {need}x)', flush=True)


def lines(must, step):
    """Mesh lines through every place that matters, no further apart than step."""
    m = sorted({round(float(x), 2) for x in must})
    out = [m[0]]
    for a, b in zip(m, m[1:]):
        n = max(1, int(np.ceil((b - a) / step)))
        out += [round(a + (b - a) * i / n, 2) for i in range(1, n + 1)]
    return out


class Robot(Shells):
    RUBBER = simulate.RUBBER / 1000

    def __init__(self, h, arms_kg, load_kg, reach, step=26.0):
        super().__init__()
        E, rho, t = self.sheet(*D.E_PLY), D.RHO_PLY, PLY
        zd, yi, yo = D.DECK_Z + HALF, D.Y_IN + PLY, D.Y_OUT + HALF
        ribs = [x + PLY for x in D.RIB_X]
        xf, xb, ys = D.COL_X1 - HALF, D.COL_X0 + HALF, D.COL_W / 2 - HALF
        xs = (xf + xb) / 2
        X = lines([-D.NOSE, D.WX_R, -D.NOTCH, D.GUS_X0, -D.TIE_X, xb, xs, xf, D.GUS_X1, D.TIE_X, D.NOTCH, D.WX_F, D.NOSE, *ribs], step)
        Yd = lines([-yo, -yi, -ys, -D.RAIL_Y, 0, D.RAIL_Y, ys, yi, yo], step)
        Zr = lines([D.RAIL_Z0, D.ZW, zd], step)
        Zc = lines([zd, zd + D.GUS_Z, D.COL_TOP + HALF], 42.0)
        Zg = [z for z in Zc if z <= zd + D.GUS_Z + 0.1]
        self.panel('deck', X, Yd, lambda x, y: (x, y, zd), D.grain('deck'), E, t, rho, lambda x, y: abs(y) < yi or abs(x) < D.NOTCH)
        Yr = [y for y in Yd if abs(y) <= yi + 0.1]
        for m, x in enumerate(ribs):
            self.panel(f'rib {m}', Yr, Zr, lambda y, z: (x, y, z), D.grain('rib'), E, 2 * t, rho)
        for s, m in ((1, 'l'), (-1, 'r')):
            self.panel(f'inner rail {m}', X, Zr, lambda x, z: (x, s * yi, z), D.grain('inner rail'), E, 2 * t, rho)
            xo = [x for x in X if abs(x) <= D.WX_F + 31]
            self.panel(f'outer rail {m}', xo, Zr, lambda x, z: (x, s * yo, z), D.grain('outer rail'), E, t, rho)
            Yt = [y for y in Yd if yi - 0.1 <= y <= yo + 0.1]
            for x in (-D.TIE_X, D.TIE_X):
                self.panel(f'tie {m} {"f" if x > 0 else "b"}', Yt, Zr, lambda y, z: (x, s * y, z), D.grain('tie'), E, 2 * t, rho)
        Yc = [y for y in Yd if abs(y) <= ys + 0.1]
        Xc = [x for x in X if xb - 0.1 <= x <= xf + 0.1]
        self.panel('column front', Yc, Zc, lambda y, z: (xf, y, z), D.grain('column'), E, t, rho)
        self.panel('column back', Yc, Zc, lambda y, z: (xb, y, z), D.grain('column'), E, t * 0.8, rho / 0.8)  # screwed, not glued
        for s, m in ((1, 'l'), (-1, 'r')):
            self.panel(f'column side {m}', Xc, Zc, lambda x, z: (x, s * ys, z), D.grain('column'), E, t, rho)
            top = zd + D.GUS_Z
            edge = lambda x: top if xb <= x <= xf else zd + 30 + (D.GUS_Z - 30) * ((D.GUS_X1 - x) / (D.GUS_X1 - xf) if x > xf else (x - D.GUS_X0) / (xb - D.GUS_X0))
            Xg = [x for x in X if D.GUS_X0 - 0.1 <= x <= D.GUS_X1 + 0.1]
            self.panel(f'long brace {m}', Xg, Zg, lambda x, z: (x, s * ys, z), D.grain('long brace'), E, t, rho, lambda x, z: z <= edge(x) + 8)
        self.panel('lid', Xc, Yc, lambda x, y: (x, y, Zc[-1]), D.grain('lid'), E, t, rho)
        self.zd, self.foot, self.ends = zd, {}, (xf, xb, ys)
        # wheels
        self.wheels, self.hubs = {}, {}
        for k, (sx, sy) in SIDES.items():
            x = D.axle_x(sx)
            i, o = self.near((x, sy * yi, D.ZW)), self.near((x, sy * yo, D.ZW))
            a, b, c = self.node((x, sy * (D.Y_IN - 6), D.ZW)), self.node((x, sy * D.TRACK, D.ZW)), self.node((x, sy * (D.Y_OUT + 3.5), D.ZW))
            self.spring(i, a, 4e4, 2e7)  # the gearbox screwed to the rail
            self.bar(a, b, AXLE, 1, f'{k} axle')
            self.bar(b, c, AXLE, 1, f'{k} axle')
            self.spring(o, c, [1e3, 1e3, 2e4], 10.0)
            self.spring(o, c, [2e4, 2e4, 10.0], 10.0)
            w = self.node((x, sy * D.TRACK, 0))
            self.spring(b, w, [2e3, 2e3, self.RUBBER], [3e7, 3e7, 3e7])
            self.mass(i, D.MOTOR['kg'])
            self.mass(b, 0.25)
            self.wheels[k] = w
        # rails on the front, and the carriage
        hc = h - D.LIFT
        rail = {}
        zr = sorted({z for z in Zc if D.RAIL_Z < z < D.RAIL_Z + D.RAIL['length']} | {hc - D.BLOCK_DZ, hc + D.BLOCK_DZ})
        for s in (1, -1):
            prev = None
            for z in zr:
                n = self.node((D.COL_X1 + D.RAIL['h'] / 2, s * D.RAIL_Y, z))
                rail[s, z] = n
                if prev is not None:
                    self.bar(prev, n, RAIL, 1, 'rail')
                prev = n
                k = (round(xf, 2), round(s * D.RAIL_Y, 2), round(z, 2))
                if k in self.at:
                    self.spring(self.at[k], n, [1.0e4, 8e3, 8e3], [3e5, 3e5, 2e5])  # 300 MPa wood squeezed under 42 mm of a 15 mm rail, est
        b, g = D.BLOCK, D.CAR_BACK + D.CAR_T / 2
        W = D.ARM_Y + D.ARM['bolts'] * np.sqrt(2) + 16
        w, r = D.RAIL_Y + b['B'] / 2 + 14, D.ARM['bolts'] * np.sqrt(2)
        lo = -D.LIFT - D.BLOCK_DZ - b['C'] / 2 - 20
        at, self.at = self.at, {}
        Yp = lines([-W, -D.ARM_Y - r, -D.ARM_Y, -D.ARM_Y + r, -w, -D.RAIL_Y - 13, -D.RAIL_Y + 13, 0, D.RAIL_Y - 13, D.RAIL_Y + 13, w, D.ARM_Y - r, D.ARM_Y, D.ARM_Y + r, W], 22.0)
        Zp = lines([lo, -D.LIFT - D.BLOCK_DZ - 13, -D.LIFT - D.BLOCK_DZ + 13, -D.LIFT + D.BLOCK_DZ - 13, -D.LIFT + D.BLOCK_DZ + 13, -D.CB - 62, -72, -r, 0, r, 72], 22.0)
        self.panel('carriage panel', Yp, Zp, lambda y, z: (g, y, h + z), D.grain('carriage panel'), E, D.CAR_T, rho, lambda y, z: abs(y) < w or z > -72)
        p = self.at
        self.at = at
        node = lambda y, z: p[tuple(np.round((g, y, h + z), 2))]
        for s in (1, -1):
            for dz in (-D.BLOCK_DZ, D.BLOCK_DZ):
                n = self.node((D.COL_X1 + 21.0, s * D.RAIL_Y, hc + dz))
                self.spring(rail[s, hc + dz], n, [1.0e5, 1.0e5, 1e-2], [2e6, 3e6, 3e6])
                self.mass(n, b['kg'])
                for a in (-13, 13):
                    for c in (-13, 13):
                        self.spring(n, node(round(s * D.RAIL_Y + a, 2), -D.LIFT + dz + c), 2e4, 1e5)
        self.arms = {}
        for s in (1, -1):
            n = self.node((D.SHOULDER_X, s * D.ARM_Y, h))
            for a, c in ((r, 0), (-r, 0), (0, r), (0, -r)):
                self.spring(n, node(s * D.ARM_Y + a, c), 2e4, 2e5)
            self.arms[s] = n
            self.mass(n, arms_kg + load_kg)
        cb = node(0, -D.CB - 62)
        hn = self.near((round(xf, 2), 0, Zc[-1]))
        kz = 1.0 / (max(D.AX_Z - h + D.CB, 60.0) / 1.5e5 + 1 / 1500.0)  # a steel chain, and the shaft and cheeks it hangs from, est
        n2 = self.node((D.LINK_X, 0, Zc[-1]))
        self.spring(hn, n2, 1e5, 1e8)
        self._add(np.r_[6 * n2 + 2, 6 * cb + 2], kz * np.array([[1, -1], [-1, 1.0]]))
        self.mass(self.near((round(xf, 2), 0, Zc[-1])), D.HOIST['kg'] + 1.2)
        near_x = lambda v: min(X, key=lambda x: abs(x - v))
        near_y = lambda v: min(Yd, key=lambda y: abs(y - v))
        bk = D.BRICK['kg'] * (D.HEAVY['bricks'] if arms_kg > 5 else D.ARM['bricks']) / 2
        for x, y, kg in ((-D.NOSE + 50, 100, bk), (-D.NOSE + 50, -100, bk), (-D.NOSE + 71, 0, D.BATTERY['kg'])):
            self.mass(self.at[tuple(np.round((near_x(x), near_y(y), zd), 2))], kg)
        self.mass(self.at[tuple(np.round((xb, 0, min(Zc, key=lambda z: abs(z - 620))), 2))], 1.8)
        # gravity on all of it, and the turning force of arms held out
        self.load = self.weight()
        for s in (1, -1):
            self.push(self.arms[s], (0, 0, 0), (0, G * reach * (load_kg + 0.45 * arms_kg), 0))
        self.kg = -sum(v[2] for v in self.load.values()) / G

    def push(self, a, f, m=(0, 0, 0)):
        self.load[a] = self.load.get(a, np.zeros(6)) + np.r_[f, m]

    def run(self, extra=()):
        L = {k: v.copy() for k, v in self.load.items()}
        for a, f, m in extra:
            L[a] = L.get(a, np.zeros(6)) + np.r_[f, m]
        return self.solve(L, [(w, (0, 1, 2)) for w in self.wheels.values()])

    def both(self, f):
        return [(self.arms[s], np.array(f, float) / 2, (0, 0, 0)) for s in (1, -1)]

    def joints(self):
        """Every glued edge: name, the panel, the way it runs, the way that pulls it open, which points, and how wide the glue is with the square strips beside it. A strip that backs up half of a tie's height counts as half a strip."""
        zd, yi, yo, c = self.zd, D.Y_IN + PLY, D.Y_OUT + HALF, 3 * PLY
        top = lambda x, y, z: abs(z - zd) < 0.1
        out = []
        for m, s in (('l', 1), ('r', -1)):
            out += [(f'inner rail {m} to the deck, between the wheels', f'inner rail {m}', 0, 2, lambda x, y, z: top(x, y, z) and abs(x) <= D.STRIP_IN, 6 * PLY), (f'inner rail {m} to the deck, at the wheels', f'inner rail {m}', 0, 2, lambda x, y, z: top(x, y, z) and x > D.STRIP_IN, 2 * PLY),
                    (f'outer rail {m} to the deck', f'outer rail {m}', 0, 2, top, c), (f'column side {m} to the deck', f'column side {m}', 0, 2, top, c), (f'long brace {m} to the deck', f'long brace {m}', 0, 2, top, c)]
            out += [(f'front tie {m} to the inner rail', f'tie {m} f', 2, 1, lambda x, y, z, s=s: abs(y - s * yi) < 0.1, c), (f'front tie {m} to the outer rail', f'tie {m} f', 2, 1, lambda x, y, z, s=s: abs(y - s * yo) < 0.1, c)]
        e = D.STRIP_RIB - 2 * PLY
        out += [(f'rib {k} to the deck', f'rib {k}', 1, 2, top, 2 * PLY) for k in (0, 1, 3)] + [('rib 2 to the deck, along its strip', 'rib 2', 1, 2, lambda x, y, z: top(x, y, z) and abs(y) <= D.STRIP_RIB, 4 * PLY)] + [('rib 2 to the deck, past its strip', 'rib 2', 1, 2, lambda x, y, z, s=s: top(x, y, z) and s * y > e, 2 * PLY) for s in (1, -1)]
        out += [(f'rib {k} to the inner rail', f'rib {k}', 2, 1, lambda x, y, z: abs(y - yi) < 0.1, (4 if k in (1, 2) else 2) * PLY) for k in range(4)]
        return out + [('column front to the deck', 'column front', 1, 2, top, c), ('column back to the deck', 'column back', 1, 2, top, PLY)]


def whole(name, arm):
    h = D.H_HI
    r = Robot(h, arm, LOAD, 600.0)
    u0 = r.run()
    n0 = {k: r.R[6 * w + 2] for k, w in r.wheels.items()}
    print(f'THE WHOLE BASE AS MESHED PANELS, with two {name}, 2 kg in each hand, arms straight out 0.6 m, shoulders at {h:.0f} mm')
    print(f'  {len(r.p)} points, {len(r.tris)} triangles, {r.kg:.1f} kg, on the wheels {", ".join(f"{k} {v:.0f}" for k, v in n0.items())} N')
    worst, glue, slide = {}, {}, {}
    xf, xb, ys = r.ends

    def note(u, what, short):
        st = r.panel_stress(u)
        top = max(st, key=lambda k: st[k][0])
        for k, v in st.items():
            if v[0] / short > worst.get(k, (0,))[0]:
                worst[k] = (v[0] / short, v[1], what)
        for j, panel, axis, n, where, t in r.joints():
            a, b, x = r.edge(u, panel, axis, n, where, t)
            if a / short > glue.get(j, (0,))[0]:
                glue[j] = (a / short, x, what)
            if b / short > slide.get(j, (0,))[0]:
                slide[j] = (b / short, x, what)
        move = np.mean([np.linalg.norm((u - u0)[r.arms[s]][:3]) for s in (1, -1)])
        print(f'  {what}: highest stress {st[top][0]:.1f} MPa in the {top}; shoulders move {move:.1f} mm; wheels carry {", ".join(f"{k} {r.R[6 * w + 2]:.0f}" for k, w in r.wheels.items())} N')

    note(u0, 'standing', 1.0)
    for f, nm in (((SHOVE, 0, 0), f'shoved forward {SHOVE:.0f} N at the shoulders'), ((-SHOVE, 0, 0), 'shoved back'), ((0, SHOVE, 0), 'shoved sideways')):
        note(r.run(r.both(f)), nm, SHORT)
    w = n0['fl']
    for what, side in (('a front wheel hits a strip', 0.0), ('the same, shoved sideways until the wheel slides', 0.7)):
        note(u0 + r.jolt({r.wheels['fl']: np.array([-0.5 * BUMP, side * w, BUMP - w, 0, 0, 0])}, r.wheels['rr']), what, SHORT)
    q = Robot(1050.0, arm, 0.0, 400.0)
    st = q.panel_stress(q.run(q.both((simulate.DOOR * 2, 0, 0))))
    k = max(st, key=lambda k: st[k][0])
    print(f'  pulling a door twice as hard as the stiffest, 1.05 m up: highest stress {st[k][0]:.1f} MPa in the {k}')
    print(f'  stresses below are divided by {SHORT} where the load lasts only seconds')
    for k, v in sorted(worst.items(), key=lambda kv: -kv[1][0])[:5]:
        say(f'{k}, stress ({v[2]}, at {v[1]})', v[0], Y_PLY, 'MPa')
    for k, v in sorted(glue.items(), key=lambda kv: -kv[1][0])[:8]:
        say(f'glue, {k}, pulled and pried open ({v[2]})', v[0], Y_GLUE, 'MPa')
    k = max(slide, key=lambda k: slide[k][0])
    say(f'glue, {k}, sliding ({slide[k][2]})', slide[k][0], 2 * Y_GLUE, 'MPa')
    for hh in (1450.0, h):
        q = Robot(hh, arm, LOAD, 600.0)
        v0 = q.run()
        for d, nm in (((50, 0, 0), 'fore and aft'), ((0, 50, 0), 'sideways')):
            v1 = q.run(q.both(d))
            say(f'shoulders at {hh:.0f} mm move under 50 N {nm}', np.mean([np.linalg.norm((v1 - v0)[q.arms[s]][:3]) for s in (1, -1)]), 3.5, 'mm', need=1.0)
        f = q.modes([(w, (0, 1, 2)) for w in q.wheels.values()], 4)
        print(f'  at {hh:.0f} mm it shakes at, Hz: {f.round(1)}')
        say(f'slowest shake with the arms out and loaded at {hh:.0f} mm', float(f[0]), 4.0, 'Hz', higher_is_bad=False, need=1.0)
    for d, m, i, what in (((0, 0, -20), (0, 20 * 600, 0), lambda q: q[2] - q[4] * 600, '2 kg more in one hand 600 mm out, the base lets that hand drop'), ((0, 20, 0), (0, 0, 20 * 600), lambda q: q[1] + q[5] * 600, '20 N sideways on one hand 600 mm out, it moves')):
        say(what, abs(i((r.run([(r.arms[1], d, m)]) - u0)[r.arms[1]])), 8.0, 'mm', need=1.0)
    for rub in (0.75, 0.5):
        class Soft(Robot):
            RUBBER = Robot.RUBBER * rub
        q = Soft(1450.0, arm, LOAD, 600.0)
        v0 = q.run()
        print(f'  with wheel rubber at {Soft.RUBBER:.0f} N/mm instead of {Robot.RUBBER:.0f}: {np.mean([np.linalg.norm((q.run(q.both((50, 0, 0))) - v0)[q.arms[s]][:3]) for s in (1, -1)]):.1f} mm under 50 N at 1450 mm, slowest shake {q.modes([(w, (0, 1, 2)) for w in q.wheels.values()], 1)[0]:.1f} Hz')
    # how stiff one wheel is against the middle of the base, which simulate.py takes as a number
    foot = [n for k, n in r.at.items() if abs(k[2] - r.zd) < 0.1 and xb - 1 < k[0] < xf + 1 and abs(k[1]) < ys + 1]
    free = np.setdiff1d(np.arange(6 * len(r.p)), [6 * n + m for n in foot for m in range(6)])
    f = np.zeros(6 * len(r.p))
    for k in ('fl', 'fr'):
        f[6 * r.wheels[k] + 2] = 1.0
    z = spl.spsolve(r._mat(r.K).tocsc()[np.ix_(free, free)], f[free])
    give = 1 / z[np.searchsorted(free, 6 * r.wheels['fl'] + 2)]
    print(f'  a wheel gives way {give:.0f} N/mm against the middle of the base, simulate.py uses {simulate.GIVE / 1000:.0f}')
    results.append(bool(abs(give / simulate.GIVE * 1000 - 1) < 0.1))
    # one wheel on a bump: how far the base twists before a wheel hangs
    q = Robot(1000.0, arm, 1.0, 300.0)
    q.run()
    m0 = {k: q.R[6 * w + 2] for k, w in q.wheels.items()}
    K0 = q._mat(q.K)
    K = K0.tolil()
    wz = 6 * q.wheels['fl'] + 2
    K[wz, wz] += 1e7
    f = np.zeros(6 * len(q.p))
    f[wz] = 1e7
    fx = [6 * a + m for a in q.wheels.values() for m in (0, 1, 2) if 6 * a + m != wz]
    free = np.setdiff1d(np.arange(len(f)), fx)
    ub = np.zeros(len(f))
    ub[free] = spl.spsolve(K.tocsc()[np.ix_(free, free)], f[free])
    dn = {k: (K0 @ ub)[6 * a + 2] for k, a in q.wheels.items()}
    say('bump under one wheel before another hangs', min(m0[k] / -dn[k] for k in m0 if dn[k] < 0), 1.5, 'mm', higher_is_bad=False, need=1.0)
    return n0


def planted():
    """The same model with the braces left off has to come out worse, and with the square strips left out the glue has to fail, or the checks are not looking."""
    class Bare(Robot):
        def panel(self, name, *a, **k):
            if 'brace' not in name:
                super().panel(name, *a, **k)

    a, b = Robot(D.H_HI, D.ARM['kg'], LOAD, 600.0), Bare(D.H_HI, D.ARM['kg'], LOAD, 600.0)
    out = []
    for q in (a, b):
        v0 = q.run()
        out.append([np.mean([np.linalg.norm((q.run(q.both(d)) - v0)[q.arms[s]][:3]) for s in (1, -1)]) for d in ((50, 0, 0), (0, 50, 0))])
    ok = bool(out[1][0] > 1.05 * out[0][0] and out[1][1] > 1.1 * out[0][1])
    print(f'  planted: braces left off, shoulders move {out[1][0]:.2f} and {out[1][1]:.2f} mm instead of {out[0][0]:.2f} and {out[0][1]:.2f}: {"caught" if ok else "MISSED"}')
    results.append(ok)
    u = a.run() + a.jolt({a.wheels['fl']: np.array([-0.5 * BUMP, 0, BUMP - 150, 0, 0, 0])}, a.wheels['rr'])
    bad = max(a.edge(u, p, ax, n, w, PLY)[0] for _, p, ax, n, w, _ in a.joints())
    print(f'  planted: square strips left out, glue pried open with {bad / SHORT:.1f} MPa: {"caught" if bad / SHORT > Y_GLUE / 1.5 else "MISSED"}')
    results.append(bool(bad / SHORT > Y_GLUE / 1.5))


def sums(n0, arm):
    print(f'SHAFTS, BEARINGS, CHAIN, SCREWS, with {arm} kg arms')
    w0 = max(n0.values())
    W = BUMP
    a, b = D.TRACK - (D.Y_IN - 6), D.Y_OUT + 3.5 - D.TRACK
    L = a + b
    d = 7.5  # an 8 mm REX shaft is 7 across the flats and 8 across the rounds
    Z = np.pi * d**3 / 32
    lip = b - D.HUB['boss']  # the shaft bends hardest where the hub lets go of it
    say(f'motor shaft bending where the hub lets go, a {W:.0f} N bump', W * a / L * lip / Z, Y_STEEL, 'MPa', need=1.1)
    say('motor shaft bending, standing, turning over and over', w0 * a / L * lip / Z, 160.0, 'MPa', need=1.5)
    EI = STEEL['E'] * np.pi * d**4 / 64
    F = 3 * EI * OFF / L**3
    say(f'the same with the outer bearing {OFF} mm off line', (w0 * a / L * lip + F * L * 0.66) / Z, 160.0, 'MPa', need=1.2)
    say(f'outer wheel bearing (608), {W:.0f} N bump', W * a / L, D.BEARING['stat'], 'N')
    say('outer wheel bearing, driving all day', 1.5 * w0 * a / L, D.BEARING['dyn'], 'N', need=3.0)
    say('gearbox bearing, standing, against what a 36 mm planetary gearbox is sold for (120 N at 12 mm out, est)', w0 * b / L + F, 120.0, 'N', need=1.3)
    say('epoxy under the outer bearing, bump', W * a / L / (D.POCKET * D.BEARING['t']), 20.0, 'MPa')
    side = 0.7 * w0
    say('outer rail pushed out by a wheel sliding sideways, its two ties\' four screws pulling out', side * (D.ZW + 24) / 30 / 2, 700.0, 'N')
    say('motor screws in the rail, stalled motor twisting it', D.MOTOR['stall_nm'] * 1000 / (4 * 11.3) / (4 * PLY), 15.0, 'MPa')
    say('hub screws pulling, each (side load at the floor)', side * D.ZW / (2 * 16.0), 3700, 'N')
    hang, H3 = CAR + 2 * (arm + LOAD), CAR + 2 * (arm + 3.0)
    R = simulate.R_LIFT
    jam = simulate.JAM * D.HOIST['stall_nm'] / R
    stall = D.HOIST['stall_nm'] / R
    say('lift chain, caught at twice the load with 3 kg in each hand, against its working load', 2 * H3 * G, D.LINK['work'], 'N')
    say('lift chain, the motor stalled by a jam with the software limit gone, against what snaps it', stall, D.LINK['snap'], 'N', need=2.0)
    k = 1 / (1 / 1500.0 + 800 / 1.5e5)
    say('lift chain, carriage dropped 10 mm onto it, 2 kg in each hand', hang * G * (1 + np.sqrt(1 + 2 * 10 * k / (hang * G))), D.LINK['snap'], 'N', need=2.0)
    beta = np.pi / D.SPROCKET['teeth']
    phi = np.radians(35 - 120 / D.SPROCKET['teeth'])
    ratio = (np.sin(phi) / np.sin(phi + 2 * beta)) ** (D.SPROCKET['teeth'] // 2)
    say('pull on the loose end so the chain can\'t climb the sprocket, at twice the load with 2 kg in each hand', D.TAIL['kg'] * G, 2 * hang * G * ratio / 2, 'N', higher_is_bad=False, need=1.0)
    say('connecting link pin in the corner brace, the jam at the software limit', jam / (2.3 * D.BRACE['t']), 350.0, 'MPa')
    say('corner brace screw, the jam at the software limit prying on it', jam * (D.CAR_BACK - D.LINK_X) / 10, 1500.0, 'N')
    say('lift motor going up with 2 kg in each hand, against its stall', (hang * (G + 0.5) + 16) * R, D.HOIST['stall_nm'], 'N m', need=3.0)
    say('lift motor, the same against its rated torque for a quarter of the time', (hang * G + 16) * R, D.HOIST['rated_nm'], 'N m', need=1.1)
    M = jam * (D.CHEEK + 5) / 2
    say('lift shaft bending, the jam at the software limit', M / Z, Y_STEEL, 'MPa', need=1.5)
    say('lift bearing (608), the same', jam / 2, D.BEARING['stat'], 'N', need=3.0)
    say('two bump blocks against the lid, the jam: the lid\'s screws pulling out of the column, ten of them', jam / 10, 500.0, 'N')
    M2 = 2.0 * 2 * G * (arm * (270 + D.CAR_FRONT - D.COL_X1 + 64) + LOAD * (600 + D.CAR_FRONT - D.COL_X1 + 64)) / 1000
    per = M2 * 1000 / (2 * D.BLOCK_DZ) / 2
    say('rail block load from the arms tipping forward at twice their weight, each', per, D.BLOCK['stat'] / 5, 'N')
    say('block screws, M4 in the block, pulling', per / 2, 1900.0, 'N')
    say('rail screws near the top block, M4 tee nuts pulling through the wood', per, 1500.0, 'N', need=1.2)
    Ma = 2.0 * G * (arm * 270 + LOAD * 600)
    say('arm screws, M5 tee nuts pulling through the carriage panel', Ma / (2 * D.ARM['bolts'] * np.sqrt(2)), 1800.0, 'N')
    n = D.HEAVY['bricks'] if arm > 5 else D.ARM['bricks']
    say('adhesive under the bricks, hard stop at 1 g', (D.BATTERY['kg'] + D.BRICK['kg'] * n) * G / (2 * D.BRICK['size'][0] * D.BRICK['size'][1]), 0.2, 'MPa')


def main():
    print(f'taken as given: plywood {D.PLY} mm thick, {D.E_PLY[0]:.0f} MPa stiff along the face grain and {D.E_PLY[1]:.0f} across it, breaking at {Y_PLY:.0f} MPa, glue at {Y_GLUE:.0f} MPa, the motor shaft at {Y_STEEL:.0f} MPa, the outer wheel bearings within {OFF} mm of the shaft\'s line')
    for name, arm in (('Maker Arms', D.ARM['kg']), ('6.7 kg arms', D.HEAVY['kg'])):
        sums(whole(name, arm), arm)
    planted()
    bad = results.count(False)
    print(f'{len(results)} checks, {bad} failed')
    return bad


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
