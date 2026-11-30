"""The arm, drawn part by part from dims.py. Every part is drawn once in the frame of the link it moves with, and Arm(q).place() puts it where a pose has it."""
from dataclasses import dataclass, field
from functools import lru_cache

import cadquery as cq
import numpy as np

import dims as D
from dims import SERVO as S

X, Y, Z = np.eye(3)


@dataclass
class Part:
    name: str
    kind: str  # print, bought, cut, screw, nut
    link: str
    shape: cq.Shape
    kg: float
    sku: str = ''


@dataclass
class Screw:
    name: str
    d: float
    L: float
    p: np.ndarray  # under the head
    dir: np.ndarray
    through: list
    into: str
    grip: float  # material between the head and the thread
    link: str
    nut: float = 0.0  # its height, 0 when the thread is in a part
    tap: bool = False  # cuts its own thread in plastic
    washer: float = 0.0  # under the nut


HEADS = {2: (3.8, 1.6), 3: (5.7, 1.65), 4: (7.0, 4.0), 5: (8.5, 5.0), 8: (14.0, 4.4)}  # widest, height. M2 pan, M3 and M8 button, the rest socket caps
NUTS = {3: (5.5, 2.4), 4: (7.0, 3.2), 5: (8.0, 4.7), 8: (13.0, 6.8)}


def vec(v):
    return cq.Vector(*map(float, v))


def at(shape, o, u, n):
    """Move a shape drawn at the origin so its x runs along u and its z along n."""
    return shape.moved(cq.Location(cq.Plane(origin=tuple(map(float, o)), xDir=tuple(map(float, u)), normal=tuple(map(float, n)))))


def cyl(o, n, r, L, r_in=0.0):
    s = cq.Solid.makeCylinder(r, L, vec(o), vec(n))
    return s.cut(cq.Solid.makeCylinder(r_in, L, vec(o), vec(n))) if r_in else s


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, vec((x0, y0, z0)))


def yc(x, z, y0, y1, r, r_in=0.0):
    return cyl((x, y0, z), Y, r, y1 - y0, r_in)


def slab(pts, o, u, n, t):
    """A flat shape through these points, t thick along n."""
    return at(cq.Workplane('XY').polyline([tuple(map(float, p)) for p in pts]).close().extrude(t).val(), o, u, n)


def hull(circles, n=40):
    """Points round a string pulled tight over circles (x, y, r)."""
    from scipy.spatial import ConvexHull
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    p = np.concatenate([np.c_[x + r * np.cos(a), y + r * np.sin(a)] for x, y, r in circles])
    return p[ConvexHull(p).vertices]


def xz(pts, y0, y1):
    """A flat shape in x and z, from y0 to y1."""
    return slab([(a, -b) for a, b in pts], (0, y0, 0), X, Y, y1 - y0)


def fuse(*s):
    return s[0].fuse(*s[1:]).clean() if len(s) > 1 else s[0]


def cut(s, *c):
    return s.cut(*c)


def hexa(o, n, flat, h, u=None):
    u = np.array(u if u is not None else (np.cross(n, [1, 0, 0]) if abs(n[0]) < 0.9 else np.cross(n, [0, 1, 0])), float)
    return at(cq.Workplane('XY').polygon(6, flat / np.cos(np.pi / 6)).extrude(h).val(), o, u, n)


@lru_cache(None)
def tooth_line(n, pts=6):
    """One tooth of an involute gear as polar points, first flank then the second."""
    m, a = D.M, np.radians(20)
    r, rb, ra, rf = m * n / 2, m * n / 2 * np.cos(a), m * n / 2 + m, m * n / 2 - 1.25 * m
    inv = lambda x: np.tan(x) - x
    half = np.pi / (2 * n) - D.BACKLASH / (2 * r)
    rr = np.linspace(max(rb, rf), ra, pts)
    th = half + inv(a) - np.array([inv(np.arccos(min(1, rb / x))) for x in rr])
    one = [(rf, th[0] + 0.15 / rf)] + list(zip(rr, th))
    return [(x, -t) for x, t in one] + [(x, t) for x, t in one[::-1]]


SMOOTH = False  # gears without teeth, for the strength sums


def gear(n, t):
    """Flat at z = 0, teeth up to z = t, a tooth pointing along x."""
    if SMOOTH:
        return cyl((0, 0, 0), Z, D.M * n / 2 - 1.25 * D.M, t)
    P = []
    for k in range(n):
        c = 2 * np.pi * k / n
        P += [(r, c + a) for r, a in tooth_line(n)]
    return cq.Workplane('XY').polyline([(r * np.cos(a), r * np.sin(a)) for r, a in P]).close().extrude(t).val()


def rack(x0, x1, pitch, back, t, sign):
    """Teeth along x from x0 to x1 in the z = 0 to t slab, pitch line at y = pitch, body out to y = back. A tooth sits at x = 0."""
    m, w = D.M, np.pi * D.M
    tip, root, hw = pitch - sign * m, pitch + sign * 1.25 * m, w / 4 - D.BACKLASH / 2
    P = []
    for k in range(int(np.ceil(x0 / w)), int(np.floor(x1 / w)) + 1):
        c, tan = k * w, np.tan(np.radians(20))
        if c - hw - 1.25 * m * tan < x0 or c + hw + 1.25 * m * tan > x1:
            continue
        P += [(c - hw - 1.25 * m * tan, root), (c - hw + m * tan, tip), (c + hw - m * tan, tip), (c + hw + 1.25 * m * tan, root)]
    P = [(x0, back), (x0, root)] + P + [(x1, root), (x1, back)]
    return cq.Workplane('XY').polyline(P).close().extrude(t).val()


@lru_cache(None)
def servo_shape(turn=0.0):
    """Output axis along z, horn face at z = 0, motor end toward x. turn is how far its horn is turned, in degrees."""
    f, b, h = S['front'], S['back'], S['half']
    s = box(f, b, -h, h, -S['rear'], -S['case']).fuse(box(6.0, 34.3, -12.0, 12.0, -S['case'] - 1, -S['seat']), box(9.2, 34.0, -6.9, 6.9, -S['case'] - 1, -S['cover']), box(17.8, 29.6, -9.2, 9.2, -S['bump'], -S['rear'] + 1))
    s = s.fuse(cyl((0, 0, -S['case'] - 1), Z, 3.2, S['case'] - 1.5), cyl((0, 0, -S['horn_t']), Z, S['horn_d'] / 2, S['horn_t']))
    for t in np.radians(turn + 90.0 * np.arange(4)):
        s = s.cut(cyl((S['horn_r'] * np.cos(t), S['horn_r'] * np.sin(t), -4), Z, 1.25, 5))
    for x in (S['near'], S['far']):
        for y in (-S['side'], S['side']):
            s = s.cut(cyl((x, y, -14), Z, 0.8, 12))
    return s.clean()


@lru_cache(None)
def pinion_shape():
    """Bolted on the horn at z = 0, teeth from 4.1 up."""
    n = 4.1
    s = fuse(cyl((0, 0, 0), Z, 9.3, n), gear(D.N1, D.PIN_L).moved(cq.Location(vec((0, 0, n)))))
    s = s.cut(cyl((0, 0, 0), Z, 2.2, 40))
    for a, c in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        o = np.array([a, c, 0]) * S['horn_r']
        s = s.cut(cyl(o, Z, 1.65, 40), cyl(o + Z * 17.5, Z, 2.95, 10))
    return s


def seat_cut(o, u, n, t):
    """What a servo takes out of a plate t thick: its horn, its raised cover and four screws. o is on the plate's servo side, n points to the horn."""
    u, n = np.array(u, float), np.array(n, float)
    v = np.cross(n, u)
    c = [cyl(o - n, n, 10.4, t + 2)]
    c.append(at(box(8.6, 34.6, -7.3, 7.3, -1, 1.5), o, u, n))
    for x in (S['near'], S['far']):
        for y in (-S['side'], S['side']):
            p = o + u * x + v * y
            c += [cyl(p - n, n, 1.2, t + 2), cyl(p + n * 2.5, n, 2.2, t)]
    return c


def rim(o, u, n, h=5.0):
    """A low wall round the servo's motor end that takes its turning force."""
    s = box(5.0, S['back'] + 3.3, -S['half'] - 3.2, S['half'] + 3.2, -h, 0.5).cut(box(0, S['back'] + 0.3, -S['half'] - 0.2, S['half'] + 0.2, -h - 1, 1))
    return at(s, o, u, n)


class Arm:
    """All parts in their links' frames."""

    def __init__(self):
        self.parts, self.screws = {}, []
        self.base()
        self.head()
        self.upper()
        self.crank()
        self.fore()
        self.roll()
        self.cradle()
        self.hand()
        self.fasten()

    # --- adding things
    def add(self, name, kind, link, shape, kg, sku=''):
        self.parts[name] = Part(name, kind, link, shape, kg, sku or name)

    def prt(self, name, link, shape, sku=''):
        """A printed part, weighed as four walls of 0.45 mm and a third of the rest filled."""
        shape = shape.clean()
        shell = min(shape.Volume(), shape.Area() * 1.8)
        self.add(name, 'print', link, shape, D.PETG * (shell + 0.33 * (shape.Volume() - shell)), sku or name)

    def servo(self, name, link, o, u, n, turn=0.0):
        """o on the mounting plane, u toward the motor end, n toward the horn. Returns the middle of the horn's face."""
        o, u, n = (np.array(v, float) for v in (o, u, n))
        self.add(name, 'bought', link, at(servo_shape(turn), o + n * S['seat'], u, n), S['kg'], 'STS3215 C018')
        return o + n * S['seat']

    def seat(self, name, plate, link, o, u, n):
        u, n = np.array(u, float), np.array(n, float)
        v, o = np.cross(n, u), np.array(o, float)
        for x in (S['near'], S['far']):
            for y in (-S['side'], S['side']):
                self.screw(2, 6, o + u * x + v * y + n * 2.5, -n, [plate], name, 2.5, link)

    def pinion(self, name, servo, link, h, n, turn=0.0):
        """h is the middle of the horn's face. turn is where one of its teeth points."""
        n = np.array(n, float)
        u0 = np.cross(n, X) if abs(n[0]) < 0.9 else np.cross(n, Y)
        u0 /= np.linalg.norm(u0)
        v0 = np.cross(n, u0)
        u = np.cos(turn) * u0 + np.sin(turn) * v0
        self.prt(name, link, at(pinion_shape(), h, u, n), 'pinion')
        for a in (u, -u, np.cross(n, u), -np.cross(n, u)):
            self.screw(3, 20, h + n * 17.5 + a * S['horn_r'], -n, [name], servo, 17.5, link)

    def screw(self, d, L, p, dir, through, into, grip, link, nut=False, tap=False, washer=0.0):
        s = Screw(f'M{d}x{L:g} #{len(self.screws)}', d, float(L), np.array(p, float), np.array(dir, float), list(through), into, float(grip + washer), link, NUTS[d][1] if nut else 0.0, tap, washer)
        self.screws.append(s)

    def fasten(self):
        """Draw every screw and nut, and make the nuts' pockets nothing: those are cut in the parts."""
        for s in self.screws:
            w, h = HEADS[s.d]
            grub = s.into == 'set' and s.d == 5
            shape = cyl(s.p, s.dir, s.d / 2, s.L) if grub else cyl(s.p - s.dir * h, s.dir, w / 2, h).fuse(cyl(s.p, s.dir, s.d / 2, s.L))
            self.add(s.name, 'screw', s.link, shape, 7.85e-6 * shape.Volume(), s.name.split(' #')[0] + (' tapping' if s.d == 2 else ' set' if grub else ''))
            if s.nut:
                f, t = NUTS[s.d]
                n = hexa(s.p + s.dir * s.grip, s.dir, f, t).cut(cyl(s.p, s.dir, s.d / 2, s.L))
                self.add(f'nut {s.name}', 'nut', s.link, n, 7.85e-6 * n.Volume(), f'M{s.d} nut')
            if s.washer:
                w = cyl(s.p + s.dir * (s.grip - s.washer), s.dir, s.d, s.washer, s.d / 2 + 0.15)
                self.add(f'washer {s.name}', 'nut', s.link, w, 7.85e-6 * w.Volume(), f'M{s.d} washer')

    def bearing(self, name, link, sku, b, o, n):
        self.add(name, 'bought', link, cyl(o, n, b['od'] / 2, b['t'], b['bore'] / 2), b['kg'], sku)

    # --- what stays put: the bracket on the panel
    def base(self):
        L, zc, k = 'base', -D.DROP, D.KFL
        x0, xf = -D.TO_AXIS, -D.TO_AXIS + D.FLANGE
        (zl, zt), (l0, l1), q, zp = D.TOP, D.LOW, D.PANEL_R, D.TOP[0] - D.PAD
        fl = slab(hull([(q, 0, 13), (-q, 0, 13), (0, q, 13), (0, -q, 13)]), (x0, 0, zc), Y, X, D.FLANGE)
        top = fuse(box(x0, -8, -71, 71, zl, zt), slab(hull([(-10, 45, 5), (-10, -45, 5), (12, 0, 25)]), (0, 0, zl), X, Z, zt - zl))
        ribs = [box(xf - 1, 14, s * 27 - 4, s * 27 + 4, l0, zl + 1) for s in (1, -1)]
        ribs += [xz([(xf - 1, D.FLOOR[0] - 2), (-78, D.FLOOR[0] - 2), (-56, zt - 1), (xf - 1, zt - 1)], s * 14 - 3, s * 14 + 3) for s in (1, -1)] + [box(xf - 1, xf + 2.5, -20, 20, zt - 1, zc + q + 10)]
        ribs += [xz([(xf - 1, zc - q - 8), (xf + 4, zc - q - 8), (-42, l0 + 1), (xf - 1, l0 + 1)], s * 14 - 3, s * 14 + 3) for s in (1, -1)]
        pad = slab(hull([(k['bolts'] / 2, 0, 8), (-k['bolts'] / 2, 0, 8), (0, 0, 19.5)]), (0, 0, zp), X, Z, D.PAD + 1)
        low = slab(hull([(x0 + 8, 27, 3), (x0 + 8, -27, 3), (8, 0, 27)]), (0, 0, l0), X, Z, l1 - l0)
        c = [cyl((x0 - 1, y, zc + z), X, 2.75, 60) for y, z in ((q, 0), (-q, 0), (0, q), (0, -q))]
        c += [cyl((xf - 5, 0, zc + q), X, 5.2, 60), cyl((0, 0, -200), Z, 11, 200)]
        c += [cyl((s * k['bolts'] / 2, 0, -200), Z, 2.75, 200) for s in (1, -1)] + [cyl((s * k['bolts'] / 2, 0, zt - 5.2), Z, 4.6, 20) for s in (1, -1)]
        seats = []
        for s, m in ((1, 'l'), (-1, 'r')):
            o = np.array([-D.UP_T * np.cos(D.PHI_T), s * D.UP_T * np.sin(D.PHI_T), zl])
            seats.append((f'turn servo {m}', o))
            c += seat_cut(o, -X, Z, zt - zl)
        self.prt('bracket', L, cut(fuse(fl, top, *ribs, low, pad), *c))
        for n, o in seats:
            h = self.servo(n, L, o, -X, Z)
            self.seat(n, 'bracket', L, o, -X, Z)
            self.pinion(n.replace('servo', 'pinion'), n, L, h, Z)
        fr = cq.Workplane('XY').polyline([tuple(p) for p in hull([(k['bolts'] / 2, 0, 7.5), (-k['bolts'] / 2, 0, 7.5), (0, 0, k['W'] / 2)])]).close().extrude(k['t']).val()
        fr = fr.fuse(cyl((0, 0, 0), Z, k['d'] / 2, k['H'])).cut(cyl((0, 0, -1), Z, k['bore'] / 2, 30), *[cyl((s * k['bolts'] / 2, 0, -1), Z, k['hole'] / 2, 20) for s in (1, -1)])
        for nm, z, zs in (('top', zp, zt - 5.2), ('low', l0, l1)):
            self.add(f'turn bearing {nm}', 'bought', L, at(fr, (0, 0, z), X, -Z), k['kg'], 'KFL12')
            for e in (1, -1):
                g = zs - z + k['t']
                self.screw(5, 20 if g < 15 else 25, (e * k['bolts'] / 2, 0, zs), -Z, ['bracket', f'turn bearing {nm}'], 'nut', g, L, nut=True, washer=1.0)
        for y, z in ((q, 0), (-q, 0), (0, q), (0, -q)):
            g = D.FLANGE - (5 if z > 0 else 0)
            self.screw(5, 45, (x0 + g, y, zc + z), -X, ['bracket'], 'panel', g, L)

    # --- what turns: floor with its gear, two cheeks, a tie
    def head(self):
        L, o, y0 = 'head', D.OFF, D.Y0
        f0, f1 = D.FLOOR
        l0, l1, r0, r1 = D.CL[0] + y0, D.CL[1] + y0, D.CR[0] + y0, D.CR[1] + y0
        spots = [(x, y) for x in (-15, 22, o + 5) for y in (l0 - 6, r1 + 6)]
        s = fuse(box(o - 80, o + 14, r1, l0, f0, f1), gear(D.N_TURN, D.FACE + 0.1).moved(cq.Location(vec((0, 0, D.GC[0])))), cyl((0, 0, f1 - 1), Z, 16, 17), box(-27, 0, -9, 9, f1 - 1, f1 + 16), box(2, 10, r1 + 12.5, l0 - 12.5, f1 - 1, f1 + 15), box(32, 41, r1 + 12.5, l0 - 12.5, f1 - 1, f1 + 9))
        c = [cyl((0, 0, -200), Z, 6.05, 250), box(-40, 0, -1, 1, f1 + 0.5, 0), box(o - 10, o + 30, y0 - 36, y0 + 15, f0 + 0.15, 0), box(o - 5, o + 30, y0 - 36, y0 + 15, f0 - 1, 0), cyl((-21, -50, f1 + 10.2), Y, 2.2, 100), hexa((-21, 5.5, f1 + 10.2), Y, 7.2, 60)]
        for x, y in spots:
            deep = np.hypot(x, y) < D.R[D.N_TURN] + 4
            c += [cyl((x, y, f0 - 30), Z, 2.2, 60)] + [cyl((x, y, f0 - 30), Z, 3.8, 26.0 if deep else 34.2)]
            self.screw(4, 25 if deep else 16, (x, y, f0 + (-4 if deep else 4.2)), Z, ['floor', f'cheek {"l" if y > y0 else "r"}'], 'nut', f1 + 4 - f0 + (4 if deep else -4.2), L, nut=True)
        self.prt('floor', L, cut(s, *c))
        self.screw(4, 20, (-21, -9, f1 + 10.2), Y, ['floor'], 'nut', 14.5, L, nut=True)
        self.add('turn shaft', 'cut', L, cyl((0, 0, f1 + 15 - D.TURN_L), Z, 6.0, D.TURN_L), D.ROD12 * D.TURN_L, '12 mm rod')
        for m, kind, y_in, y_out, n, R, ph in (('l', 'lift', l0, l1, Y, D.UP_A, D.PHI_L), ('r', 'elbow', r1, r0, -Y, D.UP_B, D.PHI_R)):
            sg, lo, hi, t = n[1], min(y_in, y_out), max(y_in, y_out), abs(y_out - y_in)
            xs, zt = o - R * np.cos(ph), R * np.sin(ph) + S['back'] + 3.3
            xb, xt = xs - S['half'] - 3.2, xs + S['half'] + 3.2
            solids = [xz(hull([(xb + 1, f1 + 1, 1), (o + 13, f1 + 1, 1), (o + 4, 8, 10), (xt - 1, zt - 1, 1), (xb + 1, zt - 1, 1)]), lo, hi), box(o - 80, o + 14, *sorted((y_in, y_in - sg * 12)), f1, f1 + 8), box(o - 87, xb + 5, lo, hi, -15, 15)]
            c = [yc(o, 0, lo - 1, hi + 1, 4.05)]
            seats = []
            for up, w in ((1, 'top'), (-1, 'low')):
                a = np.array([xs, y_out, up * R * np.sin(ph)])
                seats.append((f'{kind} servo {w}', a, up))
                solids.append(rim(a, up * Z, -n))
                c += seat_cut(a, up * Z, -n, t)
            for x, y in spots:
                if (y - y0) * sg > 0:
                    c += [cyl((x, y, f1 - 1), Z, 2.2, 30), hexa((x, y, f1 + 4), Z, 7.2, 6)]
            c += [cyl((o, y_out + sg, z), -n, 1.3, t + 2) for z in (9, -9)] + [cyl((o - 79, y_out + sg, z), -n, 2.2, 20) for z in (8, -8)]
            self.prt(f'cheek {m}', L, cut(fuse(*solids), *c))
            cap = fuse(*[yc(o, z, *sorted((y_out, y_out + sg * 2.5)), 3.6) for z in (9, -9)], box(o - 3.6, o + 3.6, *sorted((y_out, y_out + sg * 2.5)), -9, 9), yc(o, 0, *sorted((y_out, y_out + sg * 2.5)), 6))
            self.prt(f'cap {m}', L, cut(cap, *[yc(o, z, lo - 9, hi + 9, 1.7) for z in (9, -9)]), 'cap')
            for z in (9, -9):
                self.screw(3, 8, (o, y_out + sg * 2.5, z), -n, [f'cap {m}'], f'cheek {m}', 2.5, L, tap=True)
                self.screw(4, 20, (o - 79, y_out, z * 8 / 9), -n, [f'cheek {m}'], 'tie', t, L, tap=True)
            for nm, a, up in seats:
                h = self.servo(nm, L, a, up * Z, -n)
                self.seat(nm, f'cheek {m}', L, a, up * Z, -n)
                self.pinion(nm.replace('servo', 'pinion'), nm, L, h, -n)
        self.prt('tie', L, cut(box(o - 87, o - 72, r1, l0, -15, 15), *[cyl((o - 79, y, z), d, 1.7, 16) for z in (8, -8) for y, d in ((l0 + 1, -Y), (r1 - 1, Y))]))
        self.add('lift shaft', 'cut', L, yc(o, 0, r0, l1, 4.0), D.ROD8 * (l1 - r0), '8 mm rod')

    # --- the upper arm. x along it, the lift axis at the origin, the elbow at x = UPPER
    def upper(self):
        L, h, w, e, t = 'upper', D.HUB, D.TUBE['w'] / 2, D.UPPER, D.TUBE
        hz, bolts = w + 4.5, (40, 80, 222, 256)
        ga = at(gear(D.N_LIFT, D.FACE), (0, D.GA[0], 0), X, Y)
        hub = fuse(ga, yc(0, 0, -h, h + 0.1, hz), box(0, 92, -h, h, -hz, hz))
        tongue = fuse(box(208, e - 20, -h + 0.5, h - 0.5, -hz, hz), xz(hull([(e, 0, 14.5), (e - 22, 13, 4), (e - 22, -13, 4)]), -15, 15))
        sock = [box(27, 271, -w - 0.1, w + 0.1, -w - 0.1, w + 0.1)]
        for x in bolts:
            sock += [cyl((x, 0, -60), Z, 2.7, 120), hexa((x, 0, -hz - 20), Z, 8.2, 24.2)]
            self.screw(5, 35, (x, 0, hz), -Z, ['hub' if x < 150 else 'tongue', 'tube'], 'nut', 2 * hz - 4.2, L, nut=True)
        c = [yc(0, 0, -50, 50, 5.6), yc(0, 0, D.GA[1] - 7, D.GA[1] + 1, 11.0), yc(0, 0, -h - 1, -h + 7, 11.0)]
        c += [yc(40 * np.cos(a), 40 * np.sin(a), D.GA[0] + 0.1, D.GA[1] + 1, 11.5) for a in np.radians(range(50, 320, 44))]
        self.prt('hub', L, cut(hub, *sock, *c))
        c = [yc(e, 0, -50, 50, 5.6), yc(e, 0, 8, 16, 11.0), yc(e, 0, -16, -8, 11.0)]
        self.prt('tongue', L, cut(tongue, *sock, *c))
        tb = box(28, 270, -w, w, -w, w).cut(box(0, 400, -w + t['t'], w - t['t'], -w + t['t'], w - t['t']), *[cyl((x, 0, -60), Z, 2.6, 120) for x in bolts])
        self.add('tube', 'cut', L, tb, t['kg_m'] * 0.242, '1 in tube')
        for nm, x, y in (('hub bearing l', 0, D.GA[1] - 7), ('hub bearing r', 0, -h), ('elbow bearing l', e, 8), ('elbow bearing r', e, -15)):
            self.bearing(nm, L, '608ZZ', D.B608, (x, y, 0), Y)

    # --- the gear that turns the forearm. x points the way the forearm does
    def crank(self):
        L, (y0, y1), k = 'crank', D.GB, D.CRANK
        px, pz = k * np.cos(D.GAMMA), k * np.sin(D.GAMMA)
        s = fuse(at(gear(D.N_ELBOW, D.FACE), (0, y0, 0), X, Y), yc(px, pz, y1 - 1, D.EYE[0] + 0.3, 6.2), yc(0, 0, y1 - 1, -18.0, 13.5))
        c = [yc(0, 0, y0 - 1, 0, 5.6), yc(0, 0, y0 - 1, y0 + 7, 11.0), yc(0, 0, -25.0, 0, 11.0), yc(px, pz, y0 - 1, 0, 4.1), hexa((px, y0 - 1, pz), Y, 13.3, 9.3)]
        c += [yc(k * np.cos(a), k * np.sin(a), y0 - 1, y1 + 1, 11.0) for a in D.GAMMA + np.radians(np.arange(45, 320, 45))]
        self.prt('crank gear', L, cut(s, *c))
        self.bearing('crank bearing l', L, '608ZZ', D.B608, (0, -25.0, 0), Y)
        self.bearing('crank bearing r', L, '608ZZ', D.B608, (0, y0, 0), Y)
        self.screw(8, 25, (px, D.EYE[0] + 7.5, pz), -Y, ['eye bearing near', 'crank gear'], 'nut', D.EYE[0] + 7.5 - (y0 + 8.3), L, nut=True)
        # the link, x along it, its near pin at the origin
        L, (e0, e1), n = 'link', D.EYE, D.UPPER
        for nm, x, f in (('near', 0, 1), ('far', n, -1)):
            eye = fuse(yc(x, 0, e0, e1, 14.5), box(*sorted((x + f * 8, x + f * 28)), -30, -17.8, -7, 7))
            eye = cut(eye, yc(x, 0, e0 - 1, e1 + 2, 9.4), yc(x, 0, e0 + 0.5, e1 + 2, 11.0), cyl((x + f * 13, -24, 0), f * X, 3.5, 30))
            self.prt(f'eye {nm}', L, eye, 'eye')
            self.bearing(f'eye bearing {nm}', L, '608ZZ', D.B608, (x, e0 + 0.5, 0), Y)
        self.add('link rod', 'cut', L, cyl((14, -24, 0), X, 4.0, n - 28), D.M8ROD * (n - 28), 'M8 threaded rod')

    # --- the forearm. x along it from the elbow
    def fore(self):
        L, k, (a, b) = 'fore', D.CRANK, D.SLEEVE
        (l0, l1), (r0, r1), up = D.FK_L, D.FK_R, M42
        px, pz = k * np.cos(D.GAMMA), k * np.sin(D.GAMMA)
        o = np.array([112.0, 0.0, up])
        s = fuse(xz(hull([(0, 0, 13.5), (a + 2, 0, 13)]), l0, l1), xz(hull([(0, 0, 13.5), (px, pz, 11), (a + 2, 0, 13)]), r0, r1), box(a, a + 30, r0, l1, -13, 13), cyl((a, 0, 0), X, 14, b - a),
                 yc(px, pz, r1 - 1, D.EYE[0] + 0.3, 6.2), slab(hull([(-36, up - 12, 3), (-36, up + 12, 3), (11, up + 12, 3), (11, up - 12, 3), (0, 0, 14)]), o * X, Y, X, 7), box(a + 2, 113, -3.5, 3.5, 8, up - S['half'] - 0.8), rim(o, -Y, X))
        c = [cyl((a - 1, 0, 0), X, 5.2, 80), cyl((a - 1, 0, 0), X, 8.0, 6), cyl((b - 5, 0, 0), X, 8.0, 6), yc(0, 0, -60, 60, 4.05), yc(px, pz, -60, 0, 4.1), hexa((px, r0 - 1, pz), Y, 13.3, 7.5), *seat_cut(o, -Y, X, 7)]
        c += [yc(0, z, *y, 1.3) for z in (9, -9) for y in ((l0 - 1, l1 + 1), (r0 - 1, r1 + 1))] + [yc(px, pz, 0, 60, 3.2)]
        self.prt('elbow spacer', L, yc(0, 0, r1, -15.0, 5.5, 4.1))
        self.prt('fork', L, cut(s, *c))
        self.bearing('roll bearing near', L, '688ZZ', D.B688, (a, 0, 0), X)
        self.bearing('roll bearing far', L, '688ZZ', D.B688, (b - 5, 0, 0), X)
        self.add('elbow shaft', 'cut', L, yc(0, 0, r0, l1, 4.0), D.ROD8 * (l1 - r0), '8 mm rod')
        for m, y, sg in (('l', l1, 1), ('r', r0, -1)):
            q = sorted((y, y + sg * 2.5))
            cap = fuse(*[yc(0, z, *q, 3.6) for z in (9, -9)], box(-3.6, 3.6, *q, -9, 9), yc(0, 0, *q, 6))
            self.prt(f'elbow cap {m}', L, cut(cap, *[yc(0, z, -60, 60, 1.7) for z in (9, -9)]), 'cap')
            for z in (9, -9):
                self.screw(3, 8, (0, y + sg * 2.5, z), -sg * Y, [f'elbow cap {m}'], 'fork', 2.5, L, tap=True)
        self.screw(8, 16, (px, D.EYE[0] + 7.5, pz), -Y, ['eye bearing far', 'fork'], 'nut', D.EYE[0] + 7.5 - (r0 + 6.5), L, nut=True)
        h = self.servo('roll servo', L, o, -Y, X)
        self.seat('roll servo', 'fork', L, o, -Y, X)
        self.pinion('roll pinion', 'roll servo', L, h, X)

    # --- what the forearm rolls. x along the forearm from the elbow
    def roll(self):
        L, (a, b), y1, s0 = 'roll', D.GD, D.YOKE0, D.BEND_S
        (la, lb), (ra, rb), w = D.Y_LA, D.Y_RA, D.FORE
        g = fuse(at(gear(D.N_ROLL, D.FACE), (a, 0, 0), Y, X), cyl((a - 1.8, 0, 0), X, 5.4, 3))
        spots = [(20 * np.cos(t), 20 * np.sin(t)) for t in np.radians((45, 135, 225, 315))]
        c = [cyl((a - 9, 0, 0), X, 4.02, 80)] + [cyl((a - 1, y, z), X, 2.2, 80) for y, z in spots]
        self.prt('roll gear', L, cut(g, *c, *[cyl((a - 1, y, z), X, 3.8, 5.5) for y, z in spots]))
        o = np.array([s0, 12.0, 0.0])
        s = fuse(box(b + 2, y1, ra, lb, -18, 18), cyl((b, 0, 0), X, 26, 3), xz(hull([(b + 8, 0, 4), (b + 8, 14, 4), (b + 8, -14, 4), (168, 14, 6), (168, -14, 6), (206, 14, 6), (206, -14, 6), (w, 0, 11)]), la, lb), xz(hull([(b + 8, 14, 4), (b + 8, -14, 4), (170, 12, 6), (170, -12, 6), (w, 0, 11)]), ra, rb),
                 box(y1 - 1, s0 + 8, 12, 19, -16, 16), box(y1 - 1, s0 - 15, 12, la + 1, 13, 17), box(y1 - 1, s0 - 15, 12, la + 1, -17, -13))
        c = c[:1] + [cyl((a - 1, y, z), X, 2.2, 31.5) for y, z in spots] + [box(b + 11.9, b + 15.4, y - 3.65, y + 3.65, *sorted((z - np.sign(z) * 4.3, np.sign(z) * 19))) for y, z in spots]
        c += [cyl((b + 9, 0, 0), Z, 2.7, 60), hexa((b + 9, 0, 6.5), Z, 8.3, 5.2), box(b + 9 - 4.2, b + 9 + 4.2, 0, 40, 6.5, 11.7)]
        c += [yc(w, 0, la - 1, la + 5, 8.0), yc(w, 0, la, lb + 1, 5.5), yc(w, 0, rb - 5, rb + 1, 8.0), yc(w, 0, ra - 1, rb, 5.5), *seat_cut(o, -X, Y, 7), yc(s0, 0, la - 1, lb + 1, 14.2), yc(w, 0, -22, 13.4, 40.5)] + [yc(s0 - S['far'], z, la - 1, lb + 1, 2.6) for z in (S['side'], -S['side'])]
        self.prt('yoke', L, cut(s, *c))
        for y, z in spots:
            self.screw(4, 25, (a + 4.5, y, z), X, ['roll gear', 'yoke'], 'nut', b + 12 - a - 4.5, L, nut=True)
        self.screw(5, 12, (b + 9, 0, 15.9), -Z, ['yoke'], 'set', 4.7, L)
        self.add('roll shaft', 'cut', L, cyl((47, 0, 0), X, 4.0, y1 - 47), D.ROD8 * (y1 - 47), '8 mm rod')
        col = cut(fuse(cyl((47.5, 0, 0), X, 11.5, 8), cyl((55, 0, 0), X, 5.4, 1.9)), cyl((40, 0, 0), X, 4.02, 30), cyl((51.5, 0, 0), Z, 2.7, 30), box(51.5 - 4.2, 51.5 + 4.2, -4.2, 20, 4.4, 9.4))
        self.prt('collar', L, col)
        self.screw(5, 8, (51.5, 0, 11.9), -Z, ['collar'], 'set', 2.8, L)
        self.bearing('bend bearing l', L, '625-2RS', D.B625, (w, la, 0), Y)
        self.bearing('bend bearing r', L, '625-2RS', D.B625, (w, rb - 5, 0), Y)
        h = self.servo('bend servo', L, o, -X, Y)
        self.seat('bend servo', 'yoke', L, o, -X, Y)
        self.pinion('bend pinion', 'bend servo', L, h, Y)

    # --- what the wrist bends, holding the last servo. x out along the hand from the bend axis
    def cradle(self):
        L, (g0, g1), hx = 'cradle', D.GE, D.HORN_X
        o = np.array([hx - S['seat'], 0.0, 0.0])
        rr = D.R[D.N_BEND]
        sec = at(gear(D.N_BEND, g1 - g0), (0, g1, 0), X, -Y)
        keep = xz([(0, 0)] + [(60 * np.cos(a), 60 * np.sin(a)) for a in np.radians(np.linspace(70, 290, 45))], 10, 40)
        s = fuse(sec.intersect(keep), yc(0, 0, 13.0, g1, 12), yc(0, 0, g1 - 1, D.Y_LA[0] - 0.1, 4.5), box(-14, o[0] + 0.5, 13.0, 18.5, -21, 13), box(-14, o[0] + 0.5, -18.5, -13.0, -21, 13), yc(0, 0, -24.6, -13.0, 8.5), yc(0, 0, D.Y_RA[1] + 0.05, -20.0, 4.5),
                 slab(hull([(0, 0, 21.5), (-17.5, -32.5, 1), (17.5, -32.5, 1)]), o, Y, X, 4.2), cyl((o[0], 0, 0), X, 21.5, 11.0))
        c = [cyl((o[0] + 4.2, 0, 0), X, D.B6805['od'] / 2, 20), *seat_cut(o, -Z, X, 4.2), yc(0, 0, -60, 60, 2.7), hexa((0, 12, 0), Y, 8.3, 6.9), hexa((0, -12, 0), -Y, 8.3, 7.0)]
        c += [cyl((o[0] + 2.2, y, -x), X, 2.2, 30) for y in (-S['side'], S['side']) for x in (S['near'], S['far'])]
        self.prt('cradle', L, cut(s, *c))
        self.screw(5, 25, (0, D.Y_LA[0] + 5, 0), -Y, ['bend bearing l', 'cradle'], 'nut', D.Y_LA[0] + 5 - 18.9, L, nut=True)
        self.screw(5, 16, (0, D.Y_RA[1] - 5, 0), Y, ['bend bearing r', 'cradle'], 'nut', -19.0 - D.Y_RA[1] + 5, L, nut=True)
        self.servo('hand servo', L, o, -Z, X, 45.0)
        for x in (S['near'], S['far']):
            for y in (-S['side'], S['side']):
                self.screw(2, 6, o + np.array([2.2, y, -x]), -X, ['cradle'], 'hand servo', 2.2, L)
        self.bearing('hand bearing', L, '6805-2RS', D.B6805, (o[0] + 4.2, 0, 0), X)

    # --- the palm and fingers. x out along the hand from the bend axis
    def hand(self):
        L, hx, p, gx, rx = 'hand', D.HORN_X, D.PALM_X, D.GRIP_X, D.ROD_X
        z0, z1 = 6.0, 13.0
        o = np.array([gx, 0.0, z0])
        s = fuse(cyl((hx, 0, 0), X, 9.6, 4), cyl((hx + 1.4, 0, 0), X, 12.45, p - hx), box(p, p + 6, -27, 27, -27, z1), box(p, gx + 12, -44, 44, z0, z1), *[fuse(slab(hull([(p + 12, sg * 40, 4), (gx + 8, sg * 40, 4), (60, sg * 71, 5), (rx + 5, sg * 71, 5)]), (0, 0, z0), X, Z, z1 - z0), box(rx - 10, rx + 10, *sorted((sg * 66, sg * 76)), -9, z1)) for sg in (1, -1)],
                 *[slab(hull(h), (0, 0, -9), X, Z, z0 + 10) for sg in (1, -1) for h in ([(p + 3, sg * 27, 3), (p + 3, sg * 42, 3)], [(p + 3, sg * 42, 3), (62, sg * 73, 3)])],
                 *[cyl((gx, y, z1 - 1), Z, 4.5, 17.2) for y in (20, -20)], *[box(p + 5, gx - 13, *sorted((sg * 23, sg * 27)), -20, z0 + 1) for sg in (1, -1)])
        c = [box(gx + 12.6, 200, -66, 66, -50, 50), *seat_cut(o, -Y, Z, z1 - z0), yc(rx, 0, -90, 90, 4.05)]
        c += [cyl((gx, y, z1 + 2), Z, 1.3, 30) for y in (20, -20)]
        for t in np.radians((45, 135, 225, 315)):
            q = S['horn_r'] * np.array([0, np.cos(t), np.sin(t)])
            c += [cyl(q, X, 1.65, 60), cyl(q + X * (hx + 5.5), X, 3.0, 30)]
            self.screw(3, 8, q + X * (hx + 5.5), -X, ['palm'], 'hand servo', 5.5, L)
        for sg in (1, -1):  # screws that pinch the rod
            c += [cyl((rx, sg * 71, -20), Z, 1.3, 20)]
            self.screw(3, 6, (rx, sg * 71, -10.1), Z, ['palm'], 'set', 1.1, L)
        self.prt('palm', L, cut(s, *c))
        h = self.servo('grip servo', L, o, -Y, Z)
        self.seat('grip servo', 'palm', L, o, -Y, Z)
        self.pinion('grip pinion', 'grip servo', L, h, Z)
        zc = z1 + 16.2
        cov = fuse(box(gx - 19, gx + 19, -11, 11, zc, zc + 2.4), box(gx - 6, gx + 6, -25, 25, zc, zc + 2.4))
        self.prt('cover', L, cut(cov, *[cyl((gx, y, zc - 1), Z, 1.7, 9) for y in (20, -20)], *[cyl((gx, y, zc + 0.7), Z, 3.2, 9) for y in (20, -20)]))
        for y in (20, -20):
            self.screw(3, 10, (gx, y, zc + 0.7), -Z, ['cover'], 'palm', 0.7, L, tap=True)
        self.add('grip rod', 'cut', L, yc(rx, 0, -75, 75, 4.0), D.ROD8 * 150, '8 mm rod, 150')
        r0, r1 = z1 + 2, z1 + 14
        for sg, m in ((1, 'l'), (-1, 'r')):
            F = f'finger {m}'
            f = lambda a, b: sorted((sg * a, sg * b))
            blk = box(rx - 10.5, rx + 10.5, *f(0.4, 26.4), -10.5, 10.5)
            bl = xz([(rx + 10, -10.5), (D.HAND + 20, -6), (D.HAND + 20, 6), (rx + 10, 10.5)], *f(2.3, 13.4))
            if sg > 0:
                rk = at(rack(-49, 26, 0, -7, r1 - r0, -1), (gx + 12, 0, r0), Y, Z)
                s = fuse(blk, bl, rk, box(gx + 15, gx + 19, 0.4, 26, 9, r0 + 1))
            else:
                rk = at(rack(-26, 49, 0, 7, r1 - r0, 1), (gx - 12, 0, r0), Y, Z)
                s = fuse(blk, bl, rk, box(rx - 2, rx + 8, -26, -14, 9, 38), box(gx - 19, rx + 8, -26, -14, 32.2, 38), box(gx - 19, gx - 14.4, -26, -14, r0, 38))
            self.prt(F, F, cut(s, yc(rx, 0, -60, 60, 5.0), yc(rx, 0, *f(1.4, 25.4), D.LM8['od'] / 2)))
            self.add(f'slide {m}', 'bought', F, yc(rx, 0, *f(1.4, 25.4), D.LM8['od'] / 2, 4.0), D.LM8['kg'], 'LM8UU')
            self.add(f'pad {m}', 'bought', F, box(D.HAND - 22, D.HAND + 18, *f(0.4, 2.3), -6, 6), 0.002, 'rubber pad')


M42 = D.M * (D.N1 + D.N_ROLL) / 2


# --- where every link is for a pose
def rot(ax, t):
    c, s = np.cos(t), np.sin(t)
    return np.array({'x': [[1, 0, 0], [0, c, -s], [0, s, c]], 'y': [[c, 0, s], [0, 1, 0], [-s, 0, c]], 'z': [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[ax])


def frames(q, grip=0.0):
    """Link name to (3x3, point). q is the six joints, positive lift is down, the third is how far the elbow is bent."""
    f, I = {}, np.eye(3)
    th, ph = -q[1], -(q[1] + q[2])
    f['base'] = (I, np.zeros(3))
    H = rot('z', q[0])
    f['head'] = (H, np.zeros(3))
    p2 = H @ np.array([D.OFF, D.Y0, 0])
    U, C = H @ rot('y', -th), H @ rot('y', -ph)
    f['upper'], f['crank'] = (U, p2), (C, p2)
    f['link'] = (U, p2 + C @ (D.CRANK * np.array([np.cos(D.GAMMA), 0, np.sin(D.GAMMA)])))
    p3 = p2 + U @ np.array([D.UPPER, 0, 0])
    f['fore'] = (C, p3)
    W = C @ rot('x', q[3])
    f['roll'] = (W, p3)
    p5 = p3 + C @ np.array([D.FORE, 0, 0])
    K = W @ rot('y', q[4])
    f['cradle'] = (K, p5)
    G = K @ rot('x', q[5])
    f['hand'] = (G, p5)
    f['finger l'], f['finger r'] = (G, p5 + G @ np.array([0, grip, 0])), (G, p5 - G @ np.array([0, grip, 0]))
    return f


def loc(R, p):
    return cq.Location(cq.Plane(origin=tuple(map(float, p)), xDir=tuple(map(float, R[:, 0])), normal=tuple(map(float, R[:, 2]))))


def place(arm, q, grip=0.0, skip=()):
    """Every part where the pose puts it."""
    F = {k: loc(*v) for k, v in frames(q, grip).items()}
    return [Part(p.name, p.kind, p.link, p.shape.moved(F[p.link]), p.kg, p.sku) for p in arm.parts.values() if p.kind not in skip]


REST = np.radians([0, -60, 95, 0, 50, 0])
