"""The base and its lift, drawn part by part from dims.py. build() returns every part, every screw and what each screw joins."""
from dataclasses import dataclass, field

import cadquery as cq
import numpy as np

import dims as D
from dims import P, SIDES

X, Y, Z = np.eye(3)


@dataclass
class Part:
    name: str
    kind: str  # bar, plate, bracket, bought, screw, nut
    group: str  # frame, wheel_fl.., carriage, weight, load
    shape: cq.Shape
    kg: float
    sku: str = ''
    flat: dict = None  # a cut plate's outline and holes, for the cutter
    length: float = 0.0  # a bar's length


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
    part: Part = field(repr=False, default=None)


HEADS = {3: (5.5, 3.0), 4: (7.0, 4.0), 5: (8.5, 5.0), 8: (14.0, 4.4), 19.05: (32.7, 12.0)}  # widest, height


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


def profile(L, bore=None):
    """40 x 40 T-slot bar along z, centered, with its four slots and center bore."""
    s, h = D.SLOT, 20.0
    half = [(0, h + 1), (s['mouth'] / 2, h + 1), (s['mouth'] / 2, h - s['mouth_deep']), (s['open'] / 2, h - s['mouth_deep']), (s['open'] / 2, h - s['lip']), (s['wide'] / 2, h - s['lip'])]
    drop = (s['wide'] - s['floor']) / 2
    flat = s['deep'] - s['lip'] - drop
    half += [(s['wide'] / 2, h - s['lip'] - flat), (s['floor'] / 2, h - s['deep'])]
    pts = half + [(-x, y) for x, y in reversed(half)]
    w = cq.Workplane('XY').rect(40, 40).extrude(L).edges('|Z').fillet(4.0)
    cut = cq.Workplane('XY').polyline(pts).close().extrude(L)
    for a in range(4):
        w = w.cut(cut.rotate((0, 0, 0), (0, 0, 1), 90 * a))
    return w.cut(cq.Workplane('XY').circle((bore or s['bore']) / 2).extrude(L)).val()


def bracket2(cut=0.0):
    """Corner at the origin, one leg along x lying on z = 0, the other along z lying on x = 0, width along y."""
    b = D.BRACKET2
    L, w, t, a = b['leg'], b['wide'], b['thick'], b['at']
    s = box(0, L, -w / 2, w / 2, 0, t).fuse(box(0, t, -w / 2, w / 2, 0, L))
    for y in (-w / 2, w / 2 - 4):
        web = cq.Workplane('XZ', origin=(0, y + 4, 0)).polyline([(0, 0), (L, 0), (L, t), (t, L), (0, L)]).close().extrude(4).val()
        s = s.fuse(web)
    s = s.cut(cyl((a, 0, -1), Z, b['hole'] / 2, t + 2)).cut(cyl((-1, 0, a), X, b['hole'] / 2, t + 2))
    s = s.cut(box(L - cut, L + 1, -w, w, -1, L + 1)) if cut else s
    return s.clean()


def bracket4():
    b = D.BRACKET4
    L, w, t = b['leg'], b['wide'], b['thick']
    s = box(0, L, -w / 2, w / 2, 0, t).fuse(box(0, t, -w / 2, w / 2, 0, L))
    for a in b['at']:
        s = s.cut(cyl((a, 0, -1), Z, b['hole'] / 2, t + 2)).cut(cyl((-1, 0, a), X, b['hole'] / 2, t + 2))
    return s.clean()


def flat_plate(outline, holes, t, cuts=()):
    w = cq.Workplane('XY').polyline([tuple(map(float, p)) for p in outline]).close().extrude(t)
    for c in cuts:
        w = w.cut(cq.Workplane('XY').polyline([tuple(map(float, p)) for p in c]).close().extrude(t))
    for u, v, d in holes:
        w = w.cut(cq.Workplane('XY').center(u, v).circle(d / 2).extrude(t))
    return w.val()


def rail_shape():
    r = D.RAIL
    s = box(-r['w'] / 2, r['w'] / 2, 0, r['h'], 0, r['length'])
    z = r['end']
    while z < r['length']:
        s = s.cut(cyl((0, -1, z), Y, r['hole'] / 2, r['h'] + 2)).cut(cyl((0, r['h'] - r['cb_deep'], z), Y, r['cb'] / 2, r['cb_deep'] + 1))
        z += r['pitch']
    return s


def block_shape():
    """Drawn with the rail along z, rail base at y = 0, top at y = H."""
    b, r = D.BLOCK, D.RAIL
    s = box(-b['W'] / 2, b['W'] / 2, b['H1'], b['H'], -b['L'] / 2, b['L'] / 2)
    s = s.cut(box(-r['w'] / 2 - 0.5, r['w'] / 2 + 0.5, 0, r['h'] + 0.7, -b['L'], b['L']))
    for x in (-b['B'] / 2, b['B'] / 2):
        for z in (-b['C'] / 2, b['C'] / 2):
            s = s.cut(cyl((x, b['H'] - b['thread'], z), Y, 2.5, b['thread'] + 1))
    return s


def motor_shape():
    m = D.MOTOR
    s = cyl((0, 0, 0), -Z, m['gear_d'] / 2, m['gear_l']).fuse(cyl((0, 0, -m['gear_l']), -Z, m['d'] / 2, m['behind'] - m['gear_l']))
    s = s.cut(cyl((0, 0, 0), -Z, m['recess'] / 2, 4))
    for a in (-8, 8):
        for b in (-8, 8):
            s = s.cut(cyl((a, b, 0), -Z, 2, 10))
    return s.fuse(cyl((0, 0, -4), Z, 4, m['shaft'] + 4)).clean()


def wheel_shape():
    """Axle along z, middle at z = 0, hub side at z < 0. Rollers are drawn as the ring they sweep."""
    w = D.WHEEL
    s = cyl((0, 0, -w['w'] / 2), Z, w['d'] / 2, w['w'], 47).fuse(cyl((0, 0, -w['web']), Z, 48, w['web'])).fuse(cyl((0, 0, -7.5), Z, 48, 15, 30))
    s = s.cut(cyl((0, 0, -20), Z, w['bore'] / 2, 40))
    for a in range(8):
        for r in (8 * np.sqrt(2), 16 * np.sqrt(2)):
            t = np.radians(45 * a + 45)
            s = s.cut(cyl((r * np.cos(t), r * np.sin(t), -10), Z, 2.1, 20))
    return s


def hub_shape():
    """Flange face at z = 0 pointing to +z, boss above it, clamp end below."""
    h = D.HUB
    s = cyl((0, 0, -h['flange_to_back']), Z, h['d'] / 2, h['flange_to_back']).fuse(cyl((0, 0, -12), Z, h['swept'] / 2, 12)).fuse(cyl((0, 0, 0), Z, h['boss_d'] / 2, h['boss']))
    s = s.cut(cyl((0, 0, -30), Z, D.AXLE['d'] / 2, 60))
    for a in (-8, 8):
        for b in (-8, 8):
            s = s.cut(cyl((a, b, 0), -Z, 1.65, 8))
    return s


def pillow_shape():
    """Flat side at z = 0, boss toward +z."""
    p = D.PILLOW
    s = box(-p['sq'] / 2, p['sq'] / 2, -p['sq'] / 2, p['sq'] / 2, 0, p['flange']).fuse(cyl((0, 0, 0), Z, p['boss_d'] / 2, p['total']))
    s = s.cut(cyl((0, 0, -1), Z, p['bore'] / 2, 20)).cut(cyl((0, 0, 0), Z, 14.95, 0.5))
    for a in (-16, 16):
        for b in (-16, 16):
            s = s.cut(cyl((a, b, -1), Z, 2.1, 12)).cut(cyl((a, b, p['under_nut']), Z, 4.1, 10))
    return s


def face8_shape():
    """Flat side at z = 0, boss toward +z."""
    f = D.FACE8
    s = cyl((0, 0, 0), Z, f['boss_d'] / 2, f['total'])
    for a in (45, 135):
        s = s.fuse(box(-27, 27, -4, 4, 0, f['arm']).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), a))
    s = s.cut(cyl((0, 0, -1), Z, D.SHAFT8['d'] / 2, 20))
    for a in (-16, 16):
        for b in (-16, 16):
            s = s.cut(cyl((a, b, -1), Z, 2.1, 10))
    return s.clean()


def liftmotor_shape():
    """Face at z = 0, shaft toward +z."""
    m = D.LIFTM
    f = m['frame'] / 2
    s = box(-f, f, -f, f, -m['body'] - m['enc'], 0).fuse(cyl((0, 0, 0), Z, m['pilot'] / 2, m['pilot_h'])).fuse(cyl((0, 0, 0), Z, m['shaft_d'] / 2, m['shaft']))
    q = m['holes'] / 2
    for a in (-q, q):
        for b in (-q, q):
            s = s.cut(cyl((a, b, 1), -Z, m['hole'] / 2, 8)).cut(cyl((a, b, -4.8), -Z, 6.0, m['body']))
    return s


class Base:
    def __init__(self, h=1000.0):
        self.h, self.parts, self.screws = h, {}, []
        self.frame()
        self.wheels()
        self.lift()
        self.carriage()
        self.weight()
        self.stuff()

    # --- helpers
    def add(self, name, kind, group, shape, kg, sku='', **kw):
        assert name not in self.parts, name
        self.parts[name] = Part(name, kind, group, shape, kg, sku, **kw)
        return name

    def bar(self, name, o, n, L, u, group='frame', bore=None):
        return self.add(name, 'bar', group, at(profile(L, bore), o, u, n), D.SLOT['area'] * L * D.RHO_AL, 'bar', length=L)

    def plate(self, name, o, u, n, outline, holes, t=P, group='frame', rho=D.RHO_AL, cuts=(), what='6061'):
        s = flat_plate(outline, holes, t, cuts)
        return self.add(name, 'plate', group, at(s, o, u, n), s.Volume() * rho, 'plate', flat=dict(outline=outline, holes=list(holes), cuts=list(cuts), t=t, what=what))

    def screw(self, d, L, p, n, through, into, grip, group='frame', nut=None, along=None, head=None, washer=0.0):
        """nut is 't' for a drop-in nut in the slot of `into`, 'hex' for a plain nut, None for a threaded part."""
        p, n = np.asarray(p, float), np.asarray(n, float)
        hd, hh = head or HEADS[d]
        i = len(self.screws)
        if washer:
            self.add(f'washer M{d:g}x{L:g} #{i}', 'nut', group, cyl(p - n * washer, n, d, washer, d / 2 + 0.15), 0.0004, f'washer M{d:g}')
            p, grip = p - n * washer, grip + washer
        s = cyl(p - n * hh, n, hd / 2, hh).fuse(cyl(p, n, d / 2, L)).clean()
        name = f'M{d:g}x{L:g} #{i}'
        self.add(name, 'screw', group, s, s.Volume() * D.RHO_ST, f'M{d:g}x{L:g}')
        self.screws.append(Screw(name, d, L, p, n, list(through), into, grip, self.parts[name]))
        if nut == 't':
            q = D.NUT8 if d == 8 else D.NUT5
            o = p + n * grip
            t = box(-q['long'] / 2, q['long'] / 2, -q['wide'] / 2, q['wide'] / 2, 0, q['high']).cut(cyl((0, 0, -1), Z, d / 2 - 0.4, 20))
            self.add(f'nut {name}', 'nut', group, at(t, o, along, n), q['kg'], f'T-nut M{d:g}')
        elif nut == 'hex':
            w, t = {4: (7.0, 3.2), 5: (8.0, 4.7), 8: (13.0, 6.5), 19.05: (28.6, 10.7)}[d]
            o = p + n * grip
            s2 = cq.Workplane('XY').polygon(6, w / np.cos(np.pi / 6)).extrude(t).val().cut(cyl((0, 0, -1), Z, d / 2 - 0.4, 40))
            u = X if abs(n @ X) < 0.9 else Y
            self.add(f'nut {name}', 'nut', group, at(s2, o, u, n), s2.Volume() * D.RHO_ST, f'nut M{d:g}')
        return name

    def tscrew(self, p, n, along, through, bar, t=P, group='frame', L=None, d=8):
        """A screw through a plate or bracket of thickness t into a drop-in nut. p is on the bar's face."""
        n = np.asarray(n, float)
        L = L or (16.0 if t < 7 else 20.0)
        return self.screw(d, L, np.asarray(p, float) - n * t, n, through, bar, t + D.SLOT['lip'], group, 't', along)

    def corner(self, name, p, a, b, on_a, on_b, along_a, along_b, four=False, group='frame', cut=0.0):
        """Leg along a lies on the face whose normal is b, leg along b on the face whose normal is a."""
        p, a, b = (np.asarray(v, float) for v in (p, a, b))
        q = D.BRACKET4 if four else D.BRACKET2
        self.add(name, 'bracket', group, at(bracket4() if four else bracket2(cut), p, a, b), q['kg'], 'bracket 4' if four else 'bracket 2')
        for r in (q['at'] if four else (q['at'],)):
            self.tscrew(p + a * r, -b, along_a, [name], on_a, q['thick'], group)
            self.tscrew(p + b * r, -a, along_b, [name], on_b, q['thick'], group)
        return name

    # --- the frame
    def frame(self):
        for s, n in ((1, 'l'), (-1, 'r')):
            self.bar(f'side bar {n}', (D.S_X0, s * D.S_Y, D.S_Z), X, D.S_X1 - D.S_X0, Y)
        cross = {'front bar': D.X_F, 'middle bar': D.X_C, 'back bar': D.X_R}
        for n, x in cross.items():
            self.bar(n, (x, -D.C_L / 2, D.C_Z), Y, D.C_L, X)
            for s, m in ((1, 'l'), (-1, 'r')):
                for f, w in ((1, 'front'), (-1, 'back')):
                    self.corner(f'{n} {m} {w} bracket', (x + 20 * f, s * D.S_Y, D.S_Z + 20), f * X, Z, f'side bar {m}', n, X, Y, cut=D.NOSE_CUT if (n, f) == ('front bar', 1) else 0.0)
        for s, m in ((1, 'l'), (-1, 'r')):
            y = s * D.MY
            self.bar(f'long bar {m}', (D.L_X0, y, D.C_Z), X, D.L_X1 - D.L_X0, Y)
            self.corner(f'long bar {m} front bracket', (D.L_X1, y - 20 * s, D.C_Z), -X, -s * Y, f'long bar {m}', 'middle bar', X, Y)
            self.corner(f'long bar {m} back bracket', (D.L_X0, y - 20 * s, D.C_Z), X, -s * Y, f'long bar {m}', 'back bar', X, Y)
            self.bar(f'mast {m}', (D.MX, y, D.TOP), Z, D.MAST_L, X)
            self.corner(f'mast {m} foot side', (D.MX, y + 20 * s, D.TOP), s * Y, Z, 'middle bar', f'mast {m}', Y, Z, four=True)
            self.corner(f'mast {m} foot back', (D.MX - 20, y, D.TOP), -X, Z, f'long bar {m}', f'mast {m}', X, Z)
            self.stays(s, m)
            q = D.CHAIN['z'] + 20
            o = [(-280, -20), (-72, -20), (-72, 20), (-280, 20)]
            vs = (-12, 12)
            hs = [(-90, v, 8.6) for v in vs]
            if s < 0:
                o = [(-280, -20), (-72, -20), (-72, 125), (-190, 125), (-190, 20), (-280, 20)]
                vs = (-12, 12, 105)
                hs = [(-90, v, 8.6) for v in vs] + [(-148, 85, 8.6)]
                self.add('stop switch', 'bought', 'frame', box(D.MX - 20, D.MX - 20 + 58, -148 - 27.5, -148 + 27.5, q + 85 - 21.5, q + 85 + 21.5).fuse(cyl((D.MX - 20 - P, -148, q + 85), -X, 29, 45)), 0.35, '1115-510008-00')
            self.plate(f'chain plate {m}', (D.MX - 20, 0, q), -Y, -X, [(s * a, b) for a, b in o], [(s * a, b, e) for a, b, e in hs])
            for v in vs:
                self.tscrew((D.MX - 20, y, q + v), X, Z, [f'chain plate {m}'], f'mast {m}')
        self.bar('top bar', (D.MX, -D.MY + 20, D.ZT - 20), Y, 2 * D.MY - 40.5, X)
        self.top()

    def stays(self, s, m):
        for kind, (lo, hi) in (('back', D.BACK_STAY), ('side', D.SIDE_STAY)):
            d2 = hi - lo
            L = float(np.linalg.norm(d2))
            d2 = d2 / L
            if kind == 'back':
                w = lambda p: np.array([p[0], s * D.MY, p[1]])
                normal, inplane, face = s * Y, np.array([d2[1], 0, -d2[0]]), s * (D.MY + 20)
                put = lambda u, v: np.array([u, face, v])
                foot, foot_z, mast_u = f'long bar {m}', D.C_Z, D.MX
                foot_pts, mast_z = (-192.0, -155.0, -112.0), (790.0, 838.0, 886.0)
                foot_out = lambda a0, a1: [(a0, D.C_Z - 18), (a1, D.C_Z - 18), (a1, D.C_Z + 18)]
                u0, side = X, 1
            else:
                w = lambda p: np.array([D.MX, s * p[0], p[1]])
                normal, inplane, face = -X, np.array([0, s * d2[1], -d2[0]]), D.MX - 20
                put = lambda u, v: np.array([face, s * u, v])
                foot, foot_z, mast_u = 'middle bar', D.C_Z, D.MY
                foot_pts, mast_z = (132.0, 162.0, 192.0), (560.0, 600.0, 640.0)
                u0, side = s * Y, -1
            dir3 = w(hi) - w(lo)
            dir3 /= np.linalg.norm(dir3)
            name = f'{kind} stay {m}'
            self.bar(name, w(lo), dir3, L, normal)
            mast = f'mast {m}'
            # stay bolts, along its slot, 25 and 85 from each end
            lo_pts, hi_pts = [lo + d2 * r for r in (25, 85)], [hi - d2 * r for r in (25, 85)]
            n2 = np.array([d2[1], -d2[0]])
            # foot plate
            e0, e1 = lo + n2 * 18, lo - n2 * 18
            f0, f1 = lo + d2 * 103 + n2 * 18, lo + d2 * 103 - n2 * 18
            pts = [np.array([min(foot_pts) - 13, foot_z - 17]), np.array([max(foot_pts) + 13, foot_z - 17]), np.array([max(foot_pts) + 13, foot_z + 19]), np.array([min(foot_pts) - 13, foot_z + 19])] + [e0, e1, f0, f1]
            hull = convex(pts)
            holes = [(p, foot_z) for p in foot_pts] + [tuple(p) for p in lo_pts]
            self.gusset(f'{name} foot plate', put, normal, hull, holes, s, kind)
            for p in foot_pts:
                self.tscrew(put(p, foot_z), -normal, X if kind == 'back' else Y, [f'{name} foot plate'], foot)
            for p in lo_pts:
                self.tscrew(put(*p), -normal, dir3, [f'{name} foot plate'], name)
            # head plate
            e0, e1 = hi + n2 * 18, hi - n2 * 18
            f0, f1 = hi - d2 * 103 + n2 * 18, hi - d2 * 103 - n2 * 18
            pts = [np.array([mast_u - 17, min(mast_z) - 16]), np.array([mast_u + 17, min(mast_z) - 16]), np.array([mast_u + 17, max(mast_z) + 16]), np.array([mast_u - 17, max(mast_z) + 16])] + [e0, e1, f0, f1]
            hull = convex(pts)
            holes = [(mast_u, z) for z in mast_z] + [tuple(p) for p in hi_pts]
            self.gusset(f'{name} head plate', put, normal, hull, holes, s, kind)
            for z in mast_z:
                self.tscrew(put(mast_u, z), -normal, Z, [f'{name} head plate'], mast)
            for p in hi_pts:
                self.tscrew(put(*p), -normal, dir3, [f'{name} head plate'], name)

    def gusset(self, name, put, normal, hull, holes, s, kind):
        """A plate lying on a face of the frame, drawn in that face's own two directions."""
        o = put(0.0, 0.0)
        eu, ev = put(1.0, 0.0) - o, put(0.0, 1.0) - o
        n = np.cross(eu, ev)
        flip = np.sign(n @ normal)  # draw it from the side it faces
        out = [(p[0] * 1.0, p[1]) for p in hull]
        hs = [(h[0], h[1], 8.6) for h in holes]
        if flip < 0:
            eu, out, hs = -eu, [(-u, v) for u, v in out], [(-u, v, d) for u, v, d in hs]
        self.plate(name, o, eu, normal, out, hs)

    def top(self):
        z, x = D.ZT, D.MX
        # flat plate on the mast tops and the top bar
        holes = [(0, s * D.MY, 8.6) for s in (-1, 1)] + [(0, s * (D.PP_IN + P + D.BRACKET2['at']), 8.6) for s in (-1, 1)]
        self.plate('top plate', (x, 0, z), X, Z, [(-20, -110), (20, -110), (20, 110), (-20, 110)], holes)
        for s, m in ((1, 'l'), (-1, 'r')):
            self.screw(8, 16, (x, s * D.MY, z + P), -Z, ['top plate'], f'mast {m}', P)
        # plate behind the mast tops, open in the middle for the belt and weight
        H = [(-110, -120), (-72, -120), (-72, -38), (72, -38), (72, -120), (110, -120), (110, -2), (-110, -2)]
        holes = [(s * D.MY, v, 8.6) for s in (-1, 1) for v in (-105, -60, -20)] + [(s * 40, -20, 8.6) for s in (-1, 1)]
        self.plate('top back plate', (x - 20, 0, z), -Y, -X, H, holes)
        for s, m in ((1, 'l'), (-1, 'r')):
            for v in (-105, -60, -20):
                self.tscrew((x - 20, s * D.MY, z + v), X, Z, ['top back plate'], f'mast {m}')
            self.tscrew((x - 20, s * 40, z - 20), X, Y, ['top back plate'], 'top bar')
        # pulley plates, shafts, pulleys
        zt = z + P
        for s, m in ((1, 'l'), (-1, 'r')):
            y = s * D.PP_IN
            x0, x1 = D.P2_X - 46, D.P1_X + 23
            out = [(x0, D.P_Z - 46), (60, zt), (x1 - 8, zt), (x1, zt + 8), (x1, D.P_Z + 24), (D.P2_X + 50, D.P_Z + 42), (x0, D.P_Z + 42)]
            holes = [(x, zt + D.BRACKET2['at'], 8.6)]
            for px in (D.P1_X, D.P2_X):
                holes += [(px, D.P_Z, 12.0)] + [(px + a, D.P_Z + b, 4.4) for a in (-16, 16) for b in (-16, 16)]
            holes += [(D.P2_X + a, D.P_Z + b, 4.4) for a, b in ((-36, -36), (36, -36), (36, 36), (-36, 36))]
            ties = [(D.P2_X - 38, D.P_Z), (110, zt + 12), (62, D.P_Z + 28)]
            holes += [(a, b, 4.4) for a, b in ties]
            # drawn in x, z. the left one faces +y
            o = [(-u, v) for u, v in out] if s > 0 else out
            hs = [(-u, v, d) for u, v, d in holes] if s > 0 else holes
            self.plate(f'pulley plate {m}', (0, y, 0), -s * X, s * Y, o, hs)
            self.add(f'pulley plate {m} bracket', 'bracket', 'frame', at(bracket2(), (x, s * (D.PP_IN + P), zt), s * Y, Z), D.BRACKET2['kg'], 'bracket 2')
            self.screw(8, 25, (x, s * (D.PP_IN + P + D.BRACKET2['at']), zt + D.BRACKET2['thick']), -Z, [f'pulley plate {m} bracket', 'top plate'], 'top bar', D.BRACKET2['thick'] + P + D.SLOT['lip'], nut='t', along=Y, washer=3.2)
            self.screw(8, 20, (x, s * D.PP_IN, zt + D.BRACKET2['at']), s * Y, [f'pulley plate {m}', f'pulley plate {m} bracket'], f'nut pp {m}', P + D.BRACKET2['thick'], nut='hex')
            for px, nm in ((D.P1_X, 'front'), (D.P2_X, 'back')):
                self.add(f'{nm} pulley block {m}', 'bought', 'frame', at(face8_shape(), (px, s * (D.PP_IN + P), D.P_Z), X, s * Y), D.FACE8['kg'], '1603-0032-4008')
                for a in (-16, 16):
                    for b in (-16, 16):
                        self.screw(4, 14, (px + a, s * D.PP_IN, D.P_Z + b), s * Y, [f'pulley plate {m}', f'{nm} pulley block {m}'], 'nut', P + D.FACE8['arm'], nut='hex')
            if s > 0:
                for k, (a, b) in enumerate(ties):
                    self.add(f'pulley tie {k}', 'bought', 'frame', cyl((a, -D.PP_IN, b), Y, 4, 2 * D.PP_IN), 0.0038, '1516-4008-0360')
            for k, (a, b) in enumerate(ties):
                self.screw(4, 12, (a, s * (D.PP_IN + P), b), -s * Y, [f'pulley plate {m}'], f'pulley tie {k}', P)
        for px, nm in ((D.P1_X, 'front'), (D.P2_X, 'back')):
            self.add(f'{nm} pulley shaft', 'bought', 'frame', cyl((px, D.LIFT_SHAFT_END - D.SHAFT8['L'], D.P_Z), Y, 4, D.SHAFT8['L']), D.SHAFT8['kg'], '2106-4008-0880')
            p = D.PULLEY
            s = cyl((px, -p['face'] / 2, D.P_Z), Y, p['tip'] / 2, p['face']).fuse(cyl((px, -p['face'] / 2, D.P_Z), Y, p['flange'] / 2, 1.4)).fuse(cyl((px, p['face'] / 2 - 1.4, D.P_Z), Y, p['flange'] / 2, 1.4)).fuse(cyl((px, -p['face'] / 2 - (p['total'] - p['face']), D.P_Z), Y, p['hub_d'] / 2, p['total'] - p['face']))
            self.add(f'{nm} pulley', 'bought', 'frame', s.cut(cyl((px, -30, D.P_Z), Y, p['bore'] / 2, 60)), p['kg'], '20-5M15M6FA8')
            # collars and shims that keep the shaft from walking. The motor's coupler does it at the back left
            c, f = D.COLLAR8, D.PP_IN + P + D.FACE8['total']
            for s, e in ((1, 'l'), (-1, 'r')):
                self.add(f'{nm} pulley shim {e}', 'bought', 'frame', cyl((px, s * f, D.P_Z), s * Y, D.SHIM8['d'] / 2, D.SHIM8['t'], 4.0), D.SHIM8['kg'], '2807-0811-1000')
                if (nm, e) != ('back', 'l'):
                    self.add(f'{nm} pulley collar {e}', 'bought', 'frame', cyl((px, s * (f + D.SHIM8['t']), D.P_Z), s * Y, c['d'] / 2, c['L'], 4.0), c['kg'], '2910-0920-4008')
        # rubber feet where the weight's guides land at each end, and the switch that tells the lift where it is
        q = D.BUMPER
        for s, e in ((1, 'l'), (-1, 'r')):
            self.add(f'top bar bumper {e}', 'bought', 'frame', cyl((x, s * 45, D.ZT - 40), -Z, q['d'] / 2, q['h']), q['kg'], 'bumper')
            self.add(f'lift bumper {e}', 'bought', 'frame', cyl((x, s * 45, D.TOP), Z, q['d'] / 2, q['h']), q['kg'], 'bumper')
        a, t, c = D.HOME['size']
        self.add('top home switch', 'bought', 'frame', box(x - 20 - P - t, x - 20 - P, 14, 14 + a, z - 37, z - 37 + c), D.HOME['kg'], 'door switch')
        # lift motor on the left
        y0 = D.PP_IN + P
        q = 36.0
        so = D.LIFT_STANDOFF
        for a in (-q, q):
            for b in (-q, q):
                nm = f'lift standoff {a:g} {b:g}'
                self.add(nm, 'bought', 'frame', cyl((D.P2_X + a, y0, D.P_Z + b), Y, 4, so), 0.0038, '1516-4008-0360')
                self.screw(4, 12, (D.P2_X + a, D.PP_IN, D.P_Z + b), Y, ['pulley plate l'], nm, P)
                self.screw(4, 12, (D.P2_X + a, y0 + so + P, D.P_Z + b), -Y, ['lift motor plate'], nm, P)
        h = [(a, b, 4.4) for a in (-q, q) for b in (-q, q)] + [(a, b, 5.3) for a in (-D.LIFTM['holes'] / 2, D.LIFTM['holes'] / 2) for b in (-D.LIFTM['holes'] / 2, D.LIFTM['holes'] / 2)] + [(0, 0, D.LIFTM['pilot'] + 0.4)]
        self.plate('lift motor plate', (D.P2_X, y0 + so, D.P_Z), -X, Y, [(-44, -44), (44, -44), (44, 44), (-44, 44)], h)
        face = y0 + so + P
        self.add('lift motor', 'bought', 'frame', at(liftmotor_shape(), (D.P2_X, face, D.P_Z), X, -Y), D.LIFTM['kg'], '23HS45-4204D-E1000')
        for a in (-1, 1):
            for b in (-1, 1):
                e = D.LIFTM['holes'] / 2
                self.screw(5, 16, (D.P2_X + a * e, face + 4.8, D.P_Z + b * e), -Y, ['lift motor', 'lift motor plate'], 'nut', P + 4.8, nut='hex')
        self.add('lift coupler', 'bought', 'frame', cyl((D.P2_X, y0 + D.FACE8['total'] + 1.2, D.P_Z), Y, D.COUPLER8['swept'] / 2, D.COUPLER8['L'], 4.0), D.COUPLER8['kg'], '4007-0008-4008')

    # --- wheels
    def wheels(self):
        for c, (sx, sy) in SIDES.items():
            x, g = D.axle_x(sx), f'wheel_{c}'
            side = 'side bar l' if sy > 0 else 'side bar r'
            o, oy = np.array([x, 0, D.ZW]), sy * Y
            pt = lambda a, y, b: np.array([x + a, sy * y, D.ZW + b])
            tb = D.S_Z - D.ZW
            ax = [(-16, -16), (16, -16), (16, 16), (-16, 16)]
            top_holes = [(a, tb, 8.6) for a in (-59, -36, 36, 59)]
            out = [(-30, -30), (30, -30), (70, tb - 14), (70, tb + 17), (-70, tb + 17), (-70, tb - 14)]
            # drawn with x forward, then mirrored for a face whose own right hand side points back
            so = [(-24, -24), (24, -24), (24, 24), (-24, 24)]
            for nm, y, face, extra in (('outer', D.Y_OUT, sy, []), ('inner', D.Y_IN, -sy, so)):
                u = -face  # direction of the face's own right hand side along x
                ol = [(u * a, b) for a, b in out]
                hs = [(u * a, b, 4.4) for a, b in ax + extra] + [(0, 0, 20.0)] + [(u * a, b, d) for a, b, d in top_holes]
                self.plate(f'{c} {nm} plate', pt(0, y, 0), u * X, face * Y, ol, hs)
            for a, b, _ in top_holes:
                self.tscrew(pt(a, D.Y_OUT, b), -oy, X, [f'{c} outer plate'], side)
                self.tscrew(pt(a, D.Y_IN, b), oy, X, [f'{c} inner plate'], side)
            self.add(f'{c} outer bearing', 'bought', 'frame', at(pillow_shape(), pt(0, D.Y_OUT + P, 0), X, oy), D.PILLOW['kg'], '1622-0032-0012')
            self.add(f'{c} inner bearing', 'bought', 'frame', at(pillow_shape(), pt(0, D.Y_IN - P, 0), X, -oy), D.PILLOW['kg'], '1622-0032-0012')
            for a, b in ax:
                self.screw(4, 12, pt(a, D.Y_OUT, b), oy, [f'{c} outer plate', f'{c} outer bearing'], 'nut', P + D.PILLOW['under_nut'], nut='hex')
                self.screw(4, 12, pt(a, D.Y_IN, b), -oy, [f'{c} inner plate', f'{c} inner bearing'], 'nut', P + D.PILLOW['under_nut'], nut='hex')
            self.add(f'{c} axle', 'bought', g, cyl(pt(0, D.AXLE_IN, 0), oy, 6, D.AXLE['L']), D.AXLE['kg'], '2109-4012-1120')
            self.add(f'{c} outer spacer', 'bought', g, cyl(pt(0, D.OUT_BOSS, 0), oy, 7.5, D.SP_OUT, 6.0), 0.004, 'spacer 6')
            self.add(f'{c} inner spacer', 'bought', g, cyl(pt(0, D.CPL_OUT, 0), oy, 7.5, D.SP_IN, 6.0), 0.001, 'spacer 2')
            self.add(f'{c} stop spacer', 'bought', g, cyl(pt(0, D.RACE, 0), oy, 7.5, D.SP_OUT, 6.0), 0.004, 'spacer 6')
            self.add(f'{c} collar', 'bought', g, cyl(pt(0, D.RACE + D.SP_OUT, 0), oy, D.COLLAR12['d'] / 2, D.COLLAR12['L'], 6.0), D.COLLAR12['kg'], '2910-1026-4012')
            self.add(f'{c} coupler', 'bought', g, cyl(pt(0, D.CPL_OUT - D.COUPLER['L'], 0), oy, D.COUPLER['swept'] / 2, D.COUPLER['L'], 6.0), D.COUPLER['kg'], '4007-4008-4012')
            self.add(f'{c} hub', 'bought', g, at(hub_shape(), pt(0, D.WHEEL_Y, 0), X, -oy), D.HUB['kg'], '1310-0016-4012')
            self.add(f'{c} wheel', 'bought', g, at(wheel_shape(), pt(0, D.WHEEL_Y, 0), X, oy), D.WHEEL['kg'], '3213-3606-0003')
            for a, b in ((-8, -8), (8, -8), (8, 8), (-8, 8)):
                self.screw(4, 12, pt(a, D.WHEEL_Y - 6, b), oy, [f'{c} wheel'], f'{c} hub', 6.0, g)
            self.add(f'{c} motor', 'bought', 'frame', at(motor_shape(), pt(0, D.MOTOR_FACE, 0), X, oy), D.MOTOR['kg'], '5203-2402-0051')
            hs = [(a, b, 4.4) for a, b in so] + [(a, b, 4.4) for a in (-8, 8) for b in (-8, 8)] + [(0, 0, 12.0)]
            self.plate(f'{c} motor plate', pt(0, D.MOTOR_FACE, 0), -sy * X, sy * Y, [(-32, -32), (32, -32), (32, 32), (-32, 32)], hs)
            for a in (-8, 8):
                for b in (-8, 8):
                    self.screw(4, 14, pt(a, D.MOTOR_FACE + P, b), -oy, [f'{c} motor plate'], f'{c} motor', P)
            for k, (a, b) in enumerate(so):
                nm = f'{c} standoff {k}'
                self.add(nm, 'bought', 'frame', cyl(pt(a, D.MOTOR_FACE + P, b), oy, 4, D.STANDOFF), 0.0046, '1516-4008-0430')
                self.screw(4, 12, pt(a, D.Y_IN, b), -oy, [f'{c} inner plate'], nm, P)
                self.screw(4, 12, pt(a, D.MOTOR_FACE, b), oy, [f'{c} motor plate'], nm, P)

    # --- lift rails
    def lift(self):
        for s, m in ((1, 'l'), (-1, 'r')):
            self.add(f'rail {m}', 'bought', 'frame', at(rail_shape(), (D.MAST_FRONT, s * D.MY, D.TOP), -Y, Z), D.RAIL['kg_m'] * D.RAIL['length'] / 1000, 'HGR20-1500')
            z, k = D.TOP + D.RAIL['end'], 0
            while z < D.ZT:
                if k % 2 == 0:
                    self.screw(5, 20, (D.MAST_FRONT + D.RAIL['h'] - D.RAIL['cb_deep'], s * D.MY, z), -X, [f'rail {m}'], f'mast {m}', D.RAIL['h'] - D.RAIL['cb_deep'] + D.SLOT['lip'], nut='t', along=Z)
                z, k = z + D.RAIL['pitch'], k + 1

    # --- carriage
    def carriage(self):
        g, h, b = 'carriage', self.h, D.BLOCK
        holes = []
        for s, m in ((1, 'l'), (-1, 'r')):
            for dz in (-D.BLOCK_DZ, D.BLOCK_DZ):
                nm = f'block {m} {"top" if dz > 0 else "bottom"}'
                self.add(nm, 'bought', g, at(block_shape(), (D.MAST_FRONT, s * D.MY, h + dz), -Y, Z), b['kg'], 'HGH20CA')
                for a in (-b['B'] / 2, b['B'] / 2):
                    for c in (-b['C'] / 2, b['C'] / 2):
                        holes.append((s * D.MY + a, dz + c, 5.6))
                        self.screw(5, 16, (D.CAR_FRONT, s * D.MY + a, h + dz + c), -X, ['carriage plate'], nm, D.P_CAR, g, washer=1.0)
        for s in (-1, 1):
            r = D.ARM['bolts'] * np.sqrt(2)
            for a, c in ((r, 0), (-r, 0), (0, r), (0, -r)):
                holes.append((s * D.ARM_Y + a, c, 5.6))
        clamp = [(a, c) for a in (-27, 27) for c in (-12, 12)]
        holes += [(a, 120 + c, 5.6) for a, c in clamp]
        post = [(0, 20), (0, 70)]
        holes += [(0, -122, 8.6), (0, -97, 8.6)]
        w = D.MY + D.BLOCK['B'] / 2 + 13
        out = [(-285, -75), (-w, -75), (-w, -145), (w, -145), (w, -75), (285, -75), (285, 75), (w, 75), (w, 145), (-w, 145), (-w, 75), (-285, 75)]
        self.plate('carriage plate', (D.CAR_BACK, 0, h), Y, X, out, holes, D.P_CAR, g)
        # belt clamp: the belt folded back on its own teeth, flat plate, four screws
        t2 = D.BELT['fold']
        self.plate('carriage belt clamp', (D.CAR_BACK - t2 - D.P_CAR, 0, h + 120), Y, X, [(-36, -23), (36, -23), (36, 23), (-36, 23)], [(a, c, 5.6) for a, c in clamp], D.P_CAR, g)
        self.add('belt fold, carriage', 'bought', g, box(D.CAR_BACK - t2, D.CAR_BACK, -7.5, 7.5, h + 98, h + 142), 0.003, 'belt')
        for a, c in clamp:
            self.screw(5, 30, (D.CAR_FRONT, a, h + 120 + c), -X, ['carriage plate', 'carriage belt clamp'], 'nut', 2 * D.P_CAR + t2, g, nut='hex')
        self.add('belt front run', 'bought', g, box(D.CAR_BACK - D.BELT['t'], D.CAR_BACK, -7.5, 7.5, h + 142, D.P_Z), D.BELT['kg_m'] * (D.P_Z - h - 142) / 1000, 'belt')
        # cable chains, one for each arm, from a plate on the back of the mast to the back of the carriage
        q = D.CHAIN
        xm, xf = D.CAR_BACK - q['t'] / 2, D.MX - 20 - P - q['t'] / 2
        R, zc = (xm - xf) / 2, h + 15
        zu = (q['z'] + zc - q['hang']) / 2
        for s, m in ((1, 'l'), (-1, 'r')):
            y0, y1 = sorted((s * (q['y'] - q['w'] / 2), s * (q['y'] + q['w'] / 2)))
            self.add(f'chain {m} moving', 'bought', g, box(xm - q['t'] / 2, xm + q['t'] / 2, y0, y1, zu, zc + 45), q['kg_m'] * (zc - zu) / 1000, 'cable chain')
            self.add(f'chain {m} still', 'bought', g, box(xf - q['t'] / 2, xf + q['t'] / 2, y0, y1, zu, q['z'] + 40), 0.0, 'cable chain')
            ring = cyl(((xm + xf) / 2, y0, zu), Y, R + q['t'] / 2, q['w'], R - q['t'] / 2)
            self.add(f'chain {m} loop', 'bought', g, ring.cut(box(-200, 300, y0 - 1, y1 + 1, zu, zu + 200)), 0.0, 'cable chain')
        # camera post on the front
        self.bar('camera post', (D.CAR_FRONT + 20, 0, h - 138), Z, 550.0, X, g)
        for dz in (-122, -97):
            self.screw(8, 20, (D.CAR_BACK, 0, h + dz), X, ['carriage plate'], 'camera post', D.P_CAR + D.SLOT['lip'], g, nut='t', along=Z)
        for s, m in ((1, 'l'), (-1, 'r')):
            c = np.array([D.CAR_FRONT, s * D.ARM_Y, h])
            a, l, t = D.ARM['plate']
            bp = box(-l / 2, l / 2, -a / 2, a / 2, 0, t)
            r = D.ARM['bolts']
            for p in (-r, r):
                for q in (-r, r):
                    bp = bp.cut(cyl((p, q, -1), Z, 2.6, 20))
            u = np.array([0, np.cos(np.pi / 4), np.sin(np.pi / 4) * s])
            hx, hy, hz = D.ARM['body']
            body = box(-hx / 2, hx / 2, -hy / 2, hy / 2, t, t + hz)
            for p in (-r, r):
                for q in (-r, r):
                    body = body.cut(cyl((p, q, t - 1), Z, 2.6, 8)).cut(cyl((p, q, t + 6), Z, 5.5, hz))
            self.add(f'arm {m} base', 'bought', 'load', at(bp.fuse(body).clean(), c, u, X), D.ARM['kg'], 'arm')
            for p, q in ((r, r), (r, -r), (-r, r), (-r, -r)):
                v = np.cross(X, u)
                self.screw(5, 35, c + u * p + v * q + X * (t + 6), -X, [f'arm {m} base', 'carriage plate'], 'nut', t + 6 + D.P_CAR, g, nut='hex')

    # --- hanging weight
    def weight(self):
        g, z = 'weight', D.weight_z(self.h)
        n, t = D.DISC['n'], D.DISC['t']
        xb = D.W_X - D.BELT['pitch_from_back']  # back of the belt, which lies on the flange
        fl = xb - D.P_CAR  # back of the flange
        gx = D.MX - D.DEL / 2  # back of the guide
        out = [(-70, -60), (fl - 46, 112), (fl - 46, 205), (fl, 205), (fl, 117), (gx - 46, 116), (gx - 46, 190), (gx - 30, 190), (gx - 30, 154), (gx, 154), (gx, 114), (60, 60), (60, -60), (gx, -114), (gx, -158), (gx - 46, -158), (gx - 46, -116), (-40, -110)]
        holes = [(D.W_X, 0, 19.5), (fl - 20, 137, 8.6), (gx - 20, 136, 8.6), (gx - 20, -136, 8.6)]
        self.plate('weight plate', (0, P / 2, z), X, -Y, out, holes, P, g)
        a, q, c = D.HOME['size']
        self.add('weight home magnet', 'bought', g, box(gx - 45, gx - 45 + a, P / 2, P / 2 + q, z + 161, z + 161 + c), D.HOME['kg'], 'door switch magnet')
        for k in range(n):
            side = 1 if k % 2 == 0 else -1
            y0 = P / 2 + (k // 2) * t
            self.add(f'disc {k}', 'bought', g, cyl((D.W_X, side * y0, z), side * Y, D.DISC['d'] / 2, t, 13.0), D.DISC['kg'], 'disc')
        L = 2 * (P / 2 + n // 2 * t)
        self.screw(19.05, 114.3, (D.W_X, -L / 2 - 3, z), Y, [f'disc {k}' for k in range(n)], 'nut', L + 6, g, nut='hex')
        # belt flange, across the plate
        hb = [(a, c, 5.6) for a in (-15, 15) for c in (177 - 12, 177 + 12)] + [(s * D.BRACKET2['at'] + s * P / 2, 137, 8.6) for s in (-1, 1)]
        self.plate('weight belt flange', (fl, 0, z), Y, X, [(-44, 117.5), (44, 117.5), (44, 203), (-44, 203)], hb, D.P_CAR, g)
        for s in (-1, 1):
            # bracket behind the flange: one leg on the plate, one on the flange
            self.add(f'weight flange bracket {s}', 'bracket', g, at(bracket2(), (fl, s * P / 2, z + 137), -X, s * Y), D.BRACKET2['kg'], 'bracket 2')
            self.screw(8, 25, (fl + D.P_CAR, s * (P / 2 + D.BRACKET2['at']), z + 137), -X, ['weight belt flange', f'weight flange bracket {s}'], 'nut', D.P_CAR + D.BRACKET2['thick'], g, nut='hex')
        self.screw(8, 25, (fl - D.BRACKET2['at'], -P / 2 - D.BRACKET2['thick'], z + 137), Y, ['weight flange bracket -1', 'weight plate', 'weight flange bracket 1'], 'nut', P + 2 * D.BRACKET2['thick'], g, nut='hex')
        t2 = D.BELT['fold']
        self.plate('weight belt clamp', (xb + t2, 0, z + 177), Y, X, [(-24, -23), (24, -23), (24, 23), (-24, 23)], [(a, c, 5.6) for a in (-15, 15) for c in (-12, 12)], D.P_CAR, g)
        self.add('belt fold, weight', 'bought', g, box(xb, xb + t2, -7.5, 7.5, z + 155, z + 199), 0.003, 'belt')
        for a in (-15, 15):
            for c in (-12, 12):
                self.screw(5, 30, (fl, a, z + 177 + c), X, ['weight belt flange', 'weight belt clamp'], 'nut', 2 * D.P_CAR + t2, g, nut='hex')
        self.add('belt back run', 'bought', g, box(xb, xb + D.BELT['t'], -7.5, 7.5, z + 199, D.P_Z), D.BELT['kg_m'] * (D.P_Z - z - 199) / 1000, 'belt')
        # sliding guides in the masts' inner slots
        reach = D.MY - 20 + D.SLOT['deep'] - 1.8
        for dz, nm in ((136, 'top'), (-136, 'bottom')):
            gh = [(s * (P / 2 + D.BRACKET2['at']), 0, 8.6) for s in (-1, 1)]
            self.plate(f'weight guide {nm}', (gx, 0, z + dz), Y, X, [(-reach, -20), (reach, -20), (reach, 20), (-reach, 20)], gh, D.DEL, g, D.RHO_DEL, what='Delrin')
            for s in (-1, 1):
                self.add(f'weight guide {nm} bracket {s}', 'bracket', g, at(bracket2(), (gx, s * P / 2, z + dz), -X, s * Y), D.BRACKET2['kg'], 'bracket 2')
                self.screw(8, 20, (gx + D.DEL, s * (P / 2 + D.BRACKET2['at']), z + dz), -X, [f'weight guide {nm}', f'weight guide {nm} bracket {s}'], 'nut', D.DEL + D.BRACKET2['thick'], g, nut='hex')
            self.screw(8, 25, (gx - D.BRACKET2['at'], -P / 2 - D.BRACKET2['thick'], z + dz), Y, [f'weight guide {nm} bracket -1', 'weight plate', f'weight guide {nm} bracket 1'], 'nut', P + 2 * D.BRACKET2['thick'], g, nut='hex')
        up = D.BELT['pitch_from_back']
        self.add('belt top run', 'bought', 'frame', box(D.P2_X, D.P1_X, -7.5, 7.5, D.P_Z + D.R_P + up - D.BELT['t'], D.P_Z + D.R_P + up), 0.006, 'belt')

    # --- ballast, battery, electronics
    def stuff(self):
        x = D.X_R - 20
        self.plate('ballast plate', (x, 0, 0), -Y, -X, [(-205, 162), (205, 162), (205, 198), (40, 250), (-40, 250), (-205, 198)], [(s * a, D.C_Z, 8.6) for s in (-1, 1) for a in (165, 190)] + [(0, 220, 19.5)], D.P_BAL)
        for s in (-1, 1):
            for a in (165, 190):
                self.tscrew((x, s * a, D.C_Z), X, Y, ['ballast plate'], 'back bar', D.P_BAL)
        for k in range(2):
            self.add(f'ballast disc {k}', 'bought', 'frame', cyl((x - D.P_BAL - k * D.DISC25['t'], 0, 220), -X, D.DISC25['d'] / 2, D.DISC25['t'], 13.0), D.DISC25['kg'], 'disc25')
        self.screw(19.05, 101.6, (x, 0, 220), -X, ['ballast plate', 'ballast disc 0', 'ballast disc 1'], 'nut', D.P_BAL + 2 * D.DISC25['t'], nut='hex')
        W, T = 1.6, D.PLY  # washer, plywood
        z = D.TOP + T

        def ply(name, boxes, holes, z0=D.TOP, t=T):
            s = box(*boxes[0], z0, z0 + t)
            for b in boxes[1:]:
                s = s.fuse(box(*b, z0, z0 + t))
            for x, y, d in holes:
                s = s.cut(cyl((x, y, z0 - 1), Z, d / 2, t + 2))
            return s.clean()

        for s, m in ((1, 'l'), (-1, 'r')):
            # a 40 mm piece of bar stood on the side bar, its bore opened to 8.6, carries the outer edge
            self.bar(f'shelf block {m}', (-60.0, s * D.S_Y, D.TOP - 40), Z, 40.0, X, bore=8.6)
            hs = [(-229, s * 132, 8.6), (-229, s * 156, 8.6), (-60, s * 230, 8.6), (20, s * 130, 8.6)]
            if s < 0:
                posts = [(x, y, 4.4) for x in (-195, -10) for y in (-130, -241)]
                hs += posts
            p = ply('', [(-249, 40, *sorted((s * 122, s * 249)))], hs).cut(cyl((-60, s * 230, z - 4), Z, 9.0, 10))
            if s > 0:
                for x in (-182, -25):
                    p = p.cut(box(x - 1, x + 26, 162.5, 166.5, D.TOP - 1, z + 1))
            self.add(f'shelf {m}', 'plate', 'frame', p, p.Volume() * D.RHO_PLY, 'plywood')
            for y in (132, 156):
                self.screw(8, 25, (-229, s * y, z), -Z, [f'shelf {m}'], 'back bar', T + D.SLOT['lip'], nut='t', along=Y, washer=W)
            self.screw(8, 60, (-60, s * 230, z - 4), -Z, [f'shelf {m}', f'shelf block {m}'], f'side bar {m}', T - 4 + 40 + D.SLOT['lip'], nut='t', along=X, washer=W)
            self.add(f'shelf bracket {m}', 'bracket', 'frame', at(bracket2(), (20, s * 110, D.TOP), s * Y, -Z), D.BRACKET2['kg'], 'bracket 2')
            self.tscrew((20, s * 110, D.TOP - D.BRACKET2['at']), -s * Y, X, [f'shelf bracket {m}'], f'long bar {m}', D.BRACKET2['thick'])
            self.screw(8, 30, (20, s * 130, z), -Z, [f'shelf {m}', f'shelf bracket {m}'], 'nut', T + D.BRACKET2['thick'], nut='hex', washer=W)
        a, b, c = D.BATTERY['size']
        self.add('battery mat', 'bought', 'frame', box(-247, -247 + a, 166, 166 + b, z, z + 3).cut(cyl((-60, 230, z - 1), Z, 10, 5)), 0.02, 'foam')
        zb = z + 3
        self.add('battery', 'bought', 'frame', box(-247, -247 + a, 166, 166 + b, zb, zb + c), D.BATTERY['kg'], 'battery')
        for k, x in enumerate((-181.5, -24.5)):
            q = box(x, x + 25, 164, 251, zb + c, zb + c + 2).fuse(box(x, x + 25, 164, 166, D.TOP - 2, zb + c)).fuse(box(x, x + 25, 249, 251, D.TOP - 2, zb + c)).fuse(box(x, x + 25, 164, 251, D.TOP - 2, D.TOP))
            self.add(f'battery strap {k}', 'bought', 'frame', q.clean(), 0.03, 'strap')
        self.add('usb hub', 'bought', 'frame', box(-200, -200 + 154.4, 123, 123 + 22, z, z + 50), 0.105, 'USB3-HUB7C')
        # the middle shelf, between the mast's long bars and under the hanging weight
        hs = [(-229, v, 8.6) for v in (-55, 55)] + [(-18, v, 8.6) for v in (-90, 90)]
        p = ply('', [(-249, 10, -66, 66), (-45, 10, -108, 108)], hs).cut(box(-250, -233, -20, 20, D.TOP - 1, z + 1))
        self.add('shelf middle', 'plate', 'frame', p, p.Volume() * D.RHO_PLY, 'plywood')
        for v in (-1, 1):
            self.screw(8, 25, (-229, v * 55, z), -Z, ['shelf middle'], 'back bar', T + D.SLOT['lip'], nut='t', along=Y, washer=W)
            self.screw(8, 25, (-18, v * 90, z), -Z, ['shelf middle'], 'long bar l' if v > 0 else 'long bar r', T + D.SLOT['lip'], nut='t', along=X, washer=W)
        for k, nm in enumerate(('24 V converter', '5 V converter', '12 V small converter')):
            self.add(nm, 'bought', 'frame', box(-232 + 77 * k, -158 + 77 * k, -37, 37, z, z + 31), 0.28, nm)
        # the right shelf has two decks
        a, b, c = D.CONV12
        self.add('12 V converter', 'bought', 'frame', box(-165, -165 + a, -218, -218 + b, z, z + c), 0.7, '12 V converter')
        self.add('fuse block', 'bought', 'frame', box(-246, -206, -240, -172, z, z + 45), 0.1, 'fuse block')
        self.add('relay', 'bought', 'frame', box(5, 33, -222, -152, z, z + 60), 0.06, 'relay')
        z2 = z + 64
        for k, (px, py, _) in enumerate(posts):
            self.add(f'deck post {k}', 'bought', 'frame', cyl((px, py, z), Z, 4, 64), 0.007, '1516-4008-0640')
            self.screw(4, 20, (px, py, D.TOP), Z, ['shelf r'], f'deck post {k}', T)
            self.screw(4, 14, (px, py, z2 + 6), -Z, ['upper deck'], f'deck post {k}', 6.0)
        p = ply('', [(-249, 40, -249, -122)], posts, z2, 6)
        self.add('upper deck', 'plate', 'frame', p, p.Volume() * D.RHO_PLY, 'plywood')
        z3 = z2 + 6
        for nm, x0, y0, dx, dy, dz, kg in (('lift driver', -245, -205.5, 116, 69.2, 26.5, 0.28), ('wheel driver front', -118, -180, 58, 50, 12.5, 0.04), ('wheel driver back', -55, -185, 58, 50, 12.5, 0.04), ('pi', -120, -242, 85, 56, 30, 0.08), ('pico board', -28, -236, 60, 40, 15, 0.03)):
            self.add(nm, 'bought', 'frame', box(x0, x0 + dx, y0, y0 + dy, z3, z3 + dz), kg, nm)


def convex(pts):
    from scipy.spatial import ConvexHull
    p = np.array(pts)
    return [tuple(p[i]) for i in ConvexHull(p).vertices]


if __name__ == '__main__':
    import time
    t = time.time()
    b = Base(1000.0)
    print(len(b.parts), 'parts', len(b.screws), 'screws', f'{time.time() - t:.1f} s')
    kg = {}
    for p in b.parts.values():
        kg[p.group] = kg.get(p.group, 0) + p.kg
    print({k: round(v, 2) for k, v in kg.items()}, round(sum(kg.values()), 1))
