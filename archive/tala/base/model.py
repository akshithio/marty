"""The base and its lift, drawn part by part from dims.py. Base(h) holds every part, every screw and what each screw joins."""
from dataclasses import dataclass, field

import cadquery as cq
import numpy as np

import dims as D
from dims import PLY, SIDES

X, Y, Z = np.eye(3)


@dataclass
class Part:
    name: str
    kind: str  # wood, bought, screw, nut
    group: str  # frame, wheel_fl.., carriage, load
    shape: cq.Shape
    kg: float
    sku: str = ''
    flat: dict = None  # a wooden part's outline and holes, for cutting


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
    wood: bool = False
    part: Part = field(repr=False, default=None)


HEADS = {4: (7.0, 4.0), 5: (8.5, 5.0)}  # widest, height
WOOD_D = 3.5  # a number 6 wood screw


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


def flat_plate(outline, holes, t, pockets=(), slots=()):
    w = cq.Workplane('XY').polyline([tuple(map(float, p)) for p in outline]).close().extrude(t)
    for u, v, d in holes:
        w = w.cut(cq.Workplane('XY').center(u, v).circle(d / 2).extrude(t))
    for u, v, a, b in slots:
        w = w.cut(cq.Workplane('XY').center(u, v).rect(a, b).extrude(t))
    for u, v, d, deep in pockets:
        w = w.cut(cq.Workplane('XY', origin=(0, 0, t - deep if deep > 0 else 0)).center(u, v).circle(d / 2).extrude(abs(deep)))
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
            s = s.cut(cyl((x, b['H'] - b['thread'], z), Y, 2.0, b['thread'] + 1))
    return s


def motor_shape(m):
    """Face at z = 0, shaft toward +z."""
    s = cyl((0, 0, 0), -Z, m['gear_d'] / 2, m['gear_l']).fuse(cyl((0, 0, -m['gear_l']), -Z, m['d'] / 2, m['behind'] - m['gear_l']))
    s = s.cut(cyl((0, 0, 0), -Z, m['recess'] / 2, 4))
    for a in (-8, 8):
        for b in (-8, 8):
            s = s.cut(cyl((a, b, 0), -Z, 2, 10))
    return s.fuse(cyl((0, 0, -4), Z, 4, m['shaft'] + 4)).clean()


def wheel_shape():
    """Axle along z, middle plane at z = 0, the deep side, where the hub goes, at z < 0. Rollers are drawn as the ring they sweep."""
    w = D.WHEEL
    R, h = w['d'] / 2, w['w'] / 2
    s = cyl((0, 0, -h), Z, R, w['w'], R - w['roller_d']).fuse(cyl((0, 0, 0), Z, R - w['roller_d'] + 1, w['web'])).fuse(cyl((0, 0, -9), Z, R - w['roller_d'] + 1, 15, 22.5))
    s = s.cut(cyl((0, 0, -20), Z, w['bore'] / 2, 40))
    for a in range(4):
        t = np.radians(90 * a + 45)
        s = s.cut(cyl((8 * np.sqrt(2) * np.cos(t), 8 * np.sqrt(2) * np.sin(t), -20), Z, 2.1, 40))
    return s


def hub_shape():
    """Flange face at z = 0 pointing to +z, boss above it, clamp end below."""
    h = D.HUB
    s = cyl((0, 0, -h['flange_to_back']), Z, h['d'] / 2, h['flange_to_back']).fuse(cyl((0, 0, -12), Z, h['swept'] / 2, 12)).fuse(cyl((0, 0, 0), Z, h['boss_d'] / 2, h['boss']))
    s = s.cut(cyl((0, 0, -30), Z, 4, 60))
    for a in (-8, 8):
        for b in (-8, 8):
            s = s.cut(cyl((a, b, 0), -Z, 1.65, 8))
    return s


def bearing_shape():
    """One face at z = 0, the rest toward +z."""
    b = D.BEARING
    return cyl((0, 0, 0), Z, b['od'] / 2, b['t'], b['bore'] / 2)


def sprocket_shape():
    """Teeth at z = 0, the clamp toward +z."""
    q = D.SPROCKET
    s = cyl((0, 0, -q['w'] / 2), Z, q['od'] / 2, q['w']).fuse(cyl((0, 0, q['w'] / 2), Z, q['clamp_d'] / 2, q['clamp_l'])).fuse(cyl((0, 0, -q['w'] / 2 - q['shim']), Z, 7, q['shim']))
    return s.cut(cyl((0, 0, -20), Z, 4, 40))


def square4(r=8.0, d=4.5):
    return [(a, b, d) for a in (-r, r) for b in (-r, r)]


class Base:
    def __init__(self, h=1000.0):
        self.h, self.parts, self.screws = h, {}, []
        self.deck()
        self.wheels()
        self.column()
        self.rails()
        self.hoist()
        self.carriage()
        self.stuff()

    # --- helpers
    def add(self, name, kind, group, shape, kg, sku='', **kw):
        assert name not in self.parts, name
        self.parts[name] = Part(name, kind, group, shape, kg, sku, **kw)
        return name

    def wood(self, name, o, u, n, outline, holes=(), group='frame', pockets=(), slots=(), layers=1):
        """A piece cut from the sheet, or two glued face to face. The outline is in the u, v of its face and the thickness goes along n. A pocket is drilled part way, from the n side, or from the other side if its depth is negative."""
        s = flat_plate(outline, holes, layers * PLY, pockets, slots)
        return self.add(name, 'wood', group, at(s, o, u, n), s.Volume() * D.RHO_PLY, 'plywood', flat=dict(outline=list(outline), holes=list(holes), pockets=list(pockets), slots=list(slots), t=PLY, layers=layers, what='plywood', grain=self.grain(name, u, n, outline)))

    @staticmethod
    def grain(name, u, n, outline):
        """0 if the face grain runs along u, 1 along v, None for a piece so near square that it doesn't matter."""
        g, size = D.grain(name), np.ptp(np.array(outline), 0)
        if g is not None:
            return int(abs(g @ np.cross(n, u)) > 0.5)
        return int(size[1] > size[0]) if size.max() > 1.5 * size.min() else None

    def bought(self, name, shape, kg, sku='', group='frame'):
        return self.add(name, 'bought', group, shape, kg, sku or name)

    def screw(self, d, L, p, n, through, into, grip, group='frame', nut=None, washer=0.0):
        """nut is 'tee' for a tee nut pressed into the far face, 'hex' for a plain nut, None for a threaded part."""
        p, n = np.asarray(p, float), np.asarray(n, float)
        hd, hh = HEADS[d]
        i = len(self.screws)
        if washer:
            self.add(f'washer M{d:g}x{L:g} #{i}', 'nut', group, cyl(p - n * washer, n, 5.5 if washer > 1.2 else 4.0, washer, d / 2 + 0.15), 0.0008, f'washer M{d:g} {11 if washer > 1.2 else 8} mm')
            p, grip = p - n * washer, grip + washer
        s = cyl(p - n * hh, n, hd / 2, hh).fuse(cyl(p, n, d / 2, L)).clean()
        name = f'M{d:g}x{L:g} #{i}'
        self.add(name, 'screw', group, s, s.Volume() * D.RHO_ST, f'M{d:g}x{L:g}')
        if nut == 'tee':
            q = D.TEE[d]
            o = p + n * grip
            t = cyl(o, n, q['flange'] / 2, q['t']).fuse(cyl(o - n * q['L'], n, q['barrel'] / 2, q['L'] + q['t'])).cut(cyl(o - n * 30, n, d / 2 - 0.35, 60))
            self.add(f'nut {name}', 'nut', group, t, q['kg'], f'tee nut M{d:g}')
            grip = grip - q['L']
        elif nut == 'hex':
            w, t = {4: (7.0, 5.0), 5: (8.0, 5.0)}[d]
            o = p + n * grip
            self.add(f'washer2 {name}', 'nut', group, cyl(o, n, 2 * d, 1.0, d / 2 + 0.15), 0.0008, f'washer M{d:g}')
            o, grip = o + n, grip + 1.0
            s2 = cq.Workplane('XY').polygon(6, w / np.cos(np.pi / 6)).extrude(t).val().cut(cyl((0, 0, -1), Z, d / 2 - 0.35, 40))
            u = X if abs(n @ X) < 0.9 else Y
            self.add(f'nut {name}', 'nut', group, at(s2, o, u, n), s2.Volume() * D.RHO_ST, f'lock nut M{d:g}')
        self.screws.append(Screw(name, d, L, p, n, list(through), into, grip, False, self.parts[name]))
        return name

    def ws(self, p, n, through, into, L=32.0, group='frame'):
        """A number 6 wood screw with its head flush, from the outside of one piece into the next."""
        p, n = np.asarray(p, float), np.asarray(n, float)
        name = f'wood screw {L:g} #{len(self.screws)}'
        s = cyl(p, n, WOOD_D / 2, L)
        self.add(name, 'screw', group, s, s.Volume() * D.RHO_ST, f'wood screw {L:g}')
        self.screws.append(Screw(name, WOOD_D, L, p, n, [through], into, PLY, True, self.parts[name]))

    # --- deck and the four wooden rails under it
    def deck(self):
        N, W, w = D.NOSE, D.Y_OUT2, D.Y_IN2
        c = D.NOTCH
        out = [(-N, -w), (-c, -w), (-c, -W), (c, -W), (c, -w), (N, -w), (N, w), (c, w), (c, W), (-c, W), (-c, w), (-N, w)]
        self.wood('deck', (0, 0, D.DECK_Z), X, Z, out, [((D.COL_X0 + D.COL_X1) / 2, 0, 45), (D.COL_X0 - 25, 86, 12), (D.COL_X0 - 25, -86, 12)])
        hi = D.DECK_Z - D.RAIL_Z0
        ch = 8.0
        for k, x in enumerate(D.RIB_X):
            self.wood(f'rib {k}', (x, 0, D.RAIL_Z0), Y, X, [(-D.Y_IN, 0), (D.Y_IN, 0), (D.Y_IN, hi), (-D.Y_IN, hi)], layers=2)
            for y in (-140.0, 0.0, 140.0):
                self.ws((x + PLY, y, D.TOP), -Z, 'deck', f'rib {k}')
            if k == 2:  # the rib that a front wheel on a strip pries at hardest
                c = 2 * PLY
                self.wood('rib strip', (x - c, -D.STRIP_RIB, D.DECK_Z - c), Y, Z, [(0, 0), (2 * D.STRIP_RIB, 0), (2 * D.STRIP_RIB, -c), (0, -c)], layers=2)
                for y in (-150.0, -50.0, 50.0, 150.0):
                    self.ws((x - PLY, y, D.TOP), -Z, 'deck', 'rib strip')
            for s, q in ((1, 'l'), (-1, 'r')):
                for z in (12, 34):
                    self.ws((x + PLY, s * D.Y_IN2, D.RAIL_Z0 + z), -s * Y, f'inner rail {q}', f'rib {k}', 50.0)
                if k in (1, 2):  # a short piece of square strip in the corner behind the motor
                    c = 2 * PLY
                    self.wood(f'corner {k} {q}', (x + c if k == 1 else x - c, s * D.Y_IN - (c if s > 0 else 0), D.RAIL_Z0), X, Z, [(0, 0), (c, 0), (c, c), (0, c)], layers=2)
        zc = D.ZW - D.RAIL_Z0
        for s, m in ((1, 'l'), (-1, 'r')):
            L = N
            ends = [(-L, ch), (-L + ch, 0), (L - ch, 0), (L, ch), (L, hi), (-L, hi)]
            holes = [(x + a, zc + b, d) for x in (D.WX_F, D.WX_R) for a, b, d in square4(d=5.5) + [(0, 0, 12.0)]]
            # u along x, v up, so the thickness runs toward -y
            self.wood(f'inner rail {m}', (0, s * D.Y_IN2 if s > 0 else -D.Y_IN, D.RAIL_Z0), X, -Y, ends, holes, layers=2)
            L = D.WX_F + 30.0
            ends = [(-L, ch), (-L + ch, 0), (L - ch, 0), (L, ch), (L, hi), (-L, hi)]
            self.wood(f'outer rail {m}', (0, D.Y_OUT2 if s > 0 else -D.Y_OUT, D.RAIL_Z0), X, -Y, ends, [(x, zc, 14.0) for x in (D.WX_F, D.WX_R)], pockets=[(x, zc, D.POCKET, s * D.BEARING['t']) for x in (D.WX_F, D.WX_R)])
            for x in (-279, -200, -120, -40, 40, 120, 200, 279):
                self.ws((x, s * (D.Y_IN + PLY), D.TOP), -Z, 'deck', f'inner rail {m}')
            for x in (-190, -95, 0, 95, 190):
                self.ws((x, s * (D.Y_OUT + PLY / 2), D.TOP), -Z, 'deck', f'outer rail {m}')
                # square strips glued into the corner of each rail and the deck
            c = 2 * PLY
            for nm, half, y0 in ((f'inner strip {m}', D.STRIP_IN, D.Y_IN - c if s > 0 else -D.Y_IN), (f'middle strip {m}', D.STRIP_OUT, D.Y_IN2 if s > 0 else -D.Y_IN2 - c), (f'outer strip {m}', D.STRIP_OUT, D.Y_OUT - c if s > 0 else -D.Y_OUT)):
                self.wood(nm, (-half, y0, D.DECK_Z - c), X, Z, [(0, 0), (2 * half, 0), (2 * half, c), (0, c)], layers=2)
                for x in np.linspace(-half + 40, half - 40, 3 if half < 200 else 4):
                    self.ws((x + (12 if nm[0] == 'm' else 0), y0 + PLY, D.TOP), -Z, 'deck', nm)
            # blocks between the two rails, so the outer rail can't be pried off the deck
            for x in (-D.TIE_X, D.TIE_X):
                nm = f'tie {m} {"front" if x > 0 else "back"}'
                w = D.Y_OUT - D.Y_IN2
                y0 = D.Y_IN2 if s > 0 else -D.Y_OUT
                self.wood(nm, (x - PLY, y0, D.RAIL_Z0), Y, X, [(0, 0), (w, 0), (w, hi), (0, hi)], layers=2)
                for z in (D.RAIL_Z0 + 12, D.RAIL_Z0 + 36):
                    self.ws((x, s * D.Y_IN, z), s * Y, f'inner rail {m}', nm, 50.0)
                    self.ws((x, s * D.Y_OUT2, z), -s * Y, f'outer rail {m}', nm)

    # --- wheels
    def wheels(self):
        for k, (sx, sy) in SIDES.items():
            g = f'wheel_{k}'
            x, out = D.axle_x(sx), sy * Y
            m = 'l' if sy > 0 else 'r'
            p = lambda y: np.array([x, sy * y, D.ZW])
            self.bought(f'{k} motor', at(motor_shape(D.MOTOR), p(D.Y_IN), X, out), D.MOTOR['kg'], '5204-8002-0027')
            self.bought(f'{k} hub', at(hub_shape(), p(D.TRACK), X, out), D.HUB['kg'], '1310-0016-4008', g)
            self.bought(f'{k} wheel', at(wheel_shape(), p(D.TRACK), X, out), D.WHEEL['kg'], '3606-0000-0096', g)
            q = D.SPACER
            self.bought(f'{k} spacer', cyl(p(D.TRACK + D.HUB['boss']), out, q['od'] / 2, q['L'], q['id'] / 2), q['kg'], 'spacer 8 x 20', g)
            self.bought(f'{k} bearing', at(bearing_shape(), p(D.Y_OUT), X, out), D.BEARING['kg'], '1600-0722-0008')
            for a, b, _ in square4():
                c = np.array([a, 0, b])
                self.screw(4, 30, p(D.Y_IN2) + c, -out, [f'inner rail {m}'], f'{k} motor', 2 * PLY, washer=1.0)
                self.screw(4, 12, p(D.TRACK + D.WHEEL['web']) + c, -out, [f'{k} wheel'], f'{k} hub', D.WHEEL['web'], g)

    # --- column
    def column(self):
        x0, x1, w, z0, z1 = D.COL_X0, D.COL_X1, D.COL_W / 2, D.TOP, D.COL_TOP
        L = D.COL_L
        r0 = D.RAIL_Z - z0
        self.rail_holes = [r0 + D.RAIL['end'] + D.RAIL['pitch'] * i for i in range(0, int((D.RAIL['length'] - 2 * D.RAIL['end']) / D.RAIL['pitch']) + 1, 3)]
        self.wood('column front', (x1 - PLY, 0, z0), Y, X, [(-w, 0), (w, 0), (w, L), (-w, L)], [(s * D.RAIL_Y, z, 5.6) for s in (1, -1) for z in self.rail_holes])
        self.wood('column back', (x0, 0, z0), Y, X, [(-w, 0), (w, 0), (w, L), (-w, L)], [(0, 840, 22.0), (60, 320, 16.0), (-60, 320, 16.0)])
        d = x1 - x0 - 2 * PLY
        for s, m in ((1, 'l'), (-1, 'r')):
            self.wood(f'column side {m}', (x0 + PLY, s * w if s > 0 else -w + PLY, z0), X, -Y, [(0, 0), (d, 0), (d, L), (0, L)], [(d / 2, 900, 16.0)] if s < 0 else [])
            y = s * (w - PLY / 2)
            for i in range(10):
                z = z0 + 35 + i * (L - 70) / 9
                self.ws((x1, y, z), -X, 'column front', f'column side {m}')
            for i in range(15):
                z = z0 + 45 + i * (L - 90) / 14
                self.ws((x0, y, z), X, 'column back', f'column side {m}')
            c = 2 * PLY
            self.wood(f'column strip {m}', (x0 + PLY, s * (w - PLY) - (c if s > 0 else 0), z0), X, Z, [(0, 0), (d, 0), (d, c), (0, c)], layers=2)
            for x in (x0 + 45, x0 + 95):
                self.ws((x, s * (w - 2 * PLY), D.DECK_Z), Z, 'deck', f'column strip {m}')
            for x in (x0 + 51, x0 + 101):
                self.ws((x, y, D.DECK_Z), Z, 'deck', f'column side {m}')
                self.ws((x, y, D.LID), -Z, 'lid', f'column side {m}')
        c = 2 * PLY
        self.wood('column strip front', (x1 - PLY - c, -D.STRIP_COL, z0), Y, Z, [(0, 0), (2 * D.STRIP_COL, 0), (2 * D.STRIP_COL, -c), (0, -c)], layers=2)
        for y in (-35.0, 35.0):
            self.ws((x1 - c, y, D.DECK_Z), Z, 'deck', 'column strip front')
        for y in (-60.0, 0.0, 60.0):
            self.ws((x1 - PLY / 2, y, D.DECK_Z), Z, 'deck', 'column front')
            self.ws((x0 + PLY / 2, y, D.DECK_Z), Z, 'deck', 'column back')
            self.ws((x0 + PLY / 2, y, D.LID), -Z, 'lid', 'column back')
        for y in (-85.0, -62.0):  # the lift motor covers the left half
            self.ws((x1 - PLY / 2, y, D.LID), -Z, 'lid', 'column front')
        # the side braces, glued flat to the column, and one brace out to each side
        g, y0 = D.GUS_Z, D.GUS_Y
        out = [(D.GUS_X0, 0), (D.GUS_X1, 0), (D.GUS_X1, 30), (x1, g), (x0, g), (D.GUS_X0, 30)]
        for s, m in ((1, 'l'), (-1, 'r')):
            self.wood(f'long brace {m}', (0, y0 + PLY if s > 0 else -y0, z0), X, -Y, out)
            for x in np.linspace(D.GUS_X0 + 34, D.FOOT_X1, 5):
                self.ws((x, s * (y0 + PLY / 2), D.DECK_Z), Z, 'deck', f'long brace {m}')
            a = y0 + PLY
            c = 2 * PLY
            for (xa, xc), q in zip(D.CLEAT_X, ('back', 'front')):
                nm = f'foot block {m} {q}'
                self.wood(nm, (xa, s * a if s > 0 else -a - c, z0), X, Z, [(0, 0), (xc - xa, 0), (xc - xa, c), (0, c)], layers=2)
                for x in np.linspace(xa + 25, min(xc - 25, D.FOOT_X1), 3):
                    self.ws((x, s * (a + PLY), D.DECK_Z), Z, 'deck', nm)
        self.wood('lid', (0, 0, z1), X, Z, [(x0, -w), (D.LID_X1, -w), (D.LID_X1, w), (x0, w)], slots=[(D.LINK_X, 0, 14.0, 22.0), (D.TAIL_X, 0, 14.0, 22.0)])

    def rails(self):
        for s, m in ((1, 'l'), (-1, 'r')):
            self.bought(f'rail {m}', at(rail_shape(), (D.COL_X1, s * D.RAIL_Y, D.RAIL_Z), -Y, Z), D.RAIL['kg_m'] * D.RAIL['length'] / 1000, 'HGR15')
            for z in self.rail_holes:
                self.screw(4, 30, (D.COL_X1 + D.RAIL['h'] - D.RAIL['cb_deep'], s * D.RAIL_Y, D.TOP + z), -X, [f'rail {m}', 'column front'], 'nut', D.RAIL['h'] - D.RAIL['cb_deep'] + PLY, nut='tee')

    # --- hoist
    def hoist(self):
        z, f = D.LID, D.COL_X1
        ax = D.AX_Z - z
        out = [(f - 84, 0), (f + 22, 0), (f + 22, 46), (f - 54, 46), (f - 84, 22)]
        self.wood('cheek l', (0, D.CHEEK + 2 * PLY, z), X, -Y, out, [(D.AX_X + a, ax + b, d) for a, b, d in square4(d=5.5) + [(0, 0, 12.0)]], layers=2)
        self.wood('cheek r', (0, -D.CHEEK, z), X, -Y, out, [(D.AX_X, ax, 14.0)], pockets=[(D.AX_X, ax, D.POCKET, -D.BEARING['t'])])
        for s, m in ((1, 'l'), (-1, 'r')):
            for x in (f - 70, f - 46, f + 10):
                self.ws((x, s * (D.CHEEK + (PLY if s > 0 else PLY / 2)), D.COL_TOP), Z, 'lid', f'cheek {m}')
        p = lambda y: np.array([D.AX_X, y, D.AX_Z])
        self.bought('lift motor', at(motor_shape(D.HOIST), p(D.MOTOR_Y), X, -Y), D.HOIST['kg'], '5304-8002-0139')
        for a, b, _ in square4():
            self.screw(4, 30, p(D.CHEEK) + np.array([a, 0, b]), Y, ['cheek l'], 'lift motor', 2 * PLY, washer=1.0)
        self.bought('sprocket', at(sprocket_shape(), p(0.0), X, Y), D.SPROCKET['kg'], '3302-4008-0014')
        self.bought('lift bearing', at(bearing_shape(), p(-D.CHEEK), X, -Y), D.BEARING['kg'], '1600-0722-0008')
        # the loose end of the chain hangs inside the column with a small weight on it
        ztail = D.AX_Z - 90 - (self.h - D.H_LO)
        q = D.LINK
        self.bought('lift chain inside', box(D.TAIL_X - q['h'] / 2, D.TAIL_X + q['h'] / 2, -q['w'] / 2, q['w'] / 2, ztail, D.AX_Z), 0.2, '3308-0008-1000', 'tail')
        self.bought('chain weight', cyl((D.TAIL_X, 0, ztail), -Z, D.TAIL['d'] / 2, D.TAIL['L']), D.TAIL['kg'], 'weight 1 lb', 'tail')
        zs = D.H_LO - D.LIFT - D.BLOCK_DZ - D.BLOCK['C'] / 2 - 20 - D.TOP - D.BUMPER['h'] - 1
        self.wood('bottom stop', (D.CAR_BACK, 0, D.TOP), Y, X, [(-40, 0), (40, 0), (40, zs), (-40, zs)], layers=2)
        for s in (-1, 1):
            self.ws((D.CAR_BACK + PLY, s * 25, D.DECK_Z), Z, 'deck', 'bottom stop')
            self.bought(f'bottom bumper {"l" if s > 0 else "r"}', cyl((D.CAR_BACK + PLY, s * 25, D.TOP + zs), Z, D.BUMPER['d'] / 2, D.BUMPER['h']), D.BUMPER['kg'], 'rubber foot')

    # --- carriage
    def carriage(self):
        g, h, b = 'carriage', self.h, D.BLOCK
        hc = h - D.LIFT
        holes = []
        for s, m in ((1, 'l'), (-1, 'r')):
            for dz in (-D.BLOCK_DZ, D.BLOCK_DZ):
                nm = f'block {m} {"top" if dz > 0 else "bottom"}'
                self.bought(nm, at(block_shape(), (D.COL_X1, s * D.RAIL_Y, hc + dz), -Y, Z), b['kg'], 'HGH15CA', g)
                for a in (-b['B'] / 2, b['B'] / 2):
                    for c in (-b['C'] / 2, b['C'] / 2):
                        holes.append((s * D.RAIL_Y + a, dz + c - D.LIFT, 6.0))
                        self.screw(4, 30, (D.CAR_FRONT, s * D.RAIL_Y + a, hc + dz + c), -X, ['carriage panel'], nm, D.CAR_T, g, washer=1.5)
        r = D.ARM['bolts'] * np.sqrt(2)
        for s in (-1, 1):
            for a, c in ((r, 0), (-r, 0), (0, r), (0, -r)):
                holes.append((s * D.ARM_Y + a, c, 6.6))
        post = (-40.0, 40.0)
        holes.append((D.BRACE['t'] / 2 - D.BRACE['leg'] + 9, -D.CB - 62, 5.6))
        holes += [(0, c, 6.6) for c in post]
        W, w, lo = D.ARM_Y + r + 16, D.RAIL_Y + b['B'] / 2 + 14, -D.LIFT - D.BLOCK_DZ - b['C'] / 2 - 20
        out = [(-w, lo), (w, lo), (w, -72), (W, -72), (W, 72), (-W, 72), (-W, -72), (-w, -72)]
        self.wood('carriage panel', (D.CAR_BACK, 0, h), Y, X, out, holes, g, layers=2)
        # two blocks that meet the underside of the lid at the top, and the corner brace the chain ends in
        for s, m in ((1, 'l'), (-1, 'r')):
            y0, y1 = sorted((s * 16, s * 48))
            self.wood(f'bump block {m}', (D.CAR_BACK - 2 * PLY, 0, h - D.CB - 40), Y, X, [(y0, 0), (y1, 0), (y1, 40), (y0, 40)], (), g, layers=2)
            for z in (10, 30):
                self.ws((D.CAR_FRONT, s * 32, h - D.CB - z), -X, 'carriage panel', f'bump block {m}', 44.0, g)
            self.bought(f'top bumper {m}', cyl((D.CAR_BACK - PLY, s * 32, h - D.CB), Z, D.BUMPER['d'] / 2, D.BUMPER['h']), D.BUMPER['kg'], 'rubber foot', g)
        q, zb = D.BRACE, h - D.CB - 70
        t, x = q['t'], D.CAR_BACK
        s = box(x - q['leg'], x, -t / 2, t / 2, zb, zb + q['w']).fuse(box(x - t, x, t / 2 - q['leg'], t / 2, zb, zb + q['w']))
        yh = t / 2 - q['leg'] + 9
        s = s.cut(cyl((x - 5, yh, zb + 8), X, 2.4, 10)).cut(cyl((D.LINK_X, -20, zb + 12), Y, 1.2, 40))
        self.bought('chain brace', s.clean(), q['kg'], 'corner brace', g)
        self.screw(4, 30, (x - t, yh, zb + 8), X, ['chain brace', 'carriage panel'], 'nut', t + D.CAR_T, g, nut='tee')
        q = D.LINK
        self.bought('lift chain', box(D.LINK_X - q['h'] / 2, D.LINK_X + q['h'] / 2, -q['w'] / 2, q['w'] / 2, zb + 16.5, D.AX_Z), 0.2, '3308-0008-1000', g)
        self.wood('camera post', (D.CAR_FRONT, 0, h - 60), Y, X, [(-30, 0), (30, 0), (30, 500), (-30, 500)], [(0, c + 60, 5.6) for c in post], g)
        for c in post:
            self.screw(5, 35, (D.CAR_FRONT + PLY, 0, h + c), -X, ['camera post', 'carriage panel'], 'nut', PLY + D.CAR_T, g, nut='tee')
        # one cable chain for both arms, from a cleat on the column's right side to the back of the right wing. the lift motor is on the left
        q = D.CHAIN
        xm = D.CAR_BACK - q['t'] / 2
        xf = xm - 2 * q['R']
        zc = h - 78
        zu = (q['z'] + zc - q['hang']) / 2
        y0, y1 = q['y'] - q['w'] / 2, q['y'] + q['w'] / 2
        self.bought('chain moving', box(xm - q['t'] / 2, xm + q['t'] / 2, y0, y1, zu, zc + 45), q['kg_m'] * 0.4, 'cable chain', g)
        self.bought('chain still', box(xf - q['t'] / 2, xf + q['t'] / 2, y0, y1, zu, q['z'] + 40), q['kg_m'] * 0.4, 'cable chain')
        ring = cyl(((xm + xf) / 2, y0, zu), Y, q['R'] + q['t'] / 2, q['w'], q['R'] - q['t'] / 2)
        self.bought('chain loop', ring.cut(box(-300, 300, y0 - 1, y1 + 1, zu, zu + 300)), 0.0, 'cable chain', g)
        w2 = D.COL_W / 2
        self.wood('chain cleat', (xf - q['t'] / 2 - PLY, -w2 - 70, q['z']), Y, X, [(0, -10), (70, -10), (70, 50), (0, 50)])
        for z in (q['z'] + 5, q['z'] + 35):
            self.ws((xf - q['t'] / 2 - PLY / 2, -w2 + PLY, z), -Y, 'column side r', 'chain cleat')
        # the arms
        for s, m in ((1, 'l'), (-1, 'r')):
            c = np.array([D.CAR_FRONT, s * D.ARM_Y, h])
            a, l, t = D.ARM['plate']
            bp = box(-l / 2, l / 2, -a / 2, a / 2, 0, t)
            r = D.ARM['bolts']
            for p in (-r, r):
                for q_ in (-r, r):
                    bp = bp.cut(cyl((p, q_, -1), Z, 2.6, 20))
            u = np.array([0, np.cos(np.pi / 4), np.sin(np.pi / 4) * s])
            hx, hy, hz = D.ARM['body']
            body = box(-hx / 2, hx / 2, -hy / 2, hy / 2, t, t + hz)
            for p in (-r, r):
                for q_ in (-r, r):
                    body = body.cut(cyl((p, q_, t - 1), Z, 2.6, 8)).cut(cyl((p, q_, t + 6), Z, 5.5, hz))
            self.bought(f'arm {m} base', at(bp.fuse(body).clean(), c, u, X), D.ARM['kg'], 'arm', 'load')
            for p, q_ in ((r, r), (r, -r), (-r, r), (-r, -r)):
                v = np.cross(X, u)
                self.screw(5, 35, c + u * p + v * q_ + X * (t + 6), -X, [f'arm {m} base', 'carriage panel'], 'nut', t + 6 + D.CAR_T, g, nut='tee')

    # --- bricks, battery, electronics
    def stuff(self):
        z, xb = D.TOP, D.COL_X0
        a, b, c = D.BRICK['size']
        t, lays = 1.5, (D.ARM['bricks'] + 1) // 2
        base = lambda lay: z + lay * c + (t if lay == lays - 1 else 0)  # the straps run under the top layer
        for k in range(D.ARM['bricks']):
            s, lay = (1 if k % 2 == 0 else -1), k // 2
            y0, y1 = sorted((s * 0.5, s * (0.5 + b)))
            self.bought(f'brick {k}', box(-D.NOSE, -D.NOSE + a, y0, y1, base(lay), base(lay) + c), D.BRICK['kg'], 'brick')
        zt, zu = base(lays - 1) + c, base(lays - 1)
        c, a, b = D.BATTERY['size']  # lying on the bricks
        self.bought('battery mat', box(-D.NOSE, -D.NOSE + a, -b / 2, b / 2, zt, zt + 3), 0.02, 'foam')
        self.bought('battery', box(-D.NOSE, -D.NOSE + a, -b / 2, b / 2, zt + 3, zt + 3 + c), D.BATTERY['kg'], 'battery')
        for k, y in enumerate(D.STRAP_Y):  # round the battery and the top layer of bricks
            r0, rb, rm = -D.NOSE, -D.NOSE + D.BRICK['size'][0], -D.NOSE + a
            legs = ((r0 - t, r0, zu - t, zt + 3 + c + t), (r0, rm, zt + 3 + c, zt + 3 + c + t), (rm, rm + t, zt - t, zt + 3 + c + t), (rb, rm, zt - t, zt), (rb, rb + t, zu - t, zt), (r0, rb, zu - t, zu))
            q = [box(x0, x1, y, y + 25, z0, z1) for x0, x1, z0, z1 in legs]
            self.bought(f'strap {k}', q[0].fuse(*q[1:]).clean(), 0.05, 'strap')
        # boards on the back of the column
        def board(nm, y0, z0, dy, dz, deep, kg):
            self.bought(nm, box(xb - 6 - deep, xb - 6, y0, y0 + dy, z0, z0 + dz).fuse(box(xb - 6, xb, y0 + dy / 2 - 4, y0 + dy / 2 + 4, z0 + dz / 2 - 4, z0 + dz / 2 + 4)), kg)
        a, b, c = D.CONV12
        board('12 V converter', -40, z + 330, b, a, c, 0.7)
        board('5 V converter', -37, z + 470, 74, 74, 30, 0.28)
        a, b, c = D.DRIVER
        for k in range(6):
            board(f'motor driver {k}', (-90, -25, 40)[k % 3], z + 555 + 56 * (k // 3), a, b, c, 0.065)
        board('pico board', -92, z + 672, 60, 40, 15, 0.03)
        board('pi', -20, z + 672, 85, 56, 30, 0.08)
        board('usb hub', -90, z + 735, 62, 30, 15, 0.06)
        board('fuses', 20, z + 735, 60, 40, 25, 0.05)
        a, c, b = D.BRAKE['size']
        board('brake resistor', -90, z + 770, a, c, b, D.BRAKE['kg'])
        self.bought('stop switch', box(xb + PLY, xb + PLY + 58, -27.5, 27.5, z + 840 - 21.5, z + 840 + 21.5).fuse(cyl((xb, 0, z + 840), -X, 29, 45)).fuse(cyl((xb - 1, 0, z + 840), X, 11, PLY + 2)).clean(), 0.35, '1115-510008-00')


if __name__ == '__main__':
    import time
    t = time.time()
    b = Base(1000.0)
    print(len(b.parts), 'parts', len(b.screws), 'screws', f'{time.time() - t:.1f} s')
    kg = {}
    for p in b.parts.values():
        kg[p.group] = kg.get(p.group, 0) + p.kg
    print({k: round(v, 2) for k, v in kg.items()}, round(sum(kg.values()), 1))
    wood = sum(p.kg for p in b.parts.values() if p.kind == 'wood')
    print('wood', round(wood, 2), 'kg,', sum(1 for p in b.parts.values() if p.kind == 'wood'), 'pieces;', 'screws', sum(1 for s in b.screws if not s.wood), 'machine', sum(1 for s in b.screws if s.wood), 'wood')
