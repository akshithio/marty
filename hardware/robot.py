"""The robot: AhaRobot's own arms on a frame, lift, drive and wrist that can be made from parts sold in the US. Millimeters. x forward, y left, z up, floor at 0, x = 0 at the middle of the two posts."""
import math
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).parent
THEIRS = HERE.parent / 'ref' / 'aharobot'

PLY = 11.9  # 1/2 in plywood
TWO = 2 * PLY
BAR = (40.0, 20.0, 1500.0)  # the 2040 bar, long side front to back
SLOT = 6.1  # how deep a slot in the bar is
RAIL = dict(w=15.0, h=15.0, L=1500.0, x=10.0, seat=9.7)  # 15 mm rail in the front slot of the bar's outer side. seat is how high its screw heads sit
BLOCK = dict(w=34.0, L=61.4, h=28.0, under=4.3, hole=26.0, thread=5.0)
WHEEL = dict(d=165.0, w=47.0, x=25.0, mid=254.5, axle=16.0, flat=13.5, stub=57.0)  # hoverboard wheel with its motor inside. the axle has one flat, 13.5 mm from the round side across from it
DECK = dict(x0=-480.0, x1=60.0, w=450.0, under=110.0)
TOP = DECK['under'] + TWO  # top of the deck
CASTER = dict(x=-432.0, y=190.0, h=108.0, pad=2.0, d=76.0, w=32.0, trail=38.0, plate=(92.0, 60.0), bolts=(74.6, 44.5), thick=2.4)  # x, y of the swivel axis
POST_Y = BAR[1] / 2  # three bars stand side by side, the outer two carry the rails
OUT_Y = POST_Y + BAR[1]
BOLTS = [90.0 + 240.0 * k for k in range(6)]  # heights of the bolts through all three bars
BLOCK_Z = 62.0  # the two blocks above and below the middle of the carriage
SPACER = 2.0  # washers between the blocks and the carriage, so the shoulders land 133 mm out as AhaRobot's are
IN_Y = OUT_Y + BLOCK['h'] + SPACER  # the carriage's inner face
FACE_Y = IN_Y + TWO  # where an arm bolts on
PULLEY = dict(teeth=14, pitch=5.0, w=16.0, x=-37.0)
IDLER = dict(teeth=16, w=17.0)
radius = lambda teeth: teeth * PULLEY['pitch'] / 2 / math.pi
PULLEY_R = radius(PULLEY['teeth'])
PLATE = dict(x0=-40.0, x1=44.0, z0=-90.0, z1=120.0, step=-30.0, x_low=30.0, ear=PULLEY['x'] - 16.0, ear_z=24.0)  # the ear holds the belt, the step trips the bottom switch
SHOULDER = dict(x=5.0, up=60.0, out=49.0, seat=11.5)  # the arm's first axis, from the middle of the carriage and the face it bolts to, and how high its bolt heads sit
NUT = {3: (5.5, 2.4), 4: (7.0, 3.2), 5: (8.0, 4.0), 6: (10.0, 5.0)}  # across flats, height
SINK = dict(arm=(9.4, 4.5), clamp=(8.3, 7.0), block=(8.0, 4.5))  # round pockets in the carriage: across, deep. nuts are glued into the first two
GAP_LOW, GAP_HIGH = 14.0, 3.0
LOW = TOP + GAP_LOW + BLOCK_Z + BLOCK['L'] / 2  # middle of the carriage when the bottom switch trips
HIGH = TOP + RAIL['L'] - GAP_HIGH - BLOCK_Z - BLOCK['L'] / 2
TRAVEL = 1290.0  # what the software uses of it
BUMPER = 10.0
BELT_Y = OUT_Y + BLOCK['h'] - 5.0  # the run that is clamped to the carriage
MOTOR = dict(w=57.0, L=114.0, y=BELT_Y - PULLEY_R, z=TOP + 39.0, face=-51.0, shaft=20.5, slots=((20.0, 20.0), (48.0, 20.0)))  # on a steel bracket 3 mm thick, 65 mm wide, its axis 39 mm up
IDLER_Z = TOP + BAR[2] - 24.0
IDLER_Y = BELT_Y - radius(IDLER['teeth'])
IDLER_PLATE = 7.5
STAY = dict(foot=-400.0, up=940.0)  # one bar from the deck to the back of the column: where its middle line meets the deck, and how high it would meet the column
BRICK = (203.0, 92.0, 57.0)
BRICKS = 4  # on each side of the fin, standing on end at the very back
BATTERY = (335.0, 66.0, 45.0)
RATIO = (20, 40)  # teeth of each wrist pinion and of the gear they turn
PAIR = (0.0, 54.0)  # where the two pinions sit round the gear, degrees up from straight behind it, a whole number of pinion teeth so the same pinion meshes in both places
MODULE, FACEW = 1.25, 23.0
KG = dict(ply=0.68e-6, steel=7.85e-6, print=1.27e-6, brick=1.95e-6)


@dataclass
class Part:
    name: str
    kind: str  # wood, bar, bought, print, theirs, screw
    shape: object
    kg: float = 0.0
    into: tuple = ()  # what a screw's thread goes into


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0)).val()


def rod(d, L, at, axis='x'):
    v = dict(x=(1, 0, 0), y=(0, 1, 0), z=(0, 0, 1))[axis]
    return cq.Solid.makeCylinder(d / 2, L, cq.Vector(*at), cq.Vector(*v))


def cut(s, *rods):
    w = cq.Workplane(obj=s)
    for r in rods:
        w = w.cut(cq.Workplane(obj=r))
    return w.val()


def flip(s):
    return s.mirror('XZ')


def sheet(outline, holes, y0, thick):
    """A flat piece standing in the x-z plane."""
    w = cq.Workplane('XZ', origin=(0, y0 + thick, 0)).polyline(outline).close().extrude(thick)
    return cut(w.val(), *[rod(d, thick + 2, (x, y0 - 1, z), 'y') for x, z, d in holes])


HEADS = dict(cap={3: (5.5, 3.0), 4: (7.0, 4.0), 5: (8.5, 5.0), 6: (10.0, 6.0)}, button={5: (9.5, 2.75)}, pan={2: (3.8, 1.4)})


def screw(d, L, seat, way, head='cap'):
    """A screw whose head sits at seat and whose tip points along way. A flat head is flush with the seat."""
    s, v = cq.Vector(*seat), cq.Vector(*way)
    body = cq.Solid.makeCylinder(d / 2, L, s, v)
    if head == 'flat':
        return body.fuse(cq.Solid.makeCone(d, d / 2, d / 2, s, v))
    w, h = HEADS[head][d]
    return body.fuse(cq.Solid.makeCylinder(w / 2, h, s - v * h, v))


def sunk(d, deep, seat, way):
    """What a drill takes out for a flat head."""
    s, v = cq.Vector(*seat), cq.Vector(*way)
    return cq.Solid.makeCylinder(d / 2 + 0.25, deep, s, v).fuse(cq.Solid.makeCone(d + 0.5, d / 2 + 0.25, d / 2 + 0.25, s, v))


# ---- the gear pair -------------------------------------------------------------------------------------------------
def gear(teeth, m, width, play=0.10, pa=20.0):
    """A spur gear standing on z = 0. play is how much thinner than half the pitch each tooth is, for printing."""
    a = math.radians(pa)
    rp, ra, rf = m * teeth / 2, m * teeth / 2 + m, m * teeth / 2 - 1.25 * m
    rb = rp * math.cos(a)
    inv = lambda t: math.tan(t) - t
    half = (math.pi * m / 2 - play) / 2 / rp + inv(a)
    pts, steps = [], 9
    for k in range(teeth):
        c = 2 * math.pi * k / teeth
        flank = []
        for i in range(steps):
            r = max(rb, rf) + (ra - max(rb, rf)) * i / (steps - 1)
            t = half - inv(math.acos(min(1.0, rb / r)))
            flank.append((r, t))
        root = flank[0][1]
        right = ([(rf, root)] if rf < rb else []) + flank
        for r, t in right:
            pts.append((r * math.cos(c - t), r * math.sin(c - t)))
        for r, t in reversed(right):
            pts.append((r * math.cos(c + t), r * math.sin(c + t)))
    return cq.Workplane('XY').polyline(pts).close().extrude(width)


CENTER = MODULE * sum(RATIO) / 2


# The wrist is drawn in the frame of their STEP file (x out, y up, z forward), around their pitch axis.
W = dict(x=453.0, y=-7.0, z=774.75, wall=10.0, pad=3.0, gap=4.0, yaw=(426.0, 774.75), roll=442.0, cover=5.0, thin=2.8)  # pad is how much thicker the wall is away from the thrust bearing, roll where the heads of the hub's screws sit in their WristRoll part, thin what is left of the cover under the servos' screws
SERVO = dict(axis=-25.5, face=6.4, horn=9.6, deep=2.5)  # in ST3215.step: output axis, the face with the M2 holes, the horn's top, how deep the horn's holes are
HUB = dict(circle=7.0, hub=45.0, pinion=20.0, cover=16.0, through=35.0, servo=6.0)  # the horn's screw circle and the screw lengths


@lru_cache(None)
def st3215():
    """The whole servo as its maker draws it, back to front along y."""
    return cq.Compound.makeCompound(cq.importers.importStep(str(THEIRS / 'ST3215.step')).solids().vals())


def four(r):
    return [(r * math.cos(a * math.pi / 2), r * math.sin(a * math.pi / 2)) for a in range(4)]


@lru_cache(None)
def wrist():
    """Their wrist bracket with two pitch servos behind the axis, geared down two to one on the same gear, left arm, in their frame."""
    x0, ya, za = W['x'], W['y'], W['z']
    x1 = x0 + W['wall']  # far side of the wall
    xg = x1 + W['gap']  # gear face
    xc = xg + FACEW + 1.0  # inner side of the cover
    xs = xc + W['cover']  # the servos' faces sit here
    horn = xs - (SERVO['horn'] - SERVO['face'])
    pins = [(ya + CENTER * math.sin(math.radians(a)), za - CENTER * math.cos(math.radians(a))) for a in PAIR]
    (y1, z1), (y2, z2) = pins
    cyl = lambda r, a, b, y, z: rod(2 * r, b - a, (a, y, z), 'x')
    vy = lambda r, a, b, x, z: cq.Solid.makeCylinder(r, b - a, cq.Vector(x, a, z), cq.Vector(0, 1, 0))
    bx = lambda a, b, y0, y1, z0, z1: cq.Workplane(obj=cq.Solid.makeBox(b - a, y1 - y0, z1 - z0, cq.Vector(a, y0, z0)))
    wp = lambda s: cq.Workplane(obj=s)
    flat = lambda pts, a, b: cq.Workplane('YZ', origin=(a, 0, 0)).polyline(pts).close().extrude(b - a)
    yaw = W['yaw']
    # the flange that bolts to the yaw servo, as theirs
    body = wp(vy(18, 38, 48, *yaw)).union(wp(vy(9.5, 48, 52.8, *yaw))).union(bx(yaw[0], x1, 38, 48, za - 18, za + 18))
    # the wall, as far back as the servos
    low, high, back = ya - 22.5, y2 + 20.5, z1 - 36  # below the first servo, above the second, behind the first
    edge = [(low, back), (y1 + 24, back), (high - 8, back + 6), (high, back + 6)]
    body = body.union(wp(cyl(18, x0, x1, ya, za))).union(bx(x0, x1, ya, 48, za - 18, za + 18)).union(flat(edge + [(high, za), (ya - 18, za), (ya - 18, z1 + 14), (low, z1 + 14)], x0, x1))
    # thicker under the gears, round the thrust bearing
    body = body.union(flat(edge + [(high, za - 18), (ya + 26, za - 18), (ya + 26, za), (ya - 18, za), (ya - 18, z1 + 14), (low, z1 + 14)], x1, x1 + W['pad']).cut(wp(cyl(18.5, x1 - 1, x1 + W['pad'] + 1, ya, za))))
    # a corner web from the flange to the wall, behind the hand's swing
    body = body.union(cq.Workplane('XY', origin=(0, 0, za - 18)).polyline([(yaw[0] + 10, 38), (x0, 38), (x0, 24)]).close().extrude(6))
    # what holds the cover: a rib beside the first servo, one from behind both to between the pinions, and one above that leans 45 degrees so it prints without supports
    nut = (y1 + 19.0, z1 - 3.75)
    body = body.union(bx(x1, xc, low, low + 8, back, z1 + 9)).union(bx(x1, xc, y1 + 14.5, y1 + 24, back, nut[1])).union(wp(cyl(5, x1, xc, *nut)))
    body = body.union(cq.Workplane('XZ', origin=(0, high, 0)).polyline([(x1, back + 6), (xc, back + 6), (xc, z2 - 37), (x1, z2 - 37 + xc - x1)]).close().extrude(8))
    body = body.cut(wp(cyl(9.8, x0 - 1, x1 + 1, ya, za)))  # the gear's hub turns in here
    for dx, dz in four(HUB['circle']):
        body = body.cut(wp(vy(1.6, 37, 53, yaw[0] + dx, yaw[1] + dz))).cut(wp(vy(3.0, 37, 41, yaw[0] + dx, yaw[1] + dz)))
    body = body.cut(wp(vy(3.0, 37, 53, *yaw)))
    posts = [(low + 4, back + 5), (low + 4, z1 + 4), (y1 + 19.25, z1 - 28.5), (high - 4, z2 - 42)]
    for y, z in posts:
        body = body.cut(wp(cyl(1.25, xc - 12, xc + 1, y, z)))
    sink = xs - 0.1 - HUB['through']  # where the head of the screw through that post sits, in the wall
    body = body.cut(wp(cyl(1.6, x0 - 1, xc + 1, *nut))).cut(wp(cyl(3.0, x0 - 1, sink, *nut)))
    put = lambda s, x, y, z: s.rotate((0, 0, 0), (0, 1, 0), 90).translate((x, y, z))
    out = lambda r, a, b, dx, dy: cq.Workplane('XY', origin=(dx, dy, a)).circle(r).extrude(b - a)
    # the gear, its hub through the wall to their WristRoll, held by four M3 with nuts in its far face
    top = W['roll'] + HUB['hub'] - xg  # where the hub screws end, from the gear's face
    g = gear(RATIO[1], MODULE, FACEW).union(cq.Workplane('XY').circle(9.5).extrude(-(W['gap'] + W['wall'] - 0.8)))
    for dx, dy in four(HUB['circle']):
        g = g.cut(out(1.6, -30, 50, dx, dy)).cut(cq.Workplane('XY', origin=(dx, dy, top - 0.5 - NUT[3][1])).polygon(6, 6.5).extrude(20))
    # the pinion, with a boss through the cover onto the servo's horn
    long = horn - (xg + 0.5)
    p = gear(RATIO[0], MODULE, FACEW - 1.0).rotate((0, 0, 0), (0, 0, 1), 180 / RATIO[0]).union(cq.Workplane('XY').circle(9.3).extrude(long))
    floor = long + SERVO['deep'] - 0.1 - HUB['pinion']
    for dx, dy in four(HUB['circle']):
        p = p.cut(out(1.55, -1, 50, dx, dy)).cut(out(2.9, -1, floor, dx, dy))
    # the one cover both servos are screwed to, thinned under their labels and round their M2 heads as theirs is, with a pocket for the through screw's nut
    cover = flat(edge + [(high, z2 - 35), (y2 + 14, z2 - 28), (y2 + 14, z2 + 14), (y2 - 14, z2 + 14), (y2 - 14, z1 + 14), (low, z1 + 14)], xc, xs)
    m2 = [(y + dy, z - dz) for y, z in pins for dy in (-10.25, 10.25) for dz in (8.3, 29.0)]
    for y, z in pins:
        cover = cover.cut(wp(cyl(11.0, xc - 1, xs + 1, y, z))).cut(bx(xs - 1.25, xs + 1, y - 7.5, y + 7.5, z - 35.0, z - 8.2))
    for y, z in posts:
        cover = cover.cut(wp(cyl(1.6, xc - 1, xs + 1, y, z)))
    for y, z in m2:
        cover = cover.cut(wp(cyl(1.15, xc - 1, xs + 1, y, z))).cut(wp(cyl(2.2, xc - 1, xs - W['thin'], y, z)))
    cover = cover.cut(wp(cyl(1.6, xc - 1, xs + 1, *nut))).cut(cq.Workplane('YZ', origin=(xs - 0.1 - NUT[3][1], *nut)).polygon(6, 6.5).extrude(5))
    d = dict(bracket=body.val(), gear=put(g, xg, ya, za).val(), cover=cover.val())
    s = {}
    for k, (dx, dy) in enumerate(four(HUB['circle'])):
        s[f'hub screw {k}'] = (screw(3, HUB['hub'], (W['roll'], ya + dy, za - dx), (1, 0, 0)), ())
    for n, (y, z) in enumerate(pins):
        d[f'pinion {n}'] = put(p, xg + 0.5, y, z).val()
        d[f'servo {n}'] = st3215().moved(cq.Location(cq.Plane(origin=(xs + SERVO['face'], y, z + SERVO['axis']), xDir=(0, 0, -1), normal=(0, 1, 0))))
        for k, (dx, dy) in enumerate(four(HUB['circle'])):
            s[f'pinion screw {4 * n + k}'] = (screw(3, HUB['pinion'], (xg + 0.5 + floor, y + dy, z - dx), (1, 0, 0)), (f'wrist servo {n}',))
    for k, (y, z) in enumerate(posts):
        s[f'cover screw {k}'] = (screw(3, HUB['cover'], (xs, y, z), (-1, 0, 0)), ('wrist bracket',))
    s['through screw'] = (screw(3, HUB['through'], (sink, *nut), (1, 0, 0)), ())
    for k, (y, z) in enumerate(m2):
        s[f'servo screw {k}'] = (screw(2, HUB['servo'], (xs - W['thin'], y, z), (1, 0, 0), 'pan'), (f'wrist servo {k // 4}',))
    return d, s


# ---- their arm, read from their STEP file -----------------------------------------------------------------------------
HAND_CAM = dict(y=-59.0, z=875.8, apart=20.0)  # the two holes on their effector where a camera goes


@lru_cache(None)
def whole_arm():
    """Every solid of their left arm (positive x in their file) from the carriage face out, hand and fingers too, and whether it is of their own pitch bracket and servo."""
    out = []
    for i, s in enumerate(cq.importers.importStep(str(THEIRS / 'Astra.STEP')).solids().vals()):
        b = s.BoundingBox()
        if b.xmin < 83.5 or b.zmin < 410 or b.ymin < -95 or s.Volume() < 500:
            continue
        bracket = abs(b.xmin - 408) < 0.3 and abs(b.xmax - 473) < 0.3
        pitch_servo = b.xmin > 453.5 and b.zmin > 755 and b.zmax < 795
        camera = abs(b.xmin - 406.5) < 0.3 and abs(b.xmax - 445.5) < 0.3
        if not camera:
            out.append((i, s, bracket or pitch_servo))
    return out


@lru_cache(None)
def stock_arm():
    """Their arm without the pitch servo and bracket that the gear replaces."""
    return [(i, s) for i, s, pitch in whole_arm() if not pitch]


def hand_camera():
    """A plate on their effector with a tongue that a webcam's own clip grips, in their frame."""
    x, y, z = W['yaw'][0], HAND_CAM['y'], HAND_CAM['z']
    b = cq.Workplane(obj=cq.Solid.makeBox(32, 5, 20, cq.Vector(x - 16, y, z - 10))).union(cq.Workplane(obj=cq.Solid.makeBox(32, 20, 5, cq.Vector(x - 16, y, z + 5))))
    return cut(b.val(), *[cq.Solid.makeCylinder(1.6, 8, cq.Vector(x + s * HAND_CAM['apart'] / 2, y - 1, z), cq.Vector(0, 1, 0)) for s in (-1, 1)])


def webcam():
    """A C270 on that tongue."""
    x, y, z = W['yaw'][0], HAND_CAM['y'] + 20, HAND_CAM['z'] - 5
    return cq.Solid.makeBox(72, 32, 26, cq.Vector(x - 36, y, z))


def to_robot(s, z, side=1):
    """From their frame to ours, with the shoulder at height z."""
    t = s.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 1, 1), 120)  # their x, y, z become our y, z, x
    t = t.translate(cq.Vector(SHOULDER['x'] - 454.75, FACE_Y - 84.0, z - 80.0))
    return t if side > 0 else flip(t)


# ---- the robot ---------------------------------------------------------------------------------------------------------
def stay_line():
    """Where the stay runs: its foot on the deck, its direction, how long its middle line is, and a point on it (how far up, how far to its front)."""
    a, b = (STAY['foot'], TOP), (-BAR[0] / 2, TOP + STAY['up'])
    t = math.hypot(b[0] - a[0], b[1] - a[1])
    u = ((b[0] - a[0]) / t, (b[1] - a[1]) / t)
    L = (-BAR[0] / 2 - 1.0 - u[1] * 20 - a[0]) / u[0]  # its square top just clears the column
    return a, u, L, lambda s, w: (a[0] + u[0] * s + u[1] * w, a[1] + u[1] * s - u[0] * w)


def on_slot(z, w):
    """The point of the stay's slot w off its middle line that is z above the deck."""
    a, u, L, at = stay_line()
    return at((z + u[0] * w) / u[1], w)


def build(lift=0.0, arms=True):
    """lift is how far up the carriages are, 0 to 1."""
    P = []
    add = lambda name, kind, s, kg=None, into=(): P.append(Part(name, kind, s, kg if kg is not None else s.Volume() * {'wood': KG['ply'], 'print': KG['print'], 'screw': KG['steel']}.get(kind, 0), into))
    both = lambda name, kind, s, kg=None, into=(): (add(name + ' l', kind, s, kg, into), add(name + ' r', kind, flip(s), kg, into))
    bolt = lambda name, *a, into=(), **k: add(name, 'screw', screw(*a, **k), None, into)
    bolts = lambda name, *a, into=(), **k: both(name, 'screw', screw(*a, **k), None, into)
    D, u3 = DECK, (0, 0, 1)
    under, top = D['under'], TOP
    # ---- deck: two layers glued
    r, ax, yi = WHEEL['d'] / 2, WHEEL['x'], WHEEL['mid'] - WHEEL['w'] / 2
    foot = [(x, s * 20.0) for s in (-1, 0, 1) for x in (-10.0, 10.0)]
    mfoot = [(MOTOR['face'] - x, MOTOR['y'] + s * y) for x, y in MOTOR['slots'] for s in (-1, 1)]
    axles = [(ax + dx, yi - dy) for dx in (-24, 24) for dy in (12, 36)]
    casters = [(CASTER['x'] + a * CASTER['bolts'][0] / 2, CASTER['y'] + b * CASTER['bolts'][1] / 2) for a in (-1, 1) for b in (-1, 1)]
    up_down = lambda d, x, y: rod(d, TWO + 2, (x, y, under - 1), 'z')
    deck = [up_down(5.5, x, y) for x, y in foot] + [up_down(4.5, x, s * y) for x, y in mfoot for s in (1, -1)] + [up_down(6.5, x, s * y) for x, y in axles for s in (1, -1)]
    deck += [sunk(6, TWO + 1, (x, s * y, top), (0, 0, -1)) for x, y in casters for s in (1, -1)]
    deck += [up_down(6.0, x, s * 110.0) for x in (-252.0, -170.0) for s in (1, -1)]  # straps for the battery
    add('deck', 'wood', cut(box(D['x0'], D['x1'], -D['w'] / 2, D['w'] / 2, under, top), *deck))
    # ---- column: three bars side by side with bolts through all of them
    through = [rod(5.3, 80, (-10.0, -40, top + z), 'y') for z in BOLTS]
    bores = lambda y: [rod(4.2, BAR[2] + 2, (x, y, top - 1), 'z') for x in (-10, 10)]
    add('middle bar', 'bar', cut(box(-20, 20, -POST_Y, POST_Y, top, top + BAR[2]), *through, *bores(0)), 1.184)
    both('post', 'bar', cut(box(-20, 20, POST_Y, OUT_Y, top, top + BAR[2]), *through, *bores(20)), 1.184)
    for z in BOLTS:
        bolt('column bolt', 5, 65.0, (-10, OUT_Y, top + z), (0, -1, 0), head='button')
        add('column nut', 'screw', cut(rod(9.2, 2.7, (-10, -OUT_Y - 2.7, top + z), 'y'), rod(5.0, 10, (-10, -OUT_Y - 5, top + z), 'y')))
    for x, y in foot:
        bolt('foot screw', 5, 40.0, (x, y, under), u3, into=('middle bar', 'post'))
    # ---- stay
    a, u, L, at = stay_line()
    stay = cq.Workplane('XZ', origin=(0, POST_Y, 0)).polyline([at(-60, -20), at(-60, 20), at(L, 20), at(L, -20)]).close().extrude(2 * POST_Y).intersect(cq.Workplane(obj=box(-700, 0, -POST_Y, POST_Y, top, top + 1500)))
    add('stay', 'bar', stay.val(), 0.79 * L / 1000)
    cheek = [(a[0] - 45, top), (a[0] + 75, top), (a[0] + 105, top + 130), (a[0] + 5, top + 130)]
    ch = [on_slot(z, w) for z in (55.0, 100.0) for w in (-10, 10)]
    for s_, t_ in ((1, 'l'), (-1, 'r')):
        y0 = POST_Y if s_ > 0 else -POST_Y - PLY
        yo = s_ * (POST_Y + PLY)
        c = sheet(cheek, [], y0, PLY)
        add(f'foot cheek {t_}', 'wood', cut(c, *[sunk(5, PLY + 1, (x, yo, z), (0, -s_, 0)) for x, z in ch]))
        add(f'foot cleat {t_}', 'wood', box(a[0] - 45, a[0] + 75, *sorted((yo, yo + s_ * PLY)), top, top + 30))
        for x, z in ch:
            bolt(f'cheek screw {t_}', 5, 16.0, (x, yo, z), (0, -s_, 0), head='flat', into=('stay',))
    # two printed brackets hold its head to the outer bars' back slots
    zb, side, flange = top + STAY['up'], 5.0, 7.0
    hb = cq.Workplane('XZ', origin=(0, POST_Y + side, 0)).polyline([at(L - 85, -18), at(L - 85, 18), (-20, zb - 190), (-20, zb - 5), at(L - 5, 18), at(L - 5, -18)]).close().extrude(side)
    hb = hb.union(cq.Workplane(obj=box(-20 - flange, -20, POST_Y, OUT_Y - 0.5, zb - 190, zb - 5)))
    hb_stay = [at(L - d, w) for d in (25, 65) for w in (-10, 10)]
    hb_post = [zb - 165, zb - 97, zb - 30]
    hb = cut(hb.val(), *[rod(5.3, 30, (x, POST_Y - 5, z), 'y') for x, z in hb_stay], *[rod(5.3, 20, (-35, POST_Y + 10, z)) for z in hb_post])
    both('head bracket', 'print', hb)
    for x, z in hb_stay:
        bolts('head screw', 5, 10.0, (x, POST_Y + side, z), (0, -1, 0), head='button', into=('stay',))
    for z in hb_post:
        bolts('head flange screw', 5, 12.0, (-20 - flange, POST_Y + 10, z), (1, 0, 0), head='button', into=('post',))
    # ---- rails, blocks
    rail = box(RAIL['x'] - 7.5, RAIL['x'] + 7.5, OUT_Y, OUT_Y + RAIL['h'], top, top + RAIL['L'])
    both('rail', 'bought', rail, 2.1)
    z = LOW + lift * (HIGH - LOW)
    for k, dz in (('low', -BLOCK_Z), ('high', BLOCK_Z)):
        b = box(RAIL['x'] - 17, RAIL['x'] + 17, OUT_Y + BLOCK['under'], OUT_Y + BLOCK['h'], z + dz - BLOCK['L'] / 2, z + dz + BLOCK['L'] / 2)
        both(f'block {k}', 'bought', cut(b, rail), 0.18)
    # ---- carriage: two layers glued, with nuts glued into pockets
    Q = PLATE
    bh = [(RAIL['x'] + a_, z + s * BLOCK_Z + c) for s in (1, -1) for a_ in (-13, 13) for c in (-13, 13)]
    ah = [(SHOULDER['x'] + a_, z + SHOULDER['up'] + c) for a_ in (-30, 30) for c in (-40, 0, 40)]
    ch = [(PULLEY['x'] + a_, z + c) for a_ in (-10, 10) for c in (-10, 10)]
    outline = [(Q['x0'], z + Q['z0']), (Q['x_low'], z + Q['z0']), (Q['x_low'], z + Q['step']), (Q['x1'], z + Q['step']), (Q['x1'], z + Q['z1']), (Q['x0'], z + Q['z1']), (Q['x0'], z + Q['ear_z']), (Q['ear'], z + Q['ear_z']), (Q['ear'], z - Q['ear_z']), (Q['x0'], z - Q['ear_z'])]
    plate = sheet(outline, [(x, zz, 4.5) for x, zz in bh + ch] + [(x, zz, 5.5) for x, zz in ah], IN_Y, TWO)
    w, d = SINK['block']
    plate = cut(plate, *[rod(w, d + 1, (x, FACE_Y - d, zz), 'y') for x, zz in bh])
    w, d = SINK['arm']
    plate = cut(plate, *[rod(w, d + 1, (x, IN_Y - 1, zz), 'y') for x, zz in ah])
    w, d = SINK['clamp']
    plate = cut(plate, *[rod(w, d + 1, (x, FACE_Y - d, zz), 'y') for x, zz in ch])
    both('carriage', 'wood', plate)
    for x, zz in bh:
        bolts('carriage screw', 4, 25.0, (x, FACE_Y - SINK['block'][1], zz), (0, -1, 0), into=('block',))
    for x, zz in ah:
        bolts('arm bolt', 5, 35.0, (x, FACE_Y + SHOULDER['seat'], zz), (0, -1, 0))
        both('arm nut', 'screw', cut(rod(NUT[5][0], NUT[5][1], (x, IN_Y + SINK['arm'][1] - NUT[5][1], zz), 'y'), rod(5.0, 10, (x, IN_Y - 2, zz), 'y')))
    # ---- belt, pulley, motor
    px = PULLEY['x']
    for name, y0, y1 in (('belt', BELT_Y, BELT_Y), ('belt back run', MOTOR['y'] - PULLEY_R, IDLER_Y - radius(IDLER['teeth']))):
        s = cq.Workplane('YZ', origin=(px - 7.5, 0, 0)).polyline([(y0 - 1.5, MOTOR['z']), (y0 + 1.5, MOTOR['z']), (y1 + 1.5, IDLER_Z), (y1 - 1.5, IDLER_Z)]).close().extrude(15.0)
        both(name, 'bought', s.val(), 0.06)
    cx0, cx1 = px - 15, px + 15
    front = box(cx0, cx1, BELT_Y + 1.5, IN_Y, z - 20, z + 20)
    back = box(cx0, cx1, BELT_Y - 7.5, BELT_Y - 1.5, z - 20, z + 20)
    ch_ = [rod(4.5, 40, (x, BELT_Y - 20, zz), 'y') for x, zz in ch]
    both('belt clamp', 'print', cut(front, *ch_))
    both('belt clamp back', 'print', cut(back, *ch_, *[rod(3.3, 15.6, (px - 7.8, BELT_Y - 1.5, z + 5 * k)) for k in range(-3, 4)]))  # the belt's teeth sit in these
    for x, zz in ch:
        bolts('clamp screw', 4, 35.0, (x, BELT_Y - 7.5, zz), (0, 1, 0))
        both('clamp nut', 'screw', cut(rod(NUT[4][0], NUT[4][1], (x, FACE_Y - SINK['clamp'][1], zz), 'y'), rod(4.0, 10, (x, FACE_Y - 12, zz), 'y')))
    my, mz, mf = MOTOR['y'], MOTOR['z'], MOTOR['face']
    both('pulley', 'bought', cut(rod(2 * PULLEY_R - 3.2, PULLEY['w'], (px - PULLEY['w'] / 2, my, mz)), rod(8, 40, (px - 20, my, mz))), 0.04)
    both('lift motor', 'bought', box(mf - MOTOR['L'], mf, my - 28.5, my + 28.5, mz - 28.5, mz + 28.5).fuse(rod(8, MOTOR['shaft'], (mf, my, mz))), 1.8)
    mount = cq.Workplane(obj=cut(box(mf, mf + 3, my - 32.5, my + 32.5, top, mz + 29), rod(38.1, 9, (mf - 3, my, mz)))).union(cq.Workplane(obj=box(mf - 65, mf, my - 32.5, my + 32.5, top, top + 3)))
    mount = cut(mount.val(), *[rod(4.3, 10, (x, y, top - 3), 'z') for x, y in mfoot])
    both('motor bracket', 'bought', mount, 0.16)
    for x, y in mfoot:
        bolts('bracket screw', 4, 35.0, (x, y, top + 3), (0, 0, -1))
    # ---- idler on a bracket that a jack screw pushes up to tighten the belt
    ip, iw = IDLER_PLATE, IDLER['w']
    both('idler', 'bought', cut(rod(2 * radius(IDLER['teeth']) - 3.2, iw, (px - iw / 2, IDLER_Y, IDLER_Z)), rod(5, 40, (px - 20, IDLER_Y, IDLER_Z))), 0.04)
    zt = top + BAR[2]
    gap = (px - iw / 2 - 1.0, px + iw / 2 + 1.0)
    back = gap[0] - ip
    web = (1.0, IDLER_Y - radius(IDLER['teeth']) - 3.0)  # beside the belt's back run
    ib = cq.Workplane(obj=box(back, -20, *web, IDLER_Z - 70, zt + 18)).union(cq.Workplane(obj=box(gap[1], -20, web[0], IDLER_Y + 11, IDLER_Z - 20, zt + 18))).union(cq.Workplane(obj=box(back, gap[0], web[0], IDLER_Y + 11, IDLER_Z - 20, zt + 18)))
    ib = ib.union(cq.Workplane(obj=box(-20, 0, POST_Y + 0.5, OUT_Y - 0.5, zt + 4, zt + 18)))
    jack = (-10.0, POST_Y + 10)
    slots = (-54, -22)  # below the idler, where its screws go into the bar's slot
    ib = cut(ib.val(), rod(5.2, 60, (-70, IDLER_Y, IDLER_Z)), rod(5.3, 40, (*jack, zt), 'z'), rod(NUT[5][0] * 1.155 + 0.3, 5, (*jack, zt + 3.9), 'z'),
             *[box(back - 1, -19, POST_Y + 7.35, POST_Y + 12.65, IDLER_Z + c - 10, IDLER_Z + c + 10) for c in slots])
    both('idler bracket', 'print', ib)
    bolts('idler bolt', 5, 40.0, (-20, IDLER_Y, IDLER_Z), (-1, 0, 0))
    for c in slots:
        bolts('idler bracket screw', 5, 40.0, (back, POST_Y + 10, IDLER_Z + c), (1, 0, 0), into=('post',))
    bolts('jack screw', 5, 25.0, (*jack, zt + 25.0), (0, 0, -1), into=('idler bracket',))
    # ---- bottom switch and bumper
    hx, hy = 32.0, 78.0
    sz = LOW + PLATE['step'] - 23.0  # bottom of the switch, its lever trips 23 mm up
    h = cq.Workplane(obj=box(hx, hx + 28, IN_Y, 86, top, top + 5)).union(cq.Workplane(obj=box(hx, hx + 28, hy, hy + 5, top, sz + 14))).union(cq.Workplane('YZ', origin=(hx + 11, 0, 0)).polyline([(hy, top + 5), (hy, top + 25), (IN_Y, top + 5)]).close().extrude(6.0))
    h = cut(h.val(), *[rod(4.5, 20, (hx + dx, IN_Y + 7, top - 5), 'z') for dx in (5, 23)], *[box(hx + 14 + s * 11.1 - 1.6, hx + 14 + s * 11.1 + 1.6, hy - 5, hy + 10, sz - 5, sz + 12) for s in (-1, 1)])
    both('switch holder', 'print', h)
    both('bottom switch', 'bought', cut(box(hx, hx + 28, hy - 10.3, hy, sz, sz + 16), *[rod(3.1, 20, (hx + 14 + s * 11.1, hy - 15, sz + 3), 'y') for s in (-1, 1)]).fuse(box(hx + 2, hx + 26, hy - 8, hy - 3, sz + 16, sz + 22.5)), 0.01)
    both('bumper', 'bought', rod(20, BUMPER, (10, IN_Y + 12, top), 'z'), 0.01)
    # ---- wheels, axle blocks in two halves, casters
    flat_z = r - WHEEL['axle'] / 2 + WHEEL['flat']
    both('drive wheel', 'bought', rod(WHEEL['d'], WHEEL['w'], (ax, yi, r), 'y').fuse(rod(WHEEL['axle'], WHEEL['stub'], (ax, yi - WHEEL['stub'], r), 'y').intersect(box(ax - 20, ax + 20, yi - 60, yi, r - 10, flat_z))), 2.5)
    bore = rod(WHEEL['axle'] + 0.2, 60, (ax, yi - 54, r), 'y').intersect(box(ax - 20, ax + 20, yi - 60, yi + 10, r - 10, flat_z + 0.1))
    vert = [rod(6.5, 80, (x, y, r - 30), 'z') for x, y in axles]
    both('axle block top', 'print', cut(box(ax - 36, ax + 36, yi - 48, yi - 4, r + 0.6, under), bore, *vert))
    both('axle block low', 'print', cut(box(ax - 36, ax + 36, yi - 48, yi - 4, r - 20, r - 0.6), bore, *vert))
    for x, y in axles:
        bolts('axle bolt', 6, 80.0, (x, y, r - 20), u3)
    cx, cy, C = CASTER['x'], CASTER['y'], CASTER
    tip = C['h'] - C['thick']
    s = rod(C['d'], C['w'], (cx - C['trail'], cy - C['w'] / 2, C['d'] / 2), 'y')
    p = cut(box(cx - C['plate'][0] / 2, cx + C['plate'][0] / 2, cy - C['plate'][1] / 2, cy + C['plate'][1] / 2, tip, C['h']), *[rod(8, 20, (x, y, tip - 5), 'z') for x, y in casters])
    for k in (-1, 1):
        s = s.fuse(cq.Workplane('XZ', origin=(0, cy + k * 18 + 1.7, 0)).polyline([(cx - 22, tip), (cx + 22, tip), (cx - C['trail'] + 12, C['d'] / 2 - 8), (cx - C['trail'] - 12, C['d'] / 2 - 8)]).close().extrude(3.4).val())
    both('caster', 'bought', s.fuse(p), 0.65)
    both('caster pad', 'bought', cut(box(cx - C['plate'][0] / 2, cx + C['plate'][0] / 2, cy - C['plate'][1] / 2, cy + C['plate'][1] / 2, C['h'], under), *[rod(8, 20, (x, y, tip - 5), 'z') for x, y in casters]), 0.02)
    for x, y in casters:
        bolts('caster screw', 6, 35.0, (x, y, top), (0, 0, -1), head='flat')
    # ---- weight, battery
    n = 0
    for s in (1, -1):
        for k in range(BRICKS):
            across, row = k % 2, k // 2
            y = s * (37 + BRICK[1] / 2 + across * (BRICK[1] + 1))
            x = D['x0'] + 2 + row * (BRICK[2] + 1)
            add(f'brick {n}', 'bought', box(x, x + BRICK[2], y - BRICK[1] / 2, y + BRICK[1] / 2, top, top + BRICK[0]), BRICK[0] * BRICK[1] * BRICK[2] * KG['brick'])
            n += 1
    add('battery', 'bought', box(-244, -244 + BATTERY[1], -BATTERY[0] / 2, BATTERY[0] / 2, top, top + BATTERY[2]), 2.2)
    # ---- boards on two plywood panels screwed to the stay's sides
    pz = top + 230
    for t_, s_, x0, x1, dz in (('board panel', -1, -325, -110, 240), ('lift board panel', 1, -325, -110, 240)):
        yo = s_ * (POST_Y + PLY)
        ph = [on_slot(pz - top + d, w) for d in (30.0, 210.0) for w in (-10, 10)]
        add(t_, 'wood', cut(box(x0, x1, *sorted((s_ * POST_Y, yo)), pz, pz + dz), *[sunk(5, PLY + 1, (x, yo, zz), (0, -s_, 0)) for x, zz in ph]))
        for x, zz in ph:
            bolt('panel screw', 5, 16.0, (x, yo, zz), (0, -s_, 0), head='flat', into=('stay',))
    yb = -POST_Y - PLY
    add('board drive', 'bought', box(-255, -115, yb - 22, yb - 2, pz + 4, pz + 94), 0.2)
    add('board 12 V', 'bought', box(-235, -115, yb - 45, yb - 2, pz + 100, pz + 180), 0.45)
    add('computer', 'bought', box(-205, -115, yb - 30, yb - 2, pz + 186, pz + 236), 0.12)
    for k in range(2):
        add(f'board lift {k}', 'bought', box(-305 + k * 98, -209 + k * 98, POST_Y + PLY + 2, POST_Y + PLY + 36, pz + 60, pz + 178), 0.3)
    add('board fuses', 'bought', box(-260, -140, POST_Y + PLY + 2, POST_Y + PLY + 32, pz + 4, pz + 54), 0.15)
    add('board esp32', 'bought', box(-290, -130, POST_Y + PLY + 2, POST_Y + PLY + 22, pz + 184, pz + 236), 0.06)
    # ---- stop switch on a shelf on the stay's left side
    zs = top + 545
    sx = on_slot(zs - top - 25, 0)[0]
    sh = [on_slot(zs - top - d, w) for d, w in ((45, -10), (45, 10), (14, -10), (14, 10))]
    s = cq.Workplane(obj=box(sx - 36, sx + 36, POST_Y, POST_Y + 7, zs - 60, zs + 6)).union(cq.Workplane(obj=box(sx - 36, sx + 36, POST_Y, POST_Y + 84, zs, zs + 6)))
    for e in (-36, 31):
        s = s.union(cq.Workplane('YZ', origin=(sx + e, 0, 0)).polyline([(POST_Y + 6, zs - 60), (POST_Y + 6, zs), (POST_Y + 80, zs)]).close().extrude(5.0))
    sy = POST_Y + 48
    add('stop shelf', 'print', cut(s.val(), rod(25, 30, (sx, sy, zs - 10), 'z'), *[rod(5.5, 30, (sx + k * 24, sy, zs - 10), 'z') for k in (-1, 1)], *[rod(5.3, 20, (x, POST_Y - 5, zz), 'y') for x, zz in sh[:2]]))
    for x, zz in sh[:2]:
        bolt('shelf screw', 5, 12.0, (x, POST_Y + 7, zz), (0, -1, 0), head='button', into=('stay',))
    add('stop switch', 'bought', cut(rod(58, 22, (sx, sy, zs + 28), 'z').fuse(rod(24.5, 30, (sx, sy, zs), 'z')).fuse(box(sx - 28, sx + 28, sy - 21.5, sy + 21.5, zs - 43, zs)), *[rod(5.5, 12, (sx + k * 24, sy, zs - 10), 'z') for k in (-1, 1)]), 0.3)
    # ---- camera
    mast = cq.Workplane(obj=box(-20, 20, -10, 10, zt, zt + 6)).union(cq.Workplane(obj=box(-4, 4, -10, 10, zt, zt + 60))).union(cq.Workplane(obj=box(-4, 60, -10, 10, zt + 50, zt + 60)))
    add('camera mast', 'print', cut(mast.val(), *[rod(5.3, 20, (x, 0, zt - 5), 'z') for x in (-10, 10)]))
    for x in (-10, 10):
        bolt('mast screw', 5, 16.0, (x, 0, zt + 6), (0, 0, -1), head='button', into=('middle bar',))
    add('camera', 'bought', cut(box(40, 72, -36, 36, zt + 40, zt + 88), box(30, 80, -15, 15, zt + 49, zt + 61)), 0.075)
    if arms:
        d, scr = wrist()
        for side, t in ((1, 'l'), (-1, 'r')):
            for i, s in stock_arm():
                add(f'arm {i} {t}', 'theirs', to_robot(s, z + SHOULDER['up'], side), 0.0)
            for n, s in d.items():
                add(f'wrist {n} {t}', 'bought' if n.startswith('servo') else 'print', to_robot(s, z + SHOULDER['up'], side))
            for n, (s, into) in scr.items():
                add(f'wrist {n} {t}', 'screw', to_robot(s, z + SHOULDER['up'], side), None, into)
            add(f'hand camera plate {t}', 'print', to_robot(hand_camera(), z + SHOULDER['up'], side))
            add(f'hand camera {t}', 'bought', to_robot(webcam(), z + SHOULDER['up'], side))
    return P


# Every screw of ours: what, how many, size, length, how far from under its head to where its thread starts to hold, what it holds in, the least and the most it may go in there.
def screws():
    d = wrist_stack()
    fork = PULLEY['x'] - IDLER['w'] / 2 - 1.0 - IDLER_PLATE
    T = ('a T-nut', 2.0, SLOT)
    rows = [('three bars together', 6, 5, 65, 3 * BAR[1], 'a thin nut', 2.7, 6.0), ('rail to bar', 26, 4, 14, RAIL['seat'], *T), ('column to deck', 6, 5, 40, TWO, 'the bar’s own bore, tapped', 10.0, 20.0),
            ('axle block', 8, 6, 80, (TOP - (WHEEL['d'] / 2 - 20)) + 1.6, 'a nut', NUT[6][1], 12.0), ('caster', 8, 6, 35, TWO + CASTER['pad'] + CASTER['thick'], 'a nut', NUT[6][1], 8.0), ('motor bracket to deck', 8, 4, 35, 3 + TWO + 0.8, 'a nut', NUT[4][1], 12.0),
            ('carriage to block', 16, 4, 25, TWO - SINK['block'][1] + SPACER, 'the block', 3.0, BLOCK['thread']), ('arm to carriage', 12, 5, 35, SHOULDER['seat'] + TWO - SINK['arm'][1], 'a nut glued in the wood', NUT[5][1], SINK['arm'][1]),
            ('belt clamp', 8, 4, 35, IN_Y - (BELT_Y - 7.5) + TWO - SINK['clamp'][1], 'a nut glued in the wood', NUT[4][1], SINK['clamp'][1]), ('idler', 2, 5, 40, -20 - fork, 'a lock nut', 5.0, 12.0),
            ('idler bracket', 4, 5, 40, -20 - fork, *T), ('idler jack', 2, 5, 25, 7.0, 'a nut in the print', NUT[5][1], 25.0), ('foot cheek', 8, 5, 16, PLY, *T), ('head bracket to stay', 8, 5, 10, 5.0, *T), ('head bracket to bars', 6, 5, 12, 7.0, *T),
            ('panel', 8, 5, 16, PLY, *T), ('stop shelf', 2, 5, 12, 7.0, *T), ('camera mast', 2, 5, 16, 6.0, 'the bar’s own bore, tapped', 8.0, 20.0), ('bottom switch', 4, 3, 20, 5.0 + 10.3, 'a nut', NUT[3][1], 8.0),
            ('gear hub', 8, 3, HUB['hub'], d['hub'], 'a nut in the gear', NUT[3][1], 6.0), ('pinion', 16, 3, HUB['pinion'], d['pinion'], 'the servo’s horn', 2.0, SERVO['deep']), ('servo cover', 8, 3, HUB['cover'], W['cover'], 'a printed post', 7.0, 12.0),
            ('cover, from the wall', 2, 3, HUB['through'], d['through'], 'a nut in the cover', NUT[3][1], 3.0), ('servo to cover', 16, 2, HUB['servo'], W['thin'], 'the servo', 3.0, 4.5), ('hand camera', 4, 3, 8, 5.0, 'a brass insert', 2.5, 4.0)]
    return [dict(name=n, count=k, d=dd, L=L, grip=round(g, 2), into=w, engaged=round(L - g, 2), least=lo, most=hi) for n, k, dd, L, g, w, lo, hi in rows]


def wrist_stack():
    xg = W['x'] + W['wall'] + W['gap']
    xs = xg + FACEW + 1.0 + W['cover']
    horn = xs - (SERVO['horn'] - SERVO['face'])
    return dict(hub=HUB['hub'] - 0.5 - NUT[3][1], pinion=HUB['pinion'] - (SERVO['deep'] - 0.1), through=HUB['through'] - NUT[3][1], horn=horn)


ARM_KG = 0.70739 + 0.75209 + 0.39722 + 0.087098 + 0.076944 + 0.13935 + 2 * 0.046957 + 0.12 + 0.21  # their URDF, one arm from the carriage out, a webcam with its plate, and what the two-servo wrist adds
if __name__ == '__main__':
    P = build(0.5)
    print(len(P), 'parts', round(sum(p.kg for p in P if p.kind != 'theirs' and not p.name.startswith(('wrist', 'hand'))) + 2 * ARM_KG, 1), 'kg')
    print('shoulder', round(FACE_Y + SHOULDER['out'], 1), 'out,', round(LOW + SHOULDER['up']), 'to', round(LOW + TRAVEL + SHOULDER['up']), 'high of', round(HIGH + SHOULDER['up']), 'gear', RATIO, 'center', CENTER, 'stay', [round(v, 2) for v in (stay_line()[2], *stay_line()[1])])
    print({p.name: round(p.kg, 2) for p in P if p.kg > 0.3})
    for s in screws():
        if not s['least'] <= s['engaged'] <= s['most']:
            print('SCREW', s)
