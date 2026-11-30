"""Every number the base is drawn from, in mm and kg. x is forward, y is left, z is up, and the origin is on the floor in the middle of the four wheels."""
import numpy as np

# bought parts, off the makers' drawings. est marks a size no drawing gives, to be measured when the part arrives
PLY = 11.9  # 1/2 in birch plywood, 15/32 in thick. every wooden part is this thick, or two of it glued together
RAIL = dict(w=15.0, h=15.0, hole=4.5, cb=7.5, cb_deep=5.3, pitch=60.0, end=30.0, kg_m=1.45, length=1500.0)  # HGR15 sizes for the VEVOR 15 mm kit, whose page prints none
BLOCK = dict(L=61.4, W=34.0, H=28.0, H1=4.3, B=26.0, C=26.0, thread=5.0, kg=0.18, dyn=11380.0, stat=16970.0, MR=120.0, MP=100.0)  # HGH15CA, loads from the lowest HG15 sheet
MOTOR = dict(behind=116.4, gear_d=36.0, d=37.5, gear_l=41.4, shaft=79.5, shaft_d=8.0, square=16.0, recess=18.5, kg=0.458, stall_nm=3.73, stall_a=9.2, rpm=223.0, idle_a=0.25)  # goBILDA 5204-8002-0027
HOIST = dict(behind=137.6, gear_d=36.0, d=38.5, gear_l=50.3, shaft=79.5, shaft_d=8.0, square=16.0, recess=18.5, kg=0.558, stall_nm=27.56, stall_a=30.0, rpm=70.0, idle_a=0.8, rated_nm=4.95, rated_a=6.0, duty=0.25, fuse=10.0)  # goBILDA 5304-8002-0139 on 12 V, its sizes off the 71.2:1 drawing, which has the same three gear stages
WHEEL = dict(d=96.0, w=38.0, web=6.0, kg=0.207, rollers=10, roller_d=17.0, bore=14.0, shallow=13.0, deep=19.0)
HUB = dict(flange_to_back=20.0, boss=2.0, boss_d=14.0, d=24.0, swept=30.7, square=16.0, kg=0.023)  # 1310-0016-4008
BEARING = dict(od=22.0, t=7.0, bore=8.0, kg=0.012, stat=1370.0, dyn=3300.0)  # 1600-0722-0008, a common 608
SPACER = dict(id=8.0, od=10.0, L=20.0, kg=0.002)
SPROCKET = dict(teeth=14, pd=35.95, od=39.5, w=2.8, clamp_d=28.0, clamp_l=9.0, shim=1.0, kg=0.040)  # goBILDA 3302-4008-0014, steel, clamps on the shaft. all but the teeth and the weight are est
LINK = dict(pitch=8.0, h=7.1, w=8.6, kg_m=0.192, work=1177.0, snap=4400.0)  # 8 mm steel chain (05B), 120 kg working load. what snaps it is the usual for 05B, est
BRACE = dict(leg=25.4, w=16.0, t=2.0, kg=0.015)  # 1 in steel corner brace, est
TAIL = dict(d=28.0, L=65.0, kg=0.45)  # a 1 lb lead fishing weight on the loose end of the chain
ARM = dict(plate=(100.0, 200.0, 8.0), to_axis=64.5, bolts=39.5, kg=3.87, body=(95.0, 95.0, 54.0), bricks=4)  # Maker Arm, read off its mesh
HEAVY = dict(kg=6.7, bricks=8)  # Seeed reBot B601-RS, the heaviest arm the base is checked for
BATTERY = dict(size=(77.0, 142.0, 285.0), kg=3.16, full=54.6, amps=30.0, peak=60.0, wh=480.0)  # VEVOR 48 V 10 Ah. the page prints no size, drawn as big as the 20 Ah pack so either fits
CHAIN = dict(w=28.0, t=15.0, y=-116.5, z=1080.0, R=35.0, hang=660.0, kg_m=0.5)  # Maker Store 10 x 20 cable chain with both arms' cables in it
TEE = {4: dict(flange=15.0, t=1.2, barrel=5.5, L=8.0, kg=0.003), 5: dict(flange=17.0, t=1.5, barrel=6.5, L=10.0, kg=0.004)}  # tee nuts, est
BUMPER = dict(d=12.7, h=3.5, kg=0.0005)  # stick-on rubber foot
DRIVER = (50.0, 50.0, 43.0)  # one BTS7960 board with its heat sink
BRAKE = dict(size=(50.0, 29.0, 15.0), ohm=6.8, w=50.0, kg=0.032)  # aluminum cased resistor on the sixth board, est sizes. it burns what the lift gives back on its way down
CONV12 = (118.0, 80.0, 28.0)  # Daygreen 36/48 to 12 V, 40 A, 0.7 kg
BRICK = dict(size=(102.0, 203.0, 57.0), kg=2.0)  # concrete or clay brick, 8 x 4 x 2 1/4 in, weigh them

RHO_AL, RHO_ST, RHO_PLY, RHO_STONE = 2.70e-6, 7.85e-6, 0.60e-6, 2.0e-6
E_PLY = (7000.0, 5000.0, 600.0)  # MPa along the face grain, across it, and shear. low end for plywood with hardwood inside
GRAIN = {'deck': 'y', 'rib': 'y', 'inner rail': 'x', 'outer rail': 'x', 'tie': 'y', 'column': 'z', 'long brace': 'z', 'lid': 'y', 'carriage panel': 'y'}  # which way the face grain of each panel runs on the base, for the strength check and for cutting. any other piece has it along its length

H_LO, H_HI = 470.0, 1660.0  # shoulder heights

# wheels, along the axle, for the left side (the right side mirrors it)
WX_F, WX_R, ZW = 260.0, -260.0, WHEEL['d'] / 2
Y_IN = 205.0  # inner face of the inner rail, which is two layers thick, where the motor's face sits
Y_IN2 = Y_IN + 2 * PLY
HUB_BACK = Y_IN2 + 5.9
TRACK = HUB_BACK + HUB['flange_to_back']  # the hub's flange is in the wheel's middle plane
Y_OUT = TRACK + HUB['boss'] + SPACER['L'] + 0.3  # inner face of the outer rail, with the bearing flush in it
Y_OUT2 = Y_OUT + PLY
RAIL_Z0, DECK_Z = 24.0, 72.0  # bottom of the wooden rails, underside of the deck
TOP = DECK_Z + PLY
NOSE = WX_F + ZW  # front edge of the wheels and the deck
TIE_X = 182.0
STRIP_IN, STRIP_OUT = 211.5, 168.0  # half lengths of the square strips along the inner and the outer rails
STRIP_RIB = Y_IN - 2 * PLY - 0.2  # half length of the one behind rib 2, between the inner rails' strips
POCKET = 25.4  # the bearings sit in thick epoxy in a 1 in hole, set with the shaft in place
NOTCH = WX_F - ZW - 7.0  # the deck is narrow beyond this

# column, carriage and shoulders
SHOULDER_X = 210.0
ARM_Y = 140.0
CAR_FRONT = SHOULDER_X - ARM['to_axis']
CAR_T = 2 * PLY
CAR_BACK = CAR_FRONT - CAR_T
COL_X1 = CAR_BACK - BLOCK['H']  # front face
COL_D, COL_W, COL_L = 140.0, 200.0, 1505.0
COL_X0 = COL_X1 - COL_D
COL_TOP = TOP + COL_L
STRIP_COL = COL_W / 2 - 3 * PLY - 0.2  # half length of the square strip inside the foot of the column's front, between the ones on its sides
RAIL_Y, RAIL_Z = 68.0, TOP + 2.0
BLOCK_DZ = 75.0
LIFT = 235.0  # how far the shoulders are above the middle of the four blocks
CB = 80.0  # how far the top of the bump blocks is below them
GUS_Z, GUS_X0, GUS_X1, GUS_Y = 250.0, -198.0, 240.0, COL_W / 2
RIB_X = (-307.8, -236.0, 212.2, 284.0)  # back faces of the four ribs under the deck, two layers each, one on each side of every motor
FOOT_X1 = RIB_X[2] - 2 * PLY - 8.0  # the frontmost screw up into the long braces and their blocks, clear of that strip
SIDE_GUS_X, SIDE_GUS_L = (COL_X0 + COL_X1 - PLY) / 2, 100.0
CLEAT_X = ((GUS_X0, SIDE_GUS_X - 4.0), (SIDE_GUS_X + PLY + 4.0, GUS_X1))  # glue blocks in the corner of each long brace and the deck, two layers square
STRAP_Y = (-95.0, 70.0)

# hoist on top of the column
LID = COL_TOP + PLY
CHEEK = 22.0
AX_X, AX_Z = COL_X1 - 11.0, LID + 25.0
LINK_X, TAIL_X = AX_X + SPROCKET['pd'] / 2, AX_X - SPROCKET['pd'] / 2  # where the lift chain hangs in front of the column, and inside it
LID_X1 = COL_X1 + 25.0  # the lid reaches out over the rails, and the bump blocks meet it at the top
MOTOR_Y = CHEEK + 2 * PLY

SIDES = {'fl': (1, 1), 'fr': (1, -1), 'rl': (-1, 1), 'rr': (-1, -1)}


def grain(name):
    """The way a panel's face grain runs, or None for a piece not in GRAIN."""
    k = max((k for k in GRAIN if name.startswith(k) and 'strip' not in name), key=len, default=None)
    return None if k is None else np.eye(3)['xyz'.index(GRAIN[k])]


def axle_x(sx):
    return WX_F if sx > 0 else WX_R
