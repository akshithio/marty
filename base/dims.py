"""Every number the base is drawn from, in mm and kg. x is forward, y is left, z is up, and the origin is on the floor."""
import numpy as np

# bought parts, off the makers' drawings. est marks a size no drawing gives, to be measured when the part arrives
SLOT = dict(open=8.2, mouth=10.2, mouth_deep=1.0, lip=4.5, wide=20.5, deep=12.3, floor=11.9, bore=6.8, area=597.0, I=84000.0, wall=2.0)  # Maker Store LR-40-8-4040
BRACKET2 = dict(leg=40.0, wide=36.0, thick=6.0, hole=8.3, at=20.0, kg=0.057)  # Maker Store 2-hole gusset, hole and thickness from the 80/20 40-4332 it copies, est
BRACKET4 = dict(leg=80.0, wide=36.0, thick=6.0, hole=8.3, at=(20.0, 60.0), kg=0.09)  # TNutz CB-040-D, a plain 80 x 80 angle
NUT8 = dict(long=22.0, wide=13.7, high=7.0, kg=0.012)  # 40-series drop-in nut
NUT5 = dict(long=22.0, wide=13.7, high=7.0, kg=0.012)
RAIL = dict(w=20.0, h=17.5, hole=6.0, cb=9.5, cb_deep=8.5, pitch=60.0, end=30.0, kg_m=2.21, length=1500.0)  # HGR20, end is est
BLOCK = dict(L=77.5, W=44.0, H=30.0, H1=4.6, B=32.0, C=36.0, thread=6.0, kg=0.30, dyn=17750.0, stat=27760.0, MR=270.0, MP=200.0)  # HGH20CA, the clone's lower ratings
MOTOR = dict(behind=125.1, gear_d=36.0, d=37.5, gear_l=50.3, shaft=23.5, shaft_d=8.0, square=16.0, recess=18.5, kg=0.483, stall_nm=6.71, stall_a=9.2, rpm=117.0, idle_a=0.25)
WHEEL = dict(d=140.0, w=37.0, web=6.0, kg=0.383, rollers=16, roller_d=16.2, bore=14.0)
HUB = dict(flange_to_back=20.0, boss=2.0, boss_d=14.0, d=26.0, swept=30.7, square=16.0, kg=0.025)
AXLE = dict(d=12.0, flat=11.0, L=112.0, kg=0.090)
COLLAR12 = dict(d=26.0, L=10.0, kg=0.02)  # goBILDA 2910-1026-4012, 12 mm REX
PILLOW = dict(sq=40.0, flange=6.5, total=10.5, boss_d=37.0, holes=32.0, under_nut=2.5, bore=12.0, od=32.0, kg=0.05)
COUPLER = dict(d=24.0, swept=27.6, L=21.0, kg=0.024)
SPACER = dict(id=12.0, od=15.0)
LIFTM = dict(frame=57.3, pilot=38.1, pilot_h=1.6, holes=47.14, hole=5.1, shaft=21.0, shaft_d=8.0, body=113.0, enc=22.0, kg=1.8, hold=3.0, amps=4.2, ohm=0.82, mH=3.6, worst=dict(hold=2.8, ohm=0.90, mH=3.8 * 1.2))  # worst is another seller's sheet with the inductance 20% up
COUPLER8 = dict(d=20.5, swept=24.0, L=21.0, kg=0.019)
SHAFT8 = dict(d=8.0, flat=7.0, L=88.0, kg=0.028)
FACE8 = dict(sq=40.0, arm=3.0, total=6.0, boss_d=19.0, holes=32.0, kg=0.0098)
COLLAR8 = dict(d=20.0, L=9.0, kg=0.015)  # goBILDA 2910-0920-4008, 8 mm REX
SHIM8 = dict(d=11.0, t=1.0, kg=0.0004)
HOME = dict(size=(14.0, 9.0, 28.0), kg=0.005)  # each half of a magnet door switch, est
CHAIN = dict(w=28.0, t=15.0, y=265.0, z=915.0, hang=590.0, kg_m=0.5)  # Maker Store 10 x 20 cable chain with the cables in it. hang is both straight runs together
BUMPER = dict(d=12.7, h=3.5, kg=0.0005)  # stick-on rubber foot
PULLEY = dict(pd=31.83, tip=30.7, flange=34.9, face=19.8, total=26.2, hub_d=20.6, bore=8.0, kg=0.038, teeth=20)
BELT = dict(w=15.0, t=3.6, tooth=2.1, pitch_from_back=0.9, kg_m=0.06, allow=1120.0, stretch_n=280000.0, fold=5.8)  # fold is the belt doubled back on its own teeth, est
DISC25 = dict(d=290.0, t=31.0, kg=11.34)  # est, the store prints no sizes
DISC = dict(d=211.0, t=21.0, kg=3.40, n=4)  # 7.5 lb plates for Maker Arms, drawn at the 10 lb size (4.54 kg) so either fits, est
ARM = dict(plate=(100.0, 200.0, 8.0), to_axis=64.5, bolts=39.5, kg=3.87, body=(95.0, 95.0, 54.0))  # Maker Arm, read off its mesh
BATTERY = dict(size=(285.0, 77.0, 142.0), kg=5.37, full=54.6, amps=30.0, peak=60.0, wh=960.0)  # its page also says 17.64 lb, so weigh it
CONV12 = (118.0, 80.0, 28.0)  # Daygreen 36/48 to 12 V, 40 A, 0.7 kg
PLY = 12.0

NUT_PULL, SLIP = 2490.0, 1100.0  # N, safe pull of one drop-in nut in a light 40 bar, and what one tight M8 holds before it slides

# sheet thicknesses for the cut plates, 6061-T6
P, P_CAR, P_BAL, DEL = 4.75, 9.525, 6.35, 6.35
RHO_AL, RHO_ST, RHO_PLY, RHO_DEL = 2.70e-6, 7.85e-6, 0.60e-6, 1.41e-6
H_LO, H_HI = 350.0, 1450.0  # shoulder heights

# layout
SHOULDER_X = 200.0  # 50 mm behind the front edge of the wheels, as in the reach test
ARM_Y = 180.0
CAR_FRONT = SHOULDER_X - ARM['to_axis']
CAR_BACK = CAR_FRONT - P_CAR
MAST_FRONT = CAR_BACK - BLOCK['H']
MX, MY = MAST_FRONT - 20.0, 90.0  # middle of the mast bars
WX_F, WX_R = 180.0, -230.0  # wheel axles
ZW = WHEEL['d'] / 2
S_Y, S_Z, S_X0, S_X1 = 230.0, 140.0, -300.0, 250.0
X_F, X_C, X_R, C_Z, C_L = 196.5, MX, -229.0, 180.0, 494.0
NOSE_CUT = X_F + 20.0 + BRACKET2['leg'] - S_X1  # sawn off the two front brackets so nothing sticks out past the wheels
L_X0, L_X1 = X_R + 20.0, X_C - 20.0
TOP = C_Z + 20.0  # top of the cross bars, where the mast stands
MAST_L = 1500.0
ZT = TOP + MAST_L
BELT_X = CAR_BACK - BELT['pitch_from_back']
W_X = -4.0  # the hanging weight's middle
R_P = PULLEY['pd'] / 2
P1_X, P2_X, P_Z = BELT_X - R_P, W_X + R_P, ZT + P + 80.0
PP_IN = 18.0  # inner face of the pulley plates
BLOCK_DZ = 100.0  # blocks above and below the shoulder line


def weight_z(h):
    """The hanging weight's middle for a shoulder height h. The belt ties them."""
    return 1847.0 - h


SIDES = {'fl': (1, 1), 'fr': (1, -1), 'rl': (-1, 1), 'rr': (-1, -1)}


def axle_x(sx):
    return WX_F if sx > 0 else WX_R


# along the axle, for the left side (the right side mirrors it)
Y_OUT = S_Y + 20.0  # outer face of the side bar
Y_IN = S_Y - 20.0
SP_OUT, SP_IN = 6.0, 2.0  # spacers at the outer and inner bearing
OUT_BOSS = Y_OUT + P + PILLOW['total']  # the outer bearing sits inside the wheel's hollow, so the axle barely overhangs
WHEEL_Y = OUT_BOSS + SP_OUT + WHEEL['web']  # the hub goes on the wheel's outside
IN_BOSS = Y_IN - P - PILLOW['total']
CPL_OUT = IN_BOSS - SP_IN
STANDOFF = 43.0
RACE = Y_IN - P - 0.5  # the inner bearing's face under the side bar, where the axle's collar pushes
LIFT_STANDOFF, LIFT_SHAFT_END = 36.0, 40.0
MOTOR_FACE = Y_IN - P - STANDOFF - P
AXLE_IN = CPL_OUT - 9.6
TRACK = WHEEL_Y

# stays, as (bottom end middle, top end middle)
BACK_STAY = (np.array([-180.0, 230.0]), np.array([34.0, 866.0]))  # x, z in the plane y = +-MY
SIDE_STAY = (np.array([196.0, 226.0]), np.array([136.0, 640.0]))  # y, z in the plane x = MX
