"""Every number the arm is drawn from, in mm and kg. x is forward, y is left, z is up. The origin is on the turning axis, level with the shoulder lift axis. est marks a size no drawing gives, to be measured when the part arrives."""
import numpy as np

# bought parts
SERVO = dict(front=-10.1, back=35.1, half=12.4, case=4.8, seat=3.4, cover=2.1, rear=33.7, bump=37.1, horn_d=19.2, horn_t=2.5, horn_r=7.0, near=8.3, far=29.0, side=10.2, kg=0.060,
             stall=3.0, rated=0.98, rpm=45.0, play=1.30, pair=0.67, kt=1.08, idle_a=0.20, stall_a=2.7)  # Feetech STS3215 C018 12 V. sizes off AhaRobot's STEP file, distances back from the horn's face, holes measured from the output axis. play in degrees at the horn under load of one and of two coupled (HardwareX e00767, 0.62 and 0.47 without load)
B608 = dict(bore=8.0, od=22.0, t=7.0, kg=0.012, stat=1370.0, dyn=3300.0)
B688 = dict(bore=8.0, od=16.0, t=5.0, kg=0.004, stat=710.0, dyn=1610.0)
B625 = dict(bore=5.0, od=16.0, t=5.0, kg=0.005, stat=670.0, dyn=1730.0)
B6805 = dict(bore=25.0, od=37.0, t=7.0, kg=0.022, stat=2900.0, dyn=4300.0)
LM8 = dict(bore=8.0, od=15.0, L=24.0, kg=0.016, stat=390.0, dyn=260.0)
KFL = dict(L=63.0, W=38.0, bolts=48.0, hole=7.0, t=5.5, H=15.5, mid=9.0, d=28.0, bore=12.0, kg=0.10, stat=2390.0)  # KFL001, est
TUBE = dict(w=25.4, t=1.6, kg_m=0.41)  # 1 in square aluminum tube, 1/16 in wall
ROD8, ROD12 = 0.395e-3, 0.888e-3  # kg per mm of 8 and 12 mm steel rod
M8ROD = 0.31e-3  # kg per mm of M8 threaded rod
PETG = 1.27e-6
E_PETG, SIG_IN, SIG_ACROSS = 1900.0, 45.0, 25.0  # MPa, stiffness, strength along the layers and across them

# gears: 20 degrees, 1.5 module, every pinion is the same 16 teeth
M, N1 = 1.5, 16
N_TURN, N_LIFT, N_ELBOW, N_ROLL, N_BEND = 64, 88, 88, 40, 52
R1 = M * N1 / 2
R = {n: M * n / 2 for n in (N_TURN, N_ELBOW, N_ROLL, N_BEND)}
FACE, PIN_L = 14.0, 15.0
BACKLASH = 0.10  # taken off each tooth's thickness

# how long each piece is
UPPER, FORE, HAND = 300.0, 240.0, 112.0
OFF, Y0 = 55.0, 8.5  # the lift axis is this far in front of the turning axis, and the arm's plane this far left of it
TO_AXIS, DROP = 100.0, 120.0  # the turning axis in front of the panel, and the middle of the panel's four holes below the lift axis
PANEL_R = 55.86  # the base's four arm screws, up, down, left and right of that middle

LIMITS = np.radians([[-105, 105], [-100, 58], [15, 138], [-170, 170], [-95, 95], [-170, 170]])
CRANK, GAMMA = 40.0, np.radians(-12)  # the link's lever, and where it points from the forearm

# across the head, from the arm's middle plane, y
HUB = 16.0
GA = (16.0, 30.0)
CL = (32.0, 39.0)
EYE = (-29.0, -19.0)
GB = (-47.0, -33.0)
CR = (-56.0, -49.0)
PHI_L, PHI_R = np.radians(25), np.radians(25)  # where the pinions sit, up and down from straight back
FLOOR = (-90.0, -78.0)
GC = (-104.0, -90.0)
TOP = (-114.0, -107.0)  # the bracket's top plate
TURN_L = 120.0  # the turning shaft
PAD = 5.0  # extra thickness under it, where the upper bearing bolts on
LOW = (-162.0, -154.0)
PHI_T = np.radians(65)
FLANGE = 10.0

# elbow and forearm
FK_L, FK_R = (17.0, 24.0), (-38.5, -30.5)
SLEEVE = (57.0, 118.0)
GD = (120.0, 134.0)
YOKE0 = 152.0
BEND_S = FORE - M * (N1 + N_BEND) / 2  # the bend servo's axis
GE = (19.6, 33.0)
Y_LA, Y_RA = (35.0, 42.0), (-33.0, -26.0)
# hand
HORN_X = 18.0
PALM_X = 27.0
GRIP_X = 48.0  # the gripper servo's axis
ROD_X, TRAVEL = 72.0, 39.0

UP_T, UP_A, UP_B = (R1 + R[n] for n in (N_TURN, N_LIFT, N_ELBOW))  # pinion to gear, middle to middle
RATIO = dict(turn=N_TURN / N1, lift=N_LIFT / N1, elbow=N_ELBOW / N1, roll=N_ROLL / N1, bend=N_BEND / N1, hand=1.0)
COUNT = dict(turn=2, lift=2, elbow=2, roll=1, bend=1, hand=1)
JOINTS = list(RATIO)
EFF = 0.95  # greased printed spur gears, est
HOLD = np.array([SERVO['rated'] * COUNT[j] * RATIO[j] * (EFF if RATIO[j] > 1 else 1) for j in JOINTS])
STALL = HOLD * SERVO['stall'] / SERVO['rated']
SET = dict(turn=0.7, lift=0.7, elbow=0.5, roll=0.7, bend=0.7, hand=0.7, grip=0.7)  # the most each servo is set to push, as a share of stall
PEAK = STALL * [SET[j] for j in JOINTS]
FREE = np.array([SERVO['rpm'] * 2 * np.pi / 60 / RATIO[j] for j in JOINTS])
