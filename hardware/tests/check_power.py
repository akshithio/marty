"""The battery, the 12 V converter, the fuses and the wires, with every servo on the robot counted. Near empty is the hardest, because the battery then gives the most amps for the same watts."""
import json
import sys
from pathlib import Path

HERE = Path(__file__).parent
sys.path.append(str(HERE.parent))
import check_parts as C
import robot as R

SERVO = dict(stall=2.7, rated=0.9, idle=0.18)  # A, one STS3215 at 12 V as DFRobot prints it
PAIR = len(R.PAIR)  # servos on each wrist's pitch gear
JOINT = 8  # an arm's servos at the shoulder and the elbow
SHARE = C.SHORT / C.STALL  # the most the firmware lets each of those give
ETA, EMPTY, FULL, CELLS = 0.92, 30.0, 42.0, dict(amps=24.0, wh=288.0)  # what the converter keeps, the battery's volts, and the most amps VEVOR prints for it
CONVERTER = 40.0  # A at 12 V
FUSE = dict(main=20.0, converter=20.0, motor=15.0, lift=5.0, arm=15.0, pi=5.0)  # A
WIRE = {12: 41.0, 14: 32.0, 16: 22.0, 18: 16.0, 22: 7.0}  # A, one copper wire in open air
USE = dict(main=12, converter=14, motor=14, lift=16, arm=16, pi=18)  # AWG of the wire behind each fuse
OPENS = 1.10  # a blade fuse carries this much of its rating for good
LIFT_W = dict(hold=2 * 18.0, up=2 * 55.0)  # W, both lift motors on their drivers
PI_W = 27.0  # W, the computer, its hubs and the cameras
PHASE = 0.3  # ohm, one phase of a hoverboard motor, taken high
AMPS = 10.0  # A, what the motor board is told to stop at
MOTOR_W = 15.0  # W, the motor board itself


def wheels(v, share):
    """Watts from the battery for the two drive motors, at this share of the most current they're told to give, at v m/s."""
    each = 1.5 * (AMPS * share) ** 2 * PHASE + share * C.WHEEL_NM * v / (R.WHEEL['d'] / 2000)
    return 2 * each + MOTOR_W


def main():
    OUT = C.OUT = []
    line = C.line
    still = JOINT * SERVO['idle'] + (PAIR + 1) * SERVO['rated'] + 2 * SERVO['idle']  # one arm holding up what its hand carries, the gripper shut on it
    hard = JOINT * SHARE * SERVO['stall'] + (PAIR + 1) * SERVO['rated'] + 2 * SERVO['idle']  # one arm as hard as its firmware lets it, for a second or two
    pi = PI_W / 12 / ETA
    print(f'one arm, {JOINT + PAIR + 3} servos: holding {still:.1f} A at 12 V, as hard as the firmware lets it {hard:.1f}. computer {pi:.1f}')
    line('each arm’s fuse, holding what the hand carries', still, FUSE['arm'], 1.25, 'A at 12 V')
    line('each arm’s fuse, the arm as hard as its firmware lets it', hard, FUSE['arm'] * OPENS, 1.0, 'A at 12 V, and the fuse carries that for good')
    line('12 V converter, both arms holding and the computer', 2 * still + pi, CONVERTER, 1.25, 'A')
    line('12 V converter, both arms as hard as their firmware lets them and the computer', 2 * hard + pi, CONVERTER, 1.0, 'A')
    line('12 V converter, both arms’ fuses and the computer', 2 * FUSE['arm'] + pi, CONVERTER, 1.2, 'A')
    drive, ramp = wheels(0.7, 0.35), wheels(0.3, 1.0)
    line('motor board’s fuse, both wheels at the most current they’re told, battery near empty', ramp / EMPTY, FUSE['motor'], 1.25, 'A')
    cases = [('driving, both arms holding, lift still', drive, 2 * still, 'hold', 1.25), ('driving, both arms holding, lift going up', drive, 2 * still, 'up', 1.25),
             ('pulling a stiff door with one arm', ramp, hard + still, 'hold', 1.1), ('pulling with both arms as hard as their firmware lets them', ramp, 2 * hard, 'hold', 1.0), ('the same, with the lift going up', ramp, 2 * hard, 'up', 1.0)]
    for what, w, arms, lift, least in cases:
        twelve = (arms + pi) * 12 / ETA
        line(f'battery near empty, {what}', (w + twelve + LIFT_W[lift]) / EMPTY, CELLS['amps'], least, 'A')
        line(f'main fuse, {what}', (w + twelve) / EMPTY, FUSE['main'] * OPENS, 1.0, 'A')
    line('each lift driver’s fuse, going up, battery near empty', LIFT_W['up'] / 2 / EMPTY, FUSE['lift'], 1.25, 'A')
    line('computer’s fuse', pi, FUSE['pi'], 1.25, 'A')
    for name, g in USE.items():
        line(f'{g} AWG behind the {name} fuse', FUSE[name], WIRE[g], 1.0, 'A')
    watts = drive * 0.35 + (2 * still + pi) * 12 / ETA + LIFT_W['hold'] + MOTOR_W * 0.65
    hours = CELLS['wh'] * 0.85 / watts
    bad = [o for o in OUT if not o['ok']]
    print(f'{watts:.0f} W with the wheels turning a third of the time, {hours:.2f} hours on a charge')
    print(len(OUT), 'checks,', len(bad), 'failed')
    (HERE / 'results' / 'power.json').write_text(json.dumps(dict(checks=OUT, servos=2 * (JOINT + PAIR + 3), hours=round(hours, 2), watts=round(watts)), indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
