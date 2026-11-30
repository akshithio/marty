"""Battery, converters, fuses, wires, motor boards and pins, with the wheel and lift loads taken from the simulation."""
import sys

import numpy as np

import dims as D
import simulate as S

ETA = 0.92  # converters, est
CONV, BOARD, AWG10, AWG12, AWG18 = 40.0, 43.0, 55.0, 41.0, 14.0  # A: the 12 V converter, where a BTS7960 cuts its own current (Infineon, typical), and what each wire carries in free air
HOT_RES = 25.0  # W a 50 W cased resistor takes screwed to wood instead of to metal, est
# each motor's board: forward and back pulses, then its encoder's two wires. all GP numbers
PINS = dict(fl=(0, 1, 10, 11), fr=(2, 3, 12, 13), rl=(4, 5, 14, 15), rr=(6, 7, 16, 17), lift=(8, 9, 18, 19))
EXTRA = {'brake resistor': 20, 'enable, all six boards': 21, '12 V sense': 26}
HEADER = [*range(23), 26, 27, 28]  # the pins a Pico 2 brings out
ADC = (26, 27, 28)
results = []


def say(what, got, limit, unit, need=1.0, low=False):
    r = got / limit if low else limit / got
    results.append(bool(r >= need))
    print(f'  {"ok  " if r >= need else "FAIL"} {what}: {got:.3g} {unit}, limit {limit:.3g}, margin {r:.1f}x (need {need}x)')


def yes(what, ok):
    results.append(bool(ok))
    print(f'  {"ok  " if ok else "FAIL"} {what}')


def channel(pin):
    """The pulse generator and side a pin is wired to. Two pins on the same one can't be set apart."""
    return (pin // 2) % 8, pin % 2


def pins(motors, extra):
    used = [p for q in motors.values() for p in q] + list(extra.values())
    pwm = [p for q in motors.values() for p in q[:2]]
    return {'every pin is on the header': all(p in HEADER for p in used), 'no pin is used twice': len(set(used)) == len(used), 'every pulse pin has its own generator and side': len({channel(p) for p in pwm}) == len(pwm),
            'a motor\'s two pulses share a generator': all(channel(q[0])[0] == channel(q[1])[0] for q in motors.values()), 'encoder wires sit next to each other': all(q[3] == q[2] + 1 for q in motors.values()), 'the 12 V sense is on a pin that measures volts': extra['12 V sense'] in ADC}, used


def main():
    b = S.Bot(h=0.9)
    amps = []
    b.run(1.5, (0.4, 0, 0))
    b.run(2.0, (0.4, 0, 0), hook=lambda b, t: amps.append(b.amps.sum()))
    cruise = float(np.mean(amps))
    amps.clear()
    b.run(1.5, (0, 0.3, 0))
    b.run(2.0, (0, 0.3, 0), hook=lambda b, t: amps.append(b.amps.sum()))
    side = float(np.mean(amps))
    b = S.Bot(h=0.9)
    amps.clear()
    b.run(1.5, (0.4, 0, 0), hook=lambda b, t: amps.append(b.amps.sum()))
    start = float(max(amps))
    A, B = None, D.HEAVY['kg']
    strip = max(S.bump(('strip', 13, (v, 0, 0), 0.5, 0.25, 1.0, arm))[2]['amps'] for arm in (A, B) for v in (0.15, 0.3))
    runs = {(kg, arm): S.lift((kg, arm))[2] for kg, arm in ((0.0, A), (2.0, A), (3.0, A), (2.0, B))}
    up, hold, top = runs[2.0, A], runs[0.0, A], max(r['amps'] for r in runs.values())
    back = max(r['back_w'] for r in runs.values())
    stall, lift_stall = D.MOTOR['stall_a'], D.HOIST['stall_a']
    jam = S.JAM * lift_stall
    print(f'AT 12 V: driving forward {cruise:.1f} A, sideways {side:.1f} A, speeding up {start:.1f} A, over a 13 mm strip {strip:.1f} A for a moment, all four wheels stalled {4 * stall:.1f} A; the lift going up with 2 kg in each hand {up["amps"]:.1f} A, holding empty {hold["hold_a"]:.1f} A, jammed at the software limit {jam:.1f} A')
    say('12 V converter, over a strip with the lift holding', strip + hold['hold_a'], CONV, 'A', 1.2)
    say(f'12 V converter, all four wheels held still at the {100 * S.CAP:.0f}% the software allows, lift going up', 4 * stall * S.CAP + up['amps'], CONV, 'A', 1.2)
    say('a wheel\'s board, its motor stalled at full voltage', stall, BOARD, 'A', 1.2)
    say('the lift\'s board, its motor stalled at full voltage with the software limit gone', lift_stall, BOARD, 'A', 1.2)
    say('lift fuse, going up with the hardest load of both arms', top, D.HOIST['fuse'], 'A', 1.5)
    say('lift fuse, jammed at the software limit', jam, D.HOIST['fuse'], 'A', 1.2)
    say(f'10 AWG pair past all six boards, four wheels stalled at {100 * S.CAP:.0f}% and the lift going up', 4 * stall * S.CAP + up['amps'], AWG10, 'A', 1.5)
    say('the same, the most the converter gives', CONV, AWG10, 'A', 1.0)
    say('12 AWG pair from the battery, its fuse', 30.0, AWG12, 'A', 1.2)
    say('18 AWG leads of a wheel motor, stalled at full voltage', stall, AWG18, 'A', 1.5)
    say('18 AWG leads of the lift motor, its fuse', D.HOIST['fuse'], AWG18, 'A', 1.2)
    say('motor, steady against a quarter of stall', cruise / 4, stall / 4, 'A', 1.2)
    say('converter input, full battery', D.BATTERY['full'], 60, 'V', 1.05)
    say('fuse holders, full battery', D.BATTERY['full'], 58, 'V', 1.05)
    pi = 7.0 + 12.0  # Pi 3 B+, then the hub with three cameras, two arm adapters and the Pico
    arms_hold, arms_peak = 2 * 60.0, 2 * 400.0  # Maker's own supply is 48 V, 400 W for one arm
    drive, lift_hold, lift_up = (x * 12 / ETA for x in (cruise, hold['hold_a'], up['amps']))
    avg = 0.35 * drive + lift_hold + pi / ETA + arms_hold
    print(f'AT THE BATTERY: driving {drive:.0f} W, lift holding up to {lift_hold:.0f} W, computer and cameras {pi:.0f} W, arms holding {arms_hold:.0f} W (est)')
    say('hours on a charge, driving a third of the time', D.BATTERY['wh'] * 0.85 / avg, 2.0, 'h', low=True)
    both = (strip * 12 / ETA + lift_up + pi / ETA + arms_hold) / 44.0
    say('battery current: a strip, the lift and the arms at once, near empty (44 V)', both, D.BATTERY['amps'], 'A', 1.2)
    worst = (4 * stall * 12 / ETA + lift_up + pi / ETA + arms_peak) / 44.0
    say('battery peak: wheels stalled and both arms at their supply limit', worst, D.BATTERY['peak'], 'A', 1.2)
    m, v, a = b.wheel_loads().sum() / S.G, 0.4, 0.5
    wheels = max(m * a * v - S.ROLL * m * S.G * v - 4 * S.DRAG * v / S.R, 0.01)
    say('power coming back from the wheels while slowing from 0.4 m/s (nothing means none)', wheels, 20.0, 'W')
    burn = 12**2 / D.BRAKE['ohm']
    say('power coming back from the lift on its way down with the wheels slowing too, against what the resistor on the sixth board burns', back + wheels, burn, 'W', 1.1)
    say('the resistor, on all the way down, against what it takes screwed to wood (est)', burn, HOT_RES, 'W', 1.1)
    say('wheel speed at 0.7 m/s against the motor at 12 V with no load', 0.7 / S.R, S.W_FREE, 'rad/s', 1.15)
    ok, used = pins(PINS, EXTRA)
    for what, good in ok.items():
        yes(f'Pico 2, {what}', good)
    say('Pico 2, pins used', len(used), len(HEADER), 'pins')
    bad, _ = pins(dict(PINS, rr=(16, 17, 6, 7)), EXTRA)
    yes('planted: one motor\'s pulses on pins 16 and 17, which repeat 0 and 1: ' + ('MISSED' if all(bad.values()) else 'caught'), not all(bad.values()))
    print('  the stop switch cuts the 48 V to the arms and the 12 V converter. The 5 V converter (Pi, hub, cameras, Pico) is fed ahead of it, through its own 5 A fuse.')
    print('  the Pico reads the 12 V line through two resistors (10 and 2.2 kilohm, 2.2 V at 12 V). While it is gone every target follows where things are, so letting the switch out moves nothing.')
    print('  the six boards\' logic and both kinds of encoder run on the Pico\'s 3.3 V, so there are no level shifters.')
    bad = results.count(False)
    print(f'{len(results)} checks, {bad} failed')
    return bad


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
