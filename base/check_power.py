"""Battery, converters, fuse, wires, drivers and logic levels, with the wheel and lift loads taken from the simulation."""
import sys

import numpy as np

import dims as D
import simulate as S

ETA = 0.92  # converters, est
results = []


def say(what, got, limit, unit, need=1.0, low=False):
    r = got / limit if low else limit / got
    results.append(r >= need)
    print(f'  {"ok  " if r >= need else "FAIL"} {what}: {got:.3g} {unit}, limit {limit:.3g}, margin {r:.1f}x (need {need}x)')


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
    strip = max(S.bump(('strip', 10, (0.15, 0, 0)))[2]['amps'], S.bump(('strip', 10, (0.3, 0, 0)))[2]['amps'])
    print(f'WHEELS at 12 V: driving forward {cruise:.1f} A, sideways {side:.1f} A, speeding up {start:.1f} A, over a 10 mm strip {strip:.1f} A for a moment, all four stalled {4 * D.MOTOR["stall_a"]:.1f} A')
    say('12 V converter (40 A), all four wheels stalled', 4 * D.MOTOR['stall_a'], 40, 'A')
    say('wheel driver, each channel at stall', D.MOTOR['stall_a'], 12, 'A', 1.2)
    say('12 AWG pair to each wheel driver, both its wheels stalled', 2 * D.MOTOR['stall_a'], 41, 'A', 1.5)
    heat = cruise / 4
    say('motor, steady against a quarter of stall', heat, D.MOTOR['stall_a'] / 4, 'A', 1.2)
    lift_hold = 2 * (D.LIFTM['amps'] / np.sqrt(2)) ** 2 * D.LIFTM['ohm'] * 0.35  # held at a bit over half current
    lift_run = 2 * (D.LIFTM['amps'] / np.sqrt(2)) ** 2 * D.LIFTM['ohm'] + 0.9 * 15.7
    say('24 V converter (10 A), lift going up', lift_run / 24 / 0.9, 10, 'A', 1.5)
    say('lift driver supply, 24 V against its 50 V top', 24, 50, 'V', 1.5)
    say('converters in, full battery 54.6 V', D.BATTERY['full'], 60, 'V', 1.05)
    say('fuse block, full battery', D.BATTERY['full'], 58, 'V', 1.05)
    pi = 12.0 + 12.0  # Pi 5 and the hub with two cameras, two arm adapters and the Pico
    arms_hold, arms_peak = 2 * 60.0, 2 * 400.0  # Maker's own supply is 48 V, 400 W for one arm
    drive = cruise * 12 / ETA
    avg = 0.35 * drive + lift_hold / ETA + pi / ETA + arms_hold
    print(f'AT THE BATTERY: driving {drive:.0f} W, lift holding {lift_hold:.0f} W, computer and cameras {pi:.0f} W, arms holding {arms_hold:.0f} W (est)')
    say('hours on a charge, driving a third of the time', D.BATTERY['wh'] * 0.85 / avg, 3.0, 'h', low=True)
    both = (strip * 12 / ETA + lift_run / ETA + pi / ETA + arms_hold) / 44.0
    say('battery current: a strip, the lift and the arms at once, near empty (44 V)', both, D.BATTERY['amps'], 'A', 1.2)
    worst = (4 * D.MOTOR['stall_a'] * 12 / ETA + lift_run / ETA + pi / ETA + arms_peak) / 44.0
    say('battery peak: wheels stalled and both arms at their supply limit', worst, D.BATTERY['peak'], 'A', 1.2)
    # braking: what comes back up the 12 V line
    m, v, a = 98.4, 0.4, 0.3
    back = m * a * v - 0.012 * m * 9.81 * v - 4 * 0.25 * v / S.R
    say('power coming back from the wheels while slowing from 0.4 m/s at 0.3 m/s2 (below zero means none)', max(back, 0.01), 5.0, 'W')
    # speeds
    say('wheel speed at 0.7 m/s against the motor at 12 V with no load', 0.7 / S.R, S.W_FREE, 'rad/s', 1.15)
    say('lift steps at 0.25 m/s (the driver takes 200 kHz)', 0.25 / (np.pi * D.PULLEY['pd'] / 1000) * 1600, 200e3, 'Hz', 1.5)
    say('lift speed at 24 V: 150 rpm against 180 where torque is still 2.1 N m', 0.25 / (np.pi * D.PULLEY['pd'] / 1000) * 60, 180, 'rpm', 1.1)
    # wires to the Pico
    pins = dict(wheel_pwm=4, wheel_direction=8, encoders=8, lift_step_direction_enable=3, lift_alarm=1, lift_home=1, relay=1)
    say(f'Pico pins {pins}', sum(pins.values()), 26, 'pins')
    print('  the stop switch cuts the wheels, the lift and the arms. The 5 V and the small 12 V converter (Pi, hub, cameras) are fed ahead of it, through their own 5 A fuse.')
    say('small 12 V converter (10 A) for the hub and cameras', 5.0, 10, 'A', 1.5)
    print('  a relay with four changeover contacts, closed only while the Pico says so: two contacts short the lift motor when it drops, one carries the 24 V to the lift driver, so the driver is never on into a shorted motor.')
    print('  wheel driver inputs take more current than the Pico can give all at once, so two 74HCT245 chips sit between. Wheel loop: no more than 60% duty when a wheel is stopped, off after 2 s.')
    say('12 V converter with all four wheels held at the 60% the software allows', 4 * D.MOTOR['stall_a'] * 0.6, 40, 'A', 1.5)
    print('  needs 5 V: lift driver inputs (3.5 to 5 V at 7 to 16 mA) go through three transistors, the relay coil through one. Wheel drivers read 3.3 V.')
    bad = results.count(False)
    print(f'{len(results)} checks, {bad} failed')
    return bad


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
