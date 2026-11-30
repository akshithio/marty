"""12 V amps, the bus, the wires, the converter, and how warm the servos get."""
import sys

import numpy as np

import check_torque as T
import dims as D
import links

S = D.SERVO
OHM = 12.0 / S['stall_a']  # of one motor, from its 2.7 A with the shaft held
CONV = 40.0
AWG16, AWG26 = 0.0132, 0.1339  # ohm a meter
LOOM = 2.2  # A a servo lead and its board traces carry, est
FUSE = 15.0
RUN = dict(feed=1.2, bus=2.6)  # m of 16 AWG from the converter to the arm, and of servo leads from the shoulder to the hand
results = []


def say(what, got, limit, unit, need=1.0, low=False):
    r = got / limit if low else limit / got
    results.append(bool(r >= need))
    print(f'  {"ok  " if r >= need else "FAIL"} {what}: {got:.3g} {unit}, limit {limit:.3g}, margin {r:.1f}x (need {need}x)')


def amps(tau):
    """Amps of every servo at a joint torque. Supply amps are lower than motor amps while it holds still, since the board chops 12 V, so this is the most it can be."""
    t = np.abs(tau) / (np.array([D.RATIO[j] * D.COUNT[j] * (D.EFF if D.RATIO[j] > 1 else 1) for j in D.JOINTS]))[:, None]
    return t / S['kt']


def main():
    m = links.Motors(heavy=1.15)
    st = T.stretched()
    tau, load, _ = m.terms(st[3], st[4], st[2])
    n = np.array([D.COUNT[j] for j in D.JOINTS])
    idle = S['idle_a']
    print(f'each servo: {S["idle_a"]} A with nothing to do, {S["kt"]} N m an amp, {S["stall_a"]} A with the shaft held (Waveshare), so {S["rated"] / S["kt"]:.2f} A at its rated {S["rated"]} N m')
    print('MOTOR AMPS at 12 V, the arm 15% heavier, the pairs\' push against each other included (0.05 N m a servo, est)')
    rest = 0.05 / S['kt'] * 6
    out = {}
    for kg in (0.0, 1.0, 2.0):
        i = amps(tau[:, :1] + kg * load[:, :1])[:, 0]
        out[kg] = float((i * n).sum() + rest)
        print(f'  stretched out with {kg:g} kg: ' + ', '.join(f'{j} {x:.2f} A each' for j, x in zip(D.JOINTS, i)) + f', {out[kg]:.1f} A in all')
    c, q, tip, d, pts, axes, coms, ok = T.poses(200_000, 3)
    sel = ok & (d[:, 0] > 0.5) & (tip[:, 0] > 0.3)
    t, ld, _ = m.terms(axes, coms, pts)
    typ = np.median((amps(t + ld) * n[:, None]).sum(0)[sel]) + rest
    print(f'  a middle pose with 1 kg: {typ:.1f} A')
    # supply amps: copper loss plus the idle of every board
    w = lambda i: (i**2 * OHM * n).sum() + 10 * idle * 12
    hold2 = w(amps(tau[:, :1] + 2 * load[:, :1])[:, 0])
    hold1 = float(np.median([w(x) for x in amps(t + ld)[:, sel].T[:4000]]))
    work = hold1 + 25.0  # W of lifting and moving on top, est
    peak_m = float(sum(S['stall_a'] * D.SET[j] * D.COUNT[j] for j in D.JOINTS) + S['stall_a'] * D.SET['grip'])
    print(f'WATTS FROM THE SUPPLY, one arm: holding 2 kg stretched {hold2:.0f} W ({hold2 / 12:.1f} A), a middle pose with 1 kg {hold1:.0f} W ({hold1 / 12:.1f} A), moving and working about {work:.0f} W ({work / 12:.1f} A). Every servo pushing as hard as it is set to, all at once, {peak_m:.1f} A')
    real = float(sum(S['stall_a'] * D.SET[j] * D.COUNT[j] for j in ('lift', 'elbow')) + 1.0 * 4 + 10 * idle)
    print(f'  the most a real move asks: lift and elbow at their limits, the rest at 1 A, {real:.1f} A for a second')
    say('12 V converter (40 A, DayGreen), both arms holding 2 kg stretched', 2 * hold2 / 12, CONV, 'A', 2.0)
    say('12 V converter, both arms at their hardest real move', 2 * real, CONV, 'A', 1.2)
    print(f'  both arms with every servo at its limit at once would be {2 * peak_m:.0f} A, which the converter still gives')
    say('fuse of one arm, its hardest real move', real, FUSE, 'A', 1.0)
    say('wire of 16 AWG, the fuse', FUSE, 22.0, 'A', 1.3)
    print('VOLTS AT THE HAND. Servo leads of 26 AWG (est) run along the arm, with 16 AWG to the shoulder and a second 16 AWG feed into the elbow')
    # shoulder group (six servos) by 16 AWG at the head, elbow group (roll, bend, hand, grip) behind 1.0 m of leads
    for nm, shoulder, hand in (('holding 2 kg stretched', hold2 / 12 * 0.8, hold2 / 12 * 0.2), ('hardest real move', real - 4.0, 4.0)):
        feed = 2 * AWG16 * RUN['feed'] * (shoulder + hand)
        bus = 2 * AWG16 * 0.4 * hand + 2 * AWG26 * 0.6 * hand
        print(f'  {nm}: {12 - feed:.2f} V at the shoulder, {12 - feed - bus:.2f} V at the hand')
        say(f'volts at the hand, {nm}', 12 - feed - bus, 10.5, 'V', 1.0, low=True)
    say('a servo lead, the current that goes past the wrist (bend, hand and grip)', 3 * 1.0 + 0.2, LOOM * 2, 'A', 1.2)
    print('THE BUS: one adapter for each arm, 10 servos, numbers 1 to 10')
    read = (8 + 10 * (8 + 8)) * 10 / 1e6 * 1000  # ms: one sync read of 8 bytes from each, 8 bytes asked and 16 answered, 10 bits a byte at 1 Mbaud
    write = (8 + 10 * 7) * 10 / 1e6 * 1000
    turn = 10 * 0.25  # ms for each servo to begin answering, est
    loop = read + write + turn
    print(f'  one round of reading and writing all ten: {read:.2f} + {write:.2f} ms on the wire and about {turn:.1f} ms of waiting, {loop:.1f} ms')
    say('rounds a second', 1000 / loop, 100, 'Hz', 1.5, low=True)
    L = 1.0 + (D.UPPER + D.FORE + D.HAND) / 1000 + 0.6
    say('bus length, adapter to grip servo. TTL at 1 Mbaud is fine to about 5 m, est', L, 5.0, 'm', 1.5)
    print('HEAT')
    # robonine's bench: one STS3215 holding 15 kg cm (1.47 N m) for an hour stayed at 48 C. its loss sets watts to degrees
    loss = (1.47 / S['kt'])**2 * OHM + idle * 12
    rise = (48 - 24) / loss
    for kg in (0.0, 1.0, 2.0):
        i = amps(tau[:, :1] + kg * load[:, :1])[:, 0]
        hot = 24 + rise * (i**2 * OHM + idle * 12)
        j = int(np.argmax(hot))
        print(f'  stretched with {kg:g} kg for an hour: the {D.JOINTS[j]} servos settle at {hot[j]:.0f} C')
    say('hottest servo, 2 kg stretched for an hour in a 24 C room, against PETG softening', hot.max(), 70.0, 'C', 1.2)
    i = float(S['rated'] / S['kt'])
    h = 24 + rise * (i**2 * OHM + idle * 12)
    say('grip servo squeezing at its rating for an hour', h, 60.0, 'C', 1.2)
    say('the same in a 35 C kitchen', h + 11, 60.0, 'C', 1.0)
    print(f'  {D.SET["lift"]:.0%} of stall (the limit) would heat a servo to {24 + rise * ((2.1 / S["kt"])**2 * OHM + idle * 12):.0f} C if it lasted, so the servos\' own 70 C cutout and 2 s overload cutout stay on')
    print('POWER OFF')
    fr = 0.052 * np.array([D.COUNT[j] * D.RATIO[j] for j in D.JOINTS])  # N m at the joint from each servo's own friction (published fits of the STS3215, est)
    for kg in (0.0, 2.0):
        t = np.abs(tau[:, 0] + kg * load[:, 0])
        print(f'  stretched, {kg:g} kg: the weight turns the joints with ' + ', '.join(f'{j} {a:.1f} N m against {b:.1f} of friction' for j, a, b in zip(D.JOINTS[1:3], t[1:3], fr[1:3])) + '. ' + ('It sinks' if (t[1:3] > fr[1:3]).any() else 'It stays up') + ' when the power goes. How fast is in simulate.txt')
    print(f'{len(results)} checks, {results.count(False)} failed')
    return results.count(False)


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
