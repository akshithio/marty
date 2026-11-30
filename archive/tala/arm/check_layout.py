"""Other ways of building the same arm, side by side: springs, a counterweight, where the elbow's motors sit, fewer servos, other gears, other lengths. Extra cost is for one arm."""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import dims as D
import links
import kitchen as k
import check_torque as T

G = 9.81
SERVO = 13.99  # one STS3215 out of WowRobo's 10 pack at $139.90
E = D.SERVO['rated'] * D.EFF
CW = dict(kg=2.0, r=0.12)  # a counterweight behind the shoulder
# Century 5599, $13.52 (centuryspring.com): 198.4 mm free, 1.191 N/mm, 40 N before it opens, 325 mm at most, 2.67 mm music wire, 21.4 mm outside
COIL = dict(free=198.4, k=1.191, f0=40.0, long=325.0, wire=2.67, od=21.4, usd=13.52, hook=(262.0, 14.0), post=50.0)

# name: lift ratio, elbow ratio, bend ratio, servos on lift, elbow, bend and turn, spring (none, coil, both), belt or link (True) or motors at the elbow, counterweight, extra cost, what it changes
WAYS = {
    'as built, no spring, link elbow': {},
    'coil spring on the lift, lift 4:1': dict(lift=4.0, spring='coil', usd=COIL['usd'] + 1.0, note='hooks, cord and 8 more parts'),
    'coil spring on the lift, lift 5.5:1': dict(spring='coil', usd=COIL['usd'] + 1.0),
    'no spring, lift 4:1': dict(lift=4.0),
    'no spring, lift 5:1': dict(lift=5.0),
    'no spring, lift 6.5:1': dict(lift=6.5),
    'the proposal: springs on both carry the arm and 1 kg, turn one servo at 2, lift and elbow 3, two wrist servos at 2.5': dict(turn=2.0, n_turn=1, lift=3.0, elbow=3.0, bend=2.5, n_bend=2, roll=3.0, spring='both', usd=2 * COIL['usd'] + 4.0, note='two springs'),
    'the proposal without its springs': dict(turn=2.0, n_turn=1, lift=3.0, elbow=3.0, bend=2.5, n_bend=2, roll=3.0),
    'springs on both, lift and elbow 3, the rest as built': dict(lift=3.0, elbow=3.0, spring='both', usd=2 * COIL['usd'] + 4.0, note='two springs, twice as fast, half the pull'),
    'springs on both, ratios as built': dict(spring='both', usd=2 * COIL['usd'] + 4.0, note='two springs'),
    'counterweight, 2 kg at 120 mm behind the shoulder': dict(cw=True, usd=6.0, note='2 kg more on the base for each arm'),
    'elbow motors at the elbow': dict(link=False, usd=-4.0, note='no link, 0.30 kg more at the elbow'),
    'elbow motors at the elbow, lift 8:1': dict(link=False, lift=8.0, usd=-4.0, note='the gear would be 192 mm across'),
    'one servo at the lift': dict(n_lift=1, usd=-SERVO),
    'one servo at the lift with the coil spring': dict(n_lift=1, spring='coil', usd=COIL['usd'] + 1.0 - SERVO),
    'one servo at the elbow': dict(n_elbow=1, usd=-SERVO),
    'one servo at the turn': dict(n_turn=1, usd=-SERVO),
    'one servo everywhere': dict(n_lift=1, n_elbow=1, n_turn=1, usd=-3 * SERVO),
    'two servos at the wrist bend': dict(n_bend=2, usd=SERVO),
    'elbow 4:1': dict(elbow=4.0),
    'bend 2.5:1': dict(bend=2.5),
}
OK = dict(stretched=2.0, jobs=2.0, side=2.5, updown=5.0)


def coil(th, strong=1.0):
    """Turning force of the spring on the upper arm, N m, for angles up from level, its pull in N and its length in mm."""
    a, b = COIL['hook']
    x, z = a * np.cos(th) - b * np.sin(th), a * np.sin(th) + b * np.cos(th) - COIL['post']
    L = np.hypot(x, z)
    F = np.where(L > COIL['free'], COIL['f0'] + COIL['k'] * (L - COIL['free']), 0) * strong
    return F * COIL['post'] * (a * np.cos(th) - b * np.sin(th)) / L / 1000, F, L


class Way(links.Motors):
    def __init__(self, w, strong=1.0, heavy=1.0):
        self.w, self.strong, self.heavy, self.L, self.help = w, strong, heavy, links.links(), None
        r = dict(turn=4.0, lift=5.5, elbow=5.5, roll=2.5, bend=3.25)
        r.update({k_: v for k_, v in w.items() if k_ in r})
        n = {j: w.get(f'n_{j}', D.COUNT[j]) for j in D.JOINTS}
        self.n, self.r = n, dict(r, hand=1.0)
        self.hold = np.array([D.SERVO['rated'] * n[j] * self.r[j] * (D.EFF if j != 'hand' else 1) for j in D.JOINTS])

    def sums(self, axes, coms, pts, M=np.eye(3)):
        """Weight's turning force on every motor less what the springs and the counterweight carry, and what 1 kg in the hand adds."""
        t0, load, th = super().terms(axes, coms, pts, M)
        t0 = t0 / self.heavy
        t = self.heavy * t0
        link = self.w.get('link', True)
        s = self.w.get('spring')
        if not link:  # the lift carries the forearm's moment too, and two servos with their plate and gears hang on the elbow
            t[1], load[1] = t[1] + t[2] + self.heavy * 0.30 * G * D.UPPER / 1000 * np.cos(th), load[1] + load[2]
        if s == 'coil':
            t[1] = t[1] - coil(th, self.strong)[0]
        if s == 'both':
            for j in (1, 2):
                t[j] = t[j] - self.strong * (t0[j] + load[j])
        if self.w.get('cw'):
            t[1] = t[1] - CW['kg'] * G * CW['r'] * np.cos(th)
        return t, load, th

    def most(self, axes, coms, pts, M=np.eye(3)):
        t, load, th = self.sums(axes, coms, pts, M)
        R = self.hold[:, None]
        hi = ((R - np.sign(load) * t) / np.maximum(np.abs(load), 1e-6)).min(0)
        return np.where((np.abs(t) > R).any(0), 0, np.maximum(hi, 0))

    def cases(self):
        strong = (1.0, 0.75, 1.25) if self.w.get('spring') else (1.0,)
        return [(s, h) for s in strong for h in (1.0, 1.15)]


def job(a):
    name, strong, heavy = a
    m = Way(WAYS[name], strong, heavy)
    c, q, tip, d, pts, axes, coms, ok = T.poses(150_000, 2)
    sel = ok & (d[:, 0] > 0.85) & (tip[:, 0] > 0.30) & (np.abs(tip[:, 1]) < 0.2) & (np.abs(tip[:, 2]) < 0.35)
    t, load, _ = m.sums(axes, coms, pts)
    J = T.jac(axes, tip)
    g = J @ np.array([-1.0, 0, 0])
    if m.w.get('link', True):
        g[1] = g[1] - g[2]
    R = m.hold[:, None]
    F = np.min(np.where(np.abs(t) > R, 0, (R + np.sign(g) * t) / np.maximum(np.abs(g), 1e-6)), axis=0)[sel]
    st = T.most(m, T.stretched()).min()
    empty = float(np.mean(m.most(axes, coms, pts)[ok] > 0))
    up = T.hand_speed(1 - D.SERVO['rated'] / D.SERVO['stall'], np.array([D.SERVO['rpm'] * 2 * np.pi / 60 / m.r[j] for j in D.JOINTS[:3]]), m.w.get('link', True), 60_000)['up']
    k.holds, k.SAMPLES = m.holds, 250_000
    s, _ = T.arm_chain()
    b = k.run(s, np.random.default_rng(1), {'b': T.BODY}, [('upright', np.eye(3))], 0.14)['b']
    return name, strong, heavy, st, min(b[4]), float(np.median(b[4])), float(np.median(F)), up, empty


def play(m):
    """Sideways, and up and down at most, mm. Play under load of one servo and of two coupled, as in check_strength."""
    gap = np.degrees(2 * D.BACKLASH * 1.06 / D.R1)
    a = {j: np.radians(D.SERVO['pair'] if m.n[j] > 1 else D.SERVO['play'] + (gap if m.r[j] > 1 else 0)) / m.r[j] for j in D.JOINTS}
    return a['turn'] * 705, a['lift'] * 650 + a['elbow'] * (D.FORE + D.HAND) + a['bend'] * D.HAND


def springs():
    """The spring that was weighed, in full: what it pulls over the whole range, its stress, its life, and its hooks."""
    th = np.linspace(D.LIMITS[1][0], D.LIMITS[1][1], 300)
    t, F, L = coil(-th)
    d, Dm = COIL['wire'], COIL['od'] - COIL['wire']
    C = Dm / d
    Kw = (4 * C - 1) / (4 * C - 4) + 0.615 / C
    S = lambda f: 8 * f * Dm * Kw / (np.pi * d**3)
    ut = 2211 / d**0.145  # music wire, Shigley
    hook = F.max() * (16 * Dm / (np.pi * d**3) * (4 * C**2 - C - 1) / (4 * C * (C - 1)) + 4 / (np.pi * d**2))
    print(f'THE SPRING THAT WAS WEIGHED, Century 5599, ${COIL["usd"]}: {F.min():.0f} to {F.max():.0f} N and {L.min():.0f} to {L.max():.0f} mm over the range, {t[np.argmin(abs(th))]:.2f} N m on the upper arm level')
    rows = [('longest, mm', L.max(), COIL['long']), ('coil shear, MPa', S(F.max()), 0.45 * ut), ('coil shear swinging, MPa, for endless life (Zimmerli)', (S(F.max()) - S(F.min())) / 2, 241.0), ('hook bending, MPa', hook, 0.75 * ut)]
    for n, got, lim in rows:
        print(f'  {"ok  " if got <= lim else "FAIL"} {n}: {got:.0f}, limit {lim:.0f}')
    a = Way(WAYS['coil spring on the lift, lift 4:1'])
    b = Way(WAYS['no spring, lift 4:1'])
    st = T.stretched()
    print(f'  if it breaks, the lift at 4:1 still holds {T.most(b, st).min():.2f} kg stretched, {T.most(a, st).min():.2f} with it')
    return all(g <= lim for _, g, lim in rows)


def belt():
    """A toothed belt to the elbow against the rod, with the same motors and gears."""
    import check_strength as CS
    s = CS.statics(2.0)
    T = abs(s['T'][2]) * 1000
    n, p, w = 60, 5.0, 15.0  # teeth, pitch and width. a 5 mm HTD belt, 1:1
    r = n * p / (2 * np.pi)
    F, top = T / r, D.PEAK[2] * 1000 / r
    stiff = 150e3  # N for the belt stretched to twice its length, 15 mm fiberglass, est
    far = D.FORE + D.HAND
    sag = 19.62 * far / r / stiff * D.UPPER / r * far
    rod = s['N'] * (19.62 * far / T)
    arm = D.CRANK * np.sin(s['al'])
    sag_rod = rod / 8000 * 2 / arm * far + rod * 272 / (200e3 * np.pi * 6.47**2 / 4) / arm * far
    print(f'A BELT TO THE ELBOW: {n} teeth each end, {2 * r:.0f} mm across at the elbow, {F:.0f} N stretched with 2 kg and the arm 15% heavier, {top:.0f} N at the servos\' limit, and as much again in both runs to keep it tight, {2 * top:.0f} N on each shaft')
    print(f'  printed pulley teeth at the limit, 6 in mesh, shear {top / (6 * w * 2.0):.1f} of {0.6 * D.SIG_IN:.0f} MPa. Belt about $12, two idlers $4, a slotted tensioner (est), against about $7 for the rod, two more 608s and their pins')
    print(f'  2 kg sinks the hand {sag:.1f} mm from the belt\'s stretch, {sag_rod:.1f} mm from the rod and its bearings (est)')
    return sag


def lengths():
    """How much of the home each length of arm reaches. Uses check_reach's boxes."""
    import check_reach as CR
    print('LENGTHS AND THE ELBOW, 34 places, % with one hand and with both')
    base = dict(up=D.UPPER, fore=D.FORE, elbow=tuple(D.LIMITS[2]))
    rows = [('as built, 300 and 240 mm', base), ('elbow bending both ways, as a belt would allow', dict(base, elbow=(-D.LIMITS[2][1], D.LIMITS[2][1]))), ('270 and 240', dict(base, up=270.0)), ('260 and 220', dict(base, up=260.0, fore=220.0)), ('240 and 200', dict(base, up=240.0, fore=200.0)), ('330 and 270', dict(base, up=330.0, fore=270.0))]
    with ProcessPoolExecutor(6) as ex:
        out = list(ex.map(CR.length, [r[1] for r in rows]))
    for (n, _), (a, b) in zip(rows, out):
        print(f'  {n}: {100 * a:.1f} and {100 * b:.1f}')
    return out


def main():
    J = [(n, s, h) for n, w in WAYS.items() for s, h in Way(w).cases()]
    with ProcessPoolExecutor(10) as ex:
        R = list(ex.map(job, J))
    print('WAYS OF BUILDING IT. stretched and jobs are kg held with everything level and at the worst of the 16 kitchen jobs, every motor within its rating. Worst is over the arm 15% heavier and, with springs, 25% weak and strong. Pull is the middle pose, N. Speed is the hand going up at the rated load. Play is sideways, and up and down at most')
    good = {}
    for n, w in WAYS.items():
        rs = [r for r in R if r[0] == n]
        d = next(r for r in rs if r[1] == 1 and r[2] == 1)
        worst = min(r[3] for r in rs), min(r[4] for r in rs), min(r[8] for r in rs)
        sd, ud = play(Way(w))
        usd = w.get('usd', 0.0)
        miss = [t for t, bad in (('stretched', worst[0] < OK['stretched']), ('jobs', worst[1] < OK['jobs']), ('side play', sd > OK['side']), ('play up and down', ud > OK['updown']), ('cannot hold itself empty', worst[2] < 0.999)) if bad]
        good[n] = not miss
        print(f'  {n}: ${usd:+.0f}. stretched {d[3]:.2f}, worst {worst[0]:.2f} | jobs {d[4]:.2f}, worst {worst[1]:.2f} | pull {d[6]:.0f} | speed {d[7]:.2f} m/s | play {sd:.1f}, {ud:.1f} mm | ' + ('meets all' if not miss else 'falls short on ' + ', '.join(miss)) + (f' ({w["note"]})' if 'note' in w else ''))
    cheap = min((WAYS[n].get('usd', 0.0), n) for n in good if good[n])
    print(f'asked for: {OK["stretched"]:g} kg stretched and at every job in the worst case, side play under {OK["side"]:g} mm, up and down under {OK["updown"]:g} mm')
    print('the cheapest that meets all of it:', cheap[1])
    s = springs()
    belt()
    lengths()
    ok = good['as built, no spring, link elbow'] and cheap[0] >= 0 and s
    print(f'  {"ok  " if ok else "FAIL"} the arm as built meets all of it and nothing cheaper here does')
    return not ok


if __name__ == '__main__':
    sys.exit(main())
