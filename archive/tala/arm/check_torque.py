"""What it holds, how fast the hand moves, and how hard it pulls, over the whole reach, as drawn and with the arm 15% heavier."""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import dims as D
import links
import kitchen as k
import chain

WARM = 1.5  # times rated for an hour: robonine measured one STS3215 holding 15 kg cm for an hour at a steady 48 C
CASES = [('as drawn', 1.0), ('10% heavier', 1.10), ('15% heavier', 1.15)]
BODY = (0.47, 1.66, 0.0625)  # tala/base: shoulders from here to there, and how far behind the front edge the arm turns
results = []


def say(what, got, limit, unit, low=True):
    ok = got >= limit if low else got <= limit
    results.append(bool(ok))
    print(f'  {"ok  " if ok else "FAIL"} {what}: {got:.2f} {unit} ({"at least" if low else "at most"} {limit:g})')


def arm_chain(flip=1):
    s = links.urdf(flip)
    return s, chain.Chain(s['urdf'], s['root'], s['tip'], s['offset'])


def poses(n=400_000, seed=0):
    """Random poses that do not fold into themselves."""
    s, c = arm_chain()
    q = c.sample(n, np.random.default_rng(seed))
    tip, d, pts, axes, coms = c.fk(q, True)
    return c, q, tip, d, pts, axes, coms, ~k.folds(k.segments(pts), tip)


def stretched():
    """Everything level and in a line, as far as the elbow's stop lets it: the upper arm level, then both a little off, then the forearm level."""
    s, c = arm_chain()
    b = D.LIMITS[2][0]
    return c.fk(np.array([[0, 0, b, 0, -b, 0], [0, -b / 2, b, 0, -b / 2, 0], [0, -b, b, 0, 0, 0]]), True)


def most(m, f):
    return m.most(f[3], f[4], f[2])


def hold_table():
    c, q, tip, d, pts, axes, coms, ok = poses()
    fwd = ok & (d[:, 0] > 0.85) & (tip[:, 0] > 0.25)
    down = ok & (d[:, 2] < -0.85) & (tip[:, 0] > 0.25)
    st = stretched()
    print(f'motors hold, N m at the joint: { {j: round(float(h), 2) for j, h in zip(D.JOINTS, D.HOLD)} } (rated {D.SERVO["rated"]} N m a servo, gears {D.EFF})')
    print(f'kg held still, every motor within its rating. Stretched is everything level in a line, the hand {st[0][0, 0] - D.OFF / 1000:.2f} m from the shoulder. Reach is the share of hand places 5 cm apart, hand straight out, with a pose that holds 2 kg')
    cell = np.floor(np.c_[tip[fwd, 0], tip[fwd, 2]] / 0.05).astype(int)
    rows = {}
    for name, hv in CASES:
        m = links.Motors(heavy=hv)
        h, s = m.most(axes, coms, pts), most(m, st)
        best = {}
        for key, v in zip(map(tuple, cell), h[fwd]):
            best[key] = max(best.get(key, 0), v)
        share = np.mean([v >= 2.0 for v in best.values()])
        rows[name] = (s.min(), np.mean(h[ok] > 0), h[ok & (np.hypot(tip[:, 0], tip[:, 1]) > 0.1)].min())
        print(f'  {name}: stretched {s.min():.2f} kg ({", ".join(f"{x:.2f}" for x in s)}), hand straight out middle {np.median(h[fwd]):.2f} and lowest tenth {np.quantile(h[fwd], 0.1):.2f}, hand down middle {np.median(h[down]):.2f}, 2 kg straight out in {100 * share:.0f}% of {len(best)} places, holds itself empty in {100 * np.mean(h[ok] > 0):.1f}% of {ok.sum()} poses')
    say('stretched out level, as drawn', rows['as drawn'][0], 2.0, 'kg')
    say('stretched out level, arm 15% heavier', rows['15% heavier'][0], 2.0, 'kg')
    say('share of poses that hold themselves empty, 15% heavier', 100 * rows['15% heavier'][1], 99.9, '%')
    m = links.Motors()
    tau, load, th = m.terms(st[3], st[4], st[2])
    for kg in (0, 2):
        print(f'stretched, {kg} kg, share of rating used by each motor:', {j: round(float(abs(tau[i, 0] + kg * load[i, 0]) / D.HOLD[i]), 2) for i, j in enumerate(D.JOINTS)})
    print('the same with the upper arm level and the forearm straight down, 2 kg:', end=' ')
    _, c = arm_chain()
    f = c.fk(np.array([[0, 0, np.pi / 2, 0, -np.pi / 2, 0]]), True)
    tau, load, th = m.terms(f[3], f[4], f[2])
    print({j: round(float(abs(tau[i, 0] + 2 * load[i, 0]) / D.HOLD[i]), 2) for i, j in enumerate(D.JOINTS)})
    return rows


def task_hold(a):
    name, hv, mult, flip = a
    s, _ = arm_chain(flip)
    m = links.Motors(heavy=hv, mult=mult)
    k.holds, k.SAMPLES = m.holds, 600_000
    b = k.run(s, np.random.default_rng(1), {'b': BODY}, [('upright', np.eye(3))], 0.14)['b']
    return name, mult, flip, b[2], b[3], b[4]


def tasks():
    print('THE 16 KITCHEN JOBS, kg held in the better tenth of the poses that reach, shoulders from 0.47 to 1.66 m')
    T = [t[0] for t in k.TASKS]
    jobs = [(n, h, 1.0, 1) for n, h in CASES] + [('as drawn', 1.0, WARM, 1), ('as drawn, the other arm', 1.0, 1.0, -1)]
    with ProcessPoolExecutor(5) as ex:
        for n, mult, flip, one, both, w in ex.map(task_hold, jobs):
            print(f'  {n}{"" if mult == 1 else f", {mult} times rated"}: {sum(one)} jobs with one hand, {sum(both)} with both, least {min(w):.2f} kg at "{T[int(np.argmin(w))]}", middle {np.median(w):.2f} kg |', ' '.join(f'{x:.1f}' for x in w))
            if mult == 1:
                say(f'least at any job, {n}', min(w), 2.0, 'kg')
                say(f'jobs both hands can reach, {n}', sum(both), 15, 'of 16')
    print('  the jobs in that order:', ', '.join(T))


def jac(axes, tip):
    return np.array([np.cross(a, tip - p) for a, p, _ in axes])


def hand_speed(share, free, link=True, n=200_000):
    """Middle speed of the hand in a straight line with the first three joints, at this share of their free speed."""
    c, q, tip, d, pts, axes, coms, ok = poses(n)
    sel = ok & (d[:, 0] > 0.5) & (tip[:, 0] > 0.3)
    J = jac(axes, tip)[:3][:, sel].transpose(1, 2, 0)
    Ji = np.linalg.inv(J[np.abs(np.linalg.det(J)) > 4e-3])
    out = {}
    for n_, v in (('forward', [1, 0, 0]), ('up', [0, 0, 1]), ('sideways', [0, 1, 0])):
        qd = Ji @ np.array(v, float)
        mot = np.stack([qd[:, 0], qd[:, 1], qd[:, 1] + qd[:, 2] if link else qd[:, 2]], 1)
        out[n_] = float(np.median(1 / np.max(np.abs(mot) / (free * share), axis=1)))
    return out


def speed():
    print('SPEED OF THE HAND in a straight line, the orientation left free, middle over poses with the hand in front')
    for lab, share in (('nothing in the hand', 1 - 0.15), ('at the rated load', 1 - D.SERVO['rated'] / D.SERVO['stall'])):
        out = hand_speed(share, D.FREE[:3])
        print(f'  {lab}: ' + ', '.join(f'{n} {v:.2f} m/s' for n, v in out.items()) + f', joints {[int(x) for x in np.round(np.degrees(D.FREE * share))]} deg/s')
        if 'rated' in lab:
            say('hand speed up at the rated load', out['up'], 0.15, 'm/s')
    print(f'  hand down to up, 180 degrees of the bend and roll joints: {np.pi / (D.FREE[4] * 0.85):.1f} s and {np.pi / (D.FREE[3] * 0.85):.1f} s')


def pull():
    print('STEADY PULL AND PUSH at a handle in front, hand straight out, N, middle pose and better tenth')
    c, q, tip, d, pts, axes, coms, ok = poses(400_000, 2)
    sel = ok & (d[:, 0] > 0.85) & (tip[:, 0] > 0.30) & (np.abs(tip[:, 1]) < 0.2) & (np.abs(tip[:, 2]) < 0.35)
    m = links.Motors()
    tau, load, th = m.terms(axes, coms, pts)
    J = jac(axes, tip)
    res = {}
    for lab, mult in (('rated, all day', 1.0), (f'{WARM} times rated, an hour', WARM), ('as hard as the servos are set to push, two seconds', 0)):
        row = []
        R = (D.HOLD * mult if mult else D.PEAK)[:, None]
        for n, f in (('pull', [-1, 0, 0]), ('push', [1, 0, 0]), ('sideways', [0, 1, 0]), ('up', [0, 0, 1]), ('down', [0, 0, -1])):
            g = J @ np.array(f, float)
            g[1] = g[1] - g[2]
            F = np.min(np.where(np.abs(tau) > R, 0, (R + np.sign(g) * tau) / np.maximum(np.abs(g), 1e-6)), axis=0)[sel]
            row.append((n, np.median(F), np.quantile(F, 0.9)))
            res[n, mult] = np.quantile(F, 0.9)
        print(f'  {lab}: ' + ', '.join(f'{n} {a:.0f} and {b:.0f}' for n, a, b in row))
    print('  opening forces from research/idea-alohamini2-and-doors.md, the median and the top of the middle 80% of measured openings: drawer 14.6 and 26.9 N, cupboard 13.2 and 21.9, fridge 41.8 and 54.5, oven 48.6 and 68.8')
    say('steady pull against the top drawer', res['pull', 1.0], 26.9, 'N')
    say('steady pull against the top cupboard', res['pull', 1.0], 21.9, 'N')
    say('two second pull against the top fridge door', res['pull', 0], 54.5, 'N')
    say('two second pull against the top oven door', res['pull', 0], 68.8, 'N')
    say('steady push down on a counter', res['down', 1.0], 20.0, 'N')


def pouring():
    """The hand turns a full 1.9 kg carton held 4 cm off its middle."""
    need = 1.9 * 9.81 * 0.04
    print('POURING, the last joint turns what the hand holds')
    say('turning a full half gallon carton (1.9 kg) held 4 cm off its middle, hand servo rating', D.HOLD[5] / need, 1.0, 'times what it takes')


def main():
    L = links.links()
    for n, (m, c, _) in L.items():
        print(f'  {n}: {m:.3f} kg')
    total = sum(v[0] for v in L.values())
    print(f'moving up and down {links.moving():.2f} kg, turning {total - L["base"][0]:.2f} kg, the whole arm {total:.2f} kg, cables included')
    say('weight moving up and down', links.moving(), 2.65, 'kg', False)
    say('whole arm, against the heaviest the base was checked for', total, 6.7, 'kg', False)
    hold_table()
    tasks()
    speed()
    pull()
    pouring()
    print(f'{len(results)} checks, {results.count(False)} failed')
    return results.count(False)


if __name__ == '__main__':
    sys.exit(1 if main() else 0)
