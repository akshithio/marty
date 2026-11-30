"""Does it stay up: every push, tilt and stop it has to take, from the masses in the drawing, with each caster swiveled whichever way is worst."""
import json
import math
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

HERE, G = Path(__file__).parent, 9.81
sys.path.append(str(HERE.parent))
import robot as R

DOOR, FRIDGE = 57.5, 35.0  # N, the hardest spring-closed door and the hardest fridge of 31 measured in homes (Jain and others, BioRob 2010)
SHARE = 0.13  # of the weight, sideways at up to 1.5 m, IEC 62368-1
WORK, HIGH = 1.1, (R.LOW + R.TRAVEL + R.SHOULDER['up']) / 1000
ALONG = 0.365  # where an arm's own mass sits, as a share of how far out its hand is, from their URDF

PARTS = [(p.name, p.kg, np.array(cq.Shape.centerOfMass(p.shape).toTuple()) / 1000) for p in R.build(0.0, arms=False) if p.kg > 0]
LIFTED = ('block', 'carriage', 'belt clamp', 'clamp', 'arm bolt', 'arm nut')


def lay(h, reach, side, kg, bricks=None):
    """Every mass and where it is, with both shoulders at height h and both hands `reach` ahead and `side` to the left of their shoulders holding kg each."""
    out, up, seen = [], h - (R.LOW + R.SHOULDER['up']) / 1000, 0
    for n, m, c in PARTS:
        if n.startswith('brick'):
            seen += 1
            if bricks is not None and int(n.split()[1]) % R.BRICKS >= bricks // 2:
                continue
        out.append((m, c + [0, 0, up if n.startswith(LIFTED) else 0]))
    s = np.array([R.SHOULDER['x'] / 1000, (R.FACE_Y + R.SHOULDER['out']) / 1000, h])
    for k in (1, -1):
        p = s * [1, k, 1]
        out += [(R.ARM_KG, p + np.array([reach, side, 0]) * ALONG), (kg, p + np.array([reach, side, -0.1]))]
    m = np.array([a for a, _ in out])
    return m, np.array([c for _, c in out])


def corners(k, j):
    """The four contact points, with the left caster swiveled to angle k and the right one to j."""
    w, c = R.WHEEL, R.CASTER
    at = lambda s, t: (c['x'] + c['trail'] * math.cos(t), s * c['y'] + c['trail'] * math.sin(t))
    return np.array([(w['x'], w['mid']), (w['x'], -w['mid']), at(-1, j), at(1, k)]) / 1000


SWIVEL = [corners(a, b) for a in np.linspace(0, 2 * np.pi, 24, endpoint=False) for b in np.linspace(0, 2 * np.pi, 24, endpoint=False)]
A = np.array(SWIVEL)
E = np.roll(A, -1, 1) - A
E /= np.linalg.norm(E, axis=2, keepdims=True)


def room(zmp):
    """How far inside the four contact points a point is, in meters, at the worst swivel. Below zero it tips."""
    d = -(E[..., 0] * (zmp[1] - A[..., 1]) - E[..., 1] * (zmp[0] - A[..., 0]))
    return d.min()


def pushed(m, c, vec, z):
    """The push in newtons along vec at height z that just tips it."""
    W, com = m.sum() * G, (m[:, None] * c).sum(0) / m.sum()
    lo, hi = 0.0, 2000.0
    for _ in range(40):
        f = (lo + hi) / 2
        p = com[:2] + np.array(vec[:2]) * f * z / W
        lo, hi = (f, hi) if room(p) > 0 else (lo, f)
    return lo


def tilted(m, c, deg, az):
    com = (m[:, None] * c).sum(0) / m.sum()
    t = math.tan(math.radians(deg))
    return room(com[:2] + com[2] * t * np.array([math.cos(math.radians(az)), math.sin(math.radians(az))]))


def cases():
    low = 0.6
    return [('opening a stiff door at 1.05 m', 'push', (1.2, 0.4, 0, 0), (1, 0), 1.05, 1.3 * DOOR), ('pushing a stiff door at 1.05 m', 'push', (1.2, 0.4, 0, 0), (-1, 0), 1.05, 1.3 * DOOR),
            ('opening a fridge at 1.4 m', 'push', (WORK, 0.4, 0, 0), (1, 0), 1.4, 1.3 * FRIDGE)] + [
            (f'shoved {n} at 1.5 m, arms folded and up', 'push', (HIGH, 0.1, 0, 0), v, 1.5, SHARE) for n, v in (('forward', (1, 0)), ('back', (-1, 0)), ('left', (0, 1)), ('right', (0, -1)))] + [
            ('holding 2 kg in each hand at full reach, pushed forward at that height', 'push', (WORK, 0.7, 0, 2.0), (1, 0), WORK, 10.0), ('carrying 4 kg in each hand at full reach, pushed forward at that height', 'push', (WORK, 0.7, 0, 4.0), (1, 0), WORK, 10.0),
            ('holding 1.5 kg in each hand at full reach, high up', 'push', (HIGH, 0.7, 0, 1.5), (1, 0), HIGH, 10.0),
            ('both arms left with 1 kg each, pushed left', 'push', (WORK, 0.2, 0.45, 1.0), (0, 1), WORK, 10.0)] + [
            (f'10 degree floor, {az} degrees round, arms up and folded', 'tilt', (HIGH, 0.1, 0, 0), 10, az, 0.0) for az in range(0, 360, 45)] + [
            ('10 degree floor facing down, hands 0.4 m out with 1 kg each', 'tilt', (WORK, 0.4, 0, 1.0), 10, 0, 0.0), ('5 degree floor facing down, hands 0.6 m out with 2 kg each', 'tilt', (WORK, 0.6, 0, 2.0), 5, 0, 0.0),
            ('stopping at 1 m/s each second, hands 0.4 m out with 1 kg each', 'tilt', (WORK, 0.4, 0, 1.0), math.degrees(math.atan(1.0 / G)), 0, 0.0)]


def run(bricks=None):
    out = []
    for name, kind, pose, a, b, need in cases():
        m, c = lay(*pose, bricks=bricks)
        if kind == 'push':
            got = pushed(m, c, a, b)
            need = need * m.sum() * G if need < 1 else need
            out.append((name, round(got, 1), round(need, 1), got >= need - 0.5))
        else:
            got = tilted(m, c, a, b)
            out.append((name, round(1000 * got), 0, got > 0.005))
    return out, m.sum()


if __name__ == '__main__':
    for n in range(0, 2 * R.BRICKS + 1, 2):
        r, kg = run(n)
        m, c = lay(WORK, 0.1, 0, 0, n)
        print(n, 'bricks', round(m.sum(), 1), 'kg, fails', [(a, b, k) for a, b, k, ok in r if not ok])
    r, _ = run()
    m, c = lay(WORK, 0.1, 0, 0)
    com = (m[:, None] * c).sum(0) / m.sum()
    front = [m.sum() * (com[0] - x) / (R.WHEEL['x'] / 1000 - x) for x in ((R.CASTER['x'] - R.CASTER['trail']) / 1000, (R.CASTER['x'] + R.CASTER['trail']) / 1000)]
    print('checks', len(r), 'passed', sum(x[3] for x in r))
    for x in r:
        print(x)
    print('weight', round(m.sum(), 1), 'center', com.round(3), 'on the drive wheels', [round(f, 1) for f in front], 'kg')
    (HERE / 'results' / 'stand.json').write_text(json.dumps(dict(kg=round(float(m.sum()), 1), bricks=2 * R.BRICKS, on_drive_wheels_kg=[round(float(f), 1) for f in front], checks=[dict(name=a, got=float(b), need=float(k), ok=bool(o)) for a, b, k, o in r]), indent=1))
