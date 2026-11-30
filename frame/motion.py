"""For each kitchen job, a pose with both hands there and a collision-free way in: pose the arms, set the height, drive in, lower."""
import numpy as np

import kitchen as k
from chain import Chain

SAMPLES, BACKOFF, GAP = 3_000_000, 0.6, 0.035
GOALS, STEP, XS = 60, 0.35, 4.0  # XS is radians per meter, so a step moves the base or lift about 9 cm


def world(P, sx, w, h):
    return P + np.stack([sx, np.full_like(sx, w), h], 1)[:, None]


thick = k.R_TIP  # half thickness of the gripper or hand, set by plan


def touches(P, tip, sx, h, w, back, boxes):
    """Any part of the arm inside the furniture, floor, own body or base. P and tip are in the shoulder's frame."""
    rad = np.where(np.linalg.norm(P - tip[:, None], axis=2) < 0.14, thick, k.R_ARM)
    W = world(P, sx, w, h)
    bad = k.hits(W, rad, boxes + [k.FLOOR])
    B = W - np.stack([sx, np.zeros_like(sx), np.zeros_like(sx)], 1)[:, None]
    return bad | k.hits(B, 0.02, [(-0.25, -0.04, 0.2, 9, -0.10, 0.10), (-0.50, back, 0.0, 0.22, -0.25, 0.25)])


def arm_at(c, M, q):
    tip, d, pts, axes, coms = c.fk(q, True)
    return k.segments(pts) @ M.T, tip @ M.T, d @ M.T, (axes, coms, pts)


def tucked(c, M, w, body, rng):
    """Where the arms are while the robot drives, the pose that sticks out least."""
    q = c.sample(200_000, rng)
    P, tip, _, _ = arm_at(c, M, q)
    ok = ~k.folds(P, tip) & ((P[..., 1] + w).min(1) > 0.05) & (P[..., 2].max(1) < 0.30) & (P[..., 2].min(1) > -0.28) & (P[..., 0].min(1) > -0.10)
    ok &= np.abs(P[..., 1] + w).max(1) < w + 0.22
    for h in (max(0.60, body[0]), body[1]):
        ok &= ~touches(P, tip, np.zeros(len(q)), np.full(len(q), h), w, body[2], [])
    i = np.flatnonzero(ok)
    far = np.maximum(P[i][..., 0].max(1), tip[i, 0])
    return q[i[np.argmin(far + 0.2 * np.abs(tip[i, 1]))]]


class Space:
    """One state is the joints, the base's distance and the lift height, scaled so that one step is small for each."""

    def __init__(self, c, M, w, body, boxes, both, carry, x_goal, arms):
        self.c, self.M, self.w, (self.lo, self.hi, self.back) = c, M, w, body
        self.boxes, self.both, self.arms = boxes, both, arms
        self.low = np.concatenate([c.limits[:, 0], [XS * (x_goal - BACKOFF), XS * self.lo]])
        self.high = np.concatenate([c.limits[:, 1], [XS * x_goal, XS * self.hi]])
        P, tip, _, _ = arm_at(c, M, carry[None])
        self.other = (P[0] + [0, w, 0]) * [1, -1, 1]  # the arm that stays tucked

    def free(self, U):
        U = np.atleast_2d(U)
        q, x, h = U[:, :-2], U[:, -2] / XS, U[:, -1] / XS
        P, tip, _, _ = arm_at(self.c, self.M, q)
        bad = touches(P, tip, x, h, self.w, self.back, self.boxes) | k.folds(P, tip)
        bad |= k.hits(world(P, x, self.w, h), 0.02, [k.WALL])
        if self.both:
            bad |= (P[..., 1] + self.w).min(1) < GAP
        elif self.arms == 2:
            W = P + [0, self.w, 0]
            bad |= (np.linalg.norm(W[:, :, None] - self.other[None, None], axis=3) < 0.07).any((1, 2))
        return ~bad

    def edge(self, a, b):
        n = max(2, int(np.abs(b - a).max() / 0.10) + 1)
        return self.free(a + (b - a) * np.linspace(0, 1, n)[1:, None]).all()


def connect(sp, start, goals, rng, tries=6000):
    """Two trees growing toward each other. Returns the way in as a list of states, or None."""
    if not sp.free(start)[0]:
        return None
    A, B = ([start], [-1]), ([g for g in goals], [-1] * len(goals))
    forward = True
    for _ in range(tries):
        T1, T2 = (A, B) if forward else (B, A)
        u = rng.uniform(sp.low, sp.high)
        ends = []
        for T, target in ((T1, u), (T2, None)):
            V = np.array(T[0])
            target = ends[0] if target is None else target
            i = int(np.argmin(((V - target) ** 2).sum(1)))
            at, parent = V[i], i
            while True:
                d = target - at
                n = np.linalg.norm(d)
                if n < 1e-9:
                    break
                nxt = at + d * min(1, STEP / n)
                if not sp.edge(at, nxt):
                    break
                T[0].append(nxt)
                T[1].append(parent)
                at, parent = nxt, len(T[0]) - 1
                if T is T1:
                    break
            ends.append(at)
            if T is T1:
                i1 = parent
                if np.array_equal(at, V[i]) and parent == i:
                    break
            else:
                i2 = parent
        if len(ends) == 2 and np.linalg.norm(ends[0] - ends[1]) < 1e-9:
            def back_to_root(T, i):
                r = []
                while i >= 0:
                    r.append(T[0][i])
                    i = T[1][i]
                return r
            p1, p2 = back_to_root(T1, i1), back_to_root(T2, i2)
            path = p1[::-1] + p2[1:] if forward else p2[::-1] + p1[1:]
            return shorten(sp, path, rng)
        forward = not forward
    return None


def shorten(sp, path, rng):
    path = [np.array(p) for p in path]
    for _ in range(150):
        if len(path) < 3:
            break
        i, j = sorted(rng.choice(len(path), 2, replace=False))
        if j - i > 1 and sp.edge(path[i], path[j]):
            path = path[:i + 1] + path[j:]
    return path


def plan(spec, M, body, w, seed=1, arms=2):
    global thick
    thick = spec.get('thick', k.R_TIP)
    rng = np.random.default_rng(seed)
    c = Chain(spec['urdf'], spec['root'], spec['tip'], spec['offset'], spec.get('limits'), spec.get('extra_mass', 0))
    lo, hi, back = body
    carry = tucked(c, M, w, body, rng)
    q = c.sample(SAMPLES, rng)
    T, D = (np.concatenate(z) for z in zip(*(c.fk(x) for x in np.array_split(q, 30))))
    T, D = T @ M.T, D @ M.T
    out = []
    for name, x, z, how, boxes in k.TASKS:
        want = {'down': k.DOWN, 'fwd': k.FWD, 'any': None}[how]
        base = (T[:, 0] >= x + back + k.NEAR) & (T[:, 0] <= x + back + k.NEAR + k.STANDOFF) & (z - T[:, 2] >= lo) & (z - T[:, 2] <= hi)
        if want is not None:
            base &= D @ want > k.CONE
        found, seen = None, False
        for both in (True, False)[2 - arms:]:
            i = np.flatnonzero(base & (np.abs(T[:, 1] + w - 0.075) < 0.02) if both else base)
            if not len(i):
                continue
            i = rng.choice(i, min(len(i), 6000), replace=False)
            P, tip, _, (axes, coms, pts) = arm_at(c, M, q[i])
            sx, h = x - tip[:, 0], z - tip[:, 2]
            good = ~touches(P, tip, sx, h, w, back, boxes + [k.WALL]) & ~k.folds(P, tip)
            if both:
                good &= (P[..., 1] + w).min(1) > GAP
            i, sx, h = i[good], sx[good], h[good]
            if not len(i):
                continue
            seen = True
            hold = np.minimum(k.holds(c, axes, coms, pts, M, spec['rated'], spec.get('sprung', ()))[good], 3)
            pick = np.argsort(-hold - rng.uniform(0, 1, len(hold)))[:GOALS]
            found = travel(c, M, w, body, boxes, both, carry, q[i[pick]], sx[pick], h[pick], rng, arms)
            if found:
                found.update(both=both, ty=0.075 if both else float((c.fk(found['q'][None])[0] @ M.T)[0, 1] + w), short=0.0, how='both hands' if both else 'one hand')
                break
        if found is None:
            # the nearest the hand gets with the base against the counter
            s = -back - k.NEAR
            hh = np.clip(z - T[:, 2], lo, hi)
            miss = np.linalg.norm(np.stack([x - s - T[:, 0], z - hh - T[:, 2]], 1), axis=1)
            near = []
            for i in np.array_split(np.argsort(miss)[:90_000], 30):
                P, tip, _, _ = arm_at(c, M, q[i])
                good = ~touches(P, tip, np.full(len(i), s), hh[i], w, back, boxes + [k.WALL]) & ~k.folds(P, tip) & ((P[..., 1] + w).min(1) > GAP)
                near += list(i[good])
                if len(near) >= GOALS:
                    break
            near = np.array(near[:GOALS], int)
            if len(near):
                found = travel(c, M, w, body, boxes, arms == 2, carry, q[near], np.full(len(near), s), hh[near], rng, arms)
            if found:
                tip = c.fk(found['q'][None])[0][0] @ M.T
                short = float(np.hypot(x - s - tip[0], z - found['h'] - tip[2]))
                found.update(both=arms == 2, ty=0.075, short=short, how='a pose reaches it, no way in found' if seen else f'{100 * short:.0f} cm short' if short > 0.02 else 'only at the wrong angle')
        out.append(dict(found or dict(q=carry, sx=-back - k.NEAR, h=hi, both=True, ty=0.075, short=float('nan'), path=None, how='no way in found'), job=name, x=x, z=z))
        print(f'   {name}: {out[-1]["how"]}', flush=True)
    return carry, out


def travel(c, M, w, body, boxes, both, carry, Q, sx, h, rng, arms):
    sp = Space(c, M, w, body, boxes, both, carry, sx.max(), arms)
    goals = np.concatenate([Q, XS * sx[:, None], XS * h[:, None]], 1)
    goals = goals[sp.free(goals)]
    if not len(goals):
        return None
    start = np.concatenate([carry, [XS * (sx.max() - BACKOFF), XS * np.clip(max(np.median(h), 0.60), *body[:2])]])
    path = connect(sp, start, goals, rng)
    return None if path is None else dict(q=path[-1][:-2], sx=path[-1][-2] / XS, h=path[-1][-1] / XS, path=path)
