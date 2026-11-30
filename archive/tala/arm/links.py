"""What each link weighs, the arm as a URDF, and the holding torque of every motor for any pose."""
import hashlib
import json
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE.parents[2] / 'hardware' / 'tests' / 'kitchen'))
import chain
import dims as D

G = 9.81
CABLE = 0.012  # kg of cable and plugs for each servo, est
OUT = HERE / 'out'


def inertia(shape):
    """Volume, middle and inertia about the middle, mm."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, g)
    c, m = g.CentreOfMass(), g.MatrixOfInertia()
    return g.Mass(), np.array([c.X(), c.Y(), c.Z()]), np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])


def links():
    """Link to (kg, middle in mm, inertia about the middle in kg mm2). Kept in out/masses.json until the drawing changes."""
    key = hashlib.md5((HERE / 'model.py').read_bytes() + (HERE / 'dims.py').read_bytes()).hexdigest()
    f = OUT / 'masses.json'
    if f.exists():
        d = json.loads(f.read_text())
        if d['key'] == key:
            return {k: (v[0], np.array(v[1]), np.array(v[2])) for k, v in d['links'].items()}
    from model import Arm
    out = {}
    for p in Arm().parts.values():
        v, c, I = inertia(p.shape)
        m = p.kg + (CABLE if p.sku.startswith('STS') else 0)
        out.setdefault(p.link, []).append((m, c, I * m / v))
    res = {}
    for k, ps in out.items():
        M = sum(m for m, _, _ in ps)
        c = sum(m * x for m, x, _ in ps) / M
        res[k] = (M, c, sum(I + m * ((x - c) @ (x - c) * np.eye(3) - np.outer(x - c, x - c)) for m, x, I in ps))
    t = OUT / f'masses.{os.getpid()}.tmp'
    t.write_text(json.dumps(dict(key=key, links={k: [v[0], v[1].tolist(), v[2].tolist()] for k, v in res.items()})))
    t.replace(f)
    return res


def urdf(flip=1, out=OUT):
    """The arm for kitchen/chain.py, with its zero at the middle of the panel's four holes. flip = -1 mirrors it, which is how the right arm looks from its own side. The gear and the link at the shoulder are added by Motors."""
    L, name = links(), 'arm' if flip > 0 else 'arm_mirrored'
    hand = [L['cradle'], L['hand'], L['finger l'], L['finger r']]

    def link(n, items):
        m = sum(i[0] for i in items)
        c = sum(i[0] * i[1] for i in items) / m / 1000
        return f'<link name="{n}"><inertial><origin xyz="{c[0]:.5f} {flip * c[1]:.5f} {c[2]:.5f}"/><mass value="{m:.4f}"/><inertia ixx="1e-3" iyy="1e-3" izz="1e-3" ixy="0" ixz="0" iyz="0"/></inertial></link>'

    def joint(n, p, c, xyz, ax, lim):
        return f'<joint name="{n}" type="revolute"><parent link="{p}"/><child link="{c}"/><origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}" rpy="0 0 0"/><axis xyz="{ax}"/><limit lower="{lim[0]:.4f}" upper="{lim[1]:.4f}" effort="9" velocity="3"/></joint>'
    l, k = D.LIMITS, lambda x: np.round(np.array(x) / 1000, 5)
    s = '<robot name="arm">' + link('base', [L['base']]) + link('head', [L['head']]) + link('upper', [L['upper']]) + link('fore', [L['fore']]) + link('roll', [L['roll']]) + link('cradle', [L['cradle']]) + link('hand', hand[1:])
    s += joint('turn', 'base', 'head', (0, 0, 0), '0 0 1', l[0]) + joint('lift', 'head', 'upper', k((D.OFF, flip * D.Y0, D.DROP)), '0 1 0', l[1]) + joint('elbow', 'upper', 'fore', k((D.UPPER, 0, 0)), '0 1 0', l[2])
    s += joint('roll', 'fore', 'roll', (0, 0, 0), '1 0 0', l[3]) + joint('bend', 'roll', 'cradle', k((D.FORE, 0, 0)), '0 1 0', l[4]) + joint('hand', 'cradle', 'hand', (0, 0, 0), '1 0 0', l[5])
    out.mkdir(exist_ok=True)
    f = out / f'{name}.urdf'
    if not f.exists() or f.read_text() != s + '</robot>':
        t = out / f'{name}.{os.getpid()}.tmp'
        t.write_text(s + '</robot>')
        t.replace(f)
    chain.MODELS = out
    return dict(urdf=name, root='base', tip='hand', offset=(D.HAND / 1000, 0, 0), rated=list(D.HOLD))


class Motors:
    """Torque each motor holds. The elbow motors turn the forearm against the turning head, so the lift motors never feel the forearm's moment."""

    def __init__(self, hold=None, heavy=1.0, mult=1.0, help=None):
        """help, if given, is the turning force of a spring on the upper arm for an angle up from level."""
        self.hold = (D.HOLD if hold is None else np.array(hold)) * mult
        self.heavy, self.help, self.L = heavy, help, links()

    def terms(self, axes, coms, pts, M=np.eye(3)):
        down, tip = M.T @ np.array([0, 0, -1.0]), pts[-1]
        tau, load = [], []
        for j, (a, p, _) in enumerate(axes):
            tq = lambda r: (a * np.cross(r - p, down)).sum(1) * G
            tau.append(sum((m * tq(x) for m, x, i in coms if i > j and m), np.zeros(len(tip))))
            load.append(tq(tip))
        (a2, p2, _), (a3, p3, _) = axes[1], axes[2]
        u = (p3 - p2) * 1000 / D.UPPER
        f = (axes[4][1] - p3) * 1000 / D.FORE
        ct, st = (a2 * np.cross(u, down)).sum(1), -(u * down).sum(1)
        cf, sf = (a2 * np.cross(f, down)).sum(1), -(f * down).sum(1)
        mc, c, _ = self.L['crank']
        ml = self.L['link'][0]
        pin = D.CRANK * np.array([np.cos(D.GAMMA), np.sin(D.GAMMA)])
        tau[2] = tau[2] + (mc * (c[0] * cf - c[2] * sf) + ml * (pin[0] * cf - pin[1] * sf)) * G / 1000
        tau[1], load[1] = tau[1] - (tau[2] - (mc * (c[0] * cf - c[2] * sf) + ml * (pin[0] * cf - pin[1] * sf)) * G / 1000) + ml * G * D.UPPER / 2000 * ct, load[1] - load[2]
        return np.array(tau) * self.heavy, np.array(load), np.arctan2(st, ct)

    def most(self, axes, coms, pts, M=np.eye(3)):
        """The heaviest thing each pose can hold still, kg. Nothing if it cannot hold itself."""
        tau, load, th = self.terms(axes, coms, pts, M)
        hi, bad = np.full(len(th), 99.0), np.zeros(len(th), bool)
        for j in range(6):
            t, R = tau[j], self.hold[j]
            if j == 1 and self.help:
                t = t - self.help(th)
            bad |= np.abs(t) > R
            hi = np.minimum(hi, (R - np.sign(load[j]) * t) / np.maximum(np.abs(load[j]), 1e-6))
        return np.where(bad, 0, np.maximum(hi, 0))

    def holds(self, c, axes, coms, pts, M, rated, sprung=()):
        """For kitchen/kitchen.py and kitchen/motion.py in place of their own."""
        return self.most(axes, coms, pts, M)


def moving():
    L = links()
    return sum(v[0] for k, v in L.items() if k not in ('base', 'head'))


if __name__ == '__main__':
    L = links()
    for k, (m, c, I) in L.items():
        print(f'{k}: {m:.3f} kg, middle {np.round(c, 1)}')
    print(f'moving up and down {moving():.2f} kg, the whole arm {sum(v[0] for v in L.values()):.2f} kg')
