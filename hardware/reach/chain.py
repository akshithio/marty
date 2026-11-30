import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from arm import rpy

MODELS = Path(__file__).parent / 'models'


def vec(s):
    return np.array(list(map(float, (s or '0 0 0').split())))


class Chain:
    """One arm read from its maker's URDF. Samples poses inside the maker's joint limits, with gravity torques."""

    def __init__(self, urdf, root, tip, offset, limits=None, extra_mass=0.0):
        r = ET.parse(MODELS / f'{urdf}.urdf').getroot()
        links = {x.get('name'): x for x in r.findall('link')}
        by_child = {j.find('child').get('link'): j for j in r.findall('joint')}
        kids = {}
        for j in r.findall('joint'):
            kids.setdefault(j.find('parent').get('link'), []).append(j)
        path, at = [], tip
        while at != root:
            path.append(by_child[at])
            at = by_child[at].find('parent').get('link')
        path.reverse()
        on_path = {j.find('child').get('link') for j in path}
        self.offset = np.array(offset, float)
        self.seg, self.mass = [], []

        def inertia(link, R, p, out):
            m, i = links[link].find('inertial/mass'), links[link].find('inertial/origin')
            if m is not None:
                out.append((float(m.get('value')), p + R @ vec(i.get('xyz') if i is not None else None)))
            for j in kids.get(link, []):
                c = j.find('child').get('link')
                if c not in on_path:
                    o = j.find('origin')
                    inertia(c, R @ rpy(o.get('rpy') if o is not None else None), p + R @ vec(o.get('xyz') if o is not None else None), out)

        for j in path:
            o, a = j.find('origin'), j.find('axis')
            lim = j.find('limit')
            moves = j.get('type') in ('revolute', 'prismatic', 'continuous')
            self.seg.append((vec(o.get('xyz')), rpy(o.get('rpy')), j.get('type') if moves else 'fixed',
                             vec(a.get('xyz')) if moves else None,
                             (float(lim.get('lower')), float(lim.get('upper'))) if moves else None))
            m = []
            inertia(j.find('child').get('link'), np.eye(3), np.zeros(3), m)
            M = sum(x for x, _ in m)
            self.mass.append((M, sum(x * c for x, c in m) / M if M else np.zeros(3)))
        self.seg[0] = (np.zeros(3),) + self.seg[0][1:]  # everything is measured from the first joint, the shoulder
        if extra_mass:
            M, c = self.mass[-1]
            self.mass[-1] = (M + extra_mass, (M * c + extra_mass * self.offset / 2) / (M + extra_mass))
        self.move = [k for k, s in enumerate(self.seg) if s[2] != 'fixed']
        self.limits = np.radians(limits) if limits is not None else np.array([self.seg[k][4] for k in self.move])

    def fk(self, q, full=False):
        n = len(q)
        R, p = np.tile(np.eye(3), (n, 1, 1)), np.zeros((n, 3))
        pts, axes, coms, i = [p.copy()], [], [], 0
        for (xyz, rot, kind, ax, _), (m, c) in zip(self.seg, self.mass):
            p = p + R @ xyz
            R = R @ rot
            if kind != 'fixed':
                axes.append((R @ ax, p, kind))
                if kind == 'prismatic':
                    p = p + (R @ ax) * q[:, i:i + 1]
                else:
                    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
                    s, co = np.sin(q[:, i])[:, None, None], np.cos(q[:, i])[:, None, None]
                    R = R @ (np.eye(3) + s * K + (1 - co) * (K @ K))
                i += 1
            pts.append(p.copy())
            coms.append((m, p + R @ c, i))
        tip = p + R @ self.offset
        d = R @ (self.offset / np.linalg.norm(self.offset))
        return (tip, d, pts + [tip], axes, coms) if full else (tip, d)

    def sample(self, n, rng):
        return rng.uniform(self.limits[:, 0], self.limits[:, 1], (n, len(self.limits)))
