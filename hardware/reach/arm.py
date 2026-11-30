import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

URDF = Path(__file__).parent / 'arm.urdf'
TIP = 0.10  # claw tip beyond the jaw joint, m, read off the jaw size, not in the URDF
D = np.pi / 180
# the URDF limits are placeholders (+-180 deg) and no published range was found, so every result is run at both ends
RANGES = {
    'narrow': np.array([[-110, 110], [0, 200], [0, 170], [-100, 100], [-100, 100], [-170, 170]]) * D,
    'wide': np.array([[-170, 170]] * 6) * D,
}
LIMITS = RANGES['narrow']


def rpy(s):
    r, p, y = map(float, (s or '0 0 0').split())
    cx, sx, cy, sy, cz, sz = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([
        [cy * cz, sx * sy * cz - cx * sz, cx * sy * cz + sx * sz],
        [cy * sz, sx * sy * sz + cx * cz, cx * sy * sz - sx * cz],
        [-sy, sx * cy, cx * cy],
    ])


JOINTS = [j for j in ET.parse(URDF).getroot().findall('joint') if j.get('type') == 'revolute'][:6]


def fk(q):
    """Claw tip and pointing direction in the arm base frame, forward is -y, up is +z. q is (n, 6)."""
    n = len(q)
    R, p = np.tile(np.eye(3), (n, 1, 1)), np.zeros((n, 3))
    for k, j in enumerate(JOINTS):
        o = j.find('origin')
        p = p + np.einsum('nij,j->ni', R, np.array(list(map(float, o.get('xyz').split()))))
        R = R @ rpy(o.get('rpy'))
        a = np.array(list(map(float, j.find('axis').get('xyz').split())))
        K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        s, c = np.sin(q[:, k])[:, None, None], np.cos(q[:, k])[:, None, None]
        R = R @ (np.eye(3) + s * K + (1 - c) * (K @ K))
    point = R[:, :, 2]
    return p + TIP * point, point
