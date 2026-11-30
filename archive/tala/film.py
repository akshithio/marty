"""The whole of Tala, base and both arms, doing five jobs in a kitchen. Every part is drawn from the two models, every joint turns as fast as its servo does with a load, and nothing is sped up."""
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).parent
W, H, FPS = 1280, 720, 30
OUT = HERE.parents[1] / 'media' / 'tala' / 'tala.mp4'


def modules(folder, names):
    """The modules of one folder. Both folders name theirs alike, so each is loaded apart."""
    sys.path.insert(0, str(HERE / folder))
    out = [__import__(n) for n in names]
    sys.path.pop(0)
    for n in [k for k, m in sys.modules.items() if str(HERE / folder) in str(getattr(m, '__file__', ''))]:
        del sys.modules[n]
    return out


AD, AM, AL, AS = modules('arm', ['dims', 'model', 'look', 'simulate'])
BD, BM, BL = modules('base', ['dims', 'model', 'look'])
X0, Y, UP = (BD.CAR_FRONT + AD.TO_AXIS) / 1000, BD.ARM_Y / 1000, AD.DROP / 1000  # where an arm's lift axis is, from the middle of the base and its screws
NOSE = BD.NOSE / 1000
LIFT, DRIVE = 0.11, 0.35  # m/s, the lift with 3 kg in each hand, and driving
SPIN = AD.FREE * (1 - AD.SERVO['rated'] / AD.SERVO['stall'])  # rad/s of every joint at its rated load
FWD, DOWN = np.array([1.0, 0, 0]), np.array([0, 0, -1.0])
TILT = np.array([np.cos(0.5), 0, -np.sin(0.5)])

FRONT, COUNTER, SHELF, DEEP = 1.6, 0.914, 1.69, 0.33  # the counter's front and top, the cabinet's middle shelf and how far behind the counter's front it starts
KNOB = np.array([FRONT - 0.035, 0.0, 0.76])
CAN = np.array([0.0, 0.0, 0.06])


def motors(q):
    """Joint angles as the motors turn them: the elbow's turns the forearm against the head."""
    return np.array([q[0], q[1], q[1] + q[2], q[3], q[4], q[5]])


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def box(p, s, c, extra=''):
    return f'<geom type="box" pos="{p[0]} {p[1]} {p[2]}" size="{s[0]} {s[1]} {s[2]}" rgba="{c}" contype="0" conaffinity="0" {extra}/>'


def kitchen():
    wood, door, top, pale = '.80 .72 .60 1', '.86 .83 .78 1', '.36 .37 .40 1', '.93 .93 .92 1'
    x = FRONT
    g = box((x + 0.34, 0, 0.05), (0.265, 1.1, 0.05), '.25 .25 .26 1') + box((x + 0.3175, 0, 0.895), (0.3275, 1.1, 0.019), top)
    g += box((x + 0.625, 0, 0.49), (0.01, 1.1, 0.39), door)
    for y0, y1 in ((-1.1, -0.28), (0.28, 1.1)):  # the cabinets beside the drawer
        g += box((x + 0.3, (y0 + y1) / 2, 0.485), (0.3, (y1 - y0) / 2, 0.385), door)
    g += box((x + 0.3, 0, 0.375), (0.3, 0.28, 0.275), door)  # below the drawer
    for y in (-0.82, 0.82):
        g += box((x - 0.012, y, 0.6), (0.012, 0.006, 0.07), '.3 .3 .32 1')
    c = x + DEEP
    for z in (1.39, SHELF, 1.99, 2.29):
        g += box((c + 0.1525, -0.15, z - 0.01), (0.1525, 0.65, 0.01), wood)
    for y in (-0.8, 0.5):
        g += box((c + 0.1525, y, 1.83), (0.1525, 0.01, 0.46), wood)
    g += box((c + 0.31, -0.15, 1.83), (0.005, 0.65, 0.46), pale) + box((x + 0.645, 0, 1.2), (0.01, 1.6, 1.2), pale)
    g += f'<geom type="cylinder" pos="{x + 0.38} 0.12 {COUNTER + 0.003}" size=".11 .003" rgba=".12 .12 .13 1" contype="0" conaffinity="0"/>'
    for i, (y, z, col) in enumerate(((0.3, 1.99, '.70 .35 .25 1'), (0.12, 1.99, '.30 .50 .65 1'), (0.3, 1.39, '.85 .75 .45 1'))):
        g += f'<geom type="cylinder" pos="{c + 0.16} {y} {z + 0.07}" size=".045 .07" rgba="{col}" contype="0" conaffinity="0"/>'
    body = lambda n, s: f'<body name="{n}" mocap="true">{s}</body>'
    drawer = box((0.25, 0, 0.67), (0.25, 0.26, 0.006), wood) + box((0.01, 0, 0.765), (0.01, 0.275, 0.085), wood) + ''.join(box((0.25, s * 0.255, 0.72), (0.25, 0.006, 0.05), wood) for s in (-1, 1)) + box((0.495, 0, 0.72), (0.006, 0.26, 0.05), wood)
    drawer += f'<geom type="cylinder" fromto="-0.045 0 {KNOB[2]} 0 0 {KNOB[2]}" size=".013" rgba=".3 .3 .32 1" contype="0" conaffinity="0"/>'
    can = '<geom type="cylinder" size=".03 .055" rgba=".75 .18 .15 1" contype="0" conaffinity="0"/><geom type="cylinder" size=".0305 .03" rgba=".95 .93 .88 1" contype="0" conaffinity="0"/>'
    jar = '<geom type="cylinder" size=".032 .065" rgba=".25 .50 .40 1" contype="0" conaffinity="0"/><geom type="cylinder" pos="0 0 .07" size=".033 .01" rgba=".85 .80 .70 1" contype="0" conaffinity="0"/>'
    pot = '<geom type="cylinder" pos="0 0 .065" size=".10 .065" rgba=".55 .57 .60 1" contype="0" conaffinity="0"/><geom type="cylinder" pos="0 0 .132" size=".102 .004" rgba=".40 .42 .45 1" contype="0" conaffinity="0"/><geom type="sphere" pos="0 0 .145" size=".014" rgba=".15 .15 .16 1" contype="0" conaffinity="0"/>'
    for s in (-1, 1):
        pot += box((0, s * 0.14, 0.085), (0.035, 0.007, 0.012), '.15 .15 .16 1') + ''.join(box((e * 0.03, s * 0.12, 0.085), (0.006, 0.024, 0.008), '.15 .15 .16 1') for e in (-1, 1))
    return g + body('drawer', drawer) + body('can', can) + body('jar', jar) + body('pot', pot)


def skin():
    """Every moving piece as its own body. A geom in it keeps the place it has in the model it came from."""
    a, b = AM.Arm(), BM.Base(1000.0)
    assets, bodies = '', ''
    put = lambda n, g: f'<body name="{n}" mocap="true">{g}</body>'
    for k in {p.link for p in a.parts.values()}:
        x, g = AL.mesh_assets([p for p in a.parts.values() if p.link == k], 'a' + k.replace(' ', ''), 0.5)
        assets += x
        bodies += ''.join(put(f'{s} {k}', g) for s in 'lr')
    P = [p for p in b.parts.values() if not p.name.startswith(('chain', 'lift chain')) and not (p.name.startswith('arm ') and p.group == 'load')]
    wheel = lambda p: p.group.startswith('wheel')
    moving = lambda p: p.group in ('carriage', 'load')
    for n, ps in (('base', [p for p in P if not wheel(p) and not moving(p)]), ('carriage', [p for p in P if moving(p)]), *((g, [p for p in P if p.group == g]) for g in sorted({p.group for p in P if wheel(p)}))):
        x, g = BL.mesh_assets(ps, 'b' + n.replace(' ', ''), 0.6)
        assets += x
        bodies += put(n, g)
    return assets, bodies, sorted({p.group for p in P if wheel(p)})


def ik(p, way, q0):
    """Joints that put the hand at p, from the arm's own lift axis, pointing along way. The best of a few starts."""
    best = None
    for s in (q0, AM.REST, np.radians([0, -30, 80, 0, 40, 0]), np.radians([0, -70, 110, 0, 60, 0]), np.radians([0, 10, 60, 0, 20, 0])):
        q, e = AS.ik(p, way, s, 400)
        if e < 2e-3 and (best is None or np.abs(q - q0).max() < np.abs(best - q0).max()):
            best = q
            if s is q0:
                break
    assert best is not None, f'cannot reach {p} pointing {way}'
    return best


class Robot:
    def __init__(self):
        assets, bodies, self.wheels = skin()
        xml = (f'<mujoco><compiler angle="radian"/><size memory="256M"/><asset><texture type="skybox" builtin="flat" rgb1=".95 .95 .96" rgb2=".95 .95 .96" width="32" height="32"/><texture name="f" type="2d" builtin="checker" rgb1=".80 .77 .72" rgb2=".77 .74 .69" width="256" height="256"/><material name="f" texture="f" texrepeat="22 22"/>{assets}</asset>'
               f'<visual><global offwidth="{W}" offheight="{H}" fovy="38"/><quality shadowsize="4096"/><headlight ambient=".42 .42 .42" diffuse=".42 .42 .42" specular=".1 .1 .1"/><map znear="0.01"/></visual>'
               f'<worldbody><geom type="plane" size="8 8 .1" material="f" contype="0" conaffinity="0"/><light pos="-1 2 4" dir=".5 -.5 -1" diffuse=".35 .35 .35"/>{kitchen()}{bodies}</worldbody></mujoco>')
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.R = mujoco.Renderer(self.m, H, W)
        self.s = dict(x=0.0, y=0.0, a=0.0, h=0.9, l=AM.REST.copy(), r=AM.REST.copy(), gl=20.0, gr=20.0, drawer=0.0)
        self.turn = dict.fromkeys(self.wheels, 0.0)
        self.things = dict(can=np.array([1.02, -0.16, 0.055]), jar=np.array([FRONT + 0.24, -0.20, COUNTER + 0.065]), pot=np.array([FRONT + 0.24, 0.12, COUNTER + 0.006]))
        self.held, self.frames, self.text = {}, 0, ''
        self.cam = dict(look=np.array([0.5, 0, 0.75]), az=60.0, el=-14.0, dist=3.4)
        self.ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(OUT)], stdin=subprocess.PIPE)

    def body(self, n, R, p):
        i = self.m.body(n).mocapid[0]
        self.d.mocap_pos[i] = p
        mujoco.mju_mat2Quat(self.d.mocap_quat[i], np.asarray(R).ravel())

    def axis(self, s, at=None):
        """Where an arm's lift axis is."""
        c = at or self.s
        return np.array([c['x'], c['y'], 0]) + rotz(c['a']) @ np.array([X0, Y if s == 'l' else -Y, c['h'] + UP])

    def hand(self, s):
        """Where a hand's grip is and how it is turned."""
        R, p = AM.frames(self.s[s])['hand']
        A = rotz(self.s['a'])
        return self.axis(s) + A @ (p + R @ np.array([AD.HAND, 0, 0])) / 1000, A @ R

    def pose(self):
        c, A = self.s, rotz(self.s['a'])
        o = np.array([c['x'], c['y'], 0])
        self.body('base', A, o)
        self.body('carriage', A, o + [0, 0, c['h'] - 1.0])
        for w in self.wheels:
            sx, sy = BD.SIDES[w[-2:]]
            p = np.array([BD.axle_x(sx), sy * BD.TRACK, BD.ZW]) / 1000
            T = A @ AM.rot('y', self.turn[w])
            self.body(w, T, o + A @ p - T @ p)
        for s in 'lr':
            for k, (R, p) in AM.frames(c[s], c['g' + s]).items():
                self.body(f'{s} {k}', A @ R, self.axis(s) + A @ p / 1000)
        for n, f in self.held.items():
            self.things[n] = f()
        for n, p in self.things.items():
            self.body(n, np.eye(3), p)
        self.body('drawer', np.eye(3), (FRONT - c['drawer'], 0, 0))
        mujoco.mj_forward(self.m, self.d)

    def frame(self):
        self.pose()
        c = mujoco.MjvCamera()
        c.lookat[:], c.azimuth, c.elevation, c.distance = self.cam['look'], self.cam['az'], self.cam['el'], self.cam['dist']
        self.R.update_scene(self.d, c)
        im = Image.fromarray(self.R.render())
        d, f = ImageDraw.Draw(im), ImageFont.truetype(BL.FONT, 30)
        x0, y0, x1, y1 = d.textbbox((28, 24), self.text, font=f)
        d.rectangle((x0 - 12, y0 - 8, x1 + 12, y1 + 8), fill=(255, 255, 255))
        d.text((28, 24), self.text, font=f, fill=(30, 30, 30))
        self.ff.stdin.write(im.tobytes())
        self.frames += 1

    def play(self, path, T, cam=None):
        """Along a list of states, smoothly, in T seconds."""
        n, c0 = max(2, int(round(T * FPS))), {k: np.array(v, float) for k, v in self.cam.items()}
        P = [dict(self.s)] + [{**self.s, **p} for p in path]
        for i in range(1, n + 1):
            u = i / n
            u = u * u * (3 - 2 * u)
            j = min(int(u * (len(P) - 1)), len(P) - 2)
            f = u * (len(P) - 1) - j
            new = {k: (1 - f) * np.asarray(P[j][k], float) + f * np.asarray(P[j + 1][k], float) for k in self.s}
            v = rotz(-self.s['a']) @ np.array([new['x'] - self.s['x'], new['y'] - self.s['y'], 0])
            w = new['a'] - self.s['a']
            for k in self.wheels:
                sx, sy = BD.SIDES[k[-2:]]
                self.turn[k] += (v[0] - sx * sy * v[1] * 1.0 - sy * w * (BD.WX_F + BD.TRACK) / 1000) / (BD.ZW / 1000)
            self.s = new
            if cam:
                for k in cam:
                    self.cam[k] = (1 - u) * c0[k] + u * np.array(cam[k], float)
            self.frame()

    def time(self, path):
        """How long it takes at the speeds the parts have. The smooth start and stop peak at 1.5 times the middle speed."""
        P = [self.s] + [{**self.s, **p} for p in path]
        t = 0.0
        for a, b in zip(P, P[1:]):
            t += max(np.abs(np.asarray(b[k], float) - a[k]).max() / v for k, v in (('x', DRIVE), ('y', DRIVE), ('a', 0.8), ('h', LIFT), ('gl', 60.0), ('gr', 60.0), ('drawer', 0.2)))
        turns = [[np.abs(motors(b[s]) - motors(a[s])) / SPIN for a, b in zip(P, P[1:])] for s in 'lr']
        worst = max(x.max() for side in turns for x in side) * len(path)
        return 1.5 * max(t, worst, 0.2)

    def go(self, path, cam=None):
        path = path if isinstance(path, list) else [path]
        self.play(path, self.time(path), cam)

    def wait(self, T=0.3, cam=None):
        self.play([{}], T, cam)

    def to(self, hands, n=10, cam=None, line=True, **more):
        """Hands to places in the room, in straight lines. hands: side to (place, way it points)."""
        goal = {**self.s, **more}
        start = {s: self.hand(s)[0] for s in hands}
        q, path = {s: self.s[s] for s in hands}, []
        for i in range(1, n + 1):
            u = i / n
            st = {k: (1 - u) * np.asarray(self.s[k], float) + u * np.asarray(goal[k], float) for k in self.s if k not in 'lr'}
            for s, (p, way) in hands.items():
                at = (1 - u) * start[s] + u * np.asarray(p, float)
                x = self.hand(s)[1][:, 0]
                w = (1 - u) * x + u * np.asarray(way, float)
                q[s] = ik(rotz(-st['a']) @ (at - self.axis(s, st)), w / np.linalg.norm(w), q[s])
                st[s] = q[s]
            path.append(st)
        if not line:
            path = path[-1:]
        self.go(path, cam)

    def hold(self, n, side):
        p, R = self.hand(side)
        off = self.things[n] - p
        self.held[n] = lambda: self.hand(side)[0] + off

    def drop(self, n):
        self.held.pop(n)


def main():
    OUT.parent.mkdir(exist_ok=True)
    r = Robot()
    r.s.update(x=-0.55, y=0.40, a=0.0, h=0.75)
    say = lambda t: setattr(r, 'text', t)
    say('Drives in any direction. Real speed, nothing sped up')
    r.wait(0.4)
    stand = FRONT - NOSE - 0.55
    r.go(dict(x=stand - 0.15), cam=dict(look=(0.75, 0.1, 0.7)))
    r.go(dict(y=0.0), cam=dict(look=(0.95, 0, 0.7), az=64))
    say('Picks a can up off the floor')
    can = r.things['can']
    spot = np.array([can[0], can[1], 0])
    r.go(dict(x=spot[0] - X0 - 0.30, h=0.47), cam=dict(look=(0.85, -0.05, 0.6), az=72, dist=2.6))
    r.to(dict(r=(spot + [0, 0, 0.20], DOWN)), gr=37.0, line=False)
    r.to(dict(r=(spot + [0, 0, 0.075], DOWN)), 6)
    r.go(dict(gr=30.5))
    r.hold('can', 'r')
    r.to(dict(r=(spot + [0, 0, 0.30], DOWN)), 6)
    say('Opens the drawer and puts it in')
    r.go([dict(h=0.68, x=stand)], cam=dict(look=(1.2, 0, 0.8), az=74, dist=2.0, el=-20))
    r.to(dict(l=(KNOB - [0.07, 0, 0], FWD), r=(r.axis('r') + [0.30, 0, 0.05], DOWN)), gl=25.0, line=False)
    r.to(dict(l=(KNOB + [0.015, 0, 0], FWD)), 5)
    r.go(dict(gl=13.0))
    r.to(dict(l=(KNOB + [0.015 - 0.22, 0, 0], FWD)), 10, drawer=0.22)
    into = np.array([FRONT - 0.12, -0.14, 0.0])
    r.to(dict(r=(into + [0, 0, 0.92], DOWN)), 8, h=0.76)
    r.to(dict(r=(into + [0, 0, 0.755], DOWN)), 6)
    r.go(dict(gr=38.0))
    can_y = r.things['can'].copy()
    r.held['can'] = lambda: can_y + [0.22 - float(r.s['drawer']), 0, 0]
    r.to(dict(r=(into + [0, 0, 0.96], DOWN)), 6)
    r.to(dict(l=(KNOB + [0.015, 0, 0], FWD)), 10, drawer=0.0)
    r.go(dict(gl=28.0))
    r.to(dict(l=(KNOB - [0.09, 0, 0], FWD)), 4)
    say('Lifts a pot with both hands')
    near = FRONT - NOSE - 0.14
    r.go(dict(l=AM.REST, r=AM.REST, h=1.14), cam=dict(look=(1.45, 0, 1.1), az=72, dist=2.1, el=-16))
    pot = r.things['pot']
    r.go(dict(x=near, y=float(pot[1])))
    grab = {s: pot + [0, 0.14 * (1 if s == 'l' else -1), 0.085] for s in 'lr'}
    r.to({s: (grab[s] + [-0.06, 0, 0.05], TILT) for s in 'lr'}, gl=22.0, gr=22.0, line=False)
    r.to({s: (grab[s], TILT) for s in 'lr'}, 6)
    r.go(dict(gl=7.5, gr=7.5))
    r.held['pot'] = lambda: (r.hand('l')[0] + r.hand('r')[0]) / 2 - [0, 0, 0.085]
    r.to({s: (grab[s] + [0, 0, 0.16], TILT) for s in 'lr'}, 8)
    r.to({s: (grab[s] + [0.14, 0, 0.16], TILT) for s in 'lr'}, 8)
    r.to({s: (grab[s] + [0.14, 0, 0.0], TILT) for s in 'lr'}, 8)
    r.go(dict(gl=20.0, gr=20.0))
    r.drop('pot')
    r.to({s: (grab[s] + [0.03, 0, 0.10], TILT) for s in 'lr'}, 8)
    say('Puts a jar up on the middle shelf of the cabinet')
    jar = r.things['jar'].copy()
    r.go(dict(y=float(jar[1]) + Y, l=AM.REST), cam=dict(look=(1.5, -0.1, 1.15), az=74, dist=2.2, el=-12))
    r.to(dict(r=(jar + [-0.10, 0, 0.03], TILT)), gr=38.0, line=False)
    r.to(dict(r=(jar + [0, 0, 0.005], TILT)), 6)
    r.go(dict(gr=32.5))
    r.hold('jar', 'r')
    r.to(dict(r=(jar + [-0.06, 0, 0.14], TILT)), 8)
    up = np.array([FRONT + DEEP + 0.10, jar[1], SHELF + 0.065])
    r.go(dict(h=1.58), cam=dict(look=(1.55, -0.1, 1.5), az=72, dist=2.5, el=-10))
    r.to(dict(r=(up + [-0.20, 0, 0.03], FWD)), 10)
    r.to(dict(r=(up + [0, 0, 0.03], FWD)), 8)
    r.to(dict(r=(up + [0, 0, 0.005], FWD)), 4)
    r.go(dict(gr=38.5))
    r.drop('jar')
    r.to(dict(r=(up + [-0.22, 0, 0.02], FWD)), 8)
    say('Tala, $2,054 with its computer and cameras')
    r.go(dict(x=near - 1.3, y=0.0, h=1.0, l=AM.REST, r=AM.REST, gr=20.0), cam=dict(look=(0.2, -0.05, 0.85), az=62, el=-10, dist=3.3))
    r.go(dict(a=2.75), cam=dict(az=40))
    r.wait(4.0, cam=dict(az=12, el=-8, dist=3.0))
    r.ff.stdin.close()
    r.ff.wait()
    print(r.frames / FPS, 'seconds')


if __name__ == '__main__':
    main()
