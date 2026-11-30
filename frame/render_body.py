"""The tipping video and the side by side height picture, into media/sim."""
import subprocess

import mujoco
import numpy as np
from PIL import Image

import balance
import motion
import render
import scene
from chain import Chain

W, H, FPS = 640, 720, 30
FLOOR = '<geom type="plane" size="8 8 .1" rgba=".80 .78 .75 1" contype="0" conaffinity="0"/>'
# the case, its row in balance.py, robot, where the hands reach (forward, sideways), push in N, words
CASES = [
    ('stock-alohamini2', 0, (0.1, 0.45), 0, 'Stock AlohaMini2\nboth arms out to one side, 1 kg each'),
    ('unitree-arms', 4, (0.45, 0.0), 40, 'Our body, no plates\n40 N push from behind, arms out'),
    ('unitree-arms', 5, (0.45, 0.0), 40, 'Our body, 20 kg of plates\n40 N push from behind, arms out'),
]


def reach(r, M, out, side):
    """An arm pose with the hand where the tipping test puts it, shoulder height, clear of the body."""
    c = Chain(r['spec']['urdf'], r['spec']['root'], r['spec']['tip'], r['spec']['offset'], r['spec'].get('limits'))
    q = c.sample(300_000, np.random.default_rng(3))
    P, tip, _, _ = motion.arm_at(c, M, q)
    ok = ~motion.k.folds(P, tip) & ~motion.touches(P, tip, np.zeros(len(q)), np.full(len(q), 1.0), r['w'], r['body'][2], [])
    if not side:
        ok &= (P[..., 1] + r['w']).min(1) > 0.05
    target = np.array([out, 0.10 - r['w'] if not side else side - r['w'], 0.0])
    i = np.flatnonzero(ok)
    return q[i[np.argmin(np.linalg.norm(tip[i] - target, axis=1))]]


def label(img, text):
    return render.label(img, [(line, 24, (16, 16 + 40 * n), (40, 40, 40)) for n, line in enumerate(text.split('\n'))])


def fall(robot_name, row, hand, push, text):
    r, M = render.robot(robot_name)
    name, wheels, body, ballast, tower, h, ahead, rear, *arm = balance.DESIGNS[row]
    h = min(h, r['body'][1])
    m = mujoco.MjModel.from_xml_string(balance.build(wheels, body, ballast, tower, h, ahead, rear, (arm or [balance.ARM])[0], *hand))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    b = m.body('r').id
    ql = reach(r, M, *hand)
    qr = ql
    if hand[1]:  # both arms to the left, the right arm crosses in front
        qr = reach(dict(r, w=r['w']), M, 0.30, 0.05)
    static = r['static'] if robot_name != 'unitree-arms' else scene.body_parts(1.62, plates=ballast > 1)
    bot = scene.Robot('bot', scene.visuals(r['spec']['urdf'], r['spec']['root'], r['mesh']), M, r['w'], static, r['car'], r['color'])
    arrow = '<body name="arrow" mocap="true"><geom type="capsule" fromto="-.45 0 0 -.12 0 0" size=".018" rgba=".85 .15 .1 1" contype="0" conaffinity="0"/><geom type="sphere" pos="-.10 0 0" size=".035" rgba=".85 .15 .1 1" contype="0" conaffinity="0"/></body>' if push else ''
    v = scene.build([bot], FLOOR, arrow)
    vd = mujoco.MjData(v)
    R = mujoco.Renderer(v, H, W)
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.azimuth, cam.elevation, cam.distance = [0.35 if push else 0.0, 0, 0.90], 60 if not hand[1] else 25, -9, 4.3
    frames, stuck = [], False
    for n in range(int(4.0 * FPS)):
        t = n / FPS
        for _ in range(round(1 / FPS / m.opt.timestep)):
            f = push * np.clip((t - 0.8) / 0.8, 0, 1)
            d.xfrc_applied[b, :3] = [f, 0, 0]
            d.xfrc_applied[b, 3:] = np.cross([0, 0, h - d.xipos[b][2]], [f, 0, 0])
            tilt = np.degrees(np.arccos(np.clip(d.xmat[b].reshape(3, 3)[2, 2], -1, 1)))
            stuck |= tilt > 78
            if not stuck:
                mujoco.mj_step(m, d)
        L, p = d.xmat[b].reshape(3, 3).copy(), d.xpos[b].copy()
        bot.pose(v, vd, ahead, 0, h, ql, qr, 0.4, (L, p))
        if push:
            vd.mocap_pos[v.body('arrow').mocapid[0]] = L @ np.array([ahead - 0.15, 0, h]) + p
        mujoco.mj_forward(v, vd)
        R.update_scene(vd, cam)
        frames.append(label(Image.fromarray(R.render()), text))
    return frames


def tipping():
    cols = [fall(*c) for c in CASES]
    out = render.OUT / 'tipping.mp4'
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W * 3}x{H}', '-r', str(FPS), '-i', '-',
                           '-c:v', 'libx264', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(out)], stdin=subprocess.PIPE)
    for fs in zip(*cols):
        img = Image.new('RGB', (W * 3, H))
        for i, f in enumerate(fs):
            img.paste(f, (i * W, 0))
        ff.stdin.write(img.tobytes())
    ff.stdin.close()
    ff.wait()
    img.save(render.OUT / 'tipping-end.jpg', quality=90)


def person(x, y, height):
    s = height / 1.75
    c = '.62 .66 .72 1'

    def cap(z0, z1, dy, r):
        return f'<geom type="capsule" contype="0" conaffinity="0" fromto="{x} {y + dy * s} {z0 * s} {x} {y + dy * s} {z1 * s}" size="{r * s}" rgba="{c}"/>'
    return ''.join([cap(0.08, 0.85, 0.09, 0.07), cap(0.08, 0.85, -0.09, 0.07), cap(0.95, 1.32, 0.06, 0.12), cap(0.95, 1.32, -0.06, 0.12), cap(0.75, 1.38, 0.24, 0.05),
                    cap(0.75, 1.38, -0.24, 0.05), f'<geom type="sphere" contype="0" conaffinity="0" pos="{x} {y} {1.635 * s}" size="{0.115 * s}" rgba="{c}"/>'])


def side_by_side():
    """Same scale, lifts all the way up, next to a 1.75 m person and a 36 in counter."""
    spots, bots = [('stock-alohamini2', 0.0), ('unitree-arms', 1.1), ('maker-arms', 2.2)], []
    for name, y in spots:
        r, M = render.robot(name)
        c = Chain(r['spec']['urdf'], r['spec']['root'], r['spec']['tip'], r['spec']['offset'], r['spec'].get('limits'))
        q = motion.tucked(c, M, r['w'], r['body'], np.random.default_rng(1))
        bots.append((scene.Robot(name.replace('-', ''), scene.visuals(r['spec']['urdf'], r['spec']['root'], r['mesh']), M, r['w'], r['static'], r['car'], r['color']), y, r, q))
    extra = person(0.0, -1.0, 1.75) + scene.box(-0.3, 0.335, 3.0, 4.0, 0, 0.874, scene.WHITE) + scene.box(-0.3, 0.335, 3.0, 4.0, 0.874, 0.914, scene.TOP)
    extra += scene.box(0.03, 0.335, 3.0, 4.0, 1.372, 2.2, scene.WOOD)
    m = scene.build([b[0] for b in bots], FLOOR, extra)
    d = mujoco.MjData(m)
    R = mujoco.Renderer(m, 900, 1600)
    for bot, y, r, q in bots:
        bot.pose(m, d, 0, y, r['body'][1], q, q, 0.4)
    mujoco.mj_forward(m, d)
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.azimuth, cam.elevation, cam.distance = [0, 1.45, 0.95], 150, -7, 5.6
    R.update_scene(d, cam)
    render.label(Image.fromarray(R.render()), [('1.75 m person, stock AlohaMini2, our body with Unitree arms, our body with Maker Arms, kitchen counter. All to scale, lifts all the way up', 22, (24, 20), (40, 40, 40))]
                 ).save(render.OUT / 'side-by-side.jpg', quality=92)


TIERS = [
    ('alohamini2-arms', 'Tier 1', '$1,750', ['2 AlohaMini2 arms', '11 of 16 jobs', 'lifts almost nothing']),
    ('maker-arms', 'Tier 2', '$6,300', ['2 Maker Arms', '15 of 16 jobs, both hands', 'weight to be measured']),
    ('unitree-arms-and-hands', 'Tier 3', '$6,700', ['2 Unitree arms, 5-finger hands', '15 of 16 jobs, both hands', 'weight to be measured']),
]


def tiers():
    """Each full robot at the counter, with its price and what it did in the kitchen."""
    w, hh, foot = 520, 760, 250
    sheet = Image.new('RGB', (w * len(TIERS), hh + foot), 'white')
    d2 = render.ImageDraw.Draw(sheet)
    job = next(t for t in render.k.TASKS if t[0] == 'counter, middle')
    for n, (name, tier, price, words) in enumerate(TIERS):
        r, M = render.robot(name)
        arms = r.get('arms', 2)
        c = Chain(r['spec']['urdf'], r['spec']['root'], r['spec']['tip'], r['spec']['offset'], r['spec'].get('limits'))
        q = c.sample(400_000, np.random.default_rng(5))
        motion.thick = r['spec'].get('thick', motion.k.R_TIP)
        P, tip, dr, _ = motion.arm_at(c, M, q)
        sx, h = job[1] - tip[:, 0], job[2] - tip[:, 2]
        lo, hi, back = r['body']
        ok = (dr @ motion.k.DOWN > 0.85) & (sx < -back - 0.02) & (sx > -0.6) & (h > lo) & (h < hi) & (np.abs(tip[:, 1] + r['w'] - 0.12) < 0.04) & ((P[..., 1] + r['w']).min(1) > 0.04)
        i = np.flatnonzero(ok)
        i = i[~motion.touches(P[i], tip[i], sx[i], h[i], r['w'], back, job[4]) & ~motion.k.folds(P[i], tip[i])]
        j = i[np.argmin(np.abs(h[i] - 1.15))]
        bot = scene.Robot('bot', scene.visuals(r['spec']['urdf'], r['spec']['root'], r['mesh']), M, r['w'], r['static'], r['car'], r['color'], arms)
        m = scene.build([bot])
        d = mujoco.MjData(m)
        R = mujoco.Renderer(m, hh, w)
        bot.pose(m, d, sx[j], scene.Y['counter, middle'], h[j], q[j], q[j], 0.6)
        mujoco.mj_forward(m, d)
        cam = mujoco.MjvCamera()
        cam.lookat[:], cam.azimuth, cam.elevation, cam.distance = [-0.1, scene.Y['counter, middle'], 0.92], 48, -10, 2.9
        R.update_scene(d, cam)
        sheet.paste(Image.fromarray(R.render()), (n * w, 0))
        font = lambda size: render.ImageFont.truetype(render.FONT, size)
        d2.text((n * w + 20, hh + 14), tier, font=font(26), fill=(90, 90, 90))
        d2.text((n * w + 20, hh + 46), price, font=font(54), fill=(20, 20, 20))
        for k2, line in enumerate(words):
            d2.text((n * w + 20, hh + 116 + 38 * k2), line, font=font(26), fill=(50, 50, 50))
    sheet.save(render.OUT / 'tiers.jpg', quality=92)


if __name__ == '__main__':
    tipping()
    side_by_side()
    tiers()
