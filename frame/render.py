"""Stills and videos of each robot doing the 16 jobs, into media/sim."""
import subprocess
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import kitchen as k
import motion
import scene
from arms import ARMS

OUT = Path(__file__).parent.parent / 'media' / 'sim'
W, H, FPS = 1280, 720, 30
V_JOINT, V_BASE, V_LIFT, HOLD = 1.5, 0.4, 0.25, 0.7  # rad/s, m/s, m/s, s. assumed, the same for every robot
FONT = '/System/Library/Fonts/Supplemental/Arial Bold.ttf'
MN = dict(k.mounts())
LIFT = (0.35, 1.45, 0.05)


def stock_parts():
    b = scene.box
    g = [b(0.19 - 0.39, 0.19, -0.20, 0.20, 0.06, 0.24, '.85 .85 .86 1'), b(-0.06, -0.02, -0.03, 0.03, 0.24, 1.02, scene.STEEL)]
    g += [scene.cyl(x, y, 0.0, 0.10, 0.05, scene.DARK) for x, y in ((0.12, 0), (-0.14, 0.15), (-0.14, -0.15))]
    return ''.join(g)


STOCK_CAR = scene.box(-0.02, 0.0, -0.20, 0.20, -0.06, 0.02, '.85 .85 .86 1')
ROBOTS = {
    'unitree-arms': dict(title='Our body, two Unitree R1-7a arms', spec=ARMS['Unitree R1-7a'], mesh='r17a', mount='7', body=LIFT, w=0.18,
                         static=scene.body_parts(1.62), car=scene.CARRIAGE, color='.82 .83 .85 1'),
    'maker-arms': dict(title='Our body, two Maker Arms', spec=ARMS['Maker Arm'], mesh='maker', mount=None, body=LIFT, w=0.18,
                       static=scene.body_parts(1.62), car=scene.CARRIAGE, color='.93 .55 .15 1'),
    'alohamini2-arms': dict(title='Our body, two AlohaMini2 arms', spec=dict(ARMS['AM-ARM200 (AlohaMini2)'], urdf='am_arm200pro', sprung=(1,)), mesh='am_arm200', mount=None,
                            body=LIFT, w=0.18, static=scene.body_parts(1.62), car=scene.CARRIAGE, color='.25 .45 .75 1'),
    'one-maker-arm': dict(title='Our body, one Maker Arm', spec=ARMS['Maker Arm'], mesh='maker', mount=None, body=LIFT, w=0.18,
                          static=scene.body_parts(1.62), car=scene.CARRIAGE, color='.93 .55 .15 1', arms=1),
    'unitree-arms-and-hands': dict(title='Our body, two Unitree arms, five-finger hands', spec=ARMS['Unitree R1-7a, five-finger hand'], mesh='r17a', mount=None,
                                   body=LIFT, w=0.18, static=scene.body_parts(1.62), car=scene.CARRIAGE, color='.82 .83 .85 1'),
    'stock-alohamini2': dict(title='Stock AlohaMini2 (Pro arm model)', spec=dict(ARMS['AM-ARM200 (AlohaMini2)'], urdf='am_arm200pro'), mesh='am_arm200', mount=None,
                             body=(0.274, 0.874, 0.19), w=0.187, static=stock_parts(), car=STOCK_CAR, color='.25 .45 .75 1'),
}


def robot(name):
    r = ROBOTS[name]
    mount = r['mount'] or next(iter(k.run(r['spec'], np.random.default_rng(1), {'b': r['body']}, None, r['w']).values()))[1]
    return r, MN[mount]


def label(img, lines):
    d = ImageDraw.Draw(img)
    for text, size, (x, y), color in lines:
        f = ImageFont.truetype(FONT, size)
        x0, y0, x1, y1 = d.textbbox((x, y), text, font=f)
        d.rectangle((x0 - 10, y0 - 7, x1 + 10, y1 + 7), fill=(255, 255, 255))
        d.text((x, y), text, font=f, fill=color)
    return img


def shift(job):
    return -0.65 if 'dishwasher' in job else 0.0  # the dishwasher door lies open in front of the counter


def timed(path):
    """The way in as joints, base and lift sampled at the frame rate."""
    out = [path[0]]
    for a, b in zip(path, path[1:]):
        t = max(np.abs(b[:-2] - a[:-2]).max() / V_JOINT, abs(b[-2] - a[-2]) / motion.XS / V_BASE, abs(b[-1] - a[-1]) / motion.XS / V_LIFT)
        n = max(1, int(t * FPS))
        out += [a + (b - a) * (3 * s * s - 2 * s ** 3) for s in np.arange(1, n + 1) / n]
    return out


def make(name):
    r, M = robot(name)
    carry, jobs = motion.plan(r['spec'], M, r['body'], r['w'], arms=r.get('arms', 2))
    bot = scene.Robot('bot', scene.visuals(r['spec']['urdf'], r['spec']['root'], r['mesh']), M, r['w'], r['static'], r['car'], r['color'], r.get('arms', 2))
    m = scene.build([bot])
    d = mujoco.MjData(m)
    R = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    (OUT / name).mkdir(parents=True, exist_ok=True)
    done = sum(not j['short'] and j['path'] is not None for j in jobs)
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-',
                           '-c:v', 'libx264', '-crf', '21', '-preset', 'medium', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(OUT / f'{name}.mp4')], stdin=subprocess.PIPE)

    def look(y, x=-0.25, z=0.92, az=52, el=-11, dist=3.1):
        cam.lookat[:], cam.azimuth, cam.elevation, cam.distance = [x, y, z], az, el, dist

    def shot(x, y, h, ql, qr, grip, text, color):
        bot.pose(m, d, x, y, h, ql, qr, grip)
        mujoco.mj_forward(m, d)
        R.update_scene(d, cam)
        img = Image.fromarray(R.render())
        return label(img, [(r['title'], 24, (24, 20), (40, 40, 40)), (text, 34, (24, 62), color)])

    tiles, pos = [], None
    for n, j in enumerate(jobs):
        ok = not j['short'] and j['path'] is not None
        text, color = f'{n + 1}. {j["job"]}: {j["how"]}', (20, 120, 60) if ok else (190, 40, 30)
        y, dx = scene.Y[j['job']] + (0.075 - j['ty'] if not j['both'] else 0), shift(j['job'])
        frames = timed(j['path']) if j['path'] is not None else [np.concatenate([carry, [motion.XS * (j['sx'] - 0.6), motion.XS * j['h']]])]
        xs, hs = frames[0][-2] / motion.XS + dx, frames[0][-1] / motion.XS
        if pos is not None:
            t = max(abs(y - pos[1]) / V_BASE, abs(xs - pos[0]) / V_BASE, abs(hs - pos[2]) / V_LIFT, 0.2)
            for s in np.arange(1, int(t * FPS) + 1) / int(t * FPS):
                s = 3 * s * s - 2 * s ** 3
                p = np.array(pos) + (np.array([xs, y, hs]) - pos) * s
                look(p[1])
                ff.stdin.write(shot(*p, carry, carry, 0.8, text.split(':')[0], (40, 40, 40)).tobytes())
        look(y)
        for s in frames:
            ff.stdin.write(shot(s[-2] / motion.XS + dx, y, s[-1] / motion.XS, s[:-2], s[:-2] if j['both'] else carry, 0.8, text.split(':')[0], (40, 40, 40)).tobytes())
        e = frames[-1]
        for g in np.linspace(0.8, 0.45, int(HOLD * FPS)):
            img = shot(e[-2] / motion.XS + dx, y, e[-1] / motion.XS, e[:-2], e[:-2] if j['both'] else carry, g, text, color)
            ff.stdin.write(img.tobytes())
        img.save(OUT / name / f'{n + 1:02d}-{j["job"].replace(", ", "-").replace(" ", "-")}.jpg', quality=90)
        tiles.append(img.resize((W // 2, H // 2)))
        for s in frames[::-1]:
            ff.stdin.write(shot(s[-2] / motion.XS + dx, y, s[-1] / motion.XS, s[:-2], s[:-2] if j['both'] else carry, 0.45, text, color).tobytes())
        pos = [xs, y, hs]
    ff.stdin.close()
    ff.wait()
    sheet = Image.new('RGB', (W * 2, H * 2))
    for i, t in enumerate(tiles):
        sheet.paste(t, ((i % 4) * W // 2, (i // 4) * H // 2))
    sheet.save(OUT / f'{name}-all-16-jobs.jpg', quality=88)
    return name, done


if __name__ == '__main__':
    with ProcessPoolExecutor(5) as pool:
        for name, done in pool.map(make, ROBOTS):
            print(f'{ROBOTS[name]["title"]}: gets its hands there in {done} of {len(k.TASKS)} jobs', flush=True)
