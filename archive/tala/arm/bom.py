"""What to buy, where, and what it costs, with the quantities counted in the model. how is page (read on the store's page, Nov 30, 2026) or estimate."""
import json
import math
from collections import Counter
from pathlib import Path

import dims as D
from model import Arm

HERE = Path(__file__).parent
G, M = 'https://www.gobilda.com/', 'https://makerstore.cc/product/'
SHAFTS = G + 'stainless-steel-round-shafting'
M3, M4, M5 = M + 'screws-m3-bh-10pc/', M + 'bolt-m4-cap-1pc/', M + 'bolt-m5-cap-1pc/'
WASTE = 1.15  # plastic for supports, brims and one small failed print
# group, part, what it covers in the model, how many one buy gives (0 is one buy of the lot for both arms), price of one buy, store, link, how
ROWS = [
    ('Servos', 'STS3215 C018, 12 V, 10 pack, with M2 screws and leads', ['STS3215 C018', 'M2x6 tapping'], 10, 139.90, 'WowRobo', 'https://shop.wowrobo.com/products/feetech-sts3215-servo-12v-30kg-high-torque-servo-for-so-arm100', 'page'),
    ('Servos', 'Bus Servo Adapter (A), USB', ['adapter'], 1, 4.99, 'Waveshare', 'https://www.waveshare.com/bus-servo-adapter-a.htm', 'page'),
    ('Servos', '300 mm 3 wire extension leads', ['lead'], 1, 1.00, '', '', 'estimate'),
    ('Turning', '608 bearings, 2', ['608ZZ'], 2, 3.99, 'goBILDA', G + '1600-series-non-flanged-ball-bearing-8mm-id-x-22mm-od-7mm-thickness-2-pack/', 'page'),
    ('Turning', '688 bearing', ['688ZZ'], 1, 1.05, 'Maker Store', M + 'us-bear-688z/', 'page'),
    ('Turning', '625 bearing', ['625-2RS'], 1, 2.00, 'Maker Store', M + 'ball-bearing-625-2rs/', 'page'),
    ('Turning', '6805 bearing', ['6805-2RS'], 1, 3.00, '', '', 'estimate'),
    ('Turning', 'KFL001 flange bearing, 12 mm, sold as KFL12', ['KFL12'], 1, 2.00, 'Maker Store', M + 'us-bear-kfl12/', 'page'),
    ('Turning', 'LM8UU slide', ['LM8UU'], 1, 2.20, 'Maker Store', M + 'us-bear-lm8uu/', 'page'),
    ('Turning', '12 mm stainless shaft, 150 mm', ['12 mm rod'], 1, 5.29, 'goBILDA', SHAFTS, 'page'),
    ('Turning', '8 mm stainless shaft, 300 mm, cut in three', ['8 mm rod'], 3, 6.49, 'goBILDA', SHAFTS, 'page'),
    ('Turning', '8 mm stainless shaft, 150 mm, for the fingers', ['8 mm rod, 150'], 1, 4.29, 'goBILDA', SHAFTS, 'page'),
    ('Turning', 'shims 8 mm inside, 1 mm thick', ['shim'], 1, 0.35, 'Maker Store', M + 'washer-12x8x1mm/', 'page'),
    ('Body', 'PETG, 1 kg', ['PETG'], 1, 16.99, 'Anycubic', 'https://store.anycubic.com/products/petg-filament-mix-match-deal', 'page'),
    ('Body', '1 in square aluminum tube, 1/16 in wall, 3 ft', ['1 in tube'], 2, 12.00, 'Hardware store', '', 'estimate'),
    ('Body', 'M8 threaded rod, 1 m', ['M8 threaded rod'], 2, 4.00, 'Hardware store', '', 'estimate'),
    ('Body', 'rubber sheet for the finger pads', ['rubber pad'], 0, 4.00, '', '', 'estimate'),
    ('Body', 'grease, zip ties', [], 0, 6.00, '', '', 'estimate'),
    ('Screws', 'M3x6 button, 10', ['M3x6'], 10, 1.00, 'Maker Store', M3, 'page'),
    ('Screws', 'M3x8 button, 10', ['M3x8'], 10, 1.20, 'Maker Store', M3, 'page'),
    ('Screws', 'M3x10 button, 10', ['M3x10'], 10, 1.50, 'Maker Store', M3, 'page'),
    ('Screws', 'M3x20 button, 10', ['M3x20'], 10, 2.20, 'Maker Store', M3, 'page'),
    ('Screws', 'M4x16 cap', ['M4x16'], 1, 0.20, 'Maker Store', M4, 'page'),
    ('Screws', 'M4x20 cap', ['M4x20'], 1, 0.20, 'Maker Store', M4, 'page'),
    ('Screws', 'M4x25 cap', ['M4x25'], 1, 0.25, 'Maker Store', M4, 'page'),
    ('Screws', 'M5x16 cap', ['M5x16'], 1, 0.15, 'Maker Store', M5, 'page'),
    ('Screws', 'M5x20 cap', ['M5x20'], 1, 0.20, 'Maker Store', M5, 'page'),
    ('Screws', 'M5x25 cap', ['M5x25'], 1, 0.25, 'Maker Store', M5, 'page'),
    ('Screws', 'M5x35 cap', ['M5x35'], 1, 0.33, 'Maker Store', M5, 'page'),
    ('Screws', 'M5x45 cap', ['M5x45'], 1, 0.35, 'Maker Store', M5, 'page'),
    ('Screws', 'M5 set screws, 8 and 12 mm', ['M5x8 set', 'M5x12 set'], 1, 0.15, 'Maker Store', M + 'screws-m5-set-p-1pc/', 'page'),
    ('Screws', 'M5 nuts, 10, set screw nuts included', ['M5 nut', 'M5x8 set', 'M5x12 set'], 10, 1.25, 'Maker Store', M + 'm5-nut-pack-of-10/', 'page'),
    ('Screws', 'M8x16 and M8x25 button, M8 nuts, M4 nuts, M5 washers', ['M8x16', 'M8x25', 'M8 nut', 'M4 nut', 'M5 washer'], 0, 9.00, 'Hardware store', '', 'estimate'),
    ('Power', '48 V to 12 V, 40 A, one for both arms', ['converter'], 2, 38.00, 'DayGreen', 'https://www.daygreen.com/products/36v-48v-to-12v-40a-480w-dc-dc-step-down-converter-voltage-regulator', 'page'),
    ('Power', '16 AWG wire, two 15 A fuses and holders, one 1000 uF capacitor an arm', [], 0, 12.00, '', '', 'estimate'),
    ('Shipping', 'all the stores that charge it', [], 0, 55.00, '', '', 'estimate'),
]
EXTRA = {'adapter': 1, 'lead': 6, 'shim': 8, 'converter': 1}  # for one arm, not drawn


def counts(a=None):
    """How many of each bought thing one arm uses, and the printed weight in kg as PETG."""
    a = a or Arm()
    c = Counter(p.sku for p in a.parts.values() if p.kind != 'print')
    c.update(EXTRA)
    c['PETG'] = sum(p.kg for p in a.parts.values() if p.kind == 'print') * WASTE
    return c


def rows(arms, c=None):
    """Every row with how many to buy for this many arms. The lots that serve both cost the same for one."""
    c = c or counts()
    left = set(c) - {s for r in ROWS for s in r[2]}
    assert not left, f'in the model and not on the list: {left}'
    out = []
    for g, p, skus, pack, e, s, u, h in ROWS:
        assert all(c[k] for k in skus), f'on the list and not in the model: {p}'
        n = arms * sum(c[k] for k in skus if not k.startswith('M2'))
        out.append((g, p, math.ceil(n / pack - 1e-9) if pack else 1, n, e, s, u, h))
    return out


def total(R, how=None):
    return round(sum(q * e for _, _, q, _, e, _, _, h in R if how in (None, h)), 2)


def table(c):
    one, two = rows(1, c), rows(2, c)
    out = ['| | Part | Uses, one arm | Buy for one | Cost | Buy for two | Cost | Price read |', '|---|---|---:|---:|---:|---:|---:|---|']
    last = ''
    for a, b in zip(one, two):
        g, p, q, n, e, s, u, h = a
        where = f'[{s}]({u})' if u else s
        uses = f'{n:.2f} kg' if p.startswith('PETG') else f'{n:g}' if n else ''
        out.append(f'| {"**" + g + "**" if g != last else ""} | {p} | {uses} | {q} | ${q * e:,.2f} | {b[2]} | ${b[2] * e:,.2f} | {h}{", " + where if where else ""} |')
        last = g
    out.append(f'| | **Total** | | | **${total(one):,.2f}** | | **${total(two):,.2f}** | |')
    return '\n'.join(out)


def main():
    c = counts()
    print(table(c))
    two = rows(2, c)
    res = {}
    for n in (1, 2):
        R = rows(n, c)
        g = {}
        for r in R:
            g[r[0]] = round(g.get(r[0], 0) + r[2] * r[4], 2)
        res[f'{n} arm{"s" if n > 1 else ""}'] = dict(total=total(R), read=total(R, 'page'), estimated=total(R, 'estimate'), by_group=g)
        print(f'{n} arm{"s" if n > 1 else ""}: ${total(R):,.2f}, of it ${total(R, "page"):,.2f} read on the stores\' pages and ${total(R, "estimate"):,.2f} ({100 * total(R, "estimate") / total(R):.0f}%) estimated,', g)
    t = total(two)
    kit = 2526.94  # two Seeed reBot B601-RS kits before tax, from the task
    res['share_of_two_rebot_kits'] = round(t / kit, 3)
    res['pair_without_power'] = round(t - sum(r[2] * r[4] for r in two if r[0] == 'Power'), 2)
    servos = rows(2, c)[0]
    res['pair_with_seeed_servos'] = round(t - servos[2] * servos[4] + 20 * 22.00, 2)
    print(f'the pair is {100 * t / kit:.0f}% of two Seeed reBot B601-RS kits (${kit:,.2f}). Without the power parts ${res["pair_without_power"]:,.2f}. With the servos from Seeed at $22.00 each (page, https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html) ${res["pair_with_seeed_servos"]:,.2f}')
    ok = t < kit / 2
    print(f'  {"ok  " if ok else "FAIL"} the pair costs less than half of two kits, ${kit / 2:,.2f}')
    (HERE / 'results').mkdir(exist_ok=True)
    (HERE / 'results' / 'bom.json').write_text(json.dumps(res, indent=1))
    return not ok


if __name__ == '__main__':
    raise SystemExit(main())
