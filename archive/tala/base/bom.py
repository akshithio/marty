"""What to buy, where, and what it costs, with the quantities counted in the model. how is page (read on the store's page), listing (read in a search listing of it) or estimate."""
import json
import math
from collections import Counter
from pathlib import Path

import dims as D
from model import Base

HERE = Path(__file__).parent
G = 'https://www.gobilda.com/'
DG = 'https://www.daygreen.com/products/'
V = 'https://www.vevor.com/'
ROWS = [  # group, part, what it covers in the model, how many of those one buy gives (0 for one buy of the lot), each, store, link, how
    ('Drive', '96 mm mecanum wheels, set of 4', ['3606-0000-0096'], 4, 169.99, 'goBILDA', G + '96mm-mecanum-wheel-set-70a-durometer-bearing-supported-rollers/', 'page'),
    ('Drive', 'wheel motor 5204-8002-0027, 223 rpm', ['5204-8002-0027'], 1, 56.99, 'goBILDA', G + '5204-series-yellow-jacket-planetary-gear-motor-26-9-1-ratio-80mm-length-8mm-rex-shaft-223-rpm-3-3-5v-encoder/', 'page'),
    ('Drive', 'hub 1310-0016-4008', ['1310-0016-4008'], 1, 7.99, 'goBILDA', G + '1310-series-hyper-hub-8mm-rex-bore/', 'page'),
    ('Drive', '608 bearings 1600-0722-0008, pack of 2', ['1600-0722-0008'], 2, 3.99, 'goBILDA', G + '1600-series-non-flanged-ball-bearing-8mm-id-x-22mm-od-7mm-thickness-2-pack/', 'page'),
    ('Drive', 'spacers 8 mm bore, 12 mm long, pack of 4', ['spacer 8 x 20'], 4, 4.99, 'goBILDA', G + '8mm-id-x-10mm-od-spacers', 'page'),
    ('Drive', 'spacers 8 mm bore, 8 mm long, pack of 4', ['spacer 8 x 20'], 4, 3.99, 'goBILDA', G + '8mm-id-x-10mm-od-spacers', 'page'),
    ('Drive', 'bricks, 8 x 4 x 2 1/4 in, with 2 cam straps, foam and rubber feet', ['brick', 'strap', 'foam', 'rubber foot'], 0, 20.00, 'Hardware store', '', 'estimate'),
    ('Lift', '15 mm rails, 2 x 1500 mm with 4 blocks', ['HGR15', 'HGH15CA'], 6, 107.90, 'VEVOR', V + 'linear-guide-rail-c_10531/15-1500mm-2-x-linear-guideway-rail-4-x-square-type-bearing-block-hgh-15ca-p_010407324347', 'page'),
    ('Lift', 'lift motor 5304-8002-0139', ['5304-8002-0139'], 1, 61.99, 'goBILDA', G + '5304-series-saturn-planetary-gear-motor-139-1-ratio-80mm-length-8mm-rex-shaft-130-rpm-3-3-5v-encoder/', 'page'),
    ('Lift', '14 tooth clamping sprocket 3302-4008-0014', ['3302-4008-0014'], 1, 12.99, 'goBILDA', G + '8mm-pitch-steel-clamping-sprocket-8mm-rex-bore-14-tooth/', 'page'),
    ('Lift', '8 mm steel chain 3308-0008-1000, 1 m', ['3308-0008-1000'], 1000, 11.99, 'goBILDA', G + '8mm-pitch-chain/', 'page'),
    ('Lift', 'connecting links for it, pack of 6', [], 0, 2.99, 'goBILDA', G + '8mm-pitch-chain/', 'page'),
    ('Lift', '1 in corner braces, pack of 4', ['corner brace'], 4, 2.74, 'Walmart', 'https://www.walmart.com/ip/1664609201', 'listing'),
    ('Lift', '1 mm shims for 8 mm, pack of 12', [], 0, 2.69, 'goBILDA', G + '2807-series-stainless-steel-shim-8mm-id-x-11mm-od-1mm-thickness-12-pack/', 'page'),
    ('Lift', '1 lb lead fishing weight', ['weight 1 lb'], 1, 5.00, '', '', 'estimate'),
    ('Lift', 'cable chain 10 x 20, 1 m', ['cable chain'], 0, 12.95, 'Maker Store', 'https://makerstore.cc/product/us-hard-dragchain-1020-v2/', 'page'),
    ('Body', '1/2 in plywood, one 4 x 8 ft sheet', ['plywood'], 0, 45.00, 'Hardware store', '', 'estimate'),
    ('Body', 'wood screws, #6 x 1 1/4, 1 3/4 and 2 in', ['wood screw 32', 'wood screw 44', 'wood screw 50'], 0, 18.00, 'Hardware store', '', 'estimate'),
    ('Body', 'wood glue, thick epoxy, construction adhesive, varnish', [], 0, 30.00, 'Hardware store', '', 'estimate'),
    ('Body', 'M4x30 screws, pack of 25', ['M4x30'], 25, 4.29, 'goBILDA', G + 'm4-x-0-7mm-zinc-plated-socket-head-screw-30mm-length-25-pack/', 'page'),
    ('Body', 'M4x12 screws, pack of 25', ['M4x12'], 25, 3.59, 'goBILDA', G + 'm4-x-0-7mm-zinc-plated-socket-head-screw-12mm-length/', 'page'),
    ('Body', 'M4 washers 11 mm, pack of 25', ['washer M4 11 mm'], 25, 2.29, 'goBILDA', G + 'washers/', 'page'),
    ('Body', 'M4 washers 8 mm, pack of 25', ['washer M4 8 mm'], 25, 1.99, 'goBILDA', G + 'washers/', 'estimate'),
    ('Body', 'M5x35 screws, pack of 10', ['M5x35'], 10, 2.40, 'Maker Store', 'https://makerstore.cc/product/m5-cap-head-bolts/', 'page'),
    ('Body', 'tee nuts, M4 and M5', ['tee nut M4', 'tee nut M5'], 0, 12.00, 'Hardware store', '', 'estimate'),
    ('Power', '48 V 10 Ah battery with charger', ['battery'], 1, 135.90, 'VEVOR', V + 'batteries-c_14008/vevor-48v-electric-scooter-battery-10ah-ebike-lithium-battery-pack-with-30a-bms-p_010673806534', 'page'),
    ('Power', 'BTS7960 motor boards', [f'motor driver {k}' for k in range(6)], 1, 10.00, '', '', 'estimate'),
    ('Power', '6.8 ohm 50 W resistor', ['brake resistor'], 1, 8.00, '', '', 'estimate'),
    ('Power', '48 V to 12 V, 40 A', ['12 V converter'], 1, 38.00, 'DayGreen', DG + '36v-48v-to-12v-40a-480w-dc-dc-step-down-converter-voltage-regulator', 'page'),
    ('Power', '48 V to 5 V, 10 A', ['5 V converter'], 1, 14.00, 'DayGreen', DG + '48v-to-5v-10a-50w-dc-dc-step-down-converter-voltage-regulator', 'page'),
    ('Power', 'stop switch, 48 V 125 A', ['1115-510008-00'], 1, 24.15, 'Friday Parts', 'https://www.fridayparts.com/', 'page'),
    ('Power', '58 V fuses of 30 and 5 A, a 10 A fuse, holders', ['fuses'], 1, 15.00, '', '', 'estimate'),
    ('Power', '10, 12 and 18 AWG wire, plugs, motor lead extensions, standoffs and board screws', [], 0, 48.00, '', '', 'estimate'),
    ('Computer', 'Raspberry Pi 3 B+', ['pi'], 1, 40.00, 'PiShop', 'https://www.pishop.us/product/raspberry-pi-3-model-b-plus/', 'page'),
    ('Computer', '32 GB card', ['pi'], 1, 19.95, 'PiShop', 'https://www.pishop.us/product/class-10-microsd-card-with-raspberry-pi-os-bookworm-32gb/', 'page'),
    ('Computer', 'Pico 2', ['pico board'], 1, 5.00, 'PiShop', 'https://www.pishop.us/product/raspberry-pi-pico-2/', 'page'),
    ('Computer', 'USB hub, 4 ports', ['usb hub'], 1, 4.95, 'Adafruit', 'https://www.adafruit.com/product/2998', 'page'),
    ('Shipping', 'all the stores that charge it', [], 0, 60.00, '', '', 'estimate'),
]
NOT_HERE = ('arm',)  # bought on their own


def counts():
    """How many of each part the model uses. The lift chain is counted in mm, round the sprocket included."""
    b = Base(1000.0)
    c = Counter(p.sku for p in b.parts.values())
    ch = [p.shape.BoundingBox() for p in b.parts.values() if p.sku == '3308-0008-1000']
    c['3308-0008-1000'] = math.ceil(sum(q.zmax - q.zmin for q in ch) + math.pi * D.SPROCKET['pd'] / 2)
    return c


def rows():
    """Every row with how many to buy and how many the model uses."""
    c, out = counts(), []
    left = set(c) - {s for r in ROWS for s in r[2]} - set(NOT_HERE)
    assert not left, f'in the model and not on the list: {left}'
    for g, p, skus, pack, e, s, u, h in ROWS:
        assert all(k in c for k in skus), f'on the list and not in the model: {p}'
        n = sum(c[k] for k in skus)
        out.append((g, p, math.ceil(n / pack) if pack else 1, n, e, s, u, h, skus, pack, [c[k] for k in skus]))
    return out


def total(how=None):
    return round(sum(q * e for _, _, q, _, e, _, _, h, *_ in rows() if how in (None, h)), 2)


def table():
    out = ['| | Part | Buy | Uses | Cost | Price read |', '|---|---|---:|---:|---:|---|']
    last = ''
    for g, p, q, n, e, s, u, h, skus, pack, each in rows():
        where = f'[{s}]({u})' if u else s
        uses = f'{n} mm' if skus == ['3308-0008-1000'] else '' if len(skus) == 1 and not pack else ' + '.join(str(c) for c in each) if len(skus) < 5 else str(n)
        out.append(f'| {"**" + g + "**" if g != last else ""} | {p} | {q} | {uses} | ${q * e:,.2f} | {h}{", " + where if where else ""} |')
        last = g
    out.append(f'| | **Total** | | | **${total():,.2f}** | |')
    return '\n'.join(out)


if __name__ == '__main__':
    g = {}
    for r in rows():
        g[r[0]] = round(g.get(r[0], 0) + r[2] * r[4], 2)
    print(table())
    out = dict(total=total(), by_group=g, read_on_the_page=total('page'), read_in_a_listing=total('listing'), estimated=total('estimate'))
    print(out)
    (HERE / 'results' / 'bom.json').write_text(json.dumps(out, indent=1))
