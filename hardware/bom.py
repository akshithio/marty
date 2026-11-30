"""What to buy, where, and what it costs. how is page (read on the store's page), listing (read in a search listing of it) or estimate."""
import json
from pathlib import Path

HERE = Path(__file__).parent
V = 'https://www.vevor.com/linear-guide-rail-c_10531/'
RD = 'https://www.robotdigg.com/product/'
ROWS = [  # group, part, qty, each, store, link, how, what AhaRobot's own list has there
    ('Arms', 'STS3215 servo, 12 V 30 kg, pack of 10', 2, 139.90, 'WowRobo', 'https://shop.wowrobo.com/products/feetech-sts3215-servo-12v-30kg-high-torque-servo-for-so-arm100', 'page', '26 STS3215 at ¥110'),
    ('Arms', 'the same, one at a time', 6, 15.99, 'WowRobo', 'https://shop.wowrobo.com/products/feetech-sts3215-servo-12v-30kg-high-torque-servo-for-so-arm100', 'page', 'the arms use 26'),
    ('Arms', 'Servo Driver with ESP32', 2, 15.39, 'Waveshare', 'https://www.waveshare.com/servo-driver-with-esp32.htm', 'page', 'same'),
    ('Arms', 'MGN7C rail and block, 200 mm', 4, 12.83, 'AliExpress', 'https://www.aliexpress.us/item/3256802330641420.html', 'page', 'MGN7C2R200, two blocks on each rail'),
    ('Arms', 'the second MGN7C block for each rail', 4, 6.07, 'AliExpress', 'https://www.aliexpress.us/item/3256802330641420.html', 'page', ''),
    ('Arms', 'AXK2035 thrust bearings with washers, 10', 1, 10.05, 'AliExpress', 'https://www.aliexpress.us/w/wholesale-AXK2035-10pcs.html', 'listing', 'same, 2 more for the wrist gears'),
    ('Arms', 'PETG-CF filament, 1 kg', 2, 18.99, 'Elegoo', 'https://us.elegoo.com/products/petg-cf-filament-1-75mm-colored-1kg', 'page', '3 kg'),
    ('Arms', 'C270 webcam, or any other with a clip', 3, 19.99, 'Logitech', 'https://www.logitech.com/en-us/shop/p/c270-hd-webcam', 'page', '3 Hikvision webcams'),
    ('Arms', 'M2 and M3 screws, nuts and brass inserts', 1, 30.00, '', '', 'estimate', 'same, plus the wrist gears’ M3s'),
    ('Arms', 'USB-C cables, 12 V plug leads, sleeve', 1, 22.00, '', '', 'estimate', 'same'),
    ('Arms', 'USB hub, 4 ports', 2, 4.95, 'Adafruit', 'https://www.adafruit.com/product/2998', 'page', '2 UGREEN hubs'),
    ('Frame and lift', '2040 bar, 5 x 1500 mm', 1, 98.90, 'VEVOR', V + '5pcs-59-in-1500-mm-t-slot-2040-aluminum-extrusion-anodized-linear-rail-p_010761559410', 'page', 'the arm bars and most of the 3030 frame'),
    ('Frame and lift', '15 mm rails, 2 x 1500 mm with 4 blocks', 1, 107.90, 'VEVOR', V + '15-1500mm-2-x-linear-guideway-rail-4-x-square-type-bearing-block-hgh-15ca-p_010407324347', 'page', 'two GT45-1200 slides'),
    ('Frame and lift', 'NEMA 23 motor, 112 mm, 3 N m, 8 mm shaft', 2, 28.00, 'RobotDigg', RD + '1116/NEMA23-112mm-long-high-torque-stepper-motor', 'page', 'same size, sold with the slides'),
    ('Frame and lift', 'DM542 motor driver', 2, 18.00, 'RobotDigg', RD + '1285/DM542,-DM556-or-DM860H-stepper-motor-driver', 'page', 'same'),
    ('Frame and lift', 'steel L bracket for NEMA 23, with screws', 2, 9.95, 'Pololu', 'https://www.pololu.com/product/2258', 'page', 'in the slides'),
    ('Frame and lift', '5M 15 mm open belt, 10 m', 1, 36.00, 'RobotDigg', RD + '598', 'page', 'in the slides'),
    ('Frame and lift', '5M 14 tooth pulley without a hub, 8 mm bore', 2, 2.80, 'RobotDigg', RD + '1159', 'page', 'in the slides'),
    ('Frame and lift', '5M 16 tooth idler, 5 mm bore', 2, 2.80, 'RobotDigg', RD + '1696', 'page', 'in the slides'),
    ('Frame and lift', 'T-nuts for 6 mm slots, 30 M4 and 130 M5', 1, 26.00, '', '', 'estimate', '84 M5 and 30 M6'),
    ('Frame and lift', '1/2 in plywood, two 2 x 4 ft panels, glue', 1, 48.00, 'Hardware store', '', 'estimate', '3030, 3060 and 30120 bars'),
    ('Frame and lift', 'M4, M5 and M6 screws, nuts, washers, wood screws', 1, 32.00, 'Hardware store', '', 'estimate', 'M8 screws and brackets'),
    ('Frame and lift', 'ESP32-S3 board', 2, 9.99, 'Waveshare', 'https://www.waveshare.com/esp32-s3-dev-kit-n8r8.htm', 'page', 'same'),
    ('Frame and lift', 'two bottom switches, two rubber feet, 2 mm rubber, grease', 1, 10.00, '', '', 'estimate', '2 light switches'),
    ('Drive', 'Gotrax Edge hoverboard, for its two wheel motors', 1, 98.00, 'Gotrax', 'https://gotrax.com/products/edge-self-balancing-hoverboard', 'page', 'two HB-139 hub motors'),
    ('Drive', 'ODESC 3.6, an ODrive 3.6 clone, 8 to 56 V', 1, 59.99, 'SEQURE', 'https://sequremall.com/products/odesc-dual-drive', 'page', 'ODrive 3.6 clone'),
    ('Drive', 'six 22 nF capacitors for the wheels’ hall wires', 1, 2.00, '', '', 'estimate', ''),
    ('Drive', 'CANable USB to CAN adapter', 1, 9.45, 'AliExpress', 'https://www.aliexpress.us/w/wholesale-canable-usb-to-can.html', 'listing', 'same'),
    ('Drive', '3 in swivel caster, 4 1/4 in tall, 275 lb', 2, 8.75, 'Zoro', 'https://www.zoro.com/zoro-select-plate-caster-3-wheel-dia-275-lb-gray-435x79/i/G5591457/', 'listing', 'one 5 in caster'),
    ('Drive', '8 bricks, 2 cam straps, 2 straps for the battery', 1, 16.00, 'Hardware store', '', 'estimate', 'the computer and its power station were the weight'),
    ('Power', '36 V 8 Ah battery with charger', 1, 90.90, 'VEVOR', 'https://www.vevor.com/batteries-c_14008/vevor-36v-scooter-battery-pack-8ah-lithium-battery-for-imitation-m365-scooter-p_010621285232', 'page', '24 V 20 Ah battery'),
    ('Power', '36 V to 12 V, 40 A', 1, 30.00, 'DayGreen', 'https://www.daygreen.com/products/36v-48v-to-12v-40a-480w-dc-dc-step-down-converter-voltage-regulator', 'page', '24 V to 12 V, 30 A'),
    ('Power', 'stop switch, 48 V 125 A', 1, 24.15, 'Friday Parts', 'https://www.fridayparts.com/48v-125a-electric-pallet-truck-emergency-stop-switch-1115-510008-00-for-big-joe-forklift-ez30-e30-d40-ez40', 'page', 'same idea'),
    ('Power', 'fuses and holders, 12, 14, 16 and 18 AWG wire, plugs, terminal blocks, 12 V to 5 V 5 A', 1, 56.00, '', '', 'estimate', 'wire and plugs'),
    ('Shipping', 'all the stores that charge it', 1, 85.00, '', '', 'estimate', ''),
    ('Computer', 'Raspberry Pi 5, 4 GB', 1, 110.00, 'PiShop', 'https://www.pishop.us/product-category/raspberry-pi/raspberry-pi-5/raspberry-pi-5-boards/', 'page', 'RTX 5060 computer, left out of their price, “Can choose lower-spec computers like Raspberry Pi”'),
    ('Computer', '32 GB card', 1, 19.95, 'PiShop', 'https://www.pishop.us/product/class-10-microsd-card-with-raspberry-pi-os-bookworm-32gb/', 'page', ''),
]


def total(how=None, group=None):
    """Without the computer, as AhaRobot counts it, unless a group is named."""
    return round(sum(q * e for g, _, q, e, _, _, h, _ in ROWS if how in (None, h) and (g == group if group else g != 'Computer')), 2)


def table():
    out, last = ['| | Part | Qty | Cost | Price read | In place of |', '|---|---|---:|---:|---|---|'], ''
    for g, p, q, e, s, u, h, t in ROWS:
        if g == 'Computer' != last:
            out.append(f'| | **The robot** | | **${total():,.2f}** | | |')
        where = f'[{s}]({u})' if u else s
        out.append(f'| {"**" + g + "**" if g != last else ""} | {p} | {q} | ${q * e:,.2f} | {h}{", " + where if where else ""} | {t} |')
        last = g
    out.append(f'| | **With the computer** | | **${total() + total(group="Computer"):,.2f}** | | |')
    return '\n'.join(out)


if __name__ == '__main__':
    groups = list(dict.fromkeys(r[0] for r in ROWS))
    out = dict(robot=total(), computer=total(group='Computer'), total=round(total() + total(group='Computer'), 2), by_group={g: total(group=g) for g in groups}, robot_read_on_the_page=total('page'), robot_read_in_a_listing=total('listing'), robot_estimated=total('estimate'))
    print(out)
    (HERE / 'results' / 'bom.json').write_text(json.dumps(out, indent=1))
