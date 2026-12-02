# Marty

<h3 align="center"><a href="https://aharobot.readthedocs.io/en/latest/hardware_assembly.html">How to build it: AhaRobot's assembly guide, with pictures</a></h3>

Marty is a robot with two arms, each on its own lift, on a base that drives. It costs **$1,788.84** in all, with its computer, three cameras, battery, charger and shipping. It weighs 53 kg. The build steps, with pictures, are in the [build guide](hardware/guide/build-guide.pdf).

The arms, hands, firmware and software are [AhaRobot's](https://arxiv.org/abs/2503.10070), whose published robot has run six tasks with learned policies (5 to 10 of 10 successes each). The frame, lift and drive are redrawn for parts sold here, with four changes: rails 30 cm taller, a wrist gear, two rear wheels and bricks for weight.

Weight, reach, strength and electrical numbers on this page are calculated from the drawing.

![](media/hardware/robot.gif)

| <img src="media/hardware/front.jpg" width="400"> | <img src="media/hardware/back.jpg" width="400"> |
|---|---|
| <img src="media/hardware/floor.jpg" width="400"> | <img src="media/hardware/top.jpg" width="400"> |

## At a glance

|  | Marty |
|---|---|
| Cost | $1,789 |
| Weight | 53 kg |
| Shoulder height | 0.30 to 1.59 m |
| Held level in one hand | 2.9 kg for minutes, 1.5 kg for hours |
| Carried with the hand pointing down | 4.2 kg each, set by the lift motor |
| Pull on a handle, one arm, steady | 27 N, 44 N nearly straight |
| The same for a second or two | 33 N, 55 N nearly straight (a middle fridge takes 42, an oven 49) |
| Pushed forward before it tips, at 1.05 m | 99 N |
| Size | 556 mm wide, 588 mm long, 1.72 m tall |
| Driving | forward, back and turning in place |
| On a charge | 1.1 hours, both arms holding and driving a third of the time |

| <img src="media/hardware/wrist.jpg" width="400"> | <img src="media/hardware/lift.jpg" width="400"> | <img src="media/hardware/drive.jpg" width="400"> |
|---|---|---|
| The wrist gear, red, with both servos' small gears in blue | Lift motors behind the column | Bricks, battery and stop switch |

![The wrist pulled apart](media/hardware/wrist-exploded.jpg)

The wrist pulled apart. The bracket is orange, the gear red, the two small gears blue, the cover yellow and the servos black.

## Parts

Prices were read on November 30, 2026. `page` was read on the store's own page ($1,409 of the total), `listing` in a list of search results ($37), and `estimate` is mine ($343).

| | Part | Qty | Cost | Price read |
|---|---|---:|---:|---|
| **Arms** | STS3215 servo, 12 V 30 kg, pack of 10 | 2 | $279.80 | page, [WowRobo](https://shop.wowrobo.com/products/feetech-sts3215-servo-12v-30kg-high-torque-servo-for-so-arm100) |
|  | the same, one at a time | 6 | $95.94 | page, [WowRobo](https://shop.wowrobo.com/products/feetech-sts3215-servo-12v-30kg-high-torque-servo-for-so-arm100) |
|  | Servo Driver with ESP32 | 2 | $30.78 | page, [Waveshare](https://www.waveshare.com/servo-driver-with-esp32.htm) |
|  | MGN7C rail and block, 200 mm | 4 | $51.32 | page, [AliExpress](https://www.aliexpress.us/item/3256802330641420.html) |
|  | the second MGN7C block for each rail | 4 | $24.28 | page, [AliExpress](https://www.aliexpress.us/item/3256802330641420.html) |
|  | AXK2035 thrust bearings with washers, 10 | 1 | $10.05 | listing, [AliExpress](https://www.aliexpress.us/w/wholesale-AXK2035-10pcs.html) |
|  | PETG-CF filament, 1 kg | 2 | $37.98 | page, [Elegoo](https://us.elegoo.com/products/petg-cf-filament-1-75mm-colored-1kg) |
|  | C270 webcam, or any other with a clip | 3 | $59.97 | page, [Logitech](https://www.logitech.com/en-us/shop/p/c270-hd-webcam) |
|  | M2 and M3 screws, nuts and brass inserts | 1 | $30.00 | estimate |
|  | USB-C cables, 12 V plug leads, sleeve | 1 | $22.00 | estimate |
|  | USB hub, 4 ports | 2 | $9.90 | page, [Adafruit](https://www.adafruit.com/product/2998) |
| **Frame and lift** | 2040 bar, 5 x 1500 mm | 1 | $98.90 | page, [VEVOR](https://www.vevor.com/linear-guide-rail-c_10531/5pcs-59-in-1500-mm-t-slot-2040-aluminum-extrusion-anodized-linear-rail-p_010761559410) |
|  | 15 mm rails, 2 x 1500 mm with 4 blocks | 1 | $107.90 | page, [VEVOR](https://www.vevor.com/linear-guide-rail-c_10531/15-1500mm-2-x-linear-guideway-rail-4-x-square-type-bearing-block-hgh-15ca-p_010407324347) |
|  | NEMA 23 motor, 112 mm, 3 N m, 8 mm shaft | 2 | $56.00 | page, [RobotDigg](https://www.robotdigg.com/product/1116/NEMA23-112mm-long-high-torque-stepper-motor) |
|  | DM542 motor driver | 2 | $36.00 | page, [RobotDigg](https://www.robotdigg.com/product/1285/DM542,-DM556-or-DM860H-stepper-motor-driver) |
|  | steel L bracket for NEMA 23, with screws | 2 | $19.90 | page, [Pololu](https://www.pololu.com/product/2258) |
|  | 5M 15 mm open belt, 10 m | 1 | $36.00 | page, [RobotDigg](https://www.robotdigg.com/product/598) |
|  | 5M 14 tooth pulley without a hub, 8 mm bore | 2 | $5.60 | page, [RobotDigg](https://www.robotdigg.com/product/1159) |
|  | 5M 16 tooth idler, 5 mm bore | 2 | $5.60 | page, [RobotDigg](https://www.robotdigg.com/product/1696) |
|  | T-nuts for 6 mm slots, 30 M4 and 130 M5 | 1 | $26.00 | estimate |
|  | 1/2 in plywood, two 2 x 4 ft panels, glue | 1 | $48.00 | estimate, Hardware store |
|  | M4, M5 and M6 screws, nuts, washers, wood screws | 1 | $32.00 | estimate, Hardware store |
|  | ESP32-S3 board | 2 | $19.98 | page, [Waveshare](https://www.waveshare.com/esp32-s3-dev-kit-n8r8.htm) |
|  | two bottom switches, two rubber feet, 2 mm rubber, grease | 1 | $10.00 | estimate |
| **Drive** | Gotrax Edge hoverboard, for its two wheel motors | 1 | $98.00 | page, [Gotrax](https://gotrax.com/products/edge-self-balancing-hoverboard) |
|  | ODESC 3.6, an ODrive 3.6 clone, 8 to 56 V | 1 | $59.99 | page, [SEQURE](https://sequremall.com/products/odesc-dual-drive) |
|  | six 22 nF capacitors for the wheels’ hall wires | 1 | $2.00 | estimate |
|  | CANable USB to CAN adapter | 1 | $9.45 | listing, [AliExpress](https://www.aliexpress.us/w/wholesale-canable-usb-to-can.html) |
|  | 3 in swivel caster, 4 1/4 in tall, 275 lb | 2 | $17.50 | listing, [Zoro](https://www.zoro.com/zoro-select-plate-caster-3-wheel-dia-275-lb-gray-435x79/i/G5591457/) |
|  | 8 bricks, 2 cam straps, 2 straps for the battery | 1 | $16.00 | estimate, Hardware store |
| **Power** | 36 V 8 Ah battery with charger | 1 | $90.90 | page, [VEVOR](https://www.vevor.com/batteries-c_14008/vevor-36v-scooter-battery-pack-8ah-lithium-battery-for-imitation-m365-scooter-p_010621285232) |
|  | 36 V to 12 V, 40 A | 1 | $30.00 | page, [DayGreen](https://www.daygreen.com/products/36v-48v-to-12v-40a-480w-dc-dc-step-down-converter-voltage-regulator) |
|  | stop switch, 48 V 125 A | 1 | $24.15 | page, [Friday Parts](https://www.fridayparts.com/48v-125a-electric-pallet-truck-emergency-stop-switch-1115-510008-00-for-big-joe-forklift-ez30-e30-d40-ez40) |
|  | fuses and holders, 12, 14, 16 and 18 AWG wire, plugs, terminal blocks, 12 V to 5 V 5 A | 1 | $56.00 | estimate |
|  | crimp terminals, 14 rings #8 and 12 quick connects 1/4 in for 16-14 AWG, 8 rings #10 and 4 quick connects 1/4 in for 12-10 AWG | 1 | $16.00 | estimate, Hardware store |
| **Shipping** | all the stores that charge it | 1 | $85.00 | estimate |
| **Computer** | Raspberry Pi 5, 4 GB | 1 | $110.00 | page, [PiShop](https://www.pishop.us/product-category/raspberry-pi/raspberry-pi-5/raspberry-pi-5-boards/) |
|  | 32 GB card | 1 | $19.95 | page, [PiShop](https://www.pishop.us/product/class-10-microsd-card-with-raspberry-pi-os-bookworm-32gb/) |
| | **Total** | | **$1,788.84** | |

## Cut and print

**Bars**, from five of 1500 mm, with a drawing of each piece in [cuts/alum](hardware/cuts/alum) (6470 of 7500 mm used)

| Piece | Qty | Length | Ends |
|---|---:|---:|---|
| column | 3 | 1500 mm | both ends square |
| stay | 1 | 970 mm | on its long edge, lower end cut 22 degrees |
| upper arm | 2 | 300 mm | both ends square |
| forearm | 2 | 200 mm | both ends square |

**Plywood**, 1/2 in (11.9 mm), two 2 x 4 ft panels. Each piece has its own drawing in [cuts/plywood](hardware/cuts/plywood), a DXF in millimeters seen from the outside of the robot. Holes are on the layer `cut`, and each pocket or countersink is on the layer of the face it is cut from, with its width and depth beside it. The carriage and the foot cheek have a left and a right drawing.

| Piece | Qty | Layers | Size |
|---|---:|---:|---|
| deck | 1 | 2 | 540 x 450 mm |
| foot cheek | 2 | 1 | 150 x 130 mm |
| foot cleat | 2 | 1 | 120 x 30 mm |
| carriage | 2 | 2 | 210 x 97 mm |
| board panel | 1 | 1 | 240 x 215 mm |
| lift board panel | 1 | 1 | 240 x 215 mm |

**Print**, 1.8 kg of PETG-CF, 4 walls, 40% fill. All 31 are in [prints](hardware/prints) as STL, in millimeters. The first 20 in the table lie the way they print strongest. The last 11 are the arms, hands and wrists.

| Part | Qty | Each |
|---|---:|---:|
| wrist bracket left | 1 | 78 g |
| wrist bracket right | 1 | 78 g |
| wrist gear | 2 | 33 g |
| wrist pinion | 4 | 7 g |
| servo cover left | 1 | 10 g |
| servo cover right | 1 | 10 g |
| hand camera plate | 2 | 4 g |
| axle block top left | 1 | 55 g |
| axle block top right | 1 | 55 g |
| axle block low | 2 | 38 g |
| belt clamp | 2 | 4 g |
| belt clamp back | 2 | 4 g |
| idler bracket left | 1 | 78 g |
| idler bracket right | 1 | 78 g |
| head bracket left | 1 | 33 g |
| head bracket right | 1 | 33 g |
| switch holder left | 1 | 9 g |
| switch holder right | 1 | 9 g |
| camera mast | 1 | 17 g |
| stop shelf | 1 | 59 g |
| ShoulderMotorMount | 4 | 54 g |
| ShoulderMount | 8 | 41 g |
| ElbowMotorMount | 4 | 45 g |
| WristYaw | 2 | 24 g |
| WristRoll | 1 | 19 g |
| WristRoll_Mirrored | 1 | 19 g |
| Effector | 2 | 41 g |
| Finger | 2 | 24 g |
| FingerOppo | 2 | 24 g |
| Rack | 4 | 4 g |
| Gear | 2 | 2 g |

**Screws** for everything except AhaRobot's arm and hand parts, which take the ones in [their guide](https://aharobot.readthedocs.io/en/latest/hardware_assembly.html), M2x6, M3x8, M3x16 and M5 with T-nuts.

| Where | Qty | Size | Goes into | By |
|---|---:|---|---|---:|
| three bars together | 6 | M5x65 | a thin nut | 5.0 mm |
| rail to bar | 26 | M4x14 | a T-nut | 4.3 mm |
| column to deck | 6 | M5x40 | the bar’s own bore, tapped | 16.2 mm |
| axle block | 8 | M6x80 | a nut | 7.1 mm |
| caster | 8 | M6x35 | a nut | 6.8 mm |
| motor bracket to deck | 8 | M4x35 | a nut | 7.4 mm |
| carriage to block | 16 | M4x25 | the block | 3.7 mm |
| arm to carriage | 12 | M5x35 | a nut glued in the wood | 4.2 mm |
| belt clamp | 8 | M4x35 | a nut glued in the wood | 3.7 mm |
| idler | 2 | M5x40 | a lock nut | 6.0 mm |
| idler bracket | 4 | M5x40 | a T-nut | 6.0 mm |
| idler jack | 2 | M5x25 | a nut in the print | 18.0 mm |
| foot cheek | 8 | M5x16 | a T-nut | 4.1 mm |
| head bracket to stay | 8 | M5x10 | a T-nut | 5.0 mm |
| head bracket to bars | 6 | M5x12 | a T-nut | 5.0 mm |
| panel | 8 | M5x16 | a T-nut | 4.1 mm |
| stop shelf | 2 | M5x12 | a T-nut | 5.0 mm |
| camera mast | 2 | M5x16 | the bar’s own bore, tapped | 10.0 mm |
| bottom switch | 4 | M3x20 | a nut | 4.7 mm |
| gear hub | 8 | M3x45 | a nut in the gear | 2.9 mm |
| pinion | 16 | M3x20 | the servo’s horn | 2.4 mm |
| servo cover | 8 | M3x16 | a printed post | 11.0 mm |
| cover, from the wall | 2 | M3x35 | a nut in the cover | 2.4 mm |
| servo to cover | 16 | M2x6 | the servo | 3.2 mm |
| hand camera | 4 | M3x8 | a brass insert | 3.0 mm |

The hoverboard's axle sets the size of one printed part. The block is drawn for a 16 mm axle with one flat, 13.5 mm across and 57 mm long.

## Wiring and software

The [build guide](hardware/guide/build-guide.pdf) has the wiring table and the order to flash the boards. The patches to AhaRobot's code are in [software](hardware/software), and the electrical check is [check_power.py](hardware/tests/check_power.py).

## How it was checked

These checks run on the drawing. The robot is not built yet.

| Check | Result |
|---|---|
| [Fit](hardware/tests/check_fit.py) | 76 positions of 513 parts, 0 overlaps. The hand touches its own wrist in 5 extreme poses, where AhaRobot's does too |
| [Reach](hardware/tests/check_reach.py) | Both hands get from the floor to the bottom shelf of an upper cabinet. Its middle and top shelves are out of reach |
| [Tipping](hardware/tests/check_stand.py) | 22 of 22, with doors, fridges, shoves and a 10 degree floor |
| [Strength](hardware/tests/check_parts.py) | 88 of 89. The one that fails is AhaRobot's shoulder mount, which holds 1.5 kg straight out for hours but 3 kg for minutes |
| [Electrical](hardware/tests/check_power.py) | 24 of 24, with all 26 servos counted and the battery near empty |
| [Motion](hardware/tests/check_motion.py) | 17 of 19, in MuJoCo with every motor held to what it can give. With 1.5 kg in each hand up high, stopping from 1.5 m/s, turning in place and an arm swinging as fast as it goes all keep every wheel on the floor. It gets over a 1/2 in sill front first, and over a beveled one backing up too. The two that fail are backing into a square-edged sill, where the 3 in casters stop it. [Film](media/hardware/motion.mp4) |

The numbers assume a servo can hold 1.47 N m for an hour (Feetech's own rating is 0.98 N m), and that the two servos on each wrist share the load equally.

## Folders

| Folder | What is in it |
|---|---|
| [hardware](hardware) | Marty, its drawing, build guide and software patches |
| [hardware/prints](hardware/prints) | Every part to print, as STL |
| [hardware/cuts](hardware/cuts) | The plywood and bar cutting drawings |
| [hardware/tests](hardware/tests) | The five tests, and what they found in [results](hardware/tests/results) |
| [media](media) | Pictures, GIFs and videos |
| [ref](ref) | Reference, AhaRobot's own files in [ref/aharobot](ref/aharobot) and what was read in [ref/research](ref/research) |
| [archive](archive) | Earlier designs of the base and the arms |

## License

AhaRobot is [GPL-3 with no commercial use](ref/aharobot/LICENSE), and so is everything here that is drawn from it. [ref/aharobot](ref/aharobot) is a copy of [Astra_Hardwares](https://github.com/hilookas/Astra_Hardwares) at 27528e9.
