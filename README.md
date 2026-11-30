# Kitchen robot

A two-arm robot that drives, lifts its arms and works in a kitchen. Two arms, each on its own lift, on a base that drives, for **$1,642.89** with three cameras, battery, charger and shipping. A Raspberry Pi 5 to run it adds $129.95. It weighs 53 kg. The build steps, with pictures, are in the [build guide](hardware/build-guide.pdf).

The arms, hands, firmware and software are [AhaRobot's](https://arxiv.org/abs/2503.10070), whose published robot has run six tasks with learned policies (5 to 10 of 10 successes each). The frame, lift and drive are redrawn for parts sold here, with four changes: rails 30 cm taller, a wrist gear, two rear wheels and bricks for weight.

Weight, reach, strength and electrical numbers on this page are calculated from the drawing.

![](hardware/media/robot.gif)

[Clip](hardware/media/robot.mp4), [STEP](hardware/out/robot.step)

| <img src="hardware/media/front.jpg" width="400"> | <img src="hardware/media/back.jpg" width="400"> |
|---|---|
| <img src="hardware/media/floor.jpg" width="400"> | <img src="hardware/media/top.jpg" width="400"> |

## At a glance

| | This one | AhaRobot as published |
|---|---|---|
| Cost without a computer | $1,643 | ¥7,133 in China, $990 |
| Weight | 53 kg | 51 kg |
| Kitchen jobs reached | 14 of 16, both hands | 10 of 16 |
| [34 places in a home](hardware/reach/places.py) | 87.1% one hand, 85.6% both | 81.9% and 81.4% |
| Shoulder height | 0.30 to 1.59 m | 0.23 to 1.43 m |
| Held level in one hand | 2.9 kg for minutes, 1.5 kg for hours | 0.6 kg |
| Carried with the hand pointing down | 4.2 kg each, set by the lift motor | not published |
| Pull on a handle, one arm, steady | 27 N, 44 N nearly straight | 26 N, 41 N |
| The same for a second or two | 33 N, 55 N nearly straight (a middle fridge takes 42, an oven 49) | not published |
| Pushed forward before it tips, at 1.05 m | 99 N | not published |
| Size | 556 wide, 588 long, 1.72 m tall | 550 x 500 x 1550 mm |
| Driving | forward, back and turning in place | same |
| On a charge | 1.1 hours, both arms holding and driving a third of the time | not published |

## What is theirs and what is changed

| Part | Theirs | Here | Why |
|---|---|---|---|
| Arms, hands, servos | 12 STS3215 an arm, four at the shoulder and four at the elbow | same parts and files, and a 13th servo an arm at the wrist | tested on a real robot |
| Shoulder spacing | 133 mm from the middle | 132.8 mm | their arm software carries over |
| Wrist pitch | servo straight on the joint | two servos on one 20 to 40 tooth printed gear, four times the torque | holds 2.9 kg level where theirs holds 0.6, and a servo's one turn is the hand's whole 180 degrees |
| Lift | two 1200 mm slides | 15 mm rails 1500 mm long on 2040 bars, 5M belt, same size motors | the shoulder goes up 16 cm higher |
| Frame | 30 mm bars cut and drilled to order | five stock 2040 bars and two plywood panels | one angled cut |
| Drive wheels | two hub motors | the two wheel motors out of a hoverboard | same motor board, same settings with a few numbers changed |
| Rear | one caster | two casters, 380 mm apart | stands a 13% sideways shove at 1.5 m |
| Weight at the back | a computer and a 600 Wh power station | 8 bricks, 16.6 kg | the same steadiness for $6 |
| Head | pan and tilt, two servos | fixed camera | $43 less |
| Power | 24 V | 36 V battery with its charger, 12 V for the servos | $91 against ¥384 |
| Stop switch | cuts everything | cuts the wheels, arms and computer while the lift motors stay powered and hold | the arms stay where they are |

| <img src="hardware/media/wrist.jpg" width="400"> | <img src="hardware/media/lift.jpg" width="400"> | <img src="hardware/media/drive.jpg" width="400"> |
|---|---|---|
| The wrist gear, red, with both servos' small gears in blue | Lift motors behind the column | Bricks, battery and stop switch |

![The wrist pulled apart](hardware/media/wrist-exploded.jpg)

The wrist pulled apart. The bracket is orange, the gear red, the two small gears blue, the cover yellow and the servos black.

## Parts

Prices were read on November 30, 2026. `page` was read on the store's own page ($1,279 of the robot), `listing` in a list of search results ($37), and `estimate` is mine ($327).

| | Part | Qty | Cost | Price read | In place of |
|---|---|---:|---:|---|---|
| **Arms** | STS3215 servo, 12 V 30 kg, pack of 10 | 2 | $279.80 | page, [WowRobo](https://shop.wowrobo.com/products/feetech-sts3215-servo-12v-30kg-high-torque-servo-for-so-arm100) | 26 STS3215 at ¥110 |
|  | the same, one at a time | 6 | $95.94 | page, [WowRobo](https://shop.wowrobo.com/products/feetech-sts3215-servo-12v-30kg-high-torque-servo-for-so-arm100) | the arms use 26 |
|  | Servo Driver with ESP32 | 2 | $30.78 | page, [Waveshare](https://www.waveshare.com/servo-driver-with-esp32.htm) | same |
|  | MGN7C rail and block, 200 mm | 4 | $51.32 | page, [AliExpress](https://www.aliexpress.us/item/3256802330641420.html) | MGN7C2R200, two blocks on each rail |
|  | the second MGN7C block for each rail | 4 | $24.28 | page, [AliExpress](https://www.aliexpress.us/item/3256802330641420.html) |  |
|  | AXK2035 thrust bearings with washers, 10 | 1 | $10.05 | listing, [AliExpress](https://www.aliexpress.us/w/wholesale-AXK2035-10pcs.html) | same, 2 more for the wrist gears |
|  | PETG-CF filament, 1 kg | 2 | $37.98 | page, [Elegoo](https://us.elegoo.com/products/petg-cf-filament-1-75mm-colored-1kg) | 3 kg |
|  | C270 webcam, or any other with a clip | 3 | $59.97 | page, [Logitech](https://www.logitech.com/en-us/shop/p/c270-hd-webcam) | 3 Hikvision webcams |
|  | M2 and M3 screws, nuts and brass inserts | 1 | $30.00 | estimate | same, plus the wrist gears’ M3s |
|  | USB-C cables, 12 V plug leads, sleeve | 1 | $22.00 | estimate | same |
|  | USB hub, 4 ports | 2 | $9.90 | page, [Adafruit](https://www.adafruit.com/product/2998) | 2 UGREEN hubs |
| **Frame and lift** | 2040 bar, 5 x 1500 mm | 1 | $98.90 | page, [VEVOR](https://www.vevor.com/linear-guide-rail-c_10531/5pcs-59-in-1500-mm-t-slot-2040-aluminum-extrusion-anodized-linear-rail-p_010761559410) | the arm bars and most of the 3030 frame |
|  | 15 mm rails, 2 x 1500 mm with 4 blocks | 1 | $107.90 | page, [VEVOR](https://www.vevor.com/linear-guide-rail-c_10531/15-1500mm-2-x-linear-guideway-rail-4-x-square-type-bearing-block-hgh-15ca-p_010407324347) | two GT45-1200 slides |
|  | NEMA 23 motor, 112 mm, 3 N m, 8 mm shaft | 2 | $56.00 | page, [RobotDigg](https://www.robotdigg.com/product/1116/NEMA23-112mm-long-high-torque-stepper-motor) | same size, sold with the slides |
|  | DM542 motor driver | 2 | $36.00 | page, [RobotDigg](https://www.robotdigg.com/product/1285/DM542,-DM556-or-DM860H-stepper-motor-driver) | same |
|  | steel L bracket for NEMA 23, with screws | 2 | $19.90 | page, [Pololu](https://www.pololu.com/product/2258) | in the slides |
|  | 5M 15 mm open belt, 10 m | 1 | $36.00 | page, [RobotDigg](https://www.robotdigg.com/product/598) | in the slides |
|  | 5M 14 tooth pulley without a hub, 8 mm bore | 2 | $5.60 | page, [RobotDigg](https://www.robotdigg.com/product/1159) | in the slides |
|  | 5M 16 tooth idler, 5 mm bore | 2 | $5.60 | page, [RobotDigg](https://www.robotdigg.com/product/1696) | in the slides |
|  | T-nuts for 6 mm slots, 30 M4 and 130 M5 | 1 | $26.00 | estimate | 84 M5 and 30 M6 |
|  | 1/2 in plywood, two 2 x 4 ft panels, glue | 1 | $48.00 | estimate, Hardware store | 3030, 3060 and 30120 bars |
|  | M4, M5 and M6 screws, nuts, washers, wood screws | 1 | $32.00 | estimate, Hardware store | M8 screws and brackets |
|  | ESP32-S3 board | 2 | $19.98 | page, [Waveshare](https://www.waveshare.com/esp32-s3-dev-kit-n8r8.htm) | same |
|  | two bottom switches, two rubber feet, 2 mm rubber, grease | 1 | $10.00 | estimate | 2 light switches |
| **Drive** | Gotrax Edge hoverboard, for its two wheel motors | 1 | $98.00 | page, [Gotrax](https://gotrax.com/products/edge-self-balancing-hoverboard) | two HB-139 hub motors |
|  | ODESC 3.6, an ODrive 3.6 clone, 8 to 56 V | 1 | $59.99 | page, [SEQURE](https://sequremall.com/products/odesc-dual-drive) | ODrive 3.6 clone |
|  | six 22 nF capacitors for the wheels’ hall wires | 1 | $2.00 | estimate |  |
|  | CANable USB to CAN adapter | 1 | $9.45 | listing, [AliExpress](https://www.aliexpress.us/w/wholesale-canable-usb-to-can.html) | same |
|  | 3 in swivel caster, 4 1/4 in tall, 275 lb | 2 | $17.50 | listing, [Zoro](https://www.zoro.com/zoro-select-plate-caster-3-wheel-dia-275-lb-gray-435x79/i/G5591457/) | one 5 in caster |
|  | 8 bricks, 2 cam straps, 2 straps for the battery | 1 | $16.00 | estimate, Hardware store | the computer and its power station were the weight |
| **Power** | 36 V 8 Ah battery with charger | 1 | $90.90 | page, [VEVOR](https://www.vevor.com/batteries-c_14008/vevor-36v-scooter-battery-pack-8ah-lithium-battery-for-imitation-m365-scooter-p_010621285232) | 24 V 20 Ah battery |
|  | 36 V to 12 V, 40 A | 1 | $30.00 | page, [DayGreen](https://www.daygreen.com/products/36v-48v-to-12v-40a-480w-dc-dc-step-down-converter-voltage-regulator) | 24 V to 12 V, 30 A |
|  | stop switch, 48 V 125 A | 1 | $24.15 | page, [Friday Parts](https://www.fridayparts.com/48v-125a-electric-pallet-truck-emergency-stop-switch-1115-510008-00-for-big-joe-forklift-ez30-e30-d40-ez40) | same idea |
|  | fuses and holders, 12, 14, 16 and 18 AWG wire, plugs, terminal blocks, 12 V to 5 V 5 A | 1 | $56.00 | estimate | wire and plugs |
| **Shipping** | all the stores that charge it | 1 | $85.00 | estimate |  |
| | **The robot** | | **$1,642.89** | | |
| **Computer** | Raspberry Pi 5, 4 GB | 1 | $110.00 | page, [PiShop](https://www.pishop.us/product-category/raspberry-pi/raspberry-pi-5/raspberry-pi-5-boards/) | RTX 5060 computer, left out of their price, “Can choose lower-spec computers like Raspberry Pi” |
|  | 32 GB card | 1 | $19.95 | page, [PiShop](https://www.pishop.us/product/class-10-microsd-card-with-raspberry-pi-os-bookworm-32gb/) |  |
| | **With the computer** | | **$1,772.84** | | |

## Cut and print

**Bars**, from five of 1500 mm (6470 of 7500 mm used)

| Piece | Qty | Length | Ends |
|---|---:|---:|---|
| column | 3 | 1500 mm | both ends square |
| stay | 1 | 970 mm | on its long edge, lower end cut 22 degrees |
| upper arm | 2 | 300 mm | both ends square |
| forearm | 2 | 200 mm | both ends square |

**Plywood**, 1/2 in (11.9 mm), two 2 x 4 ft panels. Outlines, holes and pockets are in [out/wood.dxf](hardware/out/wood.dxf), in millimeters. Each pocket is on a layer named after the face it is cut from, with its width and depth written beside it.

| Piece | Qty | Layers | Size |
|---|---:|---:|---|
| deck | 1 | 2 | 540 x 450 mm |
| foot cheek | 2 | 1 | 150 x 130 mm |
| foot cleat | 2 | 1 | 120 x 30 mm |
| carriage | 2 | 2 | 210 x 97 mm |
| board panel | 1 | 1 | 240 x 215 mm |
| lift board panel | 1 | 1 | 240 x 215 mm |

**Print**, 1.8 kg of PETG-CF, 4 walls, 40% fill. All 31 are in [prints](hardware/prints) as STL, in millimeters. Ours each lie the way they print strongest. Print every file there the number of times below.

| Ours | Qty | Each |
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

| Theirs | Qty | Each |
|---|---:|---:|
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

**Screws** of our parts. Their arms take the ones in [their guide](https://aharobot.readthedocs.io/en/latest/hardware_assembly.html), M2x6, M3x8, M3x16 and M5 with T-nuts.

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

The [build guide](hardware/build-guide.pdf) has the wiring table and the order to flash the boards. The patches to AhaRobot's code are in [software](hardware/software), and the electrical check is [check_power.py](hardware/check_power.py).

## How it was checked

| Check | Result | File |
|---|---|---|
| Nothing touches anything else, screws and nuts too, with the carriages at five heights, the hand through its pitch at three rolls, the wrist through its yaw, and the gear through a tooth | 76 positions of 513 parts, 0 overlaps. In 5 of them, the hand up 30 degrees or more and rolled outward, AhaRobot's own wrist touches and so does this one, by less. Rolled inward it is clear, and the gripper is the same either way | [check_fit.py](hardware/check_fit.py) |
| Reach, with the arm kept clear of furniture and of the robot | 14 of 16 jobs, 85.6% of 34 places with both hands | [check_reach.py](hardware/check_reach.py) |
| Tipping with each caster turned any way, doors, fridges, shoves, a 10 degree floor, stopping | 22 of 22 pass | [check_stand.py](hardware/check_stand.py) |
| Strength, creep, stiffness, lift motors, gear teeth, ramp, and every screw's length | 88 of 89 pass. The other one is their own shoulder mount with 3 kg straight out for hours, which it holds for minutes, or 1.5 kg for hours | [check_parts.py](hardware/check_parts.py) |
| Battery, 12 V converter, fuses and wires, with all 26 servos counted, near empty, both arms at their most | 24 of 24 pass, 1.1 hours on a charge | [check_power.py](hardware/check_power.py) |
| The patches | apply cleanly, and the pitch joint's whole range converts there and back within 0.0008 rad | [software](hardware/software) |

The jobs out of reach are the middle and top shelves of an upper cabinet. The tipping test takes the hardest door, 57.5 N, and fridge, 35 N, of 31 measured in homes (Jain and others, 2010) 1.3 times over. The middle fridge and oven are from arXiv 2611.32967.

Taken as given
- A servo holds 1.47 N m for as long as needed. One was [measured](https://robonine.com/testing-of-feetech-sts3215-servomotor-backlash-repeatability-and-torque/) holding that still for an hour at a steady 48 C. Moving back and forth for two hours it reached 71 C and overheated. Feetech's own rating is 0.98 N m, at which a hand holds 1.9 kg level.
- A 3 N m lift motor gives 1.5 N m at 257 turns a minute on 36 V, and its shaft takes 285 N of belt. The usual catalog figure for a NEMA 23 is 75 N at 20 mm, and its front bearing lasts 900 million turns at 285 N by its own rating.
- A hoverboard motor gives 5.2 N m at 10 A.
- Printed PETG-CF breaks at 42 MPa and holds 15 MPa for months. Two plywood layers break at 30 MPa.
- A servo's output bearing takes its pinion's 118 N, and the two servos on a wrist gear share the load equally.
- The arms weigh what their robot description says plus a webcam and the two-servo wrist, 2.58 kg each. Printed parts are taken as 2500 MPa stiff.

## Folders

| Folder | What is in it |
|---|---|
| [hardware](hardware) | The robot on this page, its drawing, cut files, software patches and checks |
| [hardware/prints](hardware/prints) | Every part to print, as STL |
| [ref](ref) | Reference, AhaRobot's own files in [ref/aharobot](ref/aharobot) and what was read in [ref/research](ref/research) |
| [archive](archive) | Earlier designs of the base, the arms and the frame |

## License

AhaRobot is [GPL-3 with no commercial use](ref/aharobot/LICENSE), and so is everything here that is drawn from it. [ref/aharobot](ref/aharobot) is a copy of [Astra_Hardwares](https://github.com/hilookas/Astra_Hardwares) at 27528e9.
