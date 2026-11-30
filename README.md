# Kitchen robot

A two-arm robot that works in a kitchen, on a base that drives in every direction and lifts the arms from knee height to eye height. This page is about the base, which is everything except the arms.

![The lift through its whole travel, front and back](media/base/travel.gif)

The base is drawn part by part in [base/](base), and everything below comes from that drawing. All its checks pass, and the physical base is still to be built.

## At a glance

| | |
|---|---|
| Cost | **$3,260** for the base, $6,315 with two Maker Arm kits |
| Weight | 90.5 kg, 98 kg with the arms on, 100 kg with 1 kg in each hand |
| Size | 601 long, 594.5 wide, 1829 mm tall |
| Arm height | 350 to 1450 mm to the arm centers, 360 mm apart, 50 mm behind the front edge |
| Drive | 4 mecanum wheels, forward, sideways and turning, 0.7 m/s at most, 0.4 m/s normally |
| Lift | 1100 mm of travel at 0.25 m/s on two steel rails, with a hanging weight |
| Load | 2 kg in each hand |
| Battery | 48 V 20 Ah (960 Wh), about 4.6 hours |
| Computer | Raspberry Pi 5 and a Pico 2 |
| Reach | 15 of 16 kitchen jobs with both hands, with two Maker Arms |
| Pushed at 1.45 m | 129 N tips it forward, arms out and loaded. Sideways it slides first |

Contents
- [What it looks like](#what-it-looks-like)
- [How it works](#how-it-works)
- [Power and wiring](#power-and-wiring)
- [Buy and measure first](#buy-and-measure-first)
- [Parts and cost](#parts-and-cost)
- [Cut list](#cut-list)
- [Build it](#build-it)
- [What was tested](#what-was-tested)
- [Test it alone](#test-it-alone)
- [Limits to write on the robot](#limits-to-write-on-the-robot)
- [What is assumed](#what-is-assumed)
- [Files and commands](#files-and-commands)

## What it looks like

| Front | Back |
|---|---|
| <img src="media/base/front.jpg" width="420"> | <img src="media/base/back.jpg" width="420"> |
| **Wheel** | **Top pulleys and lift motor** |
| <img src="media/base/wheel.jpg" width="420"> | <img src="media/base/top.jpg" width="420"> |
| **Carriage, where the arms bolt on** | **Hanging weight, belt and stop switch** |
| <img src="media/base/carriage.jpg" width="420"> | <img src="media/base/weight.jpg" width="420"> |
| **Electronics, right side** | **Battery, left side** |
| <img src="media/base/electronics.jpg" width="420"> | <img src="media/base/battery.jpg" width="420"> |

![Side, front and top views with sizes in mm](media/base/drawing.png)

## How it works

**Frame.** Aluminum T-slot bar, 40 x 40 mm, joined with gusset brackets, M8 screws and drop-in nuts. Two side bars carry the wheels. Three bars cross them. The mast stands on the middle one, held upright by two stays to the back and two to the sides.

**Wheels.** Four 140 mm mecanum wheels, each on its own motor (117 rpm, 6.7 N m at stall). The rollers sit at 45 degrees, so the base drives forward, sideways and turns by choosing each wheel's speed. Every axle runs in two bearings, one of them inside the wheel's hollow, so the axle hardly bends. A collar and the coupler hold it in place from both sides of the inner bearing. Four screws hold each wheel plate to the side bar.

![The front left wheel cut through its axle](media/base/axle.png)

**Lift.** The carriage rides four blocks on two 1.5 m steel rails. A toothed belt goes up from the carriage, over two pulleys and down to a hanging weight behind the mast. The weight's height is 1847 mm minus the arm height, so one goes up as the other goes down. The weight matches the carriage, both arms and 1 kg in each hand, so the motor only lifts the difference.

**When power goes.** A relay lets go and shorts the lift motor's windings, which makes the motor drag. The arms creep down at 13 mm/s or less with 2 kg in each hand. Rubber feet are the first thing to touch at both ends of the travel, at 346 and 1487 mm.

**Where the lift is.** A magnet on the weight frame closes a door switch under the top plate when the arms are 350 mm off the floor. The motor's own encoder counts from there.

**Not tipping.** Two 25 lb plates on the back and a low battery hold it down with the arms straight out at full height.

**Cables.** One cable chain for each arm, from a plate on the back of the mast to the back of the carriage.

| Where the weight is | kg |
|---|---:|
| Back weights, 2 x 25 lb | 22.7 |
| T-slot bars | 14.6 |
| Hanging plates, 4 x 7.5 lb | 13.6 |
| Cut plates | 8.2 |
| Two arms | 7.7 |
| Rails and blocks | 7.8 |
| Screws, nuts and washers | 5.7 |
| Battery | 5.4 |
| Motors, wheels, brackets and the rest | 12.6 |
| **Total** | **98.3** |

## Power and wiring

```mermaid
flowchart LR
  bat["Battery<br>48 V 20 Ah"] --> f30["30 A fuse"]
  f30 --> f5["5 A fuse"]
  f30 --> stop(["Stop switch"])
  f5 --> c5["48 to 5 V, 10 A"] --> pi["Raspberry Pi 5"]
  f5 --> c12s["48 to 12 V, 10 A"] --> hub["USB hub"]
  stop --> c12["48 to 12 V, 40 A"]
  c12 --> wd1["Wheel driver, front"] --> m1["2 wheel motors"]
  c12 --> wd2["Wheel driver, back"] --> m2["2 wheel motors"]
  stop --> c24["48 to 24 V, 10 A"] --> relay["Relay"] --> ld["Lift driver"] --> lm["Lift motor"]
  stop --> arms["Two arms, 48 V"]
```

```mermaid
flowchart LR
  pi["Raspberry Pi 5"] -- USB --> hub["USB hub"]
  hub -- USB --> pico["Pico 2"]
  hub -- USB --> cams["Cameras, arm adapters"]
  pico -- 12 signals --> buf["2 x 74HCT245"] --> wd["Two wheel drivers"]
  enc["4 wheel encoders"] -- 8 signals --> pico
  pico -- 3 signals --> tr["3 transistors"] --> ld["Lift driver"]
  ld -- alarm --> pico
  home["Door switch"] --> pico
  pico -- 1 signal --> t4["1 transistor"] --> relay["Relay coil"]
```

The stop switch cuts the wheels, the lift and the arms. The Pi, hub, cameras and Pico stay on. Pressing it lets the arms go limp.

- The relay has four changeover contacts and is on only while the Pico says so. One contact feeds 24 V to the lift driver and two short the lift motor when it drops, so the driver never turns on into a shorted motor.
- The lift driver's S3 switch goes to 5 V and its S1 switch to 4 for this motor. It runs on 24 V only, since a full battery is above its 50 V limit. After an alarm it needs its power turned off and on.
- The wheel drivers take PWM from 18 to 60 kHz. A stopped wheel gets 60% of full voltage at most, and nothing after 2 s.
- All four wheels stalled draw 36.8 A at 12 V. That is why the 12 V converter is the 40 A one.

Pin plan for the Pico, 26 of its 26 pins.

| Pins | Use |
|---|---|
| GP0 to GP7 | Four wheel encoders, A and B side by side |
| GP8 to GP11 | Wheel PWM |
| GP12 to GP19 | Wheel direction, two for each wheel |
| GP20, GP21, GP22 | Lift step, direction, enable |
| GP26 | Lift driver alarm |
| GP27 | Door switch |
| GP28 | Relay |

## Buy and measure first

These arrive before anything is cut, and their sizes go into [base/dims.py](base/dims.py). Then run the checks and export again.

| Part | What to measure |
|---|---|
| Rails and blocks | The page prints 73 x 42 x 34 mm blocks and M4 rail screws. The drawing uses 77.5 x 44 x 30 and M5. |
| One gusset bracket | Hole size and place. The drawing uses 8.3 mm, 20 mm from the corner. |
| The four 7.5 lb plates | Thickness. The space between the stays takes plates up to 25 mm thick. |
| The two 25 lb plates | Drawn 290 mm across and 31 mm thick. |
| Battery | Drawn 285 x 77 x 142 mm and 5.4 kg. Its page also says 8 kg, and both pass. |
| Stop switch | Its panel hole. The plate has an 8.6 mm pilot hole. |
| Lift motor | Body length and shaft, since its drawing is another seller's. |

## Parts and cost

Prices were read on the stores' own pages on Nov 29 and 30, 2026, before sales tax. About $672 of the total is estimated, marked in the list.

| Store | Part | Qty | Each | Cost |
|---|---|---:|---:|---:|
| Maker Store | [4040 T-slot bar, 1500 mm](https://makerstore.cc/product/lr-40-8-4040-s/) | 3 | $40.33 | $120.99 |
|  | [4040 T-slot bar, 1000 mm](https://makerstore.cc/product/lr-40-8-4040-s/) | 5 | $27.80 | $139.00 |
|  | [2-hole gusset bracket, 40 series](https://makerstore.cc/product/brac-40s-gus-2h/) | 28 | $4.69 | $131.32 |
|  | [Cable chain 10x20, 1 m](https://makerstore.cc/product/us-hard-dragchain-1020-v2/) | 2 | $12.95 | $25.90 |
|  | [M5x16 cap screws, 10](https://makerstore.cc/product/m5-cap-head-bolts/) | 3 | $1.35 | $4.05 |
|  | [M5x20 cap screws, 10](https://makerstore.cc/product/m5-cap-head-bolts/) | 3 | $1.73 | $5.19 |
|  | [M5x30 cap screws, 10](https://makerstore.cc/product/m5-cap-head-bolts/) | 1 | $2.13 | $2.13 |
|  | [M5x35 cap screws, 10](https://makerstore.cc/product/m5-cap-head-bolts/) | 1 | $2.40 | $2.40 |
|  | [M5 nuts, 10](https://makerstore.cc/product/m5-nut-pack-of-10/) | 3 | $1.25 | $3.75 |
| TNutz | [CB-040-D 4-hole corner bracket](https://www.tnutz.com/product-category/40-series/) | 2 | $4.05 | $8.10 |
|  | [M8x16 screw with drop-in nut](https://www.tnutz.com/product-category/40-series/) | 145 | $0.95 | $137.75 |
|  | [DB-040 drop-in nut, 28 in M5 and 12 in M8](https://www.tnutz.com/product-category/40-series/) | 40 | $0.80 | $32.00 |
| VEVOR | [HGR20 rails, 2 x 1500 mm, 4 blocks](https://www.vevor.com/linear-guide-rail-c_10531/2x-linear-rails-hgr20-1500mm-4x-blocks-ballscrew-rm1605-1500mm-bf12-bk12-cnc-set-p_010502453819) | 1 | $149.90 | $149.90 |
|  | [48 V 20 Ah battery with charger](https://www.vevor.com/batteries-c_14008/vevor-48v-electric-scooter-battery-20ah-ebike-lithium-battery-pack-with-30a-bms-p_010464838800) | 1 | $190.82 | $190.82 |
| goBILDA | [140 mm mecanum wheels, set of 4](https://www.gobilda.com/140mm-mecanum-wheel-set-70a-durometer-bearing-supported-rollers/) | 1 | $299.99 | $299.99 |
|  | [5203 motor, 117 RPM](https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-50-9-1-ratio-24mm-length-8mm-rex-shaft-117-rpm-3-3-5v-encoder/) | 4 | $54.99 | $219.96 |
|  | [1310 Hyper Hub, 12 mm REX](https://www.gobilda.com/1310-series-hyper-hub-12mm-rex-bore/) | 4 | $7.99 | $31.96 |
|  | [12 mm REX shaft, 112 mm](https://www.gobilda.com/12mm-rex-shaft-with-e-clip-stainless-steel-112mm-length/) | 4 | $6.19 | $24.76 |
|  | [12 mm REX clamping collar](https://www.gobilda.com/2910-series-aluminum-clamping-collar-12mm-rex-id-x-26mm-od-10mm-length/) | 4 | $5.99 | $23.96 |
|  | [12 mm heavy-duty flange bearing](https://www.gobilda.com/12mm-bore-heavy-duty-flange-mount-bearing-pillow-block/) | 8 | $9.99 | $79.92 |
|  | [Coupler, 8 mm REX to 12 mm REX](https://www.gobilda.com/4007-series-hyper-coupler-8mm-rex-bore-to-12mm-rex-bore/) | 4 | $9.99 | $39.96 |
|  | [Spacers 12 mm ID, 6 mm long, 4](https://www.gobilda.com/shaft-spacers-shims/) | 2 | $3.39 | $6.78 |
|  | [Spacers 12 mm ID, 2 mm long, 4](https://www.gobilda.com/shaft-spacers-shims/) | 1 | $2.99 | $2.99 |
|  | [43 mm standoffs, 4](https://www.gobilda.com/1516-series-8mm-rex-standoff-m4-x-0-7mm-threads-43mm-length-4-pack/) | 4 | $5.49 | $21.96 |
|  | [36 mm standoffs, 4](https://www.gobilda.com/1516-series-8mm-rex-standoff-m4-x-0-7mm-threads-36mm-length-4-pack/) | 2 | $4.99 | $9.98 |
|  | [64 mm standoffs, 4](https://www.gobilda.com/1516-series-8mm-rex-standoff-m4-x-0-7mm-threads-64mm-length-4-pack/) | 1 | $6.99 | $6.99 |
|  | [8 mm REX shaft, 88 mm](https://www.gobilda.com/8mm-rex-shaft-with-e-clip-stainless-steel-88mm-length/) | 2 | $5.29 | $10.58 |
|  | [8 mm REX pillow block](https://www.gobilda.com/8mm-rex-bore-face-thru-hole-pillow-block-32mm-x-32mm-mounting-pattern/) | 4 | $7.99 | $31.96 |
|  | [8 mm REX clamping collar](https://www.gobilda.com/2910-series-aluminum-clamping-collar-8mm-rex-id-x-20mm-od-9mm-length/) | 3 | $4.99 | $14.97 |
|  | [8 mm ID shims, 1 mm, 12](https://www.gobilda.com/2807-series-stainless-steel-shim-8mm-id-x-11mm-od-1mm-thickness-12-pack/) | 1 | $2.69 | $2.69 |
|  | [Coupler, 8 mm round to 8 mm REX](https://www.gobilda.com/4007-series-hyper-coupler-8mm-round-bore-to-8mm-rex-bore/) | 1 | $9.99 | $9.99 |
|  | [M4x12 screws, 25](https://www.gobilda.com/m4-x-0-7mm-zinc-plated-socket-head-screw-12mm-length/) | 4 | $3.59 | $14.36 |
|  | [M4x14 screws, 25](https://www.gobilda.com/m4-x-0-7mm-zinc-plated-socket-head-screw-14mm-length/) | 2 | $3.69 | $7.38 |
|  | [M4 nuts, 25](https://www.gobilda.com/2811-series-zinc-plated-steel-hex-nut-m4-x-0-7mm-7mm-hex-25-pack/) | 2 | $2.49 | $4.98 |
| BuildYourCNC | [NEMA 23 closed-loop motor, 3 N m, with driver and cables](https://buildyourcnc.com/products/closed-loop-nema-23-stepper-motor-425-oz-in-8mm-single-shaft-and-mating-driver) | 1 | $124.00 | $124.00 |
| B&B Manufacturing | [20-5M15M6FA8 pulley, 20 teeth, 8 mm bore](https://www.bbman.com/catalog/product/20-5m15m6fa8) | 2 | $16.30 | $32.60 |
|  | [LL5M15US belt, per foot](https://www.bbman.com/catalog/product/ll5m15us) | 7 | $3.72 | $26.04 |
| CAP Barbell | [7.5 lb plates, 4, for the Maker Arms](https://capbarbell.com/products/cap-standard-cast-iron-plate-black) | 1 | $63.99 | $63.99 |
|  | [25 lb plates, 2](https://capbarbell.com/products/cap-standard-cast-iron-plate-black) | 1 | $89.99 | $89.99 |
| Daygreen, US stock | [48 V to 12 V, 40 A, wheels](https://www.daygreen.com/products/36v-48v-to-12v-40a-480w-dc-dc-step-down-converter-voltage-regulator) | 1 | $38.00 | $38.00 |
|  | [48 V to 24 V, 10 A, lift](https://www.daygreen.com/products/48v-to-24v-10a-240w-dc-dc-step-down-converter-voltage-regulator) | 1 | $15.00 | $15.00 |
|  | [48 V to 5 V, 10 A, Pi](https://www.daygreen.com/products/48v-to-5v-10a-50w-dc-dc-step-down-converter-voltage-regulator) | 1 | $14.00 | $14.00 |
|  | [48 V to 12 V, 10 A, hub](https://www.daygreen.com/products/36v-48v-to-12v-10a-120w-dc-dc-step-down-converter-voltage-regulator) | 1 | $9.00 | $9.00 |
| Duraforce | [Emergency stop, 48 V 125 A](https://duraforce.com/products/1115-510008-00-emergency-stop-switch-for-big-joe-electric-pallet-jacks-48v-125a) | 1 | $53.99 | $53.99 |
| DRSA | [Egis 3601 fuse block](https://www.drsa.com/products/egis-mrbf-single-output-terminal-fuse-block-w-cover-30-300-amp-3601) | 1 | $17.20 | $17.20 |
|  | [Egis 3603-030, 30 A fuse](https://www.drsa.com/products/egis-mrbf-terminal-fuse-30-amp-3603-030) | 1 | $10.99 | $10.99 |
| DFRobot | [DFR0601 dual motor driver, 12 A, duty included](https://www.dfrobot.com/product-1861.html) | 2 | $40.60 | $81.20 |
| PiShop | [Raspberry Pi 5, 4 GB](https://www.pishop.us/product/raspberry-pi-5-4gb/) | 1 | $110.00 | $110.00 |
|  | [Pi active cooler](https://www.pishop.us/product/raspberry-pi-active-cooler/) | 1 | $12.95 | $12.95 |
|  | [64 GB card with the OS](https://www.pishop.us/product/official-raspberry-pi-microsd-card-with-raspberry-pi-os-64-bit-64gb/) | 1 | $20.95 | $20.95 |
|  | [Pico 2](https://www.pishop.us/product/raspberry-pi-pico-2/) | 1 | $5.00 | $5.00 |
| Plugable | [7-port powered USB hub](https://plugable.com/products/usb3-hub7c) | 1 | $39.95 | $39.95 |
| Adafruit | [Magnet door switch, tells the lift where the top is](https://www.adafruit.com/product/375) | 1 | $3.95 | $3.95 |
| Laser-cut shop | 33 aluminum and 2 Delrin plates, 20 shapes, 8.2 kg (estimate) | 1 | $320.00 | $320.00 |
| Electronics store | 4-pole 24 V relay and socket (estimate) | 1 | $14.00 | $14.00 |
|  | 4 transistors, 2 74HCT245, board, 5 A fuse and holder (estimate) | 1 | $15.00 | $15.00 |
|  | T plugs, 12 AWG wire, motor lead extensions (estimate) | 1 | $43.00 | $43.00 |
| Hardware store | 8 M8x20, 15 M8x25, 2 M8x30, 2 M8x60, 13 M8 nuts, 20 M8 and 16 M5 washers, 4 M4x20 (estimate) | 1 | $30.00 | $30.00 |
|  | 3/4 in bolts 4 1/2 and 4 in, thin nuts, wide washers (estimate) | 1 | $20.00 | $20.00 |
|  | M8 tap, 8.6 mm drill, threadlocker (estimate) | 1 | $30.00 | $30.00 |
|  | Plywood, 12 and 6 mm (estimate) | 1 | $15.00 | $15.00 |
|  | 2 straps, wood screws, M3 standoffs, rubber feet, 3 mm foam (estimate) | 1 | $25.00 | $25.00 |
| All stores | Shipping (estimate) | 1 | $160.00 | $160.00 |
| **Total** | | | | **$3,260.22** |

Two Maker Arm kits are $3,055 landed, with cameras, so base and arms together are $6,315.

## Cut list

- Two 1500 mm bars stay whole. Tap one end of each M8, 20 mm deep.
- The third 1500 mm bar gives three 494 mm.
- Two 1000 mm bars give 671, 265 and 40 mm each. Two give 550 and 418.3 mm each. One gives 550 and 139.5 mm.
- Drill the center bore of the two 40 mm pieces to 8.6 mm.
- Saw 6.5 mm off one leg of two gusset brackets.
- 33 aluminum plates, 2 Delrin and 4 plywood. One cutting file for each shape is in [base/out/cut](base/out/cut), with the thickness and the count in its name.

![Every cut plate, to scale](media/base/plates.png)

## Build it

What each step adds is in color.

| | |
|---|---|
| <img src="media/base/steps/01.jpg" width="400"><br>**1. Base frame.** Lay the two 550 mm side bars down and put the three 494 mm bars across the top, at 53.5, 174 and 479 mm from the front ends to the middle of each bar. One gusset on each side of every joint. The two sawn gussets go on the front of the front bar. Two 265 mm bars run between the middle and back bars, 180 mm apart. Both diagonals match to 1 mm.<br><br>Uses 16 gussets, 32 M8x16. | <img src="media/base/steps/02.jpg" width="400"><br>**2. Wheel plates, bearings, motors.** Bolt an outer and an inner plate to each end of both side bars, a bearing on each plate and a motor on its plate behind four 43 mm standoffs. Leave the side bar screws a little loose.<br><br>Uses 12 plates, 8 bearings, 4 motors, 16 standoffs, 32 M8x16, 64 M4x12, 16 M4x14. |
| <img src="media/base/steps/03.jpg" width="400"><br>**3. Axles.** Take the E-clips off the axles. Slide each one in through the outer bearing, then a 6 mm spacer and the collar under the side bar, then the inner bearing, a 2 mm spacer and the coupler. Push the collar against the inner bearing and clamp it. Square the axle to the side bar, then tighten the plates.<br><br>Uses 4 axles, 4 collars, 4 couplers, 4 spacers of each length. | <img src="media/base/steps/04.jpg" width="400"><br>**4. Wheels.** Bolt each hub to the outside of its wheel on the bench. Slide a 6 mm spacer and the wheel on and clamp the hub. Seen from above, the rollers of the four wheels make an X.<br><br>Uses 4 wheels, 4 hubs, 4 spacers, 16 M4x12. |
| <img src="media/base/steps/05.jpg" width="400"><br>**5. Mast.** Stand the two 1500 mm bars on the middle bar, 180 mm apart, tapped ends up. A 4-hole bracket outside each foot and a gusset behind.<br><br>Uses 2 bars, 2 4-hole brackets, 2 gussets, 12 M8x16. | <img src="media/base/steps/06.jpg" width="400"><br>**6. Stays and chain plates.** Two 671 mm stays run back and two 418 mm stays run out to the sides, each with a plate at both ends. The two chain plates go on the back of the mast, the tall one on the right. Check the mast is upright both ways.<br><br>Uses 4 bars, 10 plates, 45 M8x16. |
| <img src="media/base/steps/07.jpg" width="400"><br>**7. Rails.** One rail on the front of each mast bar, a screw in every second hole. Tighten one rail, run the blocks up and down, then tighten the other.<br><br>Uses 2 rails, 26 M5x20 with drop-in nuts. | <img src="media/base/steps/08.jpg" width="400"><br>**8. Back weights.** Now, while nothing on top can tip it. Both 25 lb plates on the back of the ballast plate.<br><br>Uses 1 plate, 2 weights, 4 M8x16, a 3/4 x 4 in bolt. |
| <img src="media/base/steps/09.jpg" width="400"><br>**9. Weight frame.** Build it on the bench and slide its two Delrin guides into the mast from the top. It moves freely with about 2 mm of play side to side. Tape the magnet to it.<br><br>Uses 5 plates, 6 gussets, 4 M8x20, 5 M8x25, 4 M5x30. | <img src="media/base/steps/10.jpg" width="400"><br>**10. Top.** Top bar, flat plate, back plate, the two pulley plates, shafts with a shim and a collar outside each block, pulleys, then the lift motor on its plate. Stick on the four rubber feet and the door switch.<br><br>Uses 5 plates, 2 gussets, 1 bar, 2 pulleys, the lift motor, 10 M8x16, 2 M8x20, 2 M8x25, 4 M5x16, 14 M4x12, 16 M4x14. |
| <img src="media/base/steps/11.jpg" width="400"><br>**11. Carriage, belt, chains.** Bolt the carriage plate to the four blocks, a washer under each screw, and the camera post to the plate. Run the belt over both pulleys and clamp each end folded on itself, at 3 N m. Set its length so the guides touch the top rubber feet when the arm centers are 346 mm off the floor. Hang the two cable chains.<br><br>Uses 2 plates, 1 bar, 16 M5x16, 4 M5x30, 2 M8x20. | <img src="media/base/steps/12.jpg" width="400"><br>**12. Shelves.** Left, right and middle. The two 40 mm pieces of bar stand on the side bars under the outer edges.<br><br>Uses 3 plywood shelves, 2 gussets, 4 64 mm standoffs, 8 M8x25, 2 M8x60, 2 M8x30, 2 M8x16, 4 M4x20. |
| <img src="media/base/steps/13.jpg" width="400"><br>**13. Power.** Battery on its foam under two straps. Converters, fuse block and relay on the shelves. Stop switch in the tall chain plate.<br><br>Uses wood screws, 2 straps. | <img src="media/base/steps/14.jpg" width="400"><br>**14. Upper deck.** Lift driver, both wheel drivers, the Pi and the Pico board.<br><br>Uses 1 plywood deck, 4 M4x14. |
| <img src="media/base/steps/15.jpg" width="400"><br>**15. Arms.** Rest the carriage on wood blocks at the bottom, then bolt on both arms.<br><br>Uses 8 M5x35. | <img src="media/base/steps/16.jpg" width="400"><br>**16. Hanging plates.** Last, with the carriage still on the blocks. Without the arms on, the plates would pull the carriage up.<br><br>Uses 4 7.5 lb plates, a 3/4 x 4 1/2 in bolt. |

Retighten the wheel plate screws after the first drive.

## What was tested

Every number here is from [base/results](base/results). The whole set is 6 scripts and takes 24 minutes.

### Fit

872 parts and 362 screws. 0 parts run into each other at 24 lift heights, or at 10 heights with the hanging weight pushed to each end of its play. Every screw passes through its holes with enough thread. Every screw can be reached by a key, and every nut by a wrench, at its turn in the build. Every part is held by something. 10 mistakes put in on purpose were all caught.

### Driving

![Forward, sideways and spin](media/base/drive.gif)

- Speeds come out within 3% of what was asked, at three floor grips.
- 10 turns in place end 0.8% short of the wheels' own count, and the middle stays within 1 mm.
- A 2 m square ends 1.7 mm from its start.
- A full stop from 0.7 m/s at 2 m/s2, arms up with 2 kg in each hand, leans it 0.1 degrees.
- It drives straight up and across 4 degree slopes.

### Door strips

![Over a 10 mm door strip](media/base/strip.gif)

| | Crosses | Stops |
|---|---|---|
| Nose first, 0.15 and 0.3 m/s | 6, 10 and 14 mm | |
| Sideways, 0.3 m/s | 2 mm | 4 mm |
| The left wheels up a square tile edge, 0.3 m/s | 2 and 4 mm | |

### Lift

![Lift with 2 kg in each hand](media/base/lift.gif)

The whole travel, up and down at 0.25 m/s. The motor has 2.1 N m at that speed and the belt may carry 1120 N.

| In each hand | Motor | Belt |
|---|---:|---:|
| nothing | 0.96 N m | 146 N |
| 1 kg | 0.69 N m | 168 N |
| 3 kg | 1.39 N m | 211 N |

### Power cut

![Power cut with 2 kg in each hand](media/base/power-cut.gif)

Worst motor numbers, with a third of the friction.

| In each hand | Fastest |
|---|---:|
| nothing | 10 mm/s, upward |
| 2 kg | 13 mm/s, downward |
| 3 kg | 637 mm/s, downward |

The 2 kg limit comes from this table.

### Push

![Pushed forward until it tips](media/base/push.gif)

Arm centers at 1.45 m, pushed at that height unless it says otherwise. Floor grip 0.7.

| Push | What happens |
|---|---|
| Forward, arms 0.6 m out with 2 kg each | tips at 129 N |
| Backward, arms folded and empty | tips at 135 N |
| To the left, 1 kg each | slides at 165 N |
| To the right, 1 kg each | slides at 177 N |
| Sideways, both arms reaching that way, 1 kg each | slides at 151 N |
| A door pulled at 0.9 m | slides at 231 N |

With the arms at 0.9 m it takes 203 N or more.

### Strength

51 of 51 checks pass. The tightest ones are below.

| Check | Got | Limit |
|---|---:|---:|
| Slowest shake, arms fully up | 4.05 Hz | 4 Hz or more |
| Arms fully up, moved by 50 N fore and aft | 2.24 mm | 2.5 mm |
| Motor shaft twist at stall | 92 MPa | 118 MPa |
| Belt clamp plate at 3 N m | 201 MPa | 276 MPa |
| Worst nut, front wheel on a 10 mm strip and shoved sideways | 1630 N | 2490 N |
| Wheel plate screw, worst of four, on a 10 mm strip | 721 N | 1100 N |
| Axle on a 10 mm strip | 127 MPa | 205 MPa |
| Lift motor, 3 kg in each hand | 1.29 N m | 2.1 N m |
| Pulley shaft at the hardest belt pull | 119 MPa | 205 MPa |
| Unevenness before a wheel hangs | 3.2 mm | 1.5 mm or more |

### Power

18 of 18 checks pass. Driving forward takes 5.8 A at 12 V, sideways 8.9 A, a 10 mm strip 35.4 A for a moment. Driving a third of the time, with the arms holding, a charge lasts about 4.6 hours.

### Reach

Two Maker Arms on the real mast, carriage, chains and wheels do 15 of 16 kitchen jobs with both hands, with a collision-free way in for each. The top cabinet shelf is 10 cm out of reach.

The full film is [media/base/base.mp4](media/base/base.mp4).

## Test it alone

Wood or plates stand in for the arms, 3.9 kg at each arm mount, more where a test says so.

1. Wheels off the ground, every motor both ways.
2. Drive, sideways, spin. Ten turns match the wheels' own count within 1%.
3. Lift from bottom to top and back at 0.25 m/s with 3.9, 5.9 and 6.9 kg on each side.
4. Power cut with 3.9 and 5.9 kg on each side. It creeps slower than 15 mm/s. Then pull the stop switch while it moves.
5. Push at 1.45 m with a luggage scale to 80 N from all four sides.
6. Over a 10 mm strip, nose first, at 0.15 m/s.

## Limits to write on the robot

- 2 kg in each hand when the lift is up.
- 10 lb plates instead of 7.5 lb for arms over 5 kg.
- Door strips nose first, up to 10 mm, 0.3 m/s or slower. Sideways only over lips of 2 mm or less.
- Slow down at 0.3 m/s2 or gentler, so the motors send little back into the 12 V line.
- Keep clear of the carriage. One belt carries it.

## What is assumed

Measure these on the real base and put them in the code.

| Number | Value | Where |
|---|---|---|
| Wheel rubber on the floor, sets the slowest shake | 500 N/mm a wheel | simulate.py, check_strength.py |
| Floor grip | 0.7, runs repeated at 0.5 and 0.9 | simulate.py |
| Rolling drag | 1.2% of the weight | simulate.py |
| Lift motor at 24 V | 2.1 N m at 180 rpm | simulate.py |
| Friction in the lift | 15 N, worst case 5 N | simulate.py |
| A bracket's stiffness | 15 kN/mm | check_strength.py |
| What one tight M8 holds before it slides | 1100 N | dims.py |
| Wheel load limit | the maker prints none, each carries 23 to 26 kg standing and up to 107 kg on a bump | results/simulate.txt |
| Arms holding still | 60 W each | check_power.py |
| Sizes marked est | see each line | dims.py |

## Files and commands

Needs [uv](https://docs.astral.sh/uv/). Every size is in `base/dims.py`, and nothing else needs editing to change one.

```bash
uv run python base/run_all.py
```

```bash
uv run python base/export.py
```

```bash
uv run python base/film.py
```

```bash
uv run python base/pictures.py
```

| File | What it does |
|---|---|
| base/dims.py | every size and weight |
| base/model.py | draws all 872 parts |
| base/check_fit.py | collisions, holes, threads, tools, play, planted mistakes |
| base/check_strength.py, base/fea.py | frame as bars, plates as meshed solids, shafts, bearings, belt, screws |
| base/check_reach.py | the 16 kitchen jobs around the real base |
| base/simulate.py, base/mecanum.py | driving, strips, lift, power cut, pushes, with real rollers |
| base/check_power.py | battery, converters, wires, pins |
| base/run_all.py | runs all the checks, saves what they print in base/results |
| base/export.py | base/out/base.step, a cutting file for each plate, the cut list and counts |
| base/film.py | media/base/base.mp4 |
| base/pictures.py, base/look.py | every picture and clip on this page |
| frame/ | the arm comparison, reach and tipping tests the base came from |
| research/ | notes on arms, bodies, tasks and papers |
| media/ | pictures and videos |
