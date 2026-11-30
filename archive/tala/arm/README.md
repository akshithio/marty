# Tala arm

One arm costs about $329 when you build two, and it holds 2.27 kg straight out, 0.64 m from the shoulder, on ten $13.99 servos. It has six joints and a gripper, weighs 3.35 kg, reaches all 16 kitchen jobs with both hands, and prints on a 220 mm printer. The pair is $657.09 against $2,526.94 for two Seeed reBot B601-RS kits.

![Lifting 2 kg and holding it straight out](../../../media/tala/arm/lift.gif)
![Opening a drawer](../../../media/tala/arm/drawer.gif)

It is drawn and checked on the computer. The first real one is still to be built.

## At a glance

| | |
|---|---|
| Price of one arm, bought alone | $401.02, 28% of it estimated |
| Price of the pair | $657.09, 18% of it estimated, 26% of two reBot kits |
| The pair without its 12 V power parts | $607.09 |
| Holds all day, hand straight out | 2.27 kg everything level (2.08 if the arm comes out 15% heavier), 2.58 kg in the middle pose |
| Holds at the 16 kitchen jobs | 2.50 kg at the hardest (back of the counter), 2.85 kg in the middle |
| Weight moving up and down | 1.73 kg, of 3.35 kg in all |
| Lengths | 300 mm upper arm, 240 mm forearm, 112 mm to the middle of the grip, so it reaches 0.70 m from the turning axis |
| Joints | turn ±105°, lift 100° up and 58° down, elbow 15 to 138°, roll ±170°, wrist ±95°, hand ±170° |
| Hand speed | 0.23 m/s up with nothing in it, 0.18 at the rated load, 0.40 sideways |
| Steady pull at a handle | 40 N in the middle pose, 60 in the best tenth. 82 and 119 for two seconds |
| Gripper | opens 78 mm, 41 N at each finger all day, 6.7 kg by friction alone with rubber at 0.8 (estimate) |
| Play at the hand | 2.1 mm sideways and 2.2 mm up and down under load |
| Sinks with 2 kg straight out | 15.4 mm, the same every time |
| Reach on Tala's base | 96.3% of 34 places with one hand and 95.2% with both, 16 of 16 jobs with both hands |
| Printed | 33 pieces of 21 shapes, 1.51 kg of PETG, about 60 h |
| Other parts | 29 bought, 7 cut, 125 screws, 27 nuts and washers, 8 shims |

![The arm](../../../media/tala/arm/arm.jpg)
![The arm from behind](../../../media/tala/arm/back.jpg)

## How it works

Every joint is a small servo slowed down by one pair of printed gears. All nine pinions are the same 16 tooth part, bolted to the servo's horn.

| Joint | Servos | Gears | Holds all day | Speed, nothing in the hand |
|---|---|---|---|---|
| turn | 2 | 64 to 16, 4:1 | 7.45 N m | 57 deg/s |
| lift | 2 | 88 to 16, 5.5:1 | 10.24 N m | 42 deg/s |
| elbow | 2 | 88 to 16, 5.5:1 | 10.24 N m | 42 deg/s |
| roll | 1 | 40 to 16, 2.5:1 | 2.33 N m | 92 deg/s |
| wrist | 1 | 52 to 16, 3.25:1 | 3.03 N m | 71 deg/s |
| hand | 1 | none | 0.98 N m | 229 deg/s |
| gripper | 1 | rack and pinion | 41 N a finger | |

- The elbow's two servos sit at the shoulder. They turn a big gear with a pin 40 mm out, and a threaded rod carries that to the forearm. The rod stays parallel to the upper arm, so the forearm's weight reaches the turning head through the rod and the lift servos carry only the upper arm and what hangs at the elbow. That is worth 1.66 kg straight out against motors at the elbow.
- Two servos on one gear push a little against each other, which takes up the gap in the teeth. It cuts sideways play at the hand from 7.1 to 2.1 mm.
- Every joint turns in ball bearings on both sides, so a servo only carries the push of its own teeth. Printed caps hold the shafts in.
- The bracket bolts to the same four screws as any arm on Tala's base, with the turning axis 62.5 mm behind the base's front edge and the lift axis 120 mm above the middle of the screws. Left and right arms are the same parts.

| Shoulder, cut across | Turning shaft, cut along |
|---|---|
| ![shoulder](../../../media/tala/arm/cut-shoulder.png) | ![turn](../../../media/tala/arm/cut-turn.png) |

| Elbow, from above | Wrist and hand, from above |
|---|---|
| ![elbow](../../../media/tala/arm/cut-elbow.png) | ![hand](../../../media/tala/arm/cut-hand.png) |

![Sizes in mm](../../../media/tala/arm/drawing.png)
![Every part, pulled apart](../../../media/tala/arm/exploded.jpg)

## What changed from the first idea

The first idea was 300, 240 and 150 mm, springs carrying the arm and 1 kg, a belt to the elbow, and ten servos with one on the turn and two on the wrist.

- **Springs are gone.** The arm came out at 1.73 kg moving instead of up to 2.65, so bigger gears on the same servos already hold 2.27 kg. A spring on the lift ($13.52, Century 5599) gives 2.39 kg at 4:1 for $15 and eight more parts an arm.
- **A rod instead of the belt.** It saves about $9 an arm (estimate), a tensioner and a 95 mm pulley at the elbow, and it gives as little, 2.1 mm under 2 kg against 2.1 for the belt. The elbow then bends one way only, which costs 0.6 and 0.5 points of the 34 places.
- **The second wrist servo moved to the turn.** One servo on the turn leaves 7.1 mm of sideways play and two leave 2.1, and two pull 40 N against 33. The wrist holds its load with one servo at 3.25:1.
- **Lift and elbow at 5.5:1 instead of 3:1**, roll 2.5:1 instead of 3:1.
- **The hand is 112 mm instead of 150 mm**, with the servo inside the wrist, so it holds more and turns tighter.

Every way of building it was run through the same sums. Extra is for one arm against this one. Worst is with the arm 15% heavier and, where there are springs, 25% weak and 25% strong. Holds are in kg.

| Way | Extra | Straight out | worst | Hardest job | worst | Pull, N | Speed up, m/s | Play sideways, mm | Play up and down, mm | |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| as built, no spring, link elbow | $0 | 2.27 | 2.08 | 2.50 | 2.36 | 40 | 0.18 | 2.1 | 3.5 | meets all |
| coil spring on the lift, lift 4:1 | +$15 | 2.39 | 2.31 | 2.70 | 2.63 | 38 | 0.20 | 2.1 | 4.0 | meets all |
| coil spring on the lift, lift 5.5:1 | +$15 | 2.39 | 2.31 | 2.70 | 2.63 | 44 | 0.18 | 2.1 | 3.5 | meets all |
| no spring, lift 4:1 | $0 | 1.32 | 1.14 | 1.52 | 1.34 | 29 | 0.20 | 2.1 | 4.0 | falls short on stretched, jobs |
| no spring, lift 5:1 | $0 | 1.95 | 1.77 | 2.21 | 2.03 | 38 | 0.19 | 2.1 | 3.7 | falls short on stretched |
| no spring, lift 6.5:1 | $0 | 2.39 | 2.31 | 2.70 | 2.63 | 44 | 0.17 | 2.1 | 3.3 | meets all |
| the proposal: springs on both carry the arm and 1 kg, turn one servo at 2, lift and elbow 3, two wrist servos at 2.5 | +$31 | 2.62 | 2.14 | 2.80 | 2.25 | 16 | 0.34 | 14.2 | 4.4 | falls short on side play |
| the proposal without its springs | $0 | 0.68 | 0.50 | 0.84 | 0.66 | 15 | 0.34 | 14.2 | 4.4 | falls short on stretched, jobs, side play |
| springs on both, lift and elbow 3, the rest as built | +$31 | 2.58 | 2.14 | 2.79 | 2.25 | 20 | 0.34 | 2.1 | 5.3 | falls short on play up and down |
| springs on both, ratios as built | +$31 | 2.58 | 2.56 | 3.37 | 3.35 | 42 | 0.18 | 2.1 | 3.5 | meets all |
| counterweight, 2 kg at 120 mm behind the shoulder | +$6 | 2.39 | 2.31 | 2.70 | 2.63 | 43 | 0.18 | 2.1 | 3.5 | meets all |
| elbow motors at the elbow | -$4 | 0.61 | 0.46 | 0.74 | 0.59 | 46 | 0.19 | 2.1 | 3.5 | falls short on stretched, jobs |
| elbow motors at the elbow, lift 8:1 | -$4 | 1.34 | 1.19 | 1.54 | 1.39 | 53 | 0.15 | 2.1 | 3.1 | falls short on stretched, jobs |
| one servo at the lift | -$14 | 0.53 | 0.34 | 0.67 | 0.49 | 16 | 0.18 | 2.1 | 6.9 | falls short on stretched, jobs, play up and down |
| one servo at the lift with the coil spring | +$1 | 2.39 | 1.76 | 2.59 | 1.89 | 27 | 0.18 | 2.1 | 6.9 | falls short on stretched, jobs, play up and down |
| one servo at the elbow | -$14 | 0.91 | 0.83 | 1.08 | 0.99 | 35 | 0.18 | 2.1 | 5.4 | falls short on stretched, jobs, play up and down |
| one servo at the turn | -$14 | 2.27 | 2.08 | 2.50 | 2.36 | 33 | 0.18 | 7.1 | 3.5 | falls short on side play |
| one servo everywhere | -$42 | 0.53 | 0.34 | 0.67 | 0.49 | 16 | 0.18 | 7.1 | 8.7 | falls short on stretched, jobs, side play, play up and down |
| two servos at the wrist bend | +$14 | 2.27 | 2.08 | 2.50 | 2.36 | 40 | 0.18 | 2.1 | 2.5 | meets all |
| elbow 4:1 | $0 | 1.59 | 1.50 | 1.83 | 1.74 | 37 | 0.22 | 2.1 | 3.8 | falls short on stretched, jobs |
| bend 2.5:1 | $0 | 1.95 | 1.92 | 2.46 | 2.33 | 40 | 0.18 | 2.1 | 3.9 | falls short on stretched |

Springs on both joints with lift and elbow at 3:1 move the hand at 0.34 m/s instead of 0.18, for $31 more an arm, and pull 20 N instead of 40. It is the one change worth keeping in mind if the arm feels slow.

| Lengths, upper arm and forearm | 34 places, one hand | both hands |
|---|---:|---:|
| as built, 300 and 240 mm | 96.3% | 95.2% |
| elbow bending both ways, as a belt would allow | 96.9% | 95.7% |
| 270 and 240 | 95.4% | 94.4% |
| 260 and 220 | 93.6% | 92.5% |
| 240 and 200 | 86.2% | 85.7% |
| 330 and 270 | 97.4% | 96.4% |

## Parts list

Quantities come from the drawing. Pages were read on Nov 30, 2026. No cart was made, so shipping and sales tax are estimates or left out. WowRobo's price has tax in it.

| | Part | Uses, one arm | Buy for one | Cost | Buy for two | Cost | Price read |
|---|---|---:|---:|---:|---:|---:|---|
| **Servos** | STS3215 C018, 12 V, 10 pack, with M2 screws and leads | 10 | 1 | $139.90 | 2 | $279.80 | page, [WowRobo](https://shop.wowrobo.com/products/feetech-sts3215-servo-12v-30kg-high-torque-servo-for-so-arm100) |
|  | Bus Servo Adapter (A), USB | 1 | 1 | $4.99 | 2 | $9.98 | page, [Waveshare](https://www.waveshare.com/bus-servo-adapter-a.htm) |
|  | 300 mm 3 wire extension leads | 6 | 6 | $6.00 | 12 | $12.00 | estimate |
| **Turning** | 608 bearings, 2 | 8 | 4 | $15.96 | 8 | $31.92 | page, [goBILDA](https://www.gobilda.com/1600-series-non-flanged-ball-bearing-8mm-id-x-22mm-od-7mm-thickness-2-pack/) |
|  | 688 bearing | 2 | 2 | $2.10 | 4 | $4.20 | page, [Maker Store](https://makerstore.cc/product/us-bear-688z/) |
|  | 625 bearing | 2 | 2 | $4.00 | 4 | $8.00 | page, [Maker Store](https://makerstore.cc/product/ball-bearing-625-2rs/) |
|  | 6805 bearing | 1 | 1 | $3.00 | 2 | $6.00 | estimate |
|  | KFL001 flange bearing, 12 mm, sold as KFL12 | 2 | 2 | $4.00 | 4 | $8.00 | page, [Maker Store](https://makerstore.cc/product/us-bear-kfl12/) |
|  | LM8UU slide | 2 | 2 | $4.40 | 4 | $8.80 | page, [Maker Store](https://makerstore.cc/product/us-bear-lm8uu/) |
|  | 12 mm stainless shaft, 150 mm | 1 | 1 | $5.29 | 2 | $10.58 | page, [goBILDA](https://www.gobilda.com/stainless-steel-round-shafting) |
|  | 8 mm stainless shaft, 300 mm, cut in three | 3 | 1 | $6.49 | 2 | $12.98 | page, [goBILDA](https://www.gobilda.com/stainless-steel-round-shafting) |
|  | 8 mm stainless shaft, 150 mm, for the fingers | 1 | 1 | $4.29 | 2 | $8.58 | page, [goBILDA](https://www.gobilda.com/stainless-steel-round-shafting) |
|  | shims 8 mm inside, 1 mm thick | 8 | 8 | $2.80 | 16 | $5.60 | page, [Maker Store](https://makerstore.cc/product/washer-12x8x1mm/) |
| **Body** | PETG, 1 kg | 1.74 kg | 2 | $33.98 | 4 | $67.96 | page, [Anycubic](https://store.anycubic.com/products/petg-filament-mix-match-deal) |
|  | 1 in square aluminum tube, 1/16 in wall, 3 ft | 1 | 1 | $12.00 | 1 | $12.00 | estimate, Hardware store |
|  | M8 threaded rod, 1 m | 1 | 1 | $4.00 | 1 | $4.00 | estimate, Hardware store |
|  | rubber sheet for the finger pads | 2 | 1 | $4.00 | 1 | $4.00 | estimate |
|  | grease, zip ties |  | 1 | $6.00 | 1 | $6.00 | estimate |
| **Screws** | M3x6 button, 10 | 2 | 1 | $1.00 | 1 | $1.00 | page, [Maker Store](https://makerstore.cc/product/screws-m3-bh-10pc/) |
|  | M3x8 button, 10 | 12 | 2 | $2.40 | 3 | $3.60 | page, [Maker Store](https://makerstore.cc/product/screws-m3-bh-10pc/) |
|  | M3x10 button, 10 | 2 | 1 | $1.50 | 1 | $1.50 | page, [Maker Store](https://makerstore.cc/product/screws-m3-bh-10pc/) |
|  | M3x20 button, 10 | 36 | 4 | $8.80 | 8 | $17.60 | page, [Maker Store](https://makerstore.cc/product/screws-m3-bh-10pc/) |
|  | M4x16 cap | 2 | 2 | $0.40 | 4 | $0.80 | page, [Maker Store](https://makerstore.cc/product/bolt-m4-cap-1pc/) |
|  | M4x20 cap | 5 | 5 | $1.00 | 10 | $2.00 | page, [Maker Store](https://makerstore.cc/product/bolt-m4-cap-1pc/) |
|  | M4x25 cap | 8 | 8 | $2.00 | 16 | $4.00 | page, [Maker Store](https://makerstore.cc/product/bolt-m4-cap-1pc/) |
|  | M5x16 cap | 1 | 1 | $0.15 | 2 | $0.30 | page, [Maker Store](https://makerstore.cc/product/bolt-m5-cap-1pc/) |
|  | M5x20 cap | 4 | 4 | $0.80 | 8 | $1.60 | page, [Maker Store](https://makerstore.cc/product/bolt-m5-cap-1pc/) |
|  | M5x25 cap | 1 | 1 | $0.25 | 2 | $0.50 | page, [Maker Store](https://makerstore.cc/product/bolt-m5-cap-1pc/) |
|  | M5x35 cap | 4 | 4 | $1.32 | 8 | $2.64 | page, [Maker Store](https://makerstore.cc/product/bolt-m5-cap-1pc/) |
|  | M5x45 cap | 4 | 4 | $1.40 | 8 | $2.80 | page, [Maker Store](https://makerstore.cc/product/bolt-m5-cap-1pc/) |
|  | M5 set screws, 8 and 12 mm | 2 | 2 | $0.30 | 4 | $0.60 | page, [Maker Store](https://makerstore.cc/product/screws-m5-set-p-1pc/) |
|  | M5 nuts, 10, set screw nuts included | 12 | 2 | $2.50 | 3 | $3.75 | page, [Maker Store](https://makerstore.cc/product/m5-nut-pack-of-10/) |
|  | M8x16 and M8x25 button, M8 nuts, M4 nuts, M5 washers | 19 | 1 | $9.00 | 1 | $9.00 | estimate, Hardware store |
| **Power** | 48 V to 12 V, 40 A, one for both arms | 1 | 1 | $38.00 | 1 | $38.00 | page, [DayGreen](https://www.daygreen.com/products/36v-48v-to-12v-40a-480w-dc-dc-step-down-converter-voltage-regulator) |
|  | 16 AWG wire, two 15 A fuses and holders, one 1000 uF capacitor an arm |  | 1 | $12.00 | 1 | $12.00 | estimate |
| **Shipping** | all the stores that charge it |  | 1 | $55.00 | 1 | $55.00 | estimate |
| | **Total** | | | **$401.02** | | **$657.09** | |

- One arm bought alone is $401.02, $290.02 of it read on the stores' pages and $111.00 estimated.
- The pair is $657.09, $537.09 read and $120.00 estimated (18%).
- With the servos from [Seeed](https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html) at $22.00 each the pair is $817.29.

## Print list, one arm

PETG, 0.2 mm layers, 4 walls, a third filled, weighed from the drawing. The STL files in [out/print](out/print) already lie the way they print, with gears flat so the layers run across the teeth. The pair takes 3.02 kg and about 120 h at 25 g an hour.

| Part | Count | g each | h each | Size, mm, last is tall | Supports |
|---|---:|---:|---:|---|---|
| bracket | 1 | 284 | 11.4 | 142 x 138 x 137 | some |
| pinion | 9 | 8.3 | 0.3 | 27 x 27 x 19 | none |
| floor | 1 | 139.7 | 5.6 | 118 x 99 x 42 | some |
| cheek l | 1 | 92.4 | 3.7 | 101 x 24 x 149 | some |
| cap | 4 | 0.6 | 0 | 12 x 25 x 2 | none |
| cheek r | 1 | 92.4 | 3.7 | 101 x 24 x 149 | some |
| tie | 1 | 28.6 | 1.1 | 15 x 81 x 30 | none |
| hub | 1 | 189.9 | 7.6 | 159 x 135 x 46 | some |
| tongue | 1 | 59 | 2.4 | 31 x 34 x 106 | some |
| crank gear | 1 | 131.3 | 5.3 | 135 x 135 x 29 | some |
| eye | 2 | 6.1 | 0.2 | 43 x 29 x 12 | some |
| elbow spacer | 1 | 0.8 | 0 | 11 x 11 x 16 | none |
| fork | 1 | 95.3 | 3.8 | 63 x 77 x 132 | some |
| roll gear | 1 | 34 | 1.4 | 63 x 63 x 16 | none |
| yoke | 1 | 87.6 | 3.5 | 75 x 52 x 117 | some |
| collar | 1 | 3 | 0.1 | 23 x 23 x 9 | none |
| cradle | 1 | 60.3 | 2.4 | 66 x 81 x 61 | some |
| palm | 1 | 61.2 | 2.4 | 152 x 56 x 64 | some |
| cover | 1 | 3.4 | 0.1 | 38 x 50 x 2 | none |
| finger l | 1 | 26.1 | 1 | 74 x 75 x 38 | some |
| finger r | 1 | 32.7 | 1.3 | 103 x 75 x 49 | some |

## Cut list, one arm

| Part | From | mm |
|---|---|---:|
| turn shaft | 12 mm rod | 120 |
| lift shaft | 8 mm rod | 95 |
| tube | 1 in tube | 242 |
| link rod | M8 threaded rod | 272 |
| elbow shaft | 8 mm rod | 62.5 |
| roll shaft | 8 mm rod | 105 |
| grip rod | 8 mm rod | 150 |

The tube gets 5.2 mm holes 12, 52, 194 and 228 mm from its shoulder end, through both walls. [out/cut](out/cut) has it as a drawing. A hacksaw and a file do all of it, and the printed hub and tongue work as drill guides.

## Build

You need a drill with a 5 mm bit, a hacksaw, a file, hex keys of 2, 2.5, 3, 4 and 5 mm, a small Phillips driver and a vise for pressing bearings. Give the servos their numbers and center them before they go in. Grease every gear.

| | |
|---|---|
| ![1](../../../media/tala/arm/steps/01.jpg) | **1. Bracket.** Bolt the two flange bearings under its plates with four M5x20. Hang the two turn servos with four M2 each and bolt a pinion on each horn with four M3x20. |
| ![2](../../../media/tala/arm/steps/02.jpg) | **2. Head.** Put two servos and their pinions on each cheek. Clamp the 120 mm shaft in the floor, 1 mm below the top of its collar, with an M4x20. Bolt the cheeks on from below with four M4x25 and two M4x16, and the tie across the back with four M4x20. |
| ![3](../../../media/tala/arm/steps/03.jpg) | **3. Big gear and link.** Press two 608s in the gear and one in each eye. Screw the threaded rod into both eyes until the bearings are 300.0 mm apart, which the rod's own thread holds. Bolt the near eye to the gear's pin with the M8x25. |
| ![4](../../../media/tala/arm/steps/04.jpg) | **4. Roll gear.** Bolt it to the yoke with four M4x25, push the 105 mm shaft in and lock it with the M5x12 set screw. |
| ![5](../../../media/tala/arm/steps/05.jpg) | **5. Fork.** Hang the roll servo and its pinion, press in two 688s, push the roll shaft through and lock the collar with the M5x8 set screw so it turns with no slack. Bolt the far eye on with the M8x16. |
| ![6](../../../media/tala/arm/steps/06.jpg) | **6. Wrist.** Bend servo and pinion in the yoke. Press the 6805 and the hand servo in the cradle, the 625s in the yoke, and join them with the M5x25 and M5x16. |
| ![7](../../../media/tala/arm/steps/07.jpg) | **7. Palm.** Bolt it to the hand servo's horn with four M3x8. Hang the grip servo and its pinion. |
| ![8](../../../media/tala/arm/steps/08.jpg) | **8. Fingers.** Press a slide in each, run the 150 mm rod through both and pinch it with two M3x6. Mesh both racks with the fingers shut, then the cover with two M3x10. Glue on the pads. |
| ![9](../../../media/tala/arm/steps/09.jpg) | **9. Upper arm.** Press two 608s in the hub and two in the tongue. Slide both on the tube and bolt through with four M5x35. |
| ![10](../../../media/tala/arm/steps/10.jpg) | **10. Elbow.** Fork over the tongue with two shims on the left and the spacer on the right. Push the 62.5 mm shaft through and close it with two caps. |
| ![11](../../../media/tala/arm/steps/11.jpg) | **11. Shoulder.** Hold the arm and the big gear between the cheeks with two shims at each of the three gaps, push the 95 mm shaft through and close it with two caps. |
| ![12](../../../media/tala/arm/steps/12.jpg) | **12. On the base.** Screw the bracket to the panel with four M5x45, drop the head's shaft through both bearings and tighten their set screws. |

Then set every servo's torque limit to 70% of stall and the two elbow servos to 50%, its temperature limit to 70 C, and its overload cutout to 2 s. Give the second servo of each pair a target a few steps off the first so the two lean on each other.

## Wiring

One USB adapter drives all ten servos on one wire, numbered 1 to 10 from the turn to the gripper. 12 V comes from one 48 to 12 V converter for both arms with a 15 A fuse for each, over 16 AWG to the shoulder and a second 16 AWG feed into the elbow. A 1000 uF capacitor sits at each shoulder.

## What was tested

[run_all.py](run_all.py) runs everything and keeps what each script printed in [results](results). 190 checks, all pass.

| What | Result |
|---|---|
| Goes together, [check_fit](results/check_fit.txt) | 221 parts, 0 overlaps in six poses, 0 screws with a problem, a tool reaches every screw in build order, 14 of 14 planted mistakes caught |
| Moves, same file | every joint clear over its whole range, 18 of 1200 random poses (2%) hit itself |
| Holds, [check_torque](results/check_torque.txt) | 2 kg straight out in 100% of 171 places. Straight out and level it uses 92% of the lift's rating, 85% of the elbow's and 79% of the wrist's with 2 kg |
| The 16 kitchen jobs, same file | least 2.50 kg at the back of the counter (2.37 if 15% heavier), 5.0 off the floor, 2.8 in the sink, 2.8 pouring into a pot, 2.7 on the top shelf. For an hour at 1.5 times rated, 4.20 |
| Pull, same file | 40 N steady in the middle pose and 60 in the best tenth, against 14.6 N for the middle drawer and 26.9 N for a stiff one. 119 N for two seconds against 68.8 N for a stiff oven |
| Pouring, same file | turns a full half gallon carton held 4 cm off its middle with 1.31 times the torque it takes |
| Strength, [check_strength](results/check_strength.txt) | 76 checks pass. The printed part closest to its limit is the tongue at 14 of 25 MPa across the layers. Pushed sideways with 23 N, as hard as the turn servos push back, the yoke is closest at 10.4. The link carries 505 N in the worst pose. 4 of 4 planted mistakes are caught |
| Stiffness, same file | sinks 15.4 mm under 2 kg straight out, 1.3 N/mm. Most of it is in the head, the bracket and the fork. Sideways the printed parts give 12.0 mm for 23 N |
| Play, same file | 2.1 mm sideways, 2.2 mm up and down likely and 4.1 at most, 1.1 mm of roll at the finger tips |
| Other ways, [check_layout](results/check_layout.txt) | 21 ways of building it and 6 lengths and elbows |
| Reach, [check_reach](results/check_reach.txt) | 96.3% and 95.2% of 34 places, 16 of 16 jobs with both hands and the path there and back, the same for the right arm |
| Power, [check_power](results/check_power.txt) | 3.2 A holding 2 kg straight out, 4.4 A working, 12.5 A at the hardest move, 17.8 A if every servo pushed at its limit. 10.92 V left at the hand. 202 rounds of reading and writing a second |
| Heat, same file | lift servos at 37 C after an hour holding 2 kg straight out, the grip servo at 38 C squeezing at its rating |
| Moving, [simulate](results/simulate.txt) | 31 checks pass. With 1 kg the hand reaches 0.21 m/s up, 0.21 out and 0.36 sideways. A 26.9 N drawer takes 47% of what the elbow is set to and a 68.8 N oven door 70% |

## Limits

- It moves at about 0.2 m/s up and down and 0.3 to 0.4 sideways.
- It sinks when the power goes. Straight out with nothing the hand takes 0.93 s to drop 0.30 m and reaches 0.86 m/s, with 2 kg 0.48 s and 1.55 m/s. Lower it onto something before switching off.
- If the link breaks the forearm swings down free and the hand reaches 2.78 m/s. The upper arm stays up.
- The elbow stops 15 degrees short of straight and bends one way. Full reach straight ahead is 0.70 m from the turning axis.
- Sideways it pushes 15 N all day in the middle pose, and the head's printed parts twist the most, 6.23 mm at the hand for 23 N.
- The teeth reach 47 MPa of PETG's 45 at full stall, so the 70% limit has to stay set. The elbow's 50% keeps its bearing at 1330 N of 1370.
- Each servo stops 0.3 to 2.6 degrees short of its target under load. The gears divide that by up to 5.5 and the computer has to add the rest back from the angles the servos report.
- Places it gets less than fully, with one hand and with both, in %: floor, open 100 and 67, base cabinet, two shelves 84 and 80, oven, rack in 50 and 50, fridge shelves 97 and 97, bed 88 and 88, bookcase 97 and 97, top-load washer 58 and 58.

## What is assumed

| Number | Where it is from |
|---|---|
| 10 kg cm rated, 30 kg cm stall | Seeed's page for the STS3215 C047 12 V |
| 45 rpm, 0.2 A idle, 2.7 A stall, 11 kg cm an amp | Waveshare's page for the ST3215 |
| play 1.30 deg for one servo under load and 0.67 for two coupled | HardwareX e00767 (2026), one unit of each |
| holds 15 kg cm for an hour at 48 C | Robonine's bench page |
| 0.7 mm repeat with two servos a joint | AhaRobot's paper |
| gears pass on 95% | estimate for greased printed gears |
| PETG 45 MPa along the layers, 25 across, 1900 MPa stiff, and 1.5 times weaker and softer for the infill | estimate |
| servo friction 0.052 N m and rotor 0.028 kg m2 at the horn | published fits of the STS3215, estimate for this unit |
| servo body sizes | AhaRobot's STEP file. Print one servo seat first and try it |
| WowRobo's servos come with a horn, M2x6 screws and a lead each, leads of 26 AWG | estimate |
| shipping, tube, threaded rod, 6805, pads, leads, wire, fuses | estimate, marked in the list |
| flange bearing sizes and loads, bearing clearance 0.015 mm, 12 g of cable a servo | estimate |
| opening forces of drawers and doors | [research/idea-alohamini2-and-doors.md](../../../ref/research/idea-alohamini2-and-doors.md) |
| print time | 25 g an hour, estimate |

## Files

| File | What it does |
|---|---|
| [dims.py](dims.py) | every size, and where it comes from |
| [model.py](model.py) | every part, drawn |
| [links.py](links.py) | weights, the arm as a URDF, the torque each motor holds |
| [check_fit.py](check_fit.py) | overlaps, range, screws, tools, teeth, planted mistakes |
| [check_torque.py](check_torque.py) | holding, speed, pull, the 16 jobs |
| [check_strength.py](check_strength.py), [fea.py](fea.py) | loads, stress, stiffness, play |
| [check_layout.py](check_layout.py) | springs, counterweight, belt, fewer servos, other gears and lengths |
| [check_reach.py](check_reach.py) | 34 places and 16 jobs on Tala's base |
| [check_power.py](check_power.py) | amps, wires, bus, heat |
| [simulate.py](simulate.py) | the arm moving under its servos |
| [bom.py](bom.py) | the parts list |
| [export.py](export.py) | [out/arm.step](out/arm.step), [out/print](out/print), [out/cut](out/cut) |
| [pictures.py](pictures.py), [look.py](look.py) | everything in [media](../../../media/tala/arm) |
| [run_all.py](run_all.py) | all of it, into [results](results) |
