# Shopping (instinct shopping)

Scope for what to buy online. Nothing is ordered. Carts are saved per supplier and progress is logged in the PR comments.

Left out on purpose:

- Cut and print parts (aluminum bar cuts, plywood panels, the 31 printed parts). Only the filament to print them is bought.
- Hardware store items: 1/2 in plywood and glue, M4/M5/M6 screws, nuts, washers and wood screws, 8 bricks and cam/battery straps.
- Shipping: comes from each cart, replaces the README estimate.

## Online parts, by supplier (README prices, Nov 30 2026)

| Supplier | Part | Qty | README cost |
|---|---|---|---|
| WowRobo | STS3215 servo 12 V 30 kg, pack of 10 | 2 | $279.80 |
| WowRobo | STS3215 servo, single | 6 | $95.94 |
| Waveshare | Servo Driver with ESP32 | 2 | $30.78 |
| Waveshare | ESP32-S3 board | 2 | $19.98 |
| AliExpress | MGN7C 200 mm rail and block (item 3256802330641420) | 4 | $51.32 |
| AliExpress | second MGN7C block per rail | 4 | $24.28 |
| AliExpress | AXK2035 thrust bearings with washers, 10 | 1 | $10.05 |
| AliExpress | CANable USB to CAN adapter | 1 | $9.45 |
| Elegoo | PETG-CF filament 1 kg | 2 | $37.98 |
| Logitech | C270 webcam | 3 | $59.97 |
| Adafruit | USB hub, 4 ports (product 2998) | 2 | $9.90 |
| VEVOR | 2040 bar, 5 x 1500 mm | 1 | $98.90 |
| VEVOR | 15 mm rails 2 x 1500 mm with 4 blocks | 1 | $107.90 |
| VEVOR | 36 V 8 Ah battery with charger | 1 | $90.90 |
| RobotDigg | NEMA 23 motor 112 mm | 2 | $56.00 |
| RobotDigg | DM542 driver | 2 | $36.00 |
| RobotDigg | 5M 15 mm belt, 10 m | 1 | $36.00 |
| RobotDigg | 5M 14T pulley | 2 | $5.60 |
| RobotDigg | 5M 16T idler | 2 | $5.60 |
| Pololu | NEMA 23 steel L bracket (2258) | 2 | $19.90 |
| Gotrax | Edge hoverboard | 1 | $98.00 |
| SEQURE | ODESC 3.6 | 1 | $59.99 |
| Zoro | 3 in swivel caster | 2 | $17.50 |
| DayGreen | 36 V to 12 V 40 A converter | 1 | $30.00 |
| Friday Parts | stop switch 48 V 125 A | 1 | $24.15 |
| PiShop | Raspberry Pi 5, 4 GB (out of stock, see below) | 1 | $110.00 |
| PiShop | 32 GB card | 1 | $19.95 |

Small items the README only estimates (no link): M2/M3 screws, nuts and brass inserts ($30), USB-C cables and 12 V leads ($22), T-nuts ($26), bottom switches, feet, rubber, grease ($10), 22 nF capacitors ($2), fuses, wire, plugs, terminal blocks, 12 V to 5 V ($56).

## Status

Nothing is ordered. Last cart readings, Nov 30 2026 (about 10:57 PM EST). "Total" includes the shipping, tax or tariff the cart showed. Not a final price: shipping is missing on 11 carts, tax on 15, and duty is not shown on RobotDigg or the AliExpress China-warehouse lines.

| Cart | Items | Shipping | Tax / tariff | Total | Missing |
|---|---|---|---|---|---|
| AliExpress (52 lines) | $306.05 | $62.20 | not shown | $368.25 | tax, duty |
| WowRobo (26 servos) | $370.74 | at checkout | not shown | $370.74 | shipping, tax |
| VEVOR | $259.94 | free | not shown | $259.94 | tax |
| RobotDigg | $139.20 | at checkout | not shown | $139.20 | shipping, duty, tax; quote request open |
| CanaKit (Pi 5 4 GB) | $110.00 | at checkout | not shown | $110.00 | shipping, tax |
| Gotrax | $98.00 | free | not shown | $98.00 | tax |
| Zoro (2 casters, grease, 2 busbars) | $68.27 | free (over $50) | $4.78 est. tax | $73.05 | none shown |
| Logitech (3 x C270) | $59.97 | at checkout | not shown | $59.97 | shipping, tax |
| SEQURE (ODESC 3.6) | $59.99 | at checkout | not shown | $59.99 | shipping, tax |
| Waveshare | $49.96 | TBD | not shown | $49.96 | shipping, tax |
| DigiKey (2 x 03540904ZXGY) | $32.54 | $8.49 FedEx Ground ($4.99 USPS Ground offered) | $2.44 est. tariff | $43.47 | tax |
| Newark (fuses and ATO holders) | $33.23 (duties included) | $9.99 | included | $43.22 | tax |
| DayGreen (US variant) | $38.00 | at checkout | not shown | $38.00 | shipping, tax |
| Elegoo (PETG-CF) | $37.98 | at checkout | not shown | $37.98 | shipping, tax |
| Adafruit | $27.75 | at checkout | not shown | $27.75 | shipping, tax |
| Friday Parts | $24.15 | free | not shown | $24.15 | tax |
| PiShop (32 GB card) | $19.95 | at checkout | not shown | $19.95 | shipping, tax |
| Pololu | $19.90 | at checkout | not shown | $19.90 | shipping, tax |

18 carts. Sum of the Total column: $1,843.52. With USPS Ground at DigiKey ($39.97) it is $1,840.02.


## Small-item sourcing pass, Nov 30

Status: candidate carts only, no order. This is not yet a purchase-ready kit. The detailed build guide adds electrical requirements that the short estimate does not show. Keep the checks below before ordering.

### Consolidation and delivery

The existing AliExpress cart holds most mechanical consumables and wire; the signed-in Adafruit cart holds USB data cables and bottom switches. A signed-in Newark account cart below handles documented-brand fuses and holders. The signed-in Zoro cart holds grease alongside the existing casters. AliExpress is one marketplace, not one seller or a promise of one parcel. The listings inspected generally quoted Dec 9-15 or fastest delivery in 7 days. Adafruit normally dispatches in 1-2 business days, with expedited services available; actual shipping cost and arrival date are not quoted yet.

Important price correction: AliExpress's new-shopper $1.09 prices apply to ONE eligible item, not the whole cart. Selecting items together repriced the other items. Do not sum the individual welcome offers. Prices below are the observed regular/sale cart figures where available, before tax, with the new-shopper offer excluded.

### Candidate cart rows

| Item | Source and selected variant | Observed item price | Coverage / remaining check |
|---|---|---|---|
| M2 screws and nuts | AliExpress item 3256807092650644, M2 x 482 pcs | $4.39 | Product diagram includes 30 M2x6, covering the 16 listed in this repo; AhaRobot arm/hand guide requirements remain separate |
| M3 screws and nuts | Same item, M3 x 392 pcs | $8.42 | Diagram includes 30 M3x8, 15 M3x16 and 15 M3x20. Extra 20/35/45 mm packs below close this repo's count/length gaps, not the separate AhaRobot arm/hand BOM |
| T-nuts | AliExpress item 3256807341076184, M4 100 pcs; M5 100 + 50 pcs | $7.62 + $7.25 + $4.65 | Covers counts of 30 M4 and 130 M5 with spares. Listing diagrams show 10 mm width and a 6 mm neck, matching the requested slot size; final extrusion cross-section fit still should be checked |
| USB data cables | Adafruit 4474, USB-A to USB-C, 1 m, qty 5 | $24.75 | For two servo boards, two lift boards and CAN. Check connector on final CAN variant |
| Bottom limit switches | Adafruit 818, normally-open lever microswitch, qty 2 | $3.00 | Signal switch to ground, not a power rocker. Confirm mounting envelope |
| 2 mm rubber | AliExpress item 3256805809768314, black 500 x 500 x 2 mm | $15.23 | Larger sheet than necessary; a smaller sheet may save money |
| Small rubber pads | AliExpress item 3256812594849695, 10 x 2 mm, 100 pcs | $2.99 | Candidate pads only. Load-bearing carriage feet still need suitable size and load rating |
| 22 nF capacitors | AliExpress item 3256809474153810, 223 / 22 nF, 50 V, 100 pcs | $5.88 | Six required, pack leaves spares |
| 12 / 14 AWG wire | AliExpress item 3256811992723374, one red + one black metre of each gauge | $4.69 / $3.39 | Lengths remain provisional pending wiring layout |
| 16 / 18 AWG wire | AliExpress item 3256808747290917, 3 m red + 3 m black of each gauge | $6.42 / $4.05 | Lengths remain provisional |
| 22 AWG signal wire | Same wire listing, 3 m red + 3 m black | $2.85 | Carted, length provisional |
| Extra M3 fasteners | AliExpress 2251832780910689, M3 50 pcs each in 20 / 35 / 45 mm | $2.16 / $2.89 / $3.39 | This repo needs 20 M3x20, 2 M3x35, 8 M3x45. ISO7380 button head candidates, confirm head clearance against final prints |
| Braided sleeve | AliExpress item 3256811880823088, black 10 mm, 5 m | $3.45 | Check bundle diameter |
| DC barrel plugs | AliExpress item 3256813340588021, 5 male screw-terminal plugs | $2.79 | Low-current branch candidate only; not approved for battery/servo high-current wiring. Female leads and connector matching remain open |
| Lever connectors | AliExpress item 3256810341049178, PCT-211O 10 pcs | $2.59 | Candidate only; current rating and conductor compatibility not verified for power distribution |
| 12 V to 5 V converter | AliExpress item 3256807386916928, 12/24 V to 5 V 5 A | $7.39 | Correct advertised output, but Pi power connection and electrical performance still need checking. A 3 A alternative was removed |

Adafruit cart is saved signed in with ***@gmail.com: 2 hubs (existing), 2 microswitches, 5 data cables. Item subtotal $37.65, including $27.75 newly added. Shipping and tax not included.

AliExpress has 26 lines, including all five original rows. With every row selected, observed subtotal is $189.81 plus $55.74 shipping, estimated total $245.55. This is the ENTIRE AliExpress cart including rails, bearings, CANable and insert kit, not just small items. It is not a final tax-inclusive checkout quote. Per-line promotional prices can shift with selection; use this reconciled all-selected snapshot rather than adding individual welcome offers.

### Ceramic fuses and holders: Newark candidate cart

The build guide specifies 250 V ceramic fuses on the 36 V side. A Newark personal account cart is saved (signed in as ***@gmail.com) at https://www.newark.com/cart:

| Part | Newark code | Qty | Unit | Extended |
|---|---|---:|---:|---:|
| Littelfuse 0314005.HXP, 5 A ceramic | 26K8512 | 2 | $1.69 | $3.38 |
| Littelfuse 0314015.MXP, 15 A ceramic | 42K9704 | 1 | $1.73 | $1.73 |
| Littelfuse 0314020.MXP, 20 A ceramic | 42K9705 | 2 | $2.45 | $4.90 |
| Littelfuse 03420012H, 20 A / 250 VDC panel holders | 67K1754 | 5 | $5.26 | $26.30 |
| Littelfuse FHAC0001ZXJ, 20 A / 32 VDC ATO inline holders, 16 AWG leads | 56P4171 | 3 | $7.74 | $23.22 |

Item subtotal $59.53. Cart displays shipping $9.99 and total $74.58. The extra amount is not itemized in this preview, and final tax/address terms are not verified. All five rows showed in stock and same-day shipping, but Newark warns of holiday-volume delays. Saved signed in under the masked account; part codes above preserve the selection if the cart ever needs rebuilding.

The five ceramic fuses cover two lift branches, main battery, motor board and 12 V converter. Manufacturer ratings are 250 VAC / 125 VDC, 6.3 x 32 mm. The five holders have a manufacturer 250 VDC / 20 A rating and solder lugs. These need a mounting panel and insulated terminations, not an unplanned loose inline installation.

The three ATO holders are for the two 15 A servo fuses and one 5 A computer fuse on the 12 V side ONLY. Confirm the blade assortment's standard ATO size or use known-brand matching fuses. Never use a 32 V blade fuse or holder on a nominal 36 V battery.

Grease: one Super Lube 21030 3 oz tube added to the existing Zoro cart for $10.99. The cart now has two casters plus grease, $27.97 item subtotal, displayed shipping $5.99, total $33.96 before final tax. The grease product page quoted Dec 2 to the site's selected ZIP. Manufacturer's chart rates synthetic grease compatibility excellent with PET/PBT; test the exact printed polymer. Final check: Zoro is signed in and the grease and two original casters are intact. The earlier Sign In display was a page-loading state. This replaces the unverified generic lithium-grease candidate.

### Part codes to rebuild the carts

Nothing is ordered. These codes recreate the Newark and DigiKey carts if a session is lost.

- Newark: 26K8512 x2 (Littelfuse 0314005.HXP), 42K9704 x1 (0314015.MXP), 42K9705 x2 (0314020.MXP), 56P4171 x3 (FHAC0001ZXJ ATO inline holder). Newark prices include duties and tariffs: $33.23 plus $9.99 shipping.
- DigiKey (Web ID 380062403): 03540904ZXGY (F4934-ND) x2 at $16.27, tariff $2.44. At checkout choose USPS Ground ($4.99).
- Single-pole block 03540901ZXGY (F3131-ND), $6.47 each, is not carted: out of stock with a 29 week lead. One pole is broken off the second 4-way block for the battery.
- The Newark section above predates the move: the 03420012H panel holders (67K1754) are no longer in the cart, and the cart total is $43.22 as in the table.
- Open: C2 (AliExpress 200 mm rail option) stays as carted unless the listing says it ships two MGN7C blocks. K1 (VEVOR battery stock), checkout-only shipping, and crimp terminals (bought at the hardware store) are the owner's.


Source pages:
- https://www.adafruit.com/product/4474
- https://www.adafruit.com/product/818
- https://www.adafruit.com/shipping
- https://www.aliexpress.us/p/shoppingcart/index.html
- https://github.com/akshithio/kitchen/blob/main/hardware/guide/build-guide.tex
- https://www.littelfuse.com/products/fuses-overcurrent-protection/fuses/cartridge-fuses/3ab-3ag-6-3x32mm-fuses-cartridge-fuses/314/0314005
- https://www.littelfuse.com/products/fuses-overcurrent-protection/fuses/cartridge-fuses/3ab-3ag-6-3x32mm-fuses-cartridge-fuses/314/0314015
- https://www.littelfuse.com/products/fuses-overcurrent-protection/fuses/cartridge-fuses/3ab-3ag-6-3x32mm-fuses-cartridge-fuses/314/0314020

- https://www.newark.com/littelfuse/0314005-hxp/cartridge-fuse-fast-acting-5a/dp/26K8512
- https://www.newark.com/littelfuse/0314015-mxp/cartridge-fuse-fast-acting-15a/dp/42K9704
- https://www.newark.com/littelfuse/0314020-mxp/cartridge-fuse-fast-acting-20a/dp/42K9705
- https://www.newark.com/littelfuse/03420012h/fuseholder-cartridge-1-fuse-20/dp/67K1754
- https://www.newark.com/littelfuse/fhac0001zxj/fuse-holder-in-line/dp/56P4171
- https://www.zoro.com/super-lube-multi-purpose-synthetic-grease-3-oz-tube-h1-food-grade-nlgi-2-21030/i/G5124366/
- https://www.super-lube.com/resources/compatibility-charts/
