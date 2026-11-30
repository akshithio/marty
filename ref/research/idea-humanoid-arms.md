# Arms and body for the cheapest useful humanoid

Nov 29, 2026. Your words, "look for other arms then in that case. like everything here is open to being edited. we're not trying to build an aloha mini, we're trying to build the best possible mvp for a humanoid basically".

Prices were read on the makers' own pages on Nov 29 unless marked. (guess) marks a price nobody checked, (own calculation) marks my sums. The test is hardware/tests/kitchen/kitchen.py and its full output is hardware/tests/kitchen/results/arms.txt. Pictures and videos are in media.

## 1. Full systems

Every tier is the same body. A belt rail moves the shoulders from 0.35 to 1.45 m with a weight hanging behind the mast, the shoulders sit 5 cm behind the front edge of a 0.5 m square four-wheel base, and two 25 lb plates sit on the back. Jobs are from the check that finds a collision-free way in (hardware/tests/kitchen/motion.py). Picture in hardware/tests/kitchen/media/tiers.jpg.

| | Tier 1 | Tier 2 | Tier 3 |
|---|---:|---:|---:|
| Arms | 2 AM-ARM200 | 2 Maker Arm kits | 2 Unitree R1-7a, student, 2 Aero Hand Open kits |
| Arms, shipping and 40% duty | $728 | $3,055 | $3,214 |
| Base (the aluminum one, commit b2f5218) | $1,031 (AlohaMini2 parts) | $3,260 | $3,260 |
| Cameras | in the base | in the kits | $217 |
| Total | $1,759 | $6,315 | $6,691 |
| Jobs of 16 | 11 with both hands | 15 with both hands | 15 with both hands |

Weight. The 2.1 kg (Maker) against 0.6 kg (Unitree) in an earlier version set a lab rating against a hot moment on a real robot. The RobStride 6 N m is rated with a 260 by 280 mm heat sink the arm does not have (manual, reseller copy), and a motor that only holds still heats about twice as fast. Unitree publishes no continuous rating, only 84 C at 4 N m on one shoulder motor, 6 C under the driver's 90 C limit. On the same rule for both, the Unitree arm holds more at the hardest counter or stove job (own calculation).

| Rule, both arms the same | Unitree R1-7a | Maker Arm |
|---|---:|---:|
| The same share of each motor's peak, the share RobStride rates | 2.5 kg | 2.1 kg |
| 4/33 of peak, from Unitree's one heat reading | 0.6 kg | 0.0 kg |
| Peak, for a few seconds | 5 kg or more | 5 kg or more |

Unitree has 7 joints, hands that swap in later and software that has made a sandwich on it. Maker is mostly 3D printed, its files went up Nov 21 and no outside test was found. The back burner is the job Unitree gives up without the hands.

The base for tiers 2 and 3 is the aluminum one drawn in base/ at commit b2f5218, with every part, price, link and assembly step in README.md and every check's output in base/results there. Its plywood successor is in tala/base. Tier 1 uses AlohaMini2's own base, lift, battery, cameras and Pi parts ($456) with longer rails, a wider base and plates, and includes $300 guessed for filament, shipping and tax. Whether its small motors can carry the taller body is not checked. The AM-ARM200 run uses the Pro arm model. Aero Hand Open is $457 a hand as a kit on its store, $720 built, and the $314 on its project page was not on sale.

What the body and the arms each give.

- The body matters more than the arm. On this rail every arm tested reaches 13 to 16 of the 16 jobs, except HumanaOpen's at 7. Stock AlohaMini2 reaches 3. Unitree's own wheeled robot with this same arm, the R1-A7-D at $7,090, reaches 9, because its shoulders sit 17 cm behind the base's front edge.
- A fixed-height body reaches 8 to 13, so the lift earns its cost. Both arms at the front edge is the other half. With AM-ARM200 arms the tall rail gives 13, and 7 if the arms stay 19 cm back.
- YOR's desk column moves at 35 mm/s at most, so 0.6 m takes about 17 s (own calculation). The benchmark is timed, so this body uses a belt.

## 2. AM-ARM200 joint ranges

They exist. One real AlohaMini2 Pro was calibrated on Oct 22 and Nov 10 and the motor ticks are in PcOffeeP/AlohaminiCartesianLib, configs/calib-registry.yaml. 4096 ticks is one turn (own calculation to degrees, left arm, Oct 22).

| Joint | Total travel, degrees |
|---|---:|
| Shoulder turn | 237 (196 to 237 over both arms and dates) |
| Shoulder lift | 202 |
| Elbow | 190 |
| Wrist bend | 186 |
| Wrist sideways | 172 |
| Wrist roll | full turn |

Where each travel starts relative to the model's zero is not published, and that repo's own note says it is still to be measured. The test assumes the folded stop is the model's zero. Moving the shoulder and elbow zero by 20 degrees either way leaves stock at 2 to 3 of 16 and the tall rail at 13.

## 3. Test

16 kitchen jobs (floor, dishwasher rack, drawer, sink, three counter depths, toaster, pot, back burner, microwave over the stove, fridge, three cabinet shelves). Counter 36 in high and 25 in deep, upper cabinets from 54 in. Each arm is the maker's own model with the maker's own joint limits, checked against MuJoCo to under 0.001 mm. One million poses per arm, 72 ways of bolting the arm on, best one kept. A pose counts if the gripper points the needed way within 32 degrees and the arm clears the counter, cabinets, shelves, floor, wall, its own body, the base and itself. Two arms means both hands at the job, 15 cm apart, from one stance and one height.

A second check (hardware/tests/kitchen/motion.py) finds a collision-free way in for the base, lift and both arms, with the arms kept clear of each other. It gets both hands there in 14 of 16 with Unitree arms, 15 with Maker Arms and 2 with stock AlohaMini2. Those motions are the videos in hardware/tests/kitchen/media, at assumed speeds that are the same for every robot (1.5 rad/s, 0.4 m/s, lift 0.25 m/s).

Not modeled are play in the joints, bending of the rail, heat over time, and gripping.

Steady weight is the most the arm holds still at each motor's continuous rating, in the better tenth of its poses, worst of the counter and stove jobs. R1-7a publishes peak torque only, so its figure uses the one heat reading there is (section 5) and is the low end. It would be about 2.4 kg at a third of peak.

## 4. Arms on the tall rail

| Arm | Price each, with gripper | Joints | Jobs, one arm | Jobs, both | Steady weight, kg |
|---|---:|---:|---:|---:|---:|
| AM-ARM200 (AlohaMini2) | $260 | 6 | 13 | 12 | 0.0 |
| Maker Arm | $999 kit, $1,199 built, $129 shipping | 6 | 15 | 15 | 2.4 |
| Unitree R1-7a, student | $1,050 | 7 | 14 | 14 | 0.6 (2.4 at a third of peak) |
| reBot B601-DM | $1,267 in kits (reseller guide, Nov 7) | 6 | 16 | 16 | 0.0 |
| OpenArm 2 | $6,500 a pair, about $1,311 an arm in parts bought in China, without a gripper (MABEL) | 7 | 15 | 14 | 2.2 |
| reBot B601-RS | $1,699 (reseller guide, Nov 7) | 6 | 16 | 16 | 0.0 |
| YAM | $2,999 | 6 | 16 | 16 | 0.0 |
| YAM, 7 joints | none found | 7 | 16 | 16 | 1.5 |
| BIG YAM | $4,999 (search result) | 6 | 16 | 16 | 1.9 |
| HumanaOpen arm | about $800 for the whole robot's parts | 7 | 7 | 7 | 0.1 |

The zeros for reBot and YAM come from the mount that reaches the most jobs. It is tilted 45 degrees forward, and the counter jobs then load the wrist. On a desk column, with another mount, they reach 15 and hold 1.4 to 2.4 kg.

Whole robots as their makers build them are Unitree R1-A7-D 9 jobs (9 both arms), AhaRobot 10 (10), HumanaOpen 3 (3) and stock AlohaMini2 3 (2). AhaRobot misses everything from 1.45 m up and the toaster, because its arms lie flat and its rail ends at 1.43 m. Its license forbids commercial use, and MABEL's hardware license requires sharing changes.

## 5. The Unitree arm, good and bad

- Price. $1,050 with a 90 mm gripper that closes with 5 to 120 N, in stock on Nov 29, ships in 7 to 15 days after dispatch. The store says to email proof of enrollment. Regular price is $1,950. The right arm is the default and the left is asked for at checkout. The student pair with grippers and a pedestal ($1,990) and the pair with five-finger hands ($2,290) are listed and sold out.
- It is closest to a person's arm. Seven joints, 6.1 kg without the gripper, joint speed over 180 degrees a second, hands swap in later.
- Unitree already runs our kind of system on it. unitree_robotskills (Apache-2.0, repo created Oct 28) has a planner model read the cameras and send hand positions, with no detector and no training. The bread starts in a toaster and nothing is toasted. On the R1-A7-D it made a sandwich from a reference toaster, plate and lettuce dish in 55.7, 69.0 and 33.8 minutes for $32.02, $29.66 and $8.07, and later 34.5 minutes ($12.50) and 26.9 minutes ($10.11). The arm moved for 178 s of the 34.5 minutes and 327 s of the 26.9 minutes, so 80 to 91% was waiting (own calculation). Missed bread grasps from another run that day are left out of its figures. On the R1-7a it sorted markers in 20.6 to 43.6 minutes on average depending on the model.
- Heat is the weak point. The shoulder turn motor carried about 4 N m with the elbow out to the side and reached 84 C, against 0.8 N m in the normal pose. Every real sandwich run peaked between 69 and 84 C. They blame the fixed lift, which held the elbow near shoulder height. A lift that moves is the fix this body has.
- Precision needs work. Steady error was 0.01 to 0.025 rad, 5 to 14 mm at 0.55 m (own calculation), before an outer correction, and joint zeros were off by up to 0.06 rad. Unitree says the low gearing limits stiffness. Calibrated, pixel to desk was 3.6 mm RMS and about 1 cm at worst.
- Two joints limit it. The wrist bend is only plus or minus 30 degrees, and there are no brakes, so it drops when power goes.
- Payload is listed as 3 to 5 kg on the product page and 2 kg in earlier listings.
- US duty on a Chinese robot arm is 40% of its price, read in the US tariff book (2026 revision 23) on Nov 29. 2.5% base rate for industrial robots (8479.50.00), 25% for goods made in China (9903.88.01, the subheading is listed in note 20(b)) and 12.5% since July 24, 2026 (9903.05.31). It goes by where the arm was made, so shipping through India keeps it. The buyer pays it, about $400 on a $999 arm. India charges about 28 to 31% of price plus shipping on the way in (trade and press pages, not the official notice). A traveler who brings back an arm bought on their own trip for personal use owes nothing on the first $800 if they live in the US and 3% on the next $1,000 (9804.00.65, 9816.00.20), and neither rule covers goods carried for someone else.

The Maker Arm is the other choice (section 1). 3.9 kg each, RobStride motors with published continuous torque, CAD and SDK Apache-2.0. It reaches one more job with each hand. The hardware repo went up Nov 21, it is mostly 3D printed, and no independent test of it was found.

## 6. Body

Simulated in MuJoCo with wheels at 0.6 friction, 1 kg in each hand, a push that grows 1 N a second (hardware/tests/kitchen/results/balance.txt). Sums by hand agree within 3 N. Friction of the real wheels is unknown, and slipping first is not in the table.

| Force that tips it | Side push, arms in | Forward push, arms out | Both arms out to one side | Door pull at 0.85 m | Weight with loads, kg |
|---|---:|---:|---:|---:|---:|
| Stock AlohaMini2 | 14 N | 13 N | tips on its own | 23 N | 15.5 |
| Two R1-7a, no plates | 71 N | 14 N | 45 N | 44 N | 41.5 |
| Two R1-7a, 20 kg of plates | 105 N | 69 N | 79 N | 136 N | 61.5 |
| Two Maker Arms, 20 kg of plates | 96 N | 75 N | 78 N | 141 N | 56.0 |

With the arms at 1.05 m, the Unitree version takes 145 N sideways and 109 N with both arms to one side.

Rail range. 0.35 to 1.45 m gives 14 jobs. 0.35 to 1.25 m gives 13 and 0.55 to 1.45 m gives 14. Shoulders 10 cm behind the edge lose one job. The lift carries about 14.5 kg of arms and carriage plus 3 kg held, about 170 N, so a belt on a 32 mm pulley needs about 2.7 N m all the time (own calculation). The same motor reached 84 C at 4 N m inside the arm, so the lift gets a counterweight or springs, and a brake because the arms fall when power goes.

## 7. Cost, and other bodies

The base costs $3,260 (README.md), about $672 of it estimated (cut plates, shipping, hardware, small electronics).

Two Maker Arms on each body, at that body's shoulder heights and the mount that does best there. (best case) means the arms are put at the front edge like ours because the real spot was not found.

| Body | Cost without arms | Shoulder height, m | Lift speed | Drives sideways | Jobs, both hands |
|---|---:|---|---|---|---:|
| Ours | $3,260 | 0.35 to 1.45 | 0.25 m/s | yes | 15 |
| AlohaMini2 base and lift | $456 | 0.27 to 0.87, 19 cm back | not found | yes | 6 |
| Nori A3 | $1,688 with two arms | 0.52 to 1.22, 18 cm back | 0.03 m/s (maker) | no | 12 (4 with its own arms, 3 with both hands) |
| Unitree R1-A7-D | $2,200 more than the desk version, about $3,080 with duty | 0.52 to 1.37, 17 cm back | 0.04 m/s a stage | no | 12 |
| YOR | $4,008 (parts list less arms) | 0.60 to 1.24 (best case) | 0.035 m/s | yes | 14 |
| I2RT FLOW base | $4,999, no lift or battery | fixed post, 1.05 or 1.25 | none | yes | 8 or 11 |
| I2RT LinearBot | about $13,000 ($18,999 less two $2,999 arms) | 1.0 m of travel | 0.3 m/s, with brake | not found | not run |

Nori A3. Its published model (github.com/Nori-Robotics/nori_description, non-commercial license, so it is not copied here) puts the shoulders at 0.52 to 1.22 m and 18 cm behind the front edge. The 69 to 145 cm on its pages is the robot's overall height. Its own arms at rated torque hold 0.0 to 0.1 kg at the counter and stove. Its maker says the parts model is light by 8.7%, so this is rough. Parts are about $1,300 (own estimate, prices from AlohaMini2's list and shops, STS3250, battery, column, drive and frame guessed). Orders made now ship early to mid 2027 (order page, Nov 29). The founder named the choices that cut cost as high-ratio servos instead of direct-drive motors and wheels instead of legs (Launch HN, Sep 1).

MABEL's body is about $3,700 in parts (own sum from its list, with its tilting torso), AgileX Tracer $6,500 to $7,590 without a lift, TidyBot++ base $5,400 without a lift.

The base turns with four mecanum wheels, each with its own motor. Turning the left wheels back and the right wheels forward spins it in place, about 2 s for a quarter turn at 0.4 m/s wheel speed (own calculation), in a 0.71 m circle. The torso does not turn on its own. The drawn base weighs 90.5 kg, and 100 kg with two Maker Arms and 1 kg in each hand, so each wheel carries 23 to 26 kg (base/results/simulate.txt). goBILDA gives no load rating. The frame twists enough to keep all four wheels down over 3.2 mm of unevenness (base/results/check_strength.txt). Vibration is not measured (TidyBot++ says mecanum wheels shake).

## 8. Other robots looked at

- MABEL (arXiv 2611.04083, $8,056 with a Pi 5, 61.8 kg, 7-joint OpenArm arms on a torso that tilts, desk column). Parts for the two arms cost $2,622 in China on its list. Repeatability 1.65 mm median, 8 of 10 on one trained task. Its list shows no frame parts for its hands and two missing controllers. It publishes the cost list and the full model.
- AhaRobot (arXiv 2503.10070, about $1,000 to $1,800, 51 kg). Flat arms on two 1.25 m belt rails so that no turning joint carries weight, two small motors per joint, 0.7 mm repeatability, 1.5 kg a hand, 10 jobs here.
- Flourish 1 ($3,555, Dec 2026 deliveries). 110 cm tall, 1.5 kg total or per arm (sources differ), no developer access found.
- Unitree R1-A7-D ($7,090, 0.85 m lift at 40 mm/s a stage, 7-joint arms). 9 jobs here, and about $9,900 with duty.

- HopeJR (github.com/TheRobotStudio/HOPEJr, last commit May 4, 2026). The arm and hand model is song-jisu/hopejr_go2, with the forearm set to the printed weight plus its 19 servos (2.1 kg moving, 0.6 m reach). Motors taken as one SM8512BL (2.75 N m rated, 8.3 stall, reseller) and six STS3250 (1.57 rated, 4.9 stall, reseller), as in the LeRobot code, though the parts list has four weaker STS3215. At rated torque, about a third of stall, it holds 0.1 kg at the hardest counter or stove job against 2.3 kg for the Unitree arm at a third of peak, and 1.6 kg for moments at full stall. On our rail it reaches 13 jobs with one hand and 12 with both. Standing with shoulders fixed at 1.05 or 1.25 m it reaches 6 or 8 (4 or 8 with both), and a humanoid that can squat would reach more (own calculations). The legs are one unfinished right leg.

Hands. Grippers first. Aero Hand Open at $314 and 10 N a fingertip (its maker's figures) is the hand to try second, and ORCA hands cost about $1,190 a pair in servos alone on MABEL's list.

## 9. Before buying

Measure heat, play and real lifting weight on one arm before the second is bought. Tier 2 is that step.

Files. Arm models are in hardware/tests/kitchen/models, copied from the makers' repos (Unitree BSD-3, OpenArm and Maker Arm Apache-2.0, AM-ARM Apache-2.0, the others as their repos state).
