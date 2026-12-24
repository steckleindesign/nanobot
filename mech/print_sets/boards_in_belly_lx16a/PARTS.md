# boards_in_belly_lx16a: printed parts for the boards-in-the-belly robot with the deep basket, Hiwonder LX-16A servos

Written by `_src/boards_in_belly_lx16a/build.py`; every number below was computed by that script. Nothing here has been printed or fitted.
Checks: **all passed**.

## Printed parts

| file | qty | material | what it is | print orientation | size mm | g each |
|---|---|---|---|---|---|---|
| tub.step | 1 | nylon | chassis: four hip pockets, wall round the basket, nose with the tool rail; open below | upside down, top edge on the bed | 179 x 107 x 44 | 87.8 |
| pan.step | 1 | nylon | belly pan: carries both boards, bolts on from below | floor on the bed | 127 x 81 x 14 | 21.8 |
| deck.step | 1 | nylon | ring: clamps the hip servos, the basket hangs on it; lead slots | flat | 167 x 110 x 3 | 14.4 |
| basket.step | 1 | nylon | deep lift-out basket | floor on the bed, supports under the shoulder | 112 x 88 x 56 | 37.5 |
| handle.step | 1 | nylon | basket bail on two M3 pivots | flat | 46 x 84 x 7 | 3.7 |
| coxa.step | 4 | nylon | hip bracket with the knee servo's cradle (all four legs) | on one side | 48 x 39 x 70 | 18.9 |
| link.step | 4 | nylon | thigh (all four legs) | on one side plate | 55 x 49 x 23 | 11.9 |
| shin.step | 2 | nylon | rear shin with the tool rail | on one fork plate | 22 x 49 x 85 | 16.9 |
| cshin_L.step | 1 | nylon | claw shin: fork, claw servo housing, thumb, cheek, tool rail (left) | cap side down, supports in the pocket | 36 x 49 x 89 | 22.2 |
| cshin_R.step | 1 | nylon | claw shin: fork, claw servo housing, thumb, cheek, tool rail (right, mirror image) | cap side down, supports in the pocket | 36 x 49 x 89 | 22.2 |
| cap_L.step | 1 | nylon | closes the claw servo's pocket; four prongs hold the servo's ears (left) | outer face down, prongs up | 36 x 23 x 31 | 2.5 |
| cap_R.step | 1 | nylon | closes the claw servo's pocket; four prongs hold the servo's ears (right, mirror image) | outer face down, prongs up | 36 x 23 x 31 | 2.5 |
| finger_L.step | 1 | nylon | moving jaw on the claw servo's horn (left) | on the jaw's side face, journal up | 15 x 35 x 58 | 7.6 |
| finger_R.step | 1 | nylon | moving jaw on the claw servo's horn (right, mirror image) | on the jaw's side face, journal up | 15 x 35 x 58 | 7.6 |
| tpu_shoe.step | 2 | TPU | sole and thumb pad, pushed onto the thumb | on its side | 12 x 26 x 40 | 3.1 |
| tpu_fpad.step | 2 | TPU | finger pad, glued into the finger's recess | flat | 2 x 25 x 32 | 1.4 |
| tpu_boot.step | 2 | TPU | rear foot tip, pushed on | open end up | 17 x 17 x 17 | 2.5 |
| tool_dock.step | 1 | nylon | dock for the nose rail: two tapered sockets open downwards (duster left, leg mop right), magnet pockets, a second tool rail on its front | top face on the bed (sockets up) | 27 x 46 x 40 | 19.1 |
| duster_L.step | 1 | nylon | DUSTER (leg, left claw): grip block, arm, taper; clip bar with a slot and M2 pin for a microfibre strip | underside on the bed, taper up | 42 x 46 x 25 | 12.9 |
| mop_leg_R.step | 1 | nylon | MOP_LEG (leg, right claw): grip block, taper; the arm is filled down to a pad plate | underside on the bed, taper up | 48 x 46 x 25 | 16.3 |
| gripper_chassis_body.step | 1 | nylon | GRIPPER_CHASSIS: rail slider, boom over the dock, shelf for the micro servo, fixed jaw | upside down, slider top on the bed | 105 x 24 x 62 | 15.2 |
| gripper_chassis_finger.step | 1 | nylon | GRIPPER_CHASSIS: moving jaw on the micro servo's horn | flat, horn recess up | 40 x 22 x 10 | 2.0 |
| scoop.step | 1 | nylon | SCOOP (chassis): rail slider, boom, back wall, tray with side walls and a 1.2 mm lip | tray floor on the bed | 99 x 84 x 64 | 19.3 |
| mop_chassis.step | 1 | nylon | MOP_CHASSIS: rail slider, boom, stem, pad plate for a hook-and-loop microfibre pad | plate on the bed | 95 x 84 x 72 | 19.3 |

24 STEP files, 34 printed pieces. Nylon 490 g, TPU 14 g (solid).
The `tpu_` files are soft TPU (about 95A) and must NOT be ordered in PA12 nylon; tpu_fpad is a 1.5 mm sheet, under some services' minimum size. Everything else is drawn for nylon.
`_L` / `_R`: the robot's left and right. cshin, cap and finger `_R` are mirror images of `_L`; duster_L is for the left claw and socket, mop_leg_R for the right. coxa, link and shin are the same part left and right. Of the three nose tools (gripper_chassis, scoop, mop_chassis) only ONE is on the robot at a time.

## Screws, nuts and bought parts

| screw | qty |
|---|---|
| M2 x 12 into servo case | 16 |
| M2 x 5 into servo disc | 32 |
| M2 x 5 into servo shaft | 2 |
| M2 x 6 into servo case | 16 |
| M2 x 6 into servo disc | 64 |
| M2 x 8 | 4 |
| M2 x 8 into servo case | 8 |
| M3 x 10 into M3 standoff | 4 |
| M3 x 12 | 4 |
| M3 x 12 countersunk | 4 |
| M3 x 14 | 2 |
| M3 x 18 | 1 |
| M3 x 6 into M3 standoff | 4 |

| nut | qty |
|---|---|
| M2 nut | 4 |
| M3 nut | 9 |
| M3 nut (nyloc) | 2 |

- 4 x M3 female-female hex standoff, 12 mm (between the two boards)
- 4 x disc magnet 6 x 2 mm: two in the dock's sockets, one in each tool's taper (glued, poles to attract)
- dock lock: the M3 x 18 in the table (head on the dock's front rail). With a nose tool on the dock's rail use ONE M3 x 25 instead, through tool, dock and nose into the same nut; a nose tool straight on the nose rail (dock off) takes an M3 x 16
- chassis gripper: 2 x M2 x 8 + M2 nut + M2 washer for the micro servo's ears (from above through the shelf's keyhole notches, loose nuts under the ears)
- duster: 1 x M2 x 12 + M2 nut pins the cloth; a microfibre cloth strip about 90 x 40 mm folded once (bought, soft)
- hook-and-loop, self-adhesive, + microfibre pad under the chassis mop's plate (about 80 x 45 mm, cut to the plate, 4 mm ASSUMED) and under the leg mop's plate (3 mm ASSUMED)
- the claw servos' own single-arm horns and horn screws; glue for the TPU pads; about 8 small cable ties

## Servos

- 12 x Hiwonder LX-16A / HX-20L (4 hips, 4 knees, 4 ankles), one bus: board -> hip -> knee -> ankle on each leg
- 2 x MG92B / MG90S micro servo (one per front claw), PWM, one 3-wire lead each to the board
- 1 x MG92B / MG90S in the chassis gripper (travels with that tool). LEAD: up the tool's back wall, cable tie through the slot in the +y rib, over the nose and down the deck ring's front lead slot

## Lead ways

- Hip servo: a 10 x 8.5 mm window in the 3 mm wall behind its tail (the concept's wall was closed) opens into the 9 mm gap between the two hip servos of one end; the tub has an opening from that gap into the board bay under the basket (concept). The pan's end nut block and screw stand in the middle of that gap: leads pass over the block.
- Knee servo: from the same gap up through the slot in the deck ring (13 x 8 mm, on the centre line) in a free loop to the notch in the cradle's end wall.
- Ankle servo: over the knee to the 10 x 8.5 mm window in the thigh's cross bar. Claw servo: notch at either end of its pocket, tie slots in the fork plate, then along the bus lead and down the front slot.
- Board plugs leave sideways through the windows in pan and tub (concept, PLACEHOLDER positions).

## Assembly order

1. Tub: four hip servos into their pockets, tails inward, two M2 each through the outer walls.
2. Two M3 nuts into the blocks on the pocket floors (between the servo tails), two into the side slots under the tub, four into the deck slots.
3. Pan on the bench: main board on its posts, M3 x 10 from under the pan into the 12 mm standoffs; second board on top, four M3 x 6.
4. Hip leads into the bay, plug them; raise the pan into the tub; two M3 x 12 at the sides, two M3 x 14 at the ends, all from below.
5. Knee (and claw) leads up; deck ring on, four countersunk M3 x 12.
6. Legs as in the claw set: hip bracket onto the hip discs BEFORE the knee servo, knee servo, thigh, ankle servo, shin; the claw assembled on the bench first.
7. Basket: handle on two M3 x 12 with nyloc nuts; lower it in until its shoulder sits on the ring. Dock down the nose rail. Magnets in; cloth pinned into the duster, pads stuck under both mop plates; duster (left) and leg mop (right) pushed up into the sockets.
8. Nose tool (one of three): chassis gripper only: micro servo up through the shelf from below, 2 x M2 x 8 from above, horn in the finger, finger onto the spline, horn screw from below. Slide the tool down the dock's front rail, one M3 x 25 from the front. Without a nose tool the dock is locked by the M3 x 18.

## Tools (set of 2026-12-24: exactly these six, no others)

| tool | files | where it mounts | how fitted | self-swapped? | checked |
|---|---|---|---|---|---|
| gripper_leg | cshin_L/R, finger_L/R, cap_L/R, tpu_shoe, tpu_fpad | both FRONT legs: the claw is the shin | built in, one MG92B each | always on; it takes the other leg tools | ranges, insertions, drivers (below) |
| gripper_chassis | gripper_chassis_body, gripper_chassis_finger | nose: the dock's front rail (or the nose rail, dock off) | slid down the rail, ONE M3 into the nose's nut; one MG92B, shaft down | no, by hand | on the dock's rail against chassis, dock, parked tools: clear; lock screw driver: clear; front legs in the crouch: clear |
| scoop | scoop | same rail, in the gripper's place | same | no, by hand | on the dock's rail against chassis, dock, parked tools: clear; lock screw driver: clear; front legs in the crouch: clear |
| basket | basket, handle | in the deck ring over the boards | lowered in, lifts out by its handle | no (emptied by hand) | lowering path between the legs |
| duster | duster_L | LEFT claw, by its grip block; parks in the dock's left socket | claw shuts on the block | YES | docking check, path: clear; claw opening at the seat: clear; floor work: clear |
| mop_chassis | mop_chassis | same rail as gripper and scoop | same | no, by hand | on the dock's rail against chassis, dock, parked tools: clear; lock screw driver: clear |
| mop_leg | mop_leg_R | RIGHT claw, grip block; parks in the dock's right socket | claw shuts on the block | YES | docking check, path: clear; claw opening at the seat: clear; floor work: clear |

**Sharing the nose.** The dock stays on the nose rail and has a second rail of the same section on its front face (the concept's two ribs made way for it and became side gussets). A nose tool rides there on a boom that passes over the dock and goes down 45 mm ahead of that rail, in front of the parked leg tools' grip blocks and between the two docking claws (24 mm wide there; scoop and mop widen 27 mm further on). At the same time the robot carries: both claws, the basket, the dock with duster and leg mop, and ONE of gripper_chassis / scoop / mop_chassis. The price is length: see the reach numbers below. With the dock taken off, the same tools fit the nose rail directly (their lock hole is a slot for that), 8.5 mm further back; duster and leg mop are then handed to the claws by hand.
- The claws' tool change re-run with each nose tool fitted (seat to 15 mm down, pulled out, swung away, claw opening at the seat): gripper_chassis: left clear, right clear; scoop: left clear, right clear; mop_chassis: left clear, right clear.
- Front hips in the walking stance: none of the nose tools stops them (gripper_chassis: no stop down to 0; scoop: no stop down to 0; mop_chassis: no stop down to 0). The forward limit stays the parked leg tool: +17 (drawn 45).
- **Stances.** Chassis gripper and scoop work in the CROUCH: all four thighs at -7.3 deg instead of -20, shins plumb, body 12 mm down, belly 16.5 mm above the floor; legs against the body there: clear. The parked leg tools then hang 9.6 mm above the floor (leg mop's pad 6.6; the duster's cloth lies on the floor). The chassis mop works in the WALKING stance only.
- gripper_chassis: fixed jaw and one swinging finger, 16 mm apart when parallel (a 2x4 brick across its 15.8 mm), jaws' underside 1.5 mm above the floor in the crouch. Finger 60 deg open: 41.4 mm at the tips, 30.2 at mid length; open finger against everything: clear. A brick lying on the floor with its middle 104 mm ahead of the nose, long side fore and aft, sits between the shut jaws with 0.00 mm3 overlap. Jaw tips 114 mm ahead of the nose. The finger is held on the servo's horn only (one shaft, no far-side pivot).
- scoop: tray 84 mm wide at the lip, 12 mm walls, lip 0.5 mm above the floor in the crouch, 108 mm ahead of the nose. The robot shuffles forward in the crouch or a claw pushes things in (neither checked).
- mop_chassis: pad plate 84 mm wide, underside 4 mm above the floor in the walking stance for a pad of that thickness (ASSUMED).
- duster: clip bar under the tool's arm with a 3 mm slot; the cloth is pinned by one M2 and hangs 10 mm below the tool's underside (12 below the thumb's tip) and 10 mm past the bar's inner end. The printed part itself does not pass the foot: it would foul the dock and the nose tools when parked.
- mop_leg: the tool's arm filled down to a flat plate at the tool's underside (2 mm below the thumb's tip), 3 mm pad under it: the leg wipes with the sole 4.5 mm off the floor.
- Mass as fitted: gripper_chassis 34 g, scoop 19 g, mop_chassis 21 g. Heaviest combination = basket full + duster and leg mop parked + gripper_chassis: 1365 g; front knee 3.8 kg.cm walking, 4.0 in the crouch, of 17 kg.cm stall (23 %; the nose tool's overhang is counted on the front feet).

## Headline numbers

- Standing size: 276 x 226 x 112 mm without the dock; 282 x 226 mm in plan with dock and both tools. Belly (pan) 29 mm above the floor; the docked tools' lowest point is 21.6 mm above the floor.
- Stance: thighs -20 deg (the concept's lower stance for this design), shins plumb.
- Mass: 1264 g without a nose tool, 1365 g with the basket full and the gripper_chassis on; no battery (12 servos 636, 2 micro servos 27, boards 60 ASSUMED, prints 449 solid, 161 screws, nuts and standoffs 67, leads 20 ASSUMED).
- Basket: 381 ml, 55 mm deep, 29 LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml); rim 112 mm above the floor; lifts out by its handle.
- Knee torque standing in a trot: 3.4 kg.cm, 3.6 with the basket full, 3.8 at the heaviest (4.0 in the crouch), against 17 kg.cm stall: under half. Ankle 0.08 kg.cm (0.08 full), shin plumb.
- Clear joint ranges, solids with screws, tools docked: front (claw) leg hip +17 to +133 deg (drawn 45), knee -36 to +112, ankle -111 to +86; finger opens 129 deg against its own shin, 61 in the drawn stance. Rear leg hip -6 to +133, knee -36 to +112, ankle -119 to +108.

## Changes from the concept drawings

- Leg and claw: as in claw_basket_lx16a (M2 holes 2.4, sunk heads and 6.4 mm shaft hole in the hip bracket, lead window in the thigh's cross bar, claw servo entry cut, squarer housing corners, cap with two screws and four prongs in place of ear screws, horn slot and ring journal in the finger, lead notches and tie slots).
- Tub: a lead window in the wall behind each hip servo's tail (it was closed). The concept's two screws per hip servo through the basket-side wall are left out (no driver path past the wall round the basket; their holes stay): each hip servo is held by two M2 and the deck ring. A block on each hip pocket floor holds the pan's end nut, which lay loose in the concept; nut slots 0.4 mm longer at their closed end.
- Pan: the nut pockets under the board posts are filled (they cut through the 2 mm floor); the board screws come up from below into standoffs, heads proud under the belly by 2.4 mm.
- Deck ring: two 13 x 8 mm lead slots, wider side screw tabs. Tools: a 6 x 2 mm magnet pocket in the top of each taper. Dock: roof over each magnet pocket 0.6 -> 1.2 mm. Basket, handle: as drawn.
- 2026-12-24: magnet wand and brush REMOVED. Duster and leg mop keep the concept's grip block, arm and taper (sockets unchanged). Dock: second rail on its front, ribs moved to the sides, lock screw without counterbore. Chassis gripper, scoop and chassis mop added.

## Assumed, checked, not checked

ASSUMED: all LX-16A details but its three catalogue sizes (case height, shaft offset, discs, every screw hole, sockets on the tail face); micro servo tower, spline and horn sizes; 12 mm between the boards and 6 mm over the upper one (so right-angle servo plugs, no Pi or lidar there); boards 60 g; leads 20 g; the dock magnets hold a tool (not calculated here); cloth and leg pad 6 g, chassis mop pad 0.3 g/cm3 and 4 mm thick, leg pad 3 mm, chassis gripper's lead, horn and screws 3 g; the chassis gripper's horn fit (single arm, 5.2 x 14 x 1.8 recess) and that bare nylon jaws hold a brick.

CHECKED by the script:
- every STEP re-imported: one valid solid, volume as exported (24 files): all good
- whole robot in the drawn stance with both tools docked, every solid against every other (prints, servos, discs, boards with placeholder parts, standoffs, screws, nuts): no clash
- driver path (30 mm straight behind every screw head) against the parts fitted before it: all clear
- insertion paths, solids moved along the path in steps:
  - hip servo with its discs lowered into its pocket in the tub (-z, 45 mm): free
  - hip bracket (coxa) pushed onto the hip servo's two discs from outside, leg straight out (-x, 40 mm): free
  - knee servo with its discs lowered into the cradle (-z, 30 mm): free
  - thigh pushed onto the knee servo's discs from outside, thigh level (-u, 40 mm): free
  - foot servo with its discs pushed into the thigh from its outer end (-u, 40 mm): free
  - rear shin pushed onto the foot servo's discs, shin in line with the thigh (+z, 40 mm): free
  - claw shin pushed onto the foot servo's discs, shin in line with the thigh (+z, 40 mm): free
  - finger with the horn in its slot slid in between housing and cheek, 1.9 mm towards the housing (+x, 45 mm): free
  - finger moved sideways so its journal enters the cheek (+y, 1.9 mm): free
  - claw servo pushed into its pocket from the open side, spline into the horn (+y, 30 mm): free
  - cap with its four prongs onto the pocket (+y, 25 mm): free
  - deck ring lowered onto the tub over the hip servos (-z, 20 mm): free
  - pan with both boards on it raised into the tub from below (+z, 30 mm): free
  - basket with its handle lowered into the tub until its shoulder sits on the ring (and lifted out) (-z, 90 mm): free
  - dock slid down the nose rail (-z, 40 mm): free
  - duster pushed straight up into its socket (+z, 14 mm): free
  - mopleg pushed straight up into its socket (+z, 14 mm): free
  - chassis gripper's micro servo pushed UP through the shelf from below (finger not yet on) (+z, 30 mm): free
  - chassis gripper's finger pushed up onto the horn (+z, 14 mm): free
  - gripper_chassis slid down the dock's front rail past the parked leg tools (-z, 45 mm): free
  - scoop slid down the dock's front rail past the parked leg tools (-z, 45 mm): free
  - mop_chassis slid down the dock's front rail past the parked leg tools (-z, 45 mm): free
- joint ranges: 5 deg steps refined to 1 deg; stops: hip ['FL:cshin/tool_duster'] / ['FL:link/basket'], knee ['FL:coxa/FL:link'] / ['FL:knee/FL:link'], ankle ['FL:foot/FL:cshin'] / ['FL:foot/FL:cshin'], finger ['FL:coxa/FL:finger']
- wall probe (2500 rays per part; a wall is where the ray leaves by a face within 35 deg of parallel; limit 1.6 mm, 1.2 for tools and TPU):
  - tub: thinnest wall 1.60 mm at [2.9, 52.7, 24.9], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.4 %
  - pan: thinnest wall 1.80 mm at [44.6, 25.0, -15.4], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - deck: thinnest wall 2.44 mm at [-37.4, -34.5, 32.4], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - basket: thinnest wall 1.57 mm at [-46.1, -14.0, 15.5], 0.7 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - handle: thinnest wall 1.89 mm at [0.3, 39.3, 58.5], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - coxa: thinnest wall 1.61 mm at [2.3, 2.2, 40.4], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - link: thinnest wall 1.81 mm at [-4.0, 21.7, 4.2], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - shin: thinnest wall 1.81 mm at [4.1, -20.9, 4.1], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 1.0 %
  - cshin: thinnest wall 1.57 mm at [-19.7, -9.6, -11.9], 0.2 % of the surface under 1.6; wedge readings near sharp outside edges 0.3 %
  - cap: thinnest wall 1.80 mm at [-17.5, -15.6, -11.5], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - finger: thinnest wall 2.00 mm at [-7.6, 20.2, -29.5], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 1.2 %
  - tpu_shoe: thinnest wall 1.49 mm at [9.4, -4.1, -74.7], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - tpu_fpad: thinnest wall 1.50 mm at [-4.5, -3.6, -56.3], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - tpu_boot: thinnest wall 2.24 mm at [7.7, 0.9, -75.0], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - tool_dock: thinnest wall 1.20 mm at [109.9, 11.8, 3.0], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 1.8 %
  - duster_L: thinnest wall 1.67 mm at [38.1, -20.9, 0.0], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - mop_leg_R: thinnest wall 2.55 mm at [47.6, 27.0, 24.7], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - gripper_chassis_body: thinnest wall 2.50 mm at [147.3, 2.9, -5.9], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 1.1 %
  - gripper_chassis_finger: thinnest wall 2.00 mm at [168.4, 14.0, -23.4], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - scoop: thinnest wall 1.22 mm at [198.7, -4.2, -32.3], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.6 %
  - mop_chassis: thinnest wall 2.50 mm at [144.8, 0.8, -32.9], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.6 %

NOT checked: print warping and supports; strength; the fit of real servos; lead lengths and snagging; the concept's pick-to-basket path and balance on three feet; the EMPTY claw's way in to a parked tool from the front (the concept's search was not re-run: only the seated claw opening is checked, with and without a nose tool); walking in the crouch; the scoop collecting; grip force of the chassis gripper; stiffness of the long booms; the bought soft parts (drawn, not in any clash check); magnet pull against the tools' weight; TPU fits.
