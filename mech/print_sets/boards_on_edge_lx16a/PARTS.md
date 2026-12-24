# boards_on_edge_lx16a: printed parts for the boards-on-edge robot with the sunken basket, Hiwonder LX-16A servos

Written by `_src/boards_on_edge_lx16a/build.py`; every number below was computed by that script. Nothing here has been printed or fitted.
Checks: **all passed**.

## Printed parts

| file | qty | material | what it is | print orientation | size mm | g each |
|---|---|---|---|---|---|---|
| tub.step | 1 | nylon | chassis: four hip pockets, basket well, the two side pods' floors and inner walls, nose with the tool rail | as it stands, belly on the bed | 216 x 100 x 64 | 120.8 |
| hipcap_front.step | 1 | nylon | front hip cap: clamps two hip servos, lead slot | flat | 28 x 58 x 3 | 4.7 |
| hipcap_rear.step | 1 | nylon | rear hip cap | flat | 29 x 58 x 3 | 4.8 |
| cover_L.step | 1 | nylon | left pod cover | outer face on the bed | 104 x 20 x 65 | 17.5 |
| cover_R.step | 1 | nylon | right pod cover (mirror image of the left) | outer face on the bed | 104 x 20 x 65 | 17.5 |
| basket.step | 1 | nylon | TOOL basket: sunken lift-out basket with its collar over the pods | floor on the bed, supports under the collar | 140 x 100 x 70 | 58.5 |
| handle.step | 1 | nylon | basket bail on two M3 pivots | flat | 71 x 96 x 7 | 4.8 |
| coxa.step | 4 | nylon | hip bracket with the knee servo's cradle (all four legs) | on one side | 48 x 39 x 70 | 18.9 |
| link.step | 4 | nylon | thigh (all four legs) | on one side plate | 55 x 49 x 23 | 11.9 |
| shin.step | 2 | nylon | rear shin with the tool rail | on one fork plate | 22 x 49 x 85 | 16.9 |
| cshin_L.step | 1 | nylon | TOOL gripper_leg: claw shin: fork, claw servo housing, thumb, cheek, tool rail (left) | cap side down, supports in the pocket | 36 x 49 x 89 | 22.2 |
| cshin_R.step | 1 | nylon | TOOL gripper_leg: claw shin: fork, claw servo housing, thumb, cheek, tool rail (right, mirror image) | cap side down, supports in the pocket | 36 x 49 x 89 | 22.2 |
| cap_L.step | 1 | nylon | gripper_leg: closes the claw servo's pocket; four prongs hold the servo's ears (left) | outer face down, prongs up | 36 x 23 x 31 | 2.5 |
| cap_R.step | 1 | nylon | gripper_leg: closes the claw servo's pocket; four prongs hold the servo's ears (right, mirror image) | outer face down, prongs up | 36 x 23 x 31 | 2.5 |
| finger_L.step | 1 | nylon | gripper_leg: moving jaw on the claw servo's horn (left) | on the jaw's side face, journal up | 15 x 35 x 58 | 7.6 |
| finger_R.step | 1 | nylon | gripper_leg: moving jaw on the claw servo's horn (right, mirror image) | on the jaw's side face, journal up | 15 x 35 x 58 | 7.6 |
| tpu_shoe.step | 2 | TPU | sole and thumb pad, pushed onto the thumb | on its side | 12 x 26 x 40 | 3.1 |
| tpu_fpad.step | 2 | TPU | finger pad, glued into the finger's recess | flat | 2 x 25 x 32 | 1.4 |
| tpu_boot.step | 2 | TPU | rear foot tip, pushed on | open end up | 17 x 17 x 17 | 2.5 |
| dock.step | 1 | nylon | tool dock for the nose rail: two tapered sockets, mouth down; parks the duster and the leg mop | upside down (socket mouths up) | 44 x 50 x 45 | 22.7 |
| duster_L.step | 1 | nylon | TOOL duster, for the LEFT claw: wedge handle, taper, slotted tongue for a strip of microfibre | on its side (tongue flat) | 74 x 31 x 21 | 8.8 |
| mop_leg_R.step | 1 | nylon | TOOL mop_leg, for the RIGHT claw: wedge handle, taper, pad plate | pad plate on the bed | 66 x 31 x 21 | 10.3 |
| gripper_chassis_body.step | 1 | nylon | TOOL gripper_chassis: saddle for the nose rail, mount plate for the micro servo, fixed jaw, lead clip | upside down (saddle top on the bed) | 59 x 38 x 66 | 11.9 |
| gripper_chassis_finger.step | 1 | nylon | TOOL gripper_chassis: moving jaw on the micro servo's horn | horn recess up | 46 x 13 x 10 | 2.9 |
| scoop.step | 1 | nylon | TOOL scoop: dustpan for the nose rail | as it stands, floor on the bed | 63 x 84 x 66 | 18.5 |
| mop_chassis.step | 1 | nylon | TOOL mop_chassis: pad plate for the nose rail (hook-and-loop pad underneath) | as it stands, plate on the bed | 56 x 83 x 63 | 14.9 |

26 STEP files, 36 printed pieces. Nylon 540 g, TPU 14 g (solid); they are never all on the robot at once, see Tools.
The `tpu_` files are soft TPU (about 95A) and must NOT be ordered in PA12 nylon; tpu_fpad is a 1.5 mm sheet, under the 2 mm minimum of some services (not changed here). Everything else is drawn for nylon.
`_L` / `_R`: the robot's left and right. cshin, cap and finger `_R` are mirror images of `_L`; cover_R is the mirror image of cover_L. coxa, link and shin are the same part left and right. duster_L and mop_leg_R are exported in the claw's own frame (as held); each exists in one hand only.
The tub is 216 x 100 x 64 mm: check the printer's bed.

## Tools (set of 2026-12-24: these six and no others)

| tool | files | where it mounts | how fitted | changed by the robot itself? | what was checked |
|---|---|---|---|---|---|
| gripper_leg | cshin_L/R, finger_L/R, cap_L/R, tpu_shoe, tpu_fpad | both front legs: the claw IS the shin | built into the leg; one MG92B-size micro servo each | always on | finger opens 129 deg against its own shin, 52 deg in the drawn stance; finger, servo and cap can be put in (insertion list below) |
| gripper_chassis | gripper_chassis_body, gripper_chassis_finger | nose rail | slides down the rail onto its stop, the one M3 x 16 from the front into the nose's nut; one MG92B-size micro servo, shaft down, on its ears (2 x M2 x 10, washers, nuts) | no: fitted by hand | jaws open 80 deg = 56 mm at the tips (need 35), clear of the robot with tools in the claws; shut on a 2x4 brick lying on the floor 43 mm ahead of the nose, robot in the drawn standing stance; servo and jaw can be put in; lead way empty; lock driver path; front hips still swing -6 to +120 deg |
| scoop | scoop | nose rail | as above, the one M3 x 16 | no: fitted by hand | standing clash-free; floor 0.5 mm above the ground when standing, on the ground with the thighs at -9.5 deg instead of -10.0 (clash-checked); front hips swing +8 to +120 deg, so a front claw can sweep towards the mouth |
| basket | basket, handle | the well between the two board pods | lowered in; its collar lies over the pods | no (lifted out by its bail by a person) | lowered in and lifted out 90 mm with the dock on the nose and both tools parked: nothing stands over the mouth now |
| duster | duster_L (+ a bought strip of microfibre threaded through its three slots) | LEFT claw: the claw shuts on the wedge handle; parked in the dock's left socket | claw-held, no latch; magnet pair holds it in the dock | YES, at the dock: passed | seated, insertion path, carried away, release, each against the whole robot with the leg mop parked beside it; with its cloth it reaches 30 mm beyond the shut claw |
| mop_chassis | mop_chassis (+ bought hook-and-loop pad) | nose rail | as the scoop, the one M3 x 16 | no: fitted by hand | standing clash-free with the pad drawn 4 mm thick, pad on the ground in the drawn stance; front hips swing +10 to +120 deg |
| mop_leg | mop_leg_R (+ bought hook-and-loop pad) | RIGHT claw, wedge handle; parked in the dock's right socket | claw-held, no latch; magnet pair holds it in the dock | YES, at the dock: passed | the same four checks, run on the left side with the duster parked on the right (the mirror image of the robot as drawn) |

**What shares the nose.** There is one nose rail, and the dock, the chassis gripper, the scoop and the chassis mop all need the same floor space ahead of it, which is also where the claws swing in to take or park a tool. So ONE of the four is fitted at a time, each with the same single M3 x 16. Checked combinations:
- dock on: duster and leg mop parked or in the claws; the robot changes them by itself. No chassis gripper, scoop or chassis mop.
- gripper_chassis, scoop or mop_chassis on (dock off): the claws work as grippers, or carry the duster (left) and the leg mop (right), put into the claws by hand; standing clash-checked with both carried. The robot cannot put them down by itself until the dock is back.

Mass and front knee torque by what is fitted (basket full; the nose weight moves the centre of mass forward, so the front foot of a trot pair carries more than half):

| fitted | tools add g | robot g, basket empty | basket full | centre of mass mm | front foot's share | front knee kg.cm | of 17 kg.cm stall |
|---|---|---|---|---|---|---|---|
| dock with duster and leg mop parked | 47 | 1312 | 1406 | +4.8 | 52 % | 4.11 | 24 % |
| gripper_chassis on the nose, duster and leg mop in the claws | 54 | 1319 | 1413 | +4.9 | 52 % | 4.13 | 24 % |
| scoop on the nose, duster and leg mop in the claws | 43 | 1307 | 1402 | +4.1 | 52 % | 4.07 | 24 % |
| mop_chassis on the nose, duster and leg mop in the claws | 46 | 1311 | 1405 | +4.4 | 52 % | 4.09 | 24 % |

Robot without any tool: 1265 g. Cloth and pads are taken as 3, 2 and 7 g, the chassis gripper's screws, horn and lead as 2 g (ASSUMED).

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
| M3 x 12 | 2 |
| M3 x 12 countersunk | 4 |
| M3 x 16 | 1 |
| M3 x 18 | 8 |

| nut | qty |
|---|---|
| M2 nut | 4 |
| M3 nut | 13 |
| M3 nut (nyloc) | 2 |

- the M3 x 16 and its nut in the nose are the lock for whatever is on the nose rail (dock, gripper_chassis, scoop or mop_chassis)
- 1 x MG92B / MG90S micro servo with its single-arm horn and horn screw for gripper_chassis; 2 x M2 x 10 with washers and nuts for its ears (from above through the mount plate, the holes are slots; loose nuts under the ears)
- 4 x disc magnet 6 x 2 mm: one in each dock socket's roof, one in the taper of the duster and of the leg mop, glued, poles to attract (ASSUMED enough to hold a tool)
- microfibre cloth strip, about 25 x 120 mm, for the duster (threaded through the tongue's three slots and wrapped round it; drawn 4 mm thick, ASSUMED)
- hook-and-loop tape (hook side, self-adhesive) and a microfibre pad cut to size under mop_chassis (48 mm long, 48 to 88 wide) and under mop_leg (47 x 17 mm); drawn 4 mm thick, ASSUMED
- a board-to-board cable about 120 mm long (the boards are 80 mm apart, the cable runs under the basket)
- the claw servos' own single-arm horns and horn screws; glue for the TPU pads; about 8 small cable ties

## Servos

- 12 x Hiwonder LX-16A / HX-20L (4 hips, 4 knees, 4 ankles), one bus: board -> hip -> knee -> ankle on each leg
- 3 x MG92B / MG90S micro servo (one per front claw, one in gripper_chassis), PWM, one 3-wire lead each to the board

## Lead ways

- Hip servo: a 10 x 8.5 mm window in the 3 mm wall behind its tail opens into the 9 mm gap between the two hip servos of one end. From there under the inner cap column and through the well's end wall (9 x 6 mm, a plug passes), down a 1.4 mm groove in that wall's face into the 3 mm space under the basket, and through the slots in the well walls at x = +-22 to the boards. The concept's two floor openings under each end's servos are left as drawn; with the sockets on the tail face they are not used.
- Knee servo: from the same gap up through the slot in the hip cap (9 x 8 mm, on the centre line between the cap's two screws) in a free loop to the notch in the cradle's end wall.
- Ankle servo: over the knee to the 10 x 8.5 mm window in the thigh's cross bar. Claw servo: notch at either end of its pocket, tie slots in the fork plate, then along the bus lead and down the front hip cap's slot.
- gripper_chassis servo: out of its upper end, back beside the saddle, through the clip (a slit in the saddle's right side), up over the nose and down the front hip cap's slot (checked empty with keep-out solids).

## Assembly order

1. Tub: four hip servos into their pockets, tails inward, two M2 each through the outer walls. Hip leads down into the space under the basket and out through the well-wall slots.
2. Nuts into the tub's four column slots; knee (and claw) leads up through the hip caps' slots; caps on, two countersunk M3 x 12 each.
3. Each side: four M3 nuts into the pockets on the well side of the wall (tape them, or fit the basket to hold them), board onto its stand-offs with the parts outward, plug the leads, cover over it, four M3 x 18 from outside.
4. Legs as in the claw set: hip bracket onto the hip discs BEFORE the knee servo (it covers four screws), knee servo, thigh, ankle servo, shin. Claw on the bench first: horn in the finger, finger in, servo in, horn screw through the journal, cap with two M2 x 8.
5. Basket: handle on two M3 x 12 with nyloc nuts; lower the basket into the well (it holds the eight board nuts in).
6. Dock: glue the magnets in; slide it down the nose rail onto its stop, M3 x 16 from the front; hang the duster in the left socket and the leg mop in the right from below.
7. gripper_chassis, on the bench: micro servo up into the mount plate's window (shaft down), 2 x M2 x 10 with washers from above into nuts held under the ears; horn on the shaft, moving jaw up onto the horn, horn screw from below. Lead into the saddle's clip.
8. To change what is on the nose: undo the M3, lift the dock or tool up off the rail, slide the other one down, M3 back in. Cloth through the duster's slots; hook tape and pads under the two mop plates.

## Headline numbers

- Standing size: 317 x 229 x 103 mm with nothing on the nose; 373 x 229 x 103 with the dock and both tools parked; 327 mm long with gripper_chassis, 332 mm long with scoop, 325 mm long with mop_chassis. Belly 28 mm.
- Mass, no battery: 1265 g with nothing on the nose (12 servos 636, 2 micro servos 27, boards 60 ASSUMED, 157 screws and nuts 56, leads 22 ASSUMED, prints the rest); 1312 g with the dock and its two tools; heaviest on the front knees: gripper_chassis on the nose, duster and leg mop in the claws, 1319 g.
- Basket: 526 ml, 41 LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml); rim 102 mm above the floor; lifts out by its handle.
- Front knee torque standing in a trot, heaviest combination: 3.9 kg.cm, 4.1 with the basket full (1413 g), against 17 kg.cm stall: under half. Ankle 0.09 kg.cm, shin plumb.
- Clear joint ranges, solids with screws, dock on and tools parked: front (claw) leg hip +6 to +120 deg (drawn 45), knee -36 to +112, ankle -111 to +82; finger opens 129 deg against its own shin, 52 in the drawn stance. Rear leg hip -6 to +120, knee -36 to +112, ankle -119 to +114.
- Tool dock: two socket blocks on a bridge from the nose rail, front 44 mm ahead of the nose, sockets with their mouths down and out. This claw's ankle stops at 82 deg, so its shin cannot hang plumb with the thigh raised: a claw docks with the hip at -4 deg (toed in), thigh 8 deg up, ankle at 80 deg, shin leaning out 18 deg; the parked tools hang at that slant, and their tapers lean 10 deg in the tool to suit. The tool goes 10 mm into its socket along an arc, by the knee, the ankle keeping the shin's direction; off the socket's axis on that path at most 0.98 mm, never less than 0.32 mm inside the socket's clearance (10 deg taper, 0.15 mm per side when seated); the lowest point of claw and tool stays 3.2 mm above the floor with the robot standing as drawn. To let go the finger opens and the hip alone turns 9 deg; to take a tool the same backwards. No latch: the handle is a wedge, wider at the bottom, between the thumb's pad and the finger's pad.

## Changes from the concept drawings

- DOCK MOVED (2026-12-24): the concept's mast on the left cover, which parked a tool over the basket's mouth and blocked lifting the basket out, is gone. The dock is now on the nose rail: two socket blocks on a bridge, after the boards_on_edge_xl330 design but slanted, because this claw docks with its shin leaning out (see Headline numbers). Both covers are plain (mirror images), the basket's collar has no notch for the mast, and the basket lifts out with both tools parked.
- TOOL SET (2026-12-24): rake, wand, sweep blade and its TPU lip are gone; gripper_chassis, scoop, mop_chassis, duster and mop_leg are new (`tools6.py`). The claw-held tools have a wedge handle and a leaning square taper on an arm that runs back under the thigh, instead of the concept's arc tongue.
- Leg and claw: as in claw_basket_lx16a (M2 holes 2.4, sunk heads and 6.4 mm shaft hole in the hip bracket, lead window in the thigh's cross bar, claw servo entry cut, cap with two screws and four prongs in place of ear screws, horn slot and ring journal in the finger, lead notches and tie slots).
- Tub, lead way: a window in the wall behind each hip servo's tail (it was closed), the inner cap column cut away below 6.3 mm, an opening through the well's end wall and a groove down its face.
- Tub: board stand-offs 7 -> 9.6 mm (0.2 mm of wall was left round the nut pocket); the outer hip-cap column's nut slot was a closed box, now open to the lead gap; hip case holes 2.4 mm; nose lock hole 1.5 mm deeper.
- Covers: board screw heads sunk 2.4 mm (flush), screws M3 x 18 instead of M3 x 20, whose tip stood 1.4 mm into the basket well.
- Basket and handle: pivot 0.6 mm higher (2.3 under the rim) with an ear on the basket and 3.3 mm eyes (1.2 and 1.3 mm of wall were left round the pivot hole); the ears stand 1.1 mm over the rim. Tub: 1.5 mm gussets in the well's corners. Covers: roof edges squared (the fillets left a knife edge and 1.0 mm), bosses 10 mm.
- Hip caps: a 9 x 8 mm lead slot each.

## Assumed, checked, not checked

ASSUMED (parameters at the top of `lxleg.py`, geo.py and `tools6.py`): all LX-16A details but its three catalogue sizes (case height, shaft offset, discs, every screw hole, sockets on the tail face); micro servo tower, spline and horn sizes, and where its lead leaves the case; 12 mm of room on a board's outer face, 3 mm behind; boards 60 g; leads 22 g; a 6 x 2 mm magnet pair holds a tool in its socket; joint accuracy good enough for the 0.15 to 1.9 mm lead-in; cloth and pads 4 mm thick and their weights; a 2x4 brick is 31.8 x 15.8 x 9.6 mm.

CHECKED by the script:
- every STEP re-imported: one valid solid, volume as exported (26 files): all good
- whole robot in the drawn stance with the dock on and both tools parked, every solid against every other (prints, servos, discs, boards with placeholder parts, screws, nuts, cloth and pads): no clash
- the same with gripper_chassis, scoop and mop_chassis in turn on the rail and the duster and leg mop held in the claws; the lock's driver path and the front hip's clear swing with each; the chassis gripper's opening, its grip on a brick on the floor, its lead way and ear screws; the robot lowered onto the scoop
- dock, for the duster and for the leg mop (each tried in the left claw with the other parked on the right): claw shut on the seated tool; insertion path in 1 mm steps; carried away below the dock by 48 deg of hip; release (finger opening, then 33 deg of hip in 3 deg steps); the tool's lowest point above the floor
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
  - front hip cap lowered onto the tub over the two hip servos (-z, 20 mm): free
  - left board pushed sideways onto its stand-offs (-y, 15 mm): free
  - left cover pushed sideways over board and pod (-y, 25 mm): free
  - basket with its handle lowered into the well, dock on the nose and both tools parked (and lifted out) (-z, 90 mm): free
  - dock slid down the nose rail (-z, 40 mm): free
  - gripper_chassis slid down the nose rail (-z, 40 mm): free
  - scoop slid down the nose rail (-z, 40 mm): free
  - mop_chassis slid down the nose rail (-z, 40 mm): free
  - gripper_chassis: micro servo pushed up into the mount plate's window (+z, 30 mm): free
  - gripper_chassis: moving jaw pushed up onto the horn (+z, 8 mm): free
- joint ranges: 5 deg steps refined to 1 deg; stops: hip ['FL:cshin/duster@L'] / ['FL:link/cover'], knee ['FL:coxa/FL:link'] / ['FL:knee/FL:link'], ankle ['FL:foot/FL:cshin'] / ['FL:link/FL:cshin'], finger ['FL:coxa/FL:finger']
- wall probe (2500 rays per part; a wall is where the ray leaves by a face within 35 deg of parallel; limit 1.6 mm, 1.2 for TPU):
  - tub: thinnest wall 1.50 mm at [50.9, 50.0, 24.2], 0.4 % of the surface under 1.6; wedge readings near sharp outside edges 0.1 %
  - hipcap_front: thinnest wall 1.80 mm at [73.4, 0.1, 33.2], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.2 %
  - hipcap_rear: thinnest wall 1.82 mm at [-75.2, 0.2, 33.0], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.1 %
  - cover_L: thinnest wall 1.59 mm at [-18.6, 48.7, 56.8], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - cover_R: thinnest wall 1.59 mm at [-18.6, -48.8, 56.8], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.1 %
  - basket: thinnest wall 1.60 mm at [-48.1, 50.0, 65.2], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - handle: thinnest wall 1.59 mm at [3.3, 45.1, 63.2], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - coxa: thinnest wall 1.61 mm at [2.3, 2.2, 40.4], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - link: thinnest wall 1.81 mm at [-4.0, 21.7, 4.2], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - shin: thinnest wall 1.81 mm at [4.1, -20.9, 4.1], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 1.0 %
  - cshin: thinnest wall 1.57 mm at [-19.7, -9.6, -11.9], 0.2 % of the surface under 1.6; wedge readings near sharp outside edges 0.3 %
  - cap: thinnest wall 1.80 mm at [-17.5, -15.6, -11.5], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - finger: thinnest wall 2.00 mm at [-7.6, 20.2, -29.5], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 1.2 %
  - tpu_shoe: thinnest wall 1.49 mm at [9.4, -4.1, -74.7], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - tpu_fpad: thinnest wall 1.50 mm at [-4.5, -3.6, -56.3], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - tpu_boot: thinnest wall 2.24 mm at [7.7, 0.9, -75.0], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - dock: thinnest wall 1.84 mm at [139.4, -14.2, -0.3], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 1.0 %
  - duster_L: thinnest wall 2.40 mm at [29.8, -24.4, -68.5], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.2 %
  - mop_leg_R: thinnest wall 2.40 mm at [7.6, 21.4, -78.0], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.3 %
  - gripper_chassis_body: thinnest wall 1.75 mm at [113.9, -7.2, 25.0], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 1.1 %
  - gripper_chassis_finger: thinnest wall 1.70 mm at [142.2, 10.6, -26.8], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - scoop: thinnest wall 2.00 mm at [120.1, -19.2, -31.2], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 1.0 %
  - mop_chassis: thinnest wall 2.40 mm at [147.5, -29.7, -30.2], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.5 %

NOT checked: print warping and supports; strength (the dock is a long cantilever on one M3 and the rail); the fit of real servos; lead lengths and snagging; the concept's pick-to-basket path and balance; both leg tools were checked in the left claw only (the right claw is its mirror image); the other claw's approach while one holds a tool; whether the magnets hold a tool while walking; how well a 0.7 deg over-shut jaw holds a brick (no pad on the chassis gripper's jaws); whether cloth and pads stay on; walking with a tool held in a claw (its underside is 2 mm below the sole, so that foot cannot be stood on flat); the scoop and the mop plate dragging on a real floor; the front-foot share in the torque table is a plain lever estimate, not a gait simulation; TPU fits.
