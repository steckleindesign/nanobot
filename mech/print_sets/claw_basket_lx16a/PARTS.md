# claw_basket_lx16a: printed parts for the claw + lift-off basket robot, Hiwonder LX-16A servos

Written by `_src/claw_basket_lx16a/build.py`; every number below was computed by that script (tools changed 2026-12-24). Nothing here has been printed or fitted.
Checks: **all passed**.

## Printed parts

| file | qty | material | what it is | print orientation | size mm | g each | thinnest wall mm |
|---|---|---|---|---|---|---|---|
| tub.step | 1 | nylon | chassis lower half: four hip pockets, bay for both boards, nose with the tool rail | as it stands, belly on the bed; supports in the connector windows | 179 x 80 x 44 | 94.9 | 1.60 |
| deck.step | 1 | nylon | lid: clamps the hip servos, closes the bay, lead slots at both ends | flat, top face up | 167 x 83 x 3 | 21.0 | 3.00 |
| basket.step | 1 | nylon | BASKET, lifts off, spigot into the lid's window | floor on the bed | 112 x 88 x 33 | 26.5 | 1.60 |
| handle.step | 1 | nylon | BASKET bail on two M3 pivots | flat | 46 x 84 x 7 | 3.7 | 1.89 |
| coxa.step | 4 | nylon | hip bracket with the knee servo's cradle (same part on all four legs) | on one side (a cradle wall on the bed) | 48 x 39 x 70 | 18.9 | 1.61 |
| link.step | 4 | nylon | thigh: plates on the knee discs, clamps the foot servo (all four legs) | on one side plate | 55 x 49 x 23 | 11.9 | 1.81 |
| shin.step | 2 | nylon | rear shin with the tool rail | on one fork plate | 22 x 49 x 85 | 16.9 | 1.81 |
| cshin_L.step | 1 | nylon | LEG GRIPPER: claw shin, fork, claw servo housing, thumb, cheek, tool rail (left) | cap side down, supports in the pocket | 36 x 49 x 89 | 22.2 | 1.57 |
| cshin_R.step | 1 | nylon | LEG GRIPPER: claw shin, fork, claw servo housing, thumb, cheek, tool rail (right, mirror image) | cap side down, supports in the pocket | 36 x 49 x 89 | 22.2 | 1.57 |
| cap_L.step | 1 | nylon | LEG GRIPPER: closes the claw servo's pocket; four prongs hold the servo's ears (left) | outer face down, prongs up | 36 x 23 x 31 | 2.5 | 1.80 |
| cap_R.step | 1 | nylon | LEG GRIPPER: closes the claw servo's pocket; four prongs hold the servo's ears (right, mirror image) | outer face down, prongs up | 36 x 23 x 31 | 2.5 | 1.80 |
| finger_L.step | 1 | nylon | LEG GRIPPER: moving jaw on the claw servo's horn (left) | on the jaw's side face, journal up | 15 x 35 x 58 | 7.2 | 2.00 |
| finger_R.step | 1 | nylon | LEG GRIPPER: moving jaw on the claw servo's horn (right, mirror image) | on the jaw's side face, journal up | 15 x 35 x 58 | 7.2 | 2.00 |
| tpu_shoe.step | 2 | TPU | sole and thumb pad, pushed onto the thumb (glue if loose) | on its side | 12 x 26 x 40 | 3.1 | 1.49 |
| tpu_fpad.step | 2 | TPU | finger pad, glued into the finger's recess | flat | 2 x 25 x 32 | 1.9 | 2.00 |
| tpu_boot.step | 2 | TPU | rear foot tip, pushed on | open end up | 17 x 17 x 17 | 2.5 | 2.24 |
| tool_gripper_body.step | 1 | nylon | CHASSIS GRIPPER body for the nose rail: rail block, servo plate (micro servo hangs shaft down), fixed jaw, lead clip | upside down, servo plate on the bed | 50 x 38 x 63 | 9.6 | 1.36 |
| tool_gripper_jaw.step | 1 | nylon | CHASSIS GRIPPER moving jaw, on the micro servo's horn (arm in a 2 mm recess, horn screw from below) | recess up | 38 x 11 x 8 | 1.4 | 1.60 |
| tool_scoop.step | 1 | nylon | SCOOP for the nose rail: dustpan, lip 1 mm above the floor | on its back wall, mouth up | 57 x 84 x 66 | 20.5 | 1.23 |
| tool_mop_chassis.step | 1 | nylon | CHASSIS MOP for the nose rail: plate for a hook-and-loop microfibre pad | plate on the bed | 47 x 96 x 63 | 13.8 | 2.00 |
| tool_duster.step | 1 | nylon | DUSTER for a rear shin rail: slotted tongue for a microfibre strip | tongue on the bed | 70 x 20 x 22 | 4.7 | 1.75 |
| tool_mop_leg.step | 1 | nylon | LEG MOP for a rear shin rail: pad plate beside the foot | plate on the bed | 43 x 42 x 36 | 6.6 | 1.75 |

22 STEP files, 32 printed pieces. Nylon 423 g, TPU 15 g (solid; the six tool files are 57 g of that).
The `tpu_` files are soft TPU (about 95A) and must NOT be ordered in PA12 nylon; tpu_fpad is a 2.0 mm sheet (the concept's was 1.5). Everything else is drawn for nylon (PA12 or printed PA).
`_L` is the robot's left front leg, `_R` the right; the `_R` files are mirror images. The claw servo fits a mirrored pocket turned over (it is taken to be symmetric about its mid-plane).
coxa, link and shin are the same part on the left and right: they are symmetric about the leg's plane, apart from the shin's nut slot, which may open to either side.

## Screws, nuts and bought parts

| screw | qty |
|---|---|
| M2 x 12 into servo case | 16 |
| M2 x 5 into servo disc | 32 |
| M2 x 5 into servo shaft | 2 |
| M2 x 6 into servo case | 16 |
| M2 x 6 into servo disc | 64 |
| M2 x 8 | 6 |
| M2 x 8 into servo case | 16 |
| M3 x 12 | 4 |
| M3 x 12 countersunk | 4 |
| M3 x 12 into M3 standoff | 4 |
| M3 x 16 | 1 |
| M3 x 6 into M3 standoff | 4 |

| nut | qty |
|---|---|
| M2 nut | 4 |
| M2 nut (nyloc) | 2 |
| M3 nut | 7 |
| M3 nut (nyloc) | 2 |

- 4 x M3 female-female hex standoff, 22 mm (between the two boards)
- glue for the TPU pads
- microfibre cloth strip about 22 x 150 mm (duster); hook-and-loop tape and microfibre pads 96 x 40 mm (chassis mop) and 42 x 38 mm (leg mop), pad and tape together taken as 4 mm thick
- the three micro servos' own single-arm horns and horn screws; the LX-16A's own disc (horn) screws if they are not M2 x 5 / 6
- about 8 small cable ties

## Servos

- 12 x Hiwonder LX-16A / HX-20L (4 hips, 4 knees, 4 ankles), one bus: board -> hip -> knee -> ankle on each leg
- 3 x MG92B / MG90S micro servo (one per front claw, one in the chassis gripper), PWM, one 3-wire lead each to the board (a third PWM output is ASSUMED free)

## Lead ways

- Hip servo: a 10 x 8.5 mm window in the 3 mm wall behind its tail (the concept's wall was closed) opens into the 9 mm gap between the two hip servos of one end; the tub has a window from that gap into the board bay (concept). The two plugs of one end face each other across that gap.
- Knee servo: from the same gap up through the lid's lead slot (13 x 8 mm, on the centre line, outside both cradles' 33 mm sweep) in a free loop to the notch in the cradle's end wall. Leave about 60 mm of slack for the hip swing.
- Ankle servo: from the knee servo's second socket over the knee to the 10 x 8.5 mm window in the thigh's cross bar, which faces the ankle servo's tail. Tie it to the bar above the window.
- Claw servo: flat lead out through a notch at either end of the pocket (closed by the cap), up the outside of the cap, tied at the two slots in the fork plate, then along the bus lead: thigh cross bar, cradle notch, lid slot, board.
- Chassis gripper servo (drawn as a solid, in the stance clash check): out of the case end, back to the clip on the right side of the rail block, up, over the nose to the centre line, back along the lid to the front lead slot and down to the board. Unplug it at the board to change the nose tool.

## Assembly order

1. Tub: drop the four hip servos into their pockets, tails inward. Eight M2 through the bay-side walls (from inside the empty bay), eight through the outer walls. Plug the hip leads and pass them into the bay.
2. Main board on its four posts: M3 x 12 from under the belly through post and board into the 22 mm standoffs. Second board on the standoffs, four M3 x 6.
3. Knee leads up from the gap; lid on (leads through its two slots); nuts into the tub's four slots; four countersunk M3 x 12.
4. Each leg: push the hip bracket onto the hip servo's two discs from outside (leg straight out). Four M2 from above (heads sunk in the platform), four from below. Do this BEFORE the knee servo goes in: it covers the top four.
5. Knee servo down into the cradle, tail to the end wall, lead through the notch; four M2 through the cradle walls.
6. Thigh onto the knee servo's discs from outside (eight M2). Ankle servo into the thigh from its outer end, tail first, lead through the cross bar's window; four M2 x 12 through plate and pad.
7. Rear legs: shin onto the ankle discs with the shin in line with the thigh (eight M2), TPU tip on.
8. Front legs, claw first on the bench: horn into the finger's slot; slide the finger in between housing and cheek, 1.9 mm towards the housing, then sideways so the ring journal enters the cheek. Push the claw servo in from the open side, turn the horn until the spline goes in, fit the horn screw through the journal. Lead out through a notch, cap on (prongs up the ear slots), nuts into their two slots, two M2 x 8. Shoe and pad on. Then the claw shin onto the ankle discs (eight M2).
9. Basket: handle on two M3 x 12 with nyloc nuts, not tight. Lower the basket onto the lid.
10. Chassis gripper, on the bench: micro servo pushed up into the plate from below (shaft down), 2 x M2 x 8 from below through the ears, nuts on top; horn on the spline, arm forward; moving jaw up onto the horn, horn screw from below.
11. Tools, by hand: ONE nose tool (chassis gripper, scoop or chassis mop) down the nose rail onto its stop, M3 x 16 from the front, nut in the nose's slot; duster and leg mop up the two rear shin rails, M3 x 12 each. Cloth through the duster's slots; hook-and-loop on both pad plates.

## Tools

Exactly the six starting tools of 2026-12-24. All are fitted BY HAND with one M3 each; the robot cannot change a tool by itself (none of the five clip-on tools can be self-swapped; the claws are part of the legs). Nose tools share the one nose rail, one at a time.

| tool | files | where it mounts | how fitted | what was checked |
|---|---|---|---|---|
| gripper_leg (x 2) | cshin, cap, finger (L and R), tpu_shoe, tpu_fpad | both front legs: the claw shin is the leg's shin | part of the leg; its own micro servo in the shin's head | finger opens 129 deg against its own shin, 52 deg in the drawn stance; insertions and drivers below |
| gripper_chassis | tool_gripper_body, tool_gripper_jaw | nose rail | slides down the rail, M3 x 16 from the front; micro servo hangs shaft down under the plate (2 x M2 x 8, loose nuts), lead in the clip | jaws 3.5 to 11.0 mm above the floor with the robot STANDING as drawn (no crouch needed); open 43 mm at the tips at 50 deg; a 2x4 brick lying on the floor lengthwise ahead of the nose fits between the shut jaws (16.2 mm gap on its 15.8 mm width, 24 mm of its length held): no clash; jaw swept 0 to 50 deg: clear |
| scoop | tool_scoop | nose rail | slides down the rail, M3 x 16 from the front | lip underside 1 mm above the floor standing, blunt 1.2 mm edge with a ramp behind it; mouth 81 mm, 50 deep, about 41 ml; front hip then swings +14 to +133 deg |
| basket | basket, handle | on the lid, spigot in the lid's window | lowered on, lifted off by its handle; no screw | lowering and lift-off path below |
| duster | tool_duster | a rear shin rail (drawn: rear left) | slides up the rail, M3 x 12 from outside; bought cloth strip through three slots | reaches 74 mm beyond the foot, 14 mm above the floor standing; rear leg with it: hip -6 to +133, knee -36 to +112, ankle -119 to +114 |
| mop_chassis | tool_mop_chassis | nose rail | slides down the rail, M3 x 16 from the front; bought pad on hook-and-loop | 96 x 40 mm plate 4 mm above the floor standing, so a 4 mm pad lies on the floor; front hip then swings +19 to +133 deg |
| mop_leg | tool_mop_leg | a rear shin rail (drawn: rear right) | slides up the rail, M3 x 12 from outside; bought pad on hook-and-loop | 42 x 38 mm plate beside the foot, pad face level with the sole when the shin is plumb; rear leg with it: hip -6 to +133, knee -36 to +112, ankle -119 to +114 |

Fitted weight (printed + bought): gripper_chassis 28 g, scoop 21 g, mop_chassis 19 g, duster 8 g, mop_leg 9 g.

## Headline numbers

- Standing size: 279 x 229 x 102 mm (length x width x height) without clip-on tools; 322 x 296 mm in plan with chassis gripper, duster and leg mop. Belly 28 mm above the floor.
- Mass, no battery: 1193 g bare (12 servos 636, 2 micro servos 27, boards 60 ASSUMED, prints 382 solid, leads 20 ASSUMED, screws, nuts, standoffs 69); 1239 g with the heaviest tools on (gripper_chassis, duster, leg mop); 1275 g with the basket full as well.
- Basket: 212 ml, 16 LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml); rim 102 mm above the floor; lifts straight off.
- Knee torque standing in a trot (two feet down), front knee: 3.4 kg.cm bare, 3.6 with the heaviest tools, 3.7 with the basket full as well, against 17 kg.cm stall: 22 %, under half of stall. The nose tool hangs 112 mm ahead of the centre, the front feet are at 116: 99 % of its weight is put on one front foot (lever rule about the diagonal foot), the rest of the robot is halved.
- Ankle torque in the same stance: 0.07 kg.cm (0.08 loaded): the shin is plumb, the sole's centre is 1.2 mm from the ankle axis.
- Clear joint ranges, solids with screws: front (claw) leg with the chassis gripper on the nose: hip -6 to +133 deg (drawn 45), knee -36 to +112 (thigh above level, ankle as drawn), ankle -111 to +82 (from straight); the finger opens 129 deg against its own shin, 52 deg in the drawn stance, where it meets coxa. Rear leg hip -6 to +133, knee -36 to +112, ankle -119 to +114 (bare; with a tool: see Tools).

## Changes from the concept drawings

- All M2 holes 2.3 -> 2.4 mm. Hip bracket: disc screw heads sunk 2 mm top and bottom (the knee servo lies on the top ones), shaft access hole 8 -> 6.4 mm so 1.6 mm stays beside the sunk heads.
- Thigh: 10 x 8.5 mm lead window through the cross bar (it stood 0.3 mm from the ankle servo's tail, covering the sockets).
- Claw shin: the claw servo could not be pushed in (cross bar and fork plate stood 1 mm in its way): entry cut under them; tower hole deepened for the tower's overhang; bigger cheek boss (17.4 mm) and 13.5 mm bore for a ring journal; pad under the cap's tab; lug on the housing for a second cap screw; two lead notches; two tie slots.
- Cap: second screw, four prongs that hold the servo's ears. The concept's M2 screws through the ears are gone: a nut beside the inner ear stands 0.15 mm inside the servo's tower.
- Finger to horn (was assumed): through slot in the finger's root arm for the servo's single-arm horn, form fit; ring journal round it, 1.7 mm into the cheek (the concept's 3.7 mm pin journal could not be assembled into a one-piece shin). The 1 mm lip under the finger pad (knife edge) is cut off.
- Lid: two 13 x 8 mm lead slots. Tub: a lead window in the wall behind each hip servo's tail (it was closed); board screws come up from under the belly into standoffs (the nut pockets there are filled), blade lock hole 1.5 mm deeper for an M3 x 16.
- Tools (2026-12-24): the concept's blade, pod, hook and magnet foot are replaced by the six starting tools (`tools6.py`); the nose and rear shin rails and their locks are the concept's. The claw rails stay on the claw shins, unused. Basket, handle, shoe, pads: as drawn.

## Assumed, checked, not checked

ASSUMED (parameters at the top of `lxleg.py`): LX-16A case height 32, shaft 11 from the end, 20 x 3 mm discs with four M2 holes on a 14 mm circle at 45 deg, every case screw position (the concept's), both bus sockets on the tail end face, plug 8 x 5 mm. Micro servo: tower 4 mm, spline 3.2 mm, horn boss 7 x 4 mm, arm 14.5 mm long, 6 -> 4.2 mm wide, 1.6 thick; lead leaves at one end of the case bottom. Boards 60 g, leads 20 g. Chassis gripper: its horn arm's far face 8.3 mm above the servo's case top, arm 5 x 13.5 x 2 mm in a 2 mm recess; horn, screws and lead 4 g. Pad with hook-and-loop 4 mm thick; cloth 3 g, pads 5 and 2.5 g; the soft duster is drawn as a placeholder block. TPU friction and the grasp numbers are the concept's and were not re-run.

CHECKED by the script:
- every STEP re-imported: one valid solid, volume as exported (22 files): all good
- whole robot in the drawn stance with chassis gripper (servo, lead, gripped brick apart), duster and leg mop on, every solid against every other (printed parts, servos, discs, boards, standoffs, screws, nuts), then scoop and chassis mop each in the gripper's place: no clash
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
  - lid lowered onto the tub over servos and boards (-z, 30 mm): free
  - basket with its handle lowered between the four hip stacks onto the lid (and lifted off) (-z, 60 mm): free
  - duster slid up the rear shin's rail from below (+z, 30 mm): free
  - mop_leg slid up the rear shin's rail from below (+z, 30 mm): free
  - micro servo pushed up into the chassis gripper's plate (+z, 30 mm): free
  - moving jaw pushed up onto the horn under the chassis gripper (+z, 12 mm): free
  - nose tool 'gripper', complete, slid down the nose rail with the robot standing (-z, 40 mm): free
  - nose tool 'scoop', complete, slid down the nose rail with the robot standing (-z, 40 mm): free
  - nose tool 'mop', complete, slid down the nose rail with the robot standing (-z, 40 mm): free
- joint ranges above: 5 deg steps refined to 1 deg; the front leg's hip against the body, the basket, the nose tool and the neighbouring legs standing; stops: hip ['FL:coxa/tub'] / ['FL:link/basket'], knee ['FL:coxa/FL:link'] / ['FL:knee/FL:link'], ankle ['FL:foot/FL:cshin'] / ['FL:link/FL:cshin'], finger ['FL:coxa/FL:finger']
- wall probe (2500 rays per part, straight in from the surface; a wall is where the ray leaves by a face within 35 deg of parallel; limit 1.6 mm, 1.2 for tools and TPU):
  - tub: thinnest wall 1.60 mm at [2.9, -39.9, 24.0], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.1 %
  - deck: thinnest wall 3.00 mm at [-50.3, -9.5, 32.0], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - basket: thinnest wall 1.60 mm at [-33.7, 40.2, 49.1], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - handle: thinnest wall 1.89 mm at [0.3, 39.3, 58.5], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - coxa: thinnest wall 1.61 mm at [2.3, 2.2, 40.4], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - link: thinnest wall 1.81 mm at [-4.0, 21.7, 4.2], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - shin: thinnest wall 1.81 mm at [2.8, -23.2, -2.8], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.9 %
  - cshin: thinnest wall 1.57 mm at [-19.7, -9.6, -11.9], 0.2 % of the surface under 1.6; wedge readings near sharp outside edges 0.3 %
  - cap: thinnest wall 1.80 mm at [-17.5, -15.6, -11.5], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - finger: thinnest wall 2.00 mm at [-7.6, 20.2, -29.5], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 1.3 %
  - tpu_shoe: thinnest wall 1.49 mm at [9.4, -4.1, -74.7], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - tpu_fpad: thinnest wall 2.00 mm at [-3.0, -2.0, -47.3], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - tpu_boot: thinnest wall 2.24 mm at [7.7, 0.9, -75.0], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - tool_gripper_body: thinnest wall 1.36 mm at [108.3, 12.2, -16.1], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 1.3 %
  - tool_gripper_jaw: thinnest wall 1.60 mm at [122.9, 11.2, -30.9], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - tool_scoop: thinnest wall 1.23 mm at [147.7, -27.9, -35.6], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.5 %
  - tool_mop_chassis: thinnest wall 2.00 mm at [134.3, 47.4, -32.6], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.6 %
  - tool_duster: thinnest wall 1.75 mm at [11.3, 0.5, -53.6], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 1.5 %
  - tool_mop_leg: thinnest wall 1.75 mm at [13.0, -0.5, -53.3], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 1.4 %

NOT checked: print warping and support removal; strength of anything (the nose tools hang from the rail on a 4.5 x 18 mm strut); whether the mop pads stay on the floor while the body bobs in a walk (the plates are rigid; only the pad gives); grip force and friction of the bare nylon jaws; any motion that pushes things into the scoop (a claw's reach across its mouth was not searched); the duster in use; the fit of real servos (all hole positions are assumed); lead lengths and whether the free loops snag; the pick-to-basket path, balance, lowest crouch and fold from the concept (not re-run with the changed claw shin); the 0.3 mm play between finger, servo tower and cheek; TPU fits.
