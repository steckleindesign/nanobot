# low_drawer_lx16a: printed parts for the low robot with a drawer, Hiwonder LX-16A servos

Written by `_src/low_drawer_lx16a/build.py`; every number below was computed by that script. Nothing here has been printed or fitted.
Checks: **all passed**.

## Printed parts

| file | qty | material | what it is | print orientation | size mm | g each |
|---|---|---|---|---|---|---|
| pan.step | 1 | nylon | chassis: board bay, drawer bay, the two side rails for the hip servos, tail tool rail | belly on the bed | 144 x 181 x 44 | 129.2 |
| lid.step | 1 | nylon | lid: clamps the hip servos, covers the boards, open over the drawer; lead slots | flat | 140 x 181 x 3 | 47.0 |
| drawer.step | 1 | nylon | drawer = the `basket`: slides in from the front, hangs on the pan's ledges; its dustpan lip is the `scoop`; boss with M3 hole and nut pocket for the nose tools | floor on the bed | 69 x 118 x 40 | 31.7 |
| coxa.step | 4 | nylon | hip bracket: two arms on the hip discs, sleeve for the knee servo (all four legs) | on one side, supports in the sleeve | 58 x 39 x 47 | 18.5 |
| link.step | 4 | nylon | thigh: plates on the knee discs, cradle for the foot servo (all four legs) | on one side plate, supports in the cradle | 49 x 49 x 31 | 17.7 |
| shin.step | 4 | nylon | shin: fork on the foot discs, stick, tool rail (all four legs) | on one fork plate | 22 x 49 x 67 | 16.2 |
| socket.step | 1 | nylon | dovetail socket on the front left ankle: picks up the door and takes the leg tools | inner face on the bed | 19 x 8 x 23 | 2.4 |
| drawer_door.step | 1 | nylon | the drawer's door (the old sweeper blade, kept only as the door): shuts the basket, pushes things over the scoop lip; tongue for the socket | blade's front face on the bed, supports under the arm | 36 x 108 x 34 | 10.3 |
| tpu_door_lip.step | 1 | TPU | soft lower edge of the door, glued on | flat | 1 x 100 x 4 | 0.6 |
| tpu_boot.step | 4 | TPU | foot tip, pushed on | open end up | 17 x 17 x 17 | 2.5 |
| gripper_chassis.step | 1 | nylon | chassis gripper body: tab and plate on the drawer header, ring for one MG92B (shaft down), fixed jaw wall, tie lug | upside down, ring on the bed | 91 x 24 x 39 | 6.1 |
| gripper_leg.step | 1 | nylon | leg gripper body: tongue and plate for the front left ankle socket, keeper ear, ring for one MG92B, fixed jaw wall | jaw wall on the bed | 102 x 32 x 31 | 7.0 |
| gripper_finger.step | 2 | nylon | moving finger of either gripper: hub with the horn pocket, blade | hub's top face on the bed, pocket up | 56 x 18 x 10 | 2.3 |
| duster.step | 1 | nylon | duster holder: tongue plate, keeper ear, slotted paddle for a microfibre strip or sleeve | flat on the paddle's outer face | 134 x 10 x 27 | 5.4 |
| mop_chassis.step | 1 | nylon | chassis mop: tab and plate on the drawer header, shoe for a hook-and-loop microfibre pad | shoe's underside on the bed | 44 x 106 x 46 | 12.5 |
| mop_leg.step | 1 | nylon | leg mop: tongue plate, keeper ear, pad plate beyond the foot | plate's outer face on the bed, supports under the pad plate | 110 x 40 x 29 | 6.9 |

16 STEP files, 29 printed pieces. On the robot: nylon 430 g, TPU 11 g (solid); the six new tool pieces are 43 g more (`gripper_finger` is printed twice).
The `tpu_` files are soft TPU (about 95A) and must NOT be ordered in PA12 nylon; tpu_door_lip is a 1.2 mm strip (a cut strip of rubber sheet does the same job).
No left and right versions: hip bracket, thigh and shin are the same part on all four legs (the shin's nut slot then opens forward on two legs and backward on two).
The pan is 144 x 181 x 44 mm: check the printer's bed.

## Tools (2026-12-24: exactly these six)

| Tool | What it is here | Where it mounts | How fitted | Height with it fitted | Changes itself? |
|---|---|---|---|---|---|
| `basket` | the drawer | drawer bay, on the pan's ledges | slid in from the front by hand | working height 50.1 mm, unchanged | no: emptied by hand |
| `scoop` | the drawer's own dustpan lip, with the drawer door as the blade that pushes things over it | front edge of the drawer, on the floor when the robot sits on its belly | part of the drawer; the door is picked up by the front left leg | 50.1 mm, unchanged | the leg takes and leaves the door by itself (re-checked) |
| `gripper_chassis` | fixed jaw + one finger on an MG92B, shaft down, jaws 39 mm open, 75 mm ahead of the mouth, on the floor | drawer header bar (this design's nose mount) | drawer out, one M3 x 10 from below into the nut in the header, drawer back in; door left off | top 40.4 mm above the floor: adds 0.0 mm | no (screwed; lead plugged by hand) |
| `mop_chassis` | shoe with a 30 cm2 hook-and-loop pad in front of the mouth, face 9.0 mm below the belly | drawer header bar, in place of the gripper | the same M3 | adds 0 above; the robot walks it in the mop stance (76.7 mm overall) and cannot sit flat with it on | no |
| `gripper_leg` | the same jaw, finger and servo on a tongue plate, jaws beyond the foot | front left ankle socket (the door's dovetail) | pushed up into the socket from below, one M3 x 12 keeper along the shin, nut in the ear's slot | 36.8 mm with the leg level: adds 0.0 | no |
| `duster` | slotted paddle 62 mm beyond the foot for a microfibre strip or sleeve (bought) | front left ankle socket | as the leg gripper | 32.3 mm: adds 0.0 | no |
| `mop_leg` | pad plate 34 x 40 mm beyond the foot, pad on the floor with the leg level | front left ankle socket | as the leg gripper | 32.3 mm: adds 0.0 | no |

- **The old sweeper blade is kept only because it is the drawer's door** (it shuts the basket and is what pushes things over the scoop lip). File renamed to say so. No other old tool is in this set. The tail rail on the pan stays as an empty mount.
- **Scoop**: no separate part. A wider funnel was not drawn: the front hips stand on both sides of the mouth, so a funnel only gets wider than the drawer some 50 mm ahead of it, and it would lie in the door's sweep.
- **Nose mount**: this design has no nose rail (the leg sweeps across the nose). The drawer's header bar is the mount: tab under it, plate on its front, one M3 and nut. One nose tool at a time; with one on, the door is taken off by hand and the mouth is partly shut, so the robot does not collect.
- **Leg tools**: one at a time on the front left socket, in place of the door. The door's own fit (tongue up, held by weight and taper) holds nothing that is lifted, so these three have a keeper screw, and that is why the robot cannot change them itself. Only the door is self-changed.
- **Grippers**: finger on the stock single-arm horn in a pocket (0.30 clearance), held on the horn side only (no far pivot). Jaws: 38.8 mm open, parallel at 15.8, 5.6 mm shut at the tip. The chassis gripper closes on a 2x4 brick lying lengthwise on the floor ahead of the nose while the robot SITS ON ITS BELLY (no joint torque needed). Leads: tied at the slotted lug on the ring's outer side; the chassis gripper's lead runs back over the lid edge into the board bay through the pan's lead notch, the leg gripper's along the thigh with the ankle lead. Lead length is not modelled.
- **Checked with solids**: each nose tool against chassis and all four legs (gripper: sitting, finger open / on a brick / shut; mop: mop stance and standing); each leg tool on the leg at ten hip angles, level and 15 mm up, against chassis, drawer and all legs: gripper_leg clear at hip 75, 60, 45, 30, 15, 0, -15, -30, -45, -60; the same with the door parked in the mouth; duster clear at hip 75, 60, 45, 30, 15, 0, -15, -30, -45, -60; the same with the door parked in the mouth; mop_leg clear at hip 75, 60, 45, 30, 15, 0, -15, -30, -45, -60; the same with the door parked in the mouth. Fitting from below and the keeper's driver path: free. The door's docking, sweep and swing checks were re-run with the changed drawer (see the printout).
- **Mass**: gripper_chassis 25 g and gripper_leg 26 g fitted (servo included), mop_chassis 19 g, mop_leg 10 g, duster 11 g. Both grippers on: robot 1272 g, knee 4.93 kg.cm standing in a trot = 29 % of stall (under half), 5.12 with a full drawer too; ankle 1.55 kg.cm = 9 %. Mop stance with mop_chassis: knee 3.48 of 8.50, ankle 0.87 of 8.50 kg.cm allowed.
- **Thinnest sections** (designed, not probed): finger blade 3.0, hub roof over the horn pocket 2.35; ring rails beside the servo 1.6; 1.25 mm between each ear screw hole and the servo window (fixed by the MG92B's own ear); jaw wall 2.4 (chassis) / 3.0 (leg); tie lug 1.8 beside its slot; duster paddle 2.4; pad plates 2.4; tab under the header 2.8; nut slot walls 1.6 to 1.8. Every part is over 2 x 2 x 10 mm.
- **Not checked / unproven**: stiffness of the header tab (one M3 carries a nose tool), of the 2.4 mm paddle and pad plates, and of a finger held on the horn only; grip force; whether the MG92B's lead reaches; the pad thickness (3 mm ASSUMED) and with it the mop heights; walking with the mop down; nothing printed.
- **Mop stance**: belly 7.6 mm up (thigh +40, shin +15), 76.7 mm overall; found from the parts' mesh points, clash-checked standing still, not walked.

## Screws, nuts and bought parts

| screw | qty |
|---|---|
| M2 x 10 into servo case | 16 |
| M2 x 4 into servo disc | 16 |
| M2 x 5 into servo case | 32 |
| M2 x 5 into servo disc | 16 |
| M2 x 6 into servo case | 16 |
| M2 x 6 into servo disc | 60 |
| M2 x 8 into servo disc | 4 |
| M3 x 12 | 4 |
| M3 x 14 into M3 standoff | 4 |
| M3 x 6 into M3 standoff | 4 |

| nut | qty |
|---|---|
| M3 nut | 4 |

- 4 x M3 female-female hex standoff, 22 mm (between the two boards)
- camera: PLACEHOLDER block on the lid's front bridge, no mount drawn
- about 12 small cable ties; the shin rails and the tail rail carry nothing in this set
| for the tools | qty | where |
|---|---|---|
| MG92B micro servo with its single-arm horn and horn screw | 2 | one in each gripper |
| M2 x 6 pan head machine screw + M2 hex nut | 4 + 4 | gripper servo ears, from below into plain nuts on the ring |
| M3 x 12 pan head machine screw + M3 hex nut | 3 + 3 | keeper of each leg tool (only one tool is on the leg at a time) |
| M3 pan head machine screw (length in the Tools section) + M3 hex nut | 2 + 1 | nose tools onto the drawer header; the nut stays in the header |
| hook-and-loop microfibre pad, about 3 mm | 2 | cut to the chassis shoe and to the leg pad plate |
| microfibre strip or chenille sleeve | 1 | duster paddle |
| small cable ties | 2 | gripper leads at the tie slots |

## Servos

- 12 x Hiwonder LX-16A / HX-20L (4 hips, 4 knees, 4 ankles), one bus: board -> hip -> knee -> ankle on each leg
- plus 2 x MG92B micro servo (PWM, own 3-wire lead to the board), one in each gripper

## Lead ways

- Hip servo: tail into the lead pocket in the middle of its rail, then through the window in the rail's inner wall into the board bay (concept).
- Knee servo: its tail stands 0.3 mm from the bracket's back wall. A 8.5 mm slot runs up that wall from the servo's middle and 8.5 mm along the sleeve's roof; the lead turns up in the slot and leaves through the roof. From there a free loop to the slot in the lid (14 x 8 mm, one per leg) over the rail's lead pocket.
- Ankle servo: the same slot in the thigh cradle's back wall, joined to the cradle's top window; then along the knee lead.
- The slot is the weak point: between the servo's tail face and the hip servo's corner there are only 5.8 mm, so a plug that leaves the tail face straight must bend inside the slot. If the LX-16A's sockets are on its long sides the roof window is over them.

## Assembly order

1. Pan: four hip servos into the rails, tails to the middle, four M2 each through the outer wall. Leads through the windows into the board bay.
2. Main board on its posts, four M3 x 14 from under the belly into the 22 mm standoffs; second board, four M3 x 6. Plug the hip leads.
3. Four M3 nuts into the pan's slots; lid on, four M3 x 12.
4. Each leg: hip bracket slid onto the hip servo's discs from outside, eight M2. Knee servo into the sleeve, lead up through the slot first, eight M2 into its case. Thigh over the knee discs, eight M2. Foot servo into the cradle, lead up through the slot, four M2 x 10. Shin up over the foot discs, eight M2; on the front left shin the socket goes on with four M2 x 8 in place of the outer four. Boots on.
5. Knee and ankle leads down through the lid's slots to the boards. Lip glued on the door. Drawer in, door down in front of it.
6. Nose tool (gripper_chassis or mop_chassis): drawer out, drop an M3 nut into the pocket in the boss behind the header, hook the tool's tab under the boss, M3 x 10 from below, drawer back in. Gripper: push the MG92B up into the ring from below, 2 x M2 x 6 up through the ears into nuts on the ring; finger over the output, horn into the finger's pocket, horn screw.
7. Leg tool (gripper_leg, duster or mop_leg): door off; push the tool's tongue up into the ankle socket from below, drop an M3 nut into the ear's slot, M3 x 12 along the shin from the foot end until its shank lies over the socket.

## Headline numbers

- Standing size: 348 x 363 x 74 mm, door closed; belly 24 mm above the floor; body 44 mm thick. Stand: hips 45, thighs 15 deg up, shins 29 deg out.
- Mass: 1222 g, no battery or camera (12 servos 636, boards 60 ASSUMED, prints 441 solid, 172 screws with nuts and standoffs 65, leads 20 ASSUMED).
- Drawer: 278 ml behind the closed door, 21 LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml).
- Knee torque standing in a trot (two feet carry the robot): 4.7 kg.cm, 4.9 with the drawer full, against 17 kg.cm stall: under half. Ankle 1.5 kg.cm (1.6 full): under half.
- Clear joint ranges of the front left leg, solids with screws, door closed, other legs standing, each joint moved alone: hip -73 to +100 deg (drawn 45; stops ['socket/tool_sweeper'] / ['coxa/pan']), thigh -95 to +88 above level with the ankle held (stops ['coxa/link'] / ['coxa/link']), ankle bend -115 to +116 (0 = shin in line with the thigh, drawn 76; stops ['link/shin'] / ['foot/shin']). An empty stop means the sweep reached its limit without meeting anything. The rear legs were not swept separately.

## Changes from the concept drawings

- All M2 holes 2.4 mm (were 2.3), M3 3.4.
- Hip bracket: one middle rib replaced by two beside the lead slot; lead slot up the back wall and through the sleeve's roof (the concept had a 10 mm PLACEHOLDER hole that led into the hip servo's sweep); lower arm's heads sunk 1.2 mm and its shaft hole 8 -> 6.4 mm; knee case heads sunk 1.4 mm.
- Thigh: lead slot up the cradle's back wall into the top window; foot case heads sunk 2.0 mm. Shin: the tool rail is part of it (one solid).
- Pan: tail tool rail made part of it (it was drawn but not in the concept's print list); board posts 7 -> 9.6 mm and the board screws come up from below with sunk heads (the hex pockets under the belly are filled); lid nut slots 0.4 mm longer at the closed end.
- Rear lid screws moved from y = +-40 to +-55.2 (pan bosses, nut slots, lid holes): as drawn, boss, nut and screw passed through the boards, a standoff and a post.
- Pan: the blocks for the side lid screws 8 -> 9.2 mm wide (1.1 mm was left beside the nut slot).
- Lid: four lead slots. Lip strip 1.2 mm thick (was 0.7). Drawer: side walls 1.4 -> 1.6 mm, the floor's front edge 1.0 mm (was 0.3; still under 1.6, it is the dustpan's lip). Socket: 0.8 mm taller. Thigh: pads round the foot case screws 4 -> 6 mm. Sweeper: as drawn.

## Assumed, checked, not checked

ASSUMED (parameters at the top of `build.py` and in chassis_concept.py): all LX-16A details but its three catalogue sizes (case height, shaft offset, discs, every screw hole, sockets on the tail face); boards 60 g with 8 and 22 mm of room; leads 20 g; the sweeper's tongue stays in the socket by its taper and weight (the concept's, no latch).

CHECKED by the script:
- every STEP re-imported: one valid solid, volume as exported (16 files): all good
- whole robot standing with the door closed, every solid against every other (prints, servos, discs, boards, standoffs, camera block, screws, nuts): no clash
- front left leg parked with its socket on the sweeper's tongue (front right leg turned to hip 90 as in the concept, rear legs standing), against everything else: no clash
- driver path (30 mm straight behind every screw head) against the parts fitted before it, front left leg and chassis: all clear
- insertion paths, solids moved along the path in steps:
  - hip servo with its discs lowered into its rail in the pan (-z, 45 mm): free
  - main board lowered onto its posts (-z, 25 mm): free
  - lid lowered onto the pan over the four hip servos and the boards (-z, 20 mm): free
  - hip bracket slid onto the hip servo's two discs from outside (-x, 30 mm): free
  - knee servo with its discs pushed into the sleeve (-x, 40 mm): free
  - thigh slid over the knee servo's discs (-x, 30 mm): free
  - foot servo with its discs pushed into the thigh's cradle (-x, 30 mm): free
  - shin's fork pushed up over the foot servo's discs (+z, 30 mm): free
  - socket onto the front left shin's fork plate (+y, 15 mm): free
  - drawer pushed in from the front, door off, robot standing (-x, 75 mm): free
  - socket (leg parked at hip -75, thigh 1, shin level) lowered onto the sweeper's tongue (-z, 15.0 mm): free
- wall probe (2500 rays per part; a wall is where the ray leaves by a face within 35 deg of parallel; limit 1.6 mm, 1.2 for tools and TPU):
  - pan: thinnest wall 1.70 mm at [37.0, -87.6, 8.9], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.6 %
  - lid: thinnest wall 3.00 mm at [-34.3, 34.3, 32.0], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - drawer: thinnest wall 1.00 mm at [50.0, 32.8, -9.0], 3.6 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - coxa: thinnest wall 1.60 mm at [39.4, 17.9, 15.8], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - link: thinnest wall 1.80 mm at [93.0, -20.4, 8.1], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 0.0 %
  - shin: thinnest wall 1.80 mm at [107.4, 22.4, 12.2], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 1.1 %
  - socket: thinnest wall 1.65 mm at [120.3, -26.7, 3.1], 0.0 % of the surface under 1.6; wedge readings near sharp outside edges 3.0 %
  - drawer_door: thinnest wall 1.80 mm at [34.5, -49.6, -1.5], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.4 %
  - tpu_door_lip: thinnest wall 1.20 mm at [46.6, -42.1, -3.9], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - tpu_boot: thinnest wall 2.24 mm at [119.2, 0.9, -48.8], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - gripper_chassis: thinnest wall 1.25 mm at [59.2, 0.0, 8.6], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - gripper_leg: thinnest wall 1.25 mm at [162.0, -43.4, 10.1], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.8 %
  - gripper_finger: thinnest wall 0.95 mm at [7.0, 2.8, 4.6], 0.4 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - duster: thinnest wall 1.60 mm at [125.2, -28.6, 15.4], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.8 %
  - mop_chassis: thinnest wall 2.40 mm at [57.8, -11.9, -12.1], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.0 %
  - mop_leg: thinnest wall 1.60 mm at [125.9, -30.6, 15.4], 0.0 % of the surface under 1.2; wedge readings near sharp outside edges 0.6 %

The tool checks' printout:

```
    gripper_chassis  x1   6.1 g  91 x 24 x 39  one solid True, valid True
    gripper_leg      x1   7.0 g  103 x 32 x 31  one solid True, valid True
    gripper_finger   x2   2.3 g  56 x 18 x 10  one solid True, valid True
    duster           x1   5.4 g  135 x 10 x 27  one solid True, valid True
    mop_chassis      x1  12.5 g  44 x 106 x 46  one solid True, valid True
    mop_leg          x1   6.9 g  110 x 40 x 29  one solid True, valid True
grippers: jaws 38.8 mm apart at the tip opened (-30 deg), parallel at 15.8 mm (0 deg), 5.6 mm at the tip shut (+12 deg); blade and jaw 9.5 mm high, reaching 48 mm from the shaft
gripper_chassis on the drawer header, robot sitting on its belly, legs in the sit pose, finger open / at a brick / shut, brick in the jaws on the floor: no clash; top 40.4 mm above the floor (working height 50.1: adds 0.0); jaws reach 75 mm ahead of the mouth; underside 1.0 mm above the floor
mop_chassis on the drawer header, robot in the mop stance (shoe drawn for a belly 8.0 mm up) and standing: no clash; pad 28 x 106 mm = 30 cm2, its face 9.0 mm below the belly (1 mm of press in the mop stance); top below the lid: adds 0 to the height; the robot cannot sit flat on its belly with it on
gripper_leg on the front left socket, robot sitting, leg level at the door's height and 15 mm up, hip at 75, 60, 45, 30, 15, 0, -15, -30, -45, -60: no clash at hip 75, 60, 45, 30, 15, 0, -15, -30, -45, -60; with the door parked in the mouth as well: 75, 60, 45, 30, 15, 0, -15, -30, -45, -60; first stops none; own parts: no clash; top 36.8 mm above the floor (adds 0.0)
duster on the front left socket, robot sitting, leg level at the door's height and 15 mm up, hip at 75, 60, 45, 30, 15, 0, -15, -30, -45, -60: no clash at hip 75, 60, 45, 30, 15, 0, -15, -30, -45, -60; with the door parked in the mouth as well: 75, 60, 45, 30, 15, 0, -15, -30, -45, -60; first stops none; own parts: no clash; top 32.3 mm above the floor (adds 0.0)
mop_leg on the front left socket, robot sitting, leg level at the door's height and 15 mm up, hip at 75, 60, 45, 30, 15, 0, -15, -30, -45, -60: no clash at hip 75, 60, 45, 30, 15, 0, -15, -30, -45, -60; with the door parked in the mouth as well: 75, 60, 45, 30, 15, 0, -15, -30, -45, -60; first stops none; own parts: no clash; top 32.3 mm above the floor (adds 0.0)
fitting: each leg tool raised onto the socket from 16 mm below, 1 mm steps, against the front left leg: free
keeper screw: 4.4 mm driver, 40 mm long, along the shin from the foot end: clear on all three
nose lock: M3 x 10 from below through the tab into the nut in the header's top (5.2 mm of header under the nut); the drawer is slid out to fit a nose tool, so the driver path is free
duster: paddle 62 mm beyond the foot tip, 2.4 mm thick, two 20 x 4 mm slots; mop_leg: pad 34 x 40 mm = 13.6 cm2 beyond the foot, on the floor with the leg level at the door's height
tool masses fitted (print + MG92B 13.8 + 2.5 screws, horn, lead ASSUMED): gripper_chassis 24.7 g, gripper_leg 25.6 g; mop_chassis 18.5 g with a 6 g pad (ASSUMED); mop_leg 9.9 g with pad; duster 11.4 g with a 6 g cloth (ASSUMED)
heaviest set, both grippers on (+50 g, robot 1272 g): knee 4.93 kg.cm standing in a trot = 29 % of 17.0 stall (under half); ankle 1.55 = 9 % of 17.0; with a full drawer as well: knee 5.12
mop stance with mop_chassis (+19 g), trot: knee 3.48 of 8.50 allowed, ankle 0.87 of 8.50 (under half of stall; the pad's own drag and the weight it carries are not in this)
front left leg holding gripper_leg level off the floor: ankle 0.17 kg.cm, knee 0.31 kg.cm (tool only; 26 g at 68 mm from the ankle axis)
TOOL clash and solid findings: 0
```

NOT checked: print warping and supports; strength (the slotted back walls above all); the fit of real servos; lead lengths and snagging; the concept's crouch, sit, sweep and door-opening moves (not re-run with screws and the changed parts); whether the tongue stays seated while sweeping; TPU fits.
