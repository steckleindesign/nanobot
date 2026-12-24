# Printable part sets, 2026-12-23: six designs x three servos

The owner picked six round-4 concepts and wants, for each, a COMPLETE set of 3D-printable parts for each of three
servo types. Eighteen sets. You do one job from this list (your task text says which).

Designs (concept folders under `/home/pstecklein/repos/nanobot/mech/variants_2026-12-22/`, read-only):
`side_holsters` (r4_side_holsters), `claw_basket` (r4_claw_basket), `mini` (r4_mini), `boards_on_edge`
(r4_boards_on_edge), `boards_in_belly` (r4_boards_in_belly), `low_drawer` (r4_low_drawer).
Servos: `lx16a`, `mg92b`, `xl330`.

Read first: `variants_2026-12-22/BRIEF.md` (house rules, run command, gotchas; its temp path is replaced below),
`variants_2026-12-22/BRIEF_ROUND4.md`, your design's script, sheet and the scripts it imports, and
`/home/pstecklein/repos/nanobot/mech/HARDWARE.md` (what the owner has printed and fitted before).

## Where things go
- STEP files, and nothing else but `PARTS.md` and `assembly.png`: `/home/pstecklein/repos/nanobot/mech/print_sets/<design>_<servo>/`
- Your scripts: `/home/pstecklein/repos/nanobot/mech/print_sets/_src/<design>_<servo>/`
- Temp: `/tmp/claude-1000/s/694081640471/scratchpad/p_<design>_<servo>/` (use as SHELL_TMP; keep helper scripts in it)
- Edit nothing else. No git. Do not spawn agents. Do not ask questions.

## The servos
- `lx16a`: Hiwonder LX-16A / HX-20L, as every concept assumes (constants in `chassis_concept.py`). Case height,
  shaft offset, disc sizes and ALL screw holes are still ASSUMED. Keep them as named parameters at the top.
- `mg92b`: MG92B / MG90S micro servo, MEASURED by the owner (numbers in BRIEF.md and in
  `variants_2026-12-22/stack_leg_claw/stack_leg_claw.py`): body 22.5 x 12 x 25, ears 31 tip to tip, 2 thick, holes 28
  apart, shaft 5 from the nearer end, 13.4-13.8 g, about 2-3 kg.cm. ONE output shaft, no idler: a joint is held on
  the horn side only unless you add a printed or screw pivot on the far side, in line with the shaft. Say which you
  did at every joint. PWM, one 3-wire lead per servo to the board. The owner's present robot uses these: look at
  `mech/hip_bracket`, `mech/femur_plate`, `mech/foot` and HARDWARE.md for horn and ear fits that already worked.
- `xl330`: Dynamixel XL330 / XC330 size, 20 x 34 x 26 mm, 18-23 g, 5 V bus servo. Twelve are arriving: four strong
  (about 5-9 kg.cm stall, use at the KNEES) and eight XL330-M077 (about 2.2 kg.cm stall, hips and ankles). Take the
  shaft position, horn, rear boss or idler, cable exits and case screw holes from the published ROBOTIS drawing /
  e-manual (web search and fetch allowed for that; never put the owner's name or project in a query). Cite what you
  read; mark what you could not find as ASSUMED.
A gripper finger, where the design has one, is driven by its own small servo: MG92B size for `lx16a` and `mg92b`
sets; for `xl330` sets also MG92B size unless you show an XL330 is better. Draw it and its pocket.

The robot shrinks or grows with the servo. Keep the design's IDEA and both 100 x 60 mm boards (hole pattern 92 x 52);
resize links, brackets, basket and docks to suit, and check the knee and ankle torque for the estimated mass against
the servo (stay under half of stall standing in a trot; say so if you cannot).

## What "printable" means here
1. EVERY printed part of the whole robot is a STEP file: chassis parts, all four legs' parts, basket or drawer, docks,
   tools, covers. Parts inherited from another script are exported too. Left and right hand parts are separate
   files (`_L`, `_R`) wherever a mirror image is needed; if the servo's own asymmetry means a mirror image does not
   fit, design the other hand properly. Soft parts get the prefix `tpu_`.
2. Each STEP is ONE valid solid, in millimetres, re-imported and checked (`isValid`, one solid, volume > 0).
3. Fastened as the house rules say: never thread into plastic; M2 / M2.5 / M3 clearance holes (2.4 / 2.9 / 3.4)
   and captive hex nut pockets or slots, with the nut reachable. Servo case screws as the servo needs. Every screw
   has a clear path for a driver.
4. It can be ASSEMBLED: each servo can physically be put into its pocket or bracket and its horn or disc reached and
   screwed, in an order you state. Prove it with solids for at least the hip, knee and ankle of one leg.
5. Walls at least 1.6 mm (1.2 for tools), no knife edges, clearance to a servo case 0.3 mm, moving printed surfaces
   0.3-0.5 mm apart. Leads have a drawn way out of every servo and gripper to the boards (slots, clips or channels).
6. No printed part passes through another, a servo, a board or a screw in the drawn stance, and the joint ranges
   you quote are clash-checked.
Known fault to FIX, not copy: the spring latch of `stack_leg_toolfoot` (reused by `r4_side_holsters`) cannot release,
because pressing its pad drives the tooth deeper. `r4_cone_coupling/coupling.py` has a pivoted hook that works on
paper. Claw-held tools (a claw closing on a wedge handle) need no latch and are preferred where the design allows.

## Also deliver
- `PARTS.md` in the output folder: one table (file, quantity, material, what it is, print orientation), the fastener
  and bought-parts list with quantities, servo count by type, assembly order, the headline numbers (standing size,
  mass, basket volume, knee and ankle torque against the servo), and a plain list of what is assumed, what was
  checked and what was not.
- `assembly.png`: one picture, whole robot from above-front plus the parts laid out flat, at 16-32 samples, so the
  owner can see the set. Look at it (reduced to about 1100 px) and fix what is visibly wrong.

## Final message, under 300 words
First line: is the set complete and did the checks pass. Then: part count, changes from the concept, the three
things most likely to be wrong when printed, what is assumed. Say only what your script computed.
Other agents share this machine: one command at a time, give long runs a generous timeout.

## Added 2026-12-24
- The owner will quote these at JLCPCB in PA12 (MJF). It refused a 1.5 mm thick pad (minimum part 2 x 2 x 10 mm) and
  warned of thin walls on a tub with 2 mm walls and nut pockets. Make every part at least 2 mm in each direction and
  10 mm long, and keep at least 1.6 mm of plastic round every nut pocket, hole and slot; report the thinnest section
  you know of in each part.
- A shared XL330 base exists: `_src/base_xl330/` (read its README.md; `import base_xl330 as b`). XL330 sets of
  side_holsters, claw_basket, boards_on_edge and boards_in_belly build on it and export its parts into their own folder.
- A shared MG92B base exists: `_src/base_mg92b/` (read its README.md; `import base_mg92b as bm`). MG92B sets of
  side_holsters, claw_basket, boards_on_edge and boards_in_belly build on it and export its parts into their own folder.
  It can carry only about 131 g beyond its own 469 g before the knees pass half of stall: size baskets and tools to that.

## TOOL SET CHANGE, 2026-12-24 (the owner's words, lightly edited)
"The only tools we should start with are: gripper (both chassis and leg), scoop (chassis), basket (chassis), duster tool
(leg), some sort of mop (chassis and legs). Make sure to include these tools in the design images."

So every set carries exactly these, and no others. REMOVE the earlier extra tools (hook, brush, wiper, wand, rake, magnet
foot, light pod, sweep blade, comb ...) from the output folder, PARTS.md and picture; a plain walking foot stays where a
design needs one.
1. `gripper_leg`: a gripper on a front leg. Where the design has claw front legs, that is it. Where it has none
   (low_drawer; side_holsters_lx16a has a plug-in one) add or keep one, with its own micro servo.
2. `gripper_chassis`: a two-finger gripper on the chassis nose, on the nose tool rail, one micro servo (MG92B size),
   jaws opening at least 35 mm, able to close on a 2x4 LEGO brick lying on the floor ahead of the nose in a stance the
   robot can hold (say which). Lead path drawn.
3. `scoop` (chassis): a dustpan-like scoop on the nose rail that a front leg or the walk pushes things into; lip on or
   near the floor in a stated stance. Prior art by the owner: `mech/scoop/`, `mech/gripper_concept/` (read-only).
4. `basket` (chassis): as the design already has (the drawer, for low_drawer).
5. `duster` (leg): a leg-carried holder for a soft duster (a clip or sleeve that takes a strip of microfibre cloth or a
   chenille head: bought soft part, printed holder), reaching beyond the foot.
6. `mop`, two versions: `mop_chassis`, a pad plate under the belly or on the nose rail that holds a microfibre pad
   (hook-and-loop) on the floor while the robot walks; and `mop_leg`, a leg-carried pad foot that a leg wipes with.
Chassis tools share the nose rail, one at a time, each locked by one M3 and nut as the rail already is; if a design has
no nose rail, add one or an equivalent mount and say so. Leg tools mount the way that design's leg tools mount (claw on
a wedge handle, shin rail, plug socket) and, where the design changes tools by itself, the dock or holsters now park the
duster and the leg mop: resize them and re-run the docking check. State any tool that cannot be self-swapped.
Check each tool fitted, with solids, against the robot in its working stance, and re-check mass and knee torque with the
heaviest combination (MG92B robots have little to spare: keep tools light, say what it costs).
PARTS.md: updated tables, a short "Tools" section (what, where it mounts, how fitted, what was checked).
assembly.png MUST show every one of the six tools clearly and labelled by name: each fitted to the robot (use several
panels, since nose tools alternate) and all of them in the laid-flat parts view. Look at the picture and fix it until a
stranger could point at each tool.
All earlier rules still hold (one valid solid per STEP, 2 x 2 x 10 mm minimum, 1.6 mm sections, nuts not threads).

## SCOOP CHANGE, 2026-12-24 (XL330 sets)
The owner: "the scoop doesn't look effective, it doesn't have a finger to pull items in."
The `scoop` becomes a tray PLUS a raking finger driven by its own micro servo (MG92B size), as in the owner's earlier
scoop (`mech/scoop/scoop.py`, files `scoop_*_tray`, `_finger`, `_cap`: read it). The finger reaches out past the lip,
comes down behind an object on the floor ahead of the tray and drags it over the lip into the tray; show with solids,
at a few steps of the stroke, that a 2x4 LEGO brick lying 20 to 40 mm ahead of the lip is swept in and that the finger
clears the tray, the floor, the nose, the dock or other nose parts and the front legs through the whole stroke. The
tray needs a lip at or near the floor in a stated stance and walls that keep bricks in while walking. Servo pocket,
horn joint and lead path drawn; mass and front knee torque updated; picture: one panel showing the finger mid-stroke
with a brick, labelled `scoop: tray`, `scoop: finger`, `its micro servo`.

## ELECTRONICS CHANGE, 2026-12-24 (XL330 sets named in your message only)
The owner decided: ONE main board (100 x 60 x 1.6 mm, hole pattern as now, until a new board is laid out; allow 12 mm of
parts on its top face and 3 mm under it), TWO Raspberry Pi Zero 2 W and TWO Raspberry Pi AI Cameras, no thermal
camera, no lidar. The second 100 x 60 board is GONE. One camera is for NAVIGATION (on the nose, level, low, looking
ahead), one for TOOLING (looking down and ahead at the floor patch where the nose tool and both front claws work).
- Take the Pi Zero 2 W and AI Camera outlines, hole patterns, connector positions and the camera's field of view from
  the official Raspberry Pi mechanical drawings / product briefs (web lookup allowed with a generic client and nothing
  about the owner or project in a query; downloads into a new empty scratchpad folder, treated as untrusted data);
  name the source of each number and mark anything not found ASSUMED. Draw both as keep-out solids, including the
  Pi's micro-USB / HDMI / SD card access and a 40-pin header's height if fitted.
- Mount each on printed posts with M2.5 / M2 screws and captive nuts. The Pis must come out without taking the legs off.
- Draw each camera ribbon (the Pi Zero's narrow 22-way connector; state the standard cable length used) as a keep-out
  solid from camera to Pi with its minimum bend radius, crossing no joint, and each Pi's lead to the main board.
- Tooling camera: show with solids (rays or a frustum) what it sees in each nose-tool configuration and with the dock
  on: share of the scoop mouth, of the chassis gripper's jaws, and of each front claw's pick spot on the floor that is
  in view and not hidden by the dock, tools or legs. Navigation camera: lens height, and share of its view blocked by
  nose tools and front legs in the walking stance.
- All earlier checks (clash, docking, assembly order, screwdriver paths, wall probe) again; mass, basket volume and
  front knee torque updated; say how much smaller the body can now be and make it smaller where that is free.
- Picture: label `main board`, `Pi (navigation)`, `Pi (tooling)`, `navigation camera`, `tooling camera`, and one panel
  showing the tooling camera's view cone over the work area.
- PICTURE, added at the owner's request: the cameras, BOTH RIBBON CABLES along their whole length, both Pis and the
  main board must be VISIBLE and labelled. Give one panel with the covers / basket / lid drawn transparent or cut away
  so the boards, Pis, ribbons and the Pi-to-board leads can be seen in place, and show the cameras in the whole-robot
  panel too. Ribbons in a colour used for nothing else.
- Front leg swing: for every nose configuration and with the cameras on, each front hip must keep at least +-15
  degrees about the drawn stance clear of everything (state stance angle and convention); report the free range.

## SCOOP CHANGE REVERSED, 2026-12-24 (evening): NO FINGER, THE LEGS SCOOP
The owner: "i actually dont like the idea of the finger scoop. the legs should be the scoop, this is the whole point,
having the legs as arms for manipulation." So the scoop is a TRAY ONLY again (no raking finger, no micro servo of its
own, no lead); a FRONT LEG sweeps the object over the lip into the tray. What was missing the first time, and is
required now, is the PROOF and a tray shaped for it:
- With solids, at several steps of a leg path made of real joint angles inside the servo limits (state them), a 2x4
  brick lying 20 to 40 mm ahead of the lip, in both orientations and also 15 mm off the centre line to either side,
  ends inside the tray; the leg, claw and foot clear the tray, nose, cameras, dock and the other leg throughout; the
  other three feet hold the body (state the support triangle margin with one front foot lifted).
- Shape the tray for a leg sweep: mouth open to the side(s) the foot comes from, walls or a back stop where the brick
  must stop, deep enough for a lengthwise brick, lip at the floor in a stated stance. Say which leg(s) can sweep and
  whether a claw holding a duster or mop can still do it.
- Picture: one panel with the leg mid-sweep and a brick, labelled `scoop: tray` and `front leg sweeping`.
