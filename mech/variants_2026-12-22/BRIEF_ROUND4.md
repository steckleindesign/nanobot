# Round 4, 2026-12-23: twenty designs for tool swapping and a basket on top

Read, in this order: `BRIEF.md` (hardware facts, assumed servo dimensions, house rules, run command, gotchas,
report format), `BRIEF_ROUND2.md`, `BRIEF_ROUND3.md` (all in `/home/pstecklein/repos/nanobot/mech/variants_2026-12-22/`).
Everything in them applies, with the changes below.

## What the owner wants now

He saw round 3 and said the quick-change tool foot, the gripper leg and the arm leg are "exactly what I want to
see": pictures that SHOW Nanobot changing tools on the fly, picking things up and putting them in a basket on top.
The job is a room-decluttering run (picking up Lego scattered across a room) or a trash pickup run (wrappers,
bottle caps, tissues), with the robot carrying what it collects in a basket on its back.

Look at these three designs' scripts and sheets before you start, and borrow freely (do not edit them):
`stack_leg_toolfoot/`, `stack_leg_claw/`, `stack_leg_arm/`, and the chassis they share, `sprawl_stacked_knee/`.
Their known weak points, which your design should beat where your task touches them:
- tool foot: a leg reaches the lid rack but cannot push a tool in STRAIGHT (9 mm drift or 8 deg turn over the last
  15 mm against a 0.15 mm fit); the rack covers most of the lid and stands 8 mm above the knee servos;
- gripper leg: cannot walk while holding (must drop into the tray first); the body must shift 19 mm first;
- arm leg: front knee load x1.9, wrist servo cannot share the Hiwonder bus as drawn.

Still fixed: sprawling quadruped; at least three servo joints per leg (a fourth is allowed); both boards carried
(100 x 60 mm main board, second board of the same outline about 22 mm above it, unless your task restacks them);
printed nylon with clearance holes and captive nuts; appearance matters (it should look like a product someone
would want, not a test rig); keep the hip-stack idea (knee servo on its side on the hip) unless your task says
otherwise.

## Your job

One complete robot (chassis, four legs, basket, tool storage, at least two tools), in your own folder
`/home/pstecklein/repos/nanobot/mech/variants_2026-12-22/<slug>/`, temp folder
`/tmp/claude-1000/s/404742289613/scratchpad/v_<slug>`. Your task text fixes the idea. Where it leaves a choice
open, pick what makes the idea work best and say why. If the idea does not work, get as close as you can and say
plainly what failed. Do not quietly draw something else.

Three things must be CHECKED with solids, not just drawn:
1. PICK TO BASKET: a leg (or a chassis tool) takes a test object from the floor and drops it into the basket.
   Check the floor pose, the drop pose over the basket and at least five poses in between for clashes, and the
   balance on the remaining feet (centre of mass inside the support triangle with a stated margin, body shift
   stated). Robot mass 1.1 kg plus what is in the basket.
2. TOOL SWAP: if your design swaps tools, show how the robot does it BY ITSELF: the docking pose and the insertion
   (or removal) PATH, sampled at 1 mm steps over the last 15 mm, with the alignment error at each step against the
   coupling's lead-in. Say whether it works. If your design swaps tools only by hand, say so in the first line.
3. BASKET: its inside size, its volume in ml, how many LEGO 2x4 bricks (31.8 x 15.8 x 11.4 mm with studs) it holds
   loosely (volume x 0.45 / 5.73 ml, and say so), and how it is emptied (by hand, by tipping, by a leg).

Test objects (use these names): `brick` (LEGO 2x4, 31.8 x 15.8 x 11.4 mm, 2.3 g), `small brick` (LEGO 2x2,
15.8 x 15.8 x 11.4 mm, 1.2 g), `cap` (bottle cap, 30 mm dia x 12 mm, 2 g), `wrapper` (crumpled, 50 x 35 x 20 mm,
3 g), `capsule` (earbud case size, as in round 1).

Also write `freespace_<slug>.py` with the shared tool `../freespace.py` (read its docstring and the example
`../sprawl_stacked_knee/freespace_sprawl_stacked_knee.py`): count the basket and tool racks as body, and put the
basket rectangle next to the free rectangle in a note. Run it and look at its picture.

## Numbers to print in `check` and report, with exactly these labels

The round-3 labels (`overall standing`, `chassis`, `stance`, `belly`, `body top`, `leg top`, `lowest crouch`,
`tallest stand`, `printed`, `hip swing`, `knee range`, `ankle range`, `knee torque`, `leg height`, `folded`,
`reach`, `payload`, `tool mount`, `per leg`, `lid space`, `against stock`), plus:
- `basket`: inside length x width x depth, volume ml, bricks (loose), how emptied, its top above the floor
- `pick to basket`: which leg, objects it can lift into the basket, body shift, balance margin, poses checked
- `tool swap`: by itself yes / no / partly, steps, docking time estimate, insertion alignment error vs lead-in
- `tools carried`: how many tools the robot carries at once, where, and which
- `servos`: total count, and any servo that is not a Hiwonder bus servo with how it is driven
- `mass`: estimated total robot mass with servos, boards, prints and an empty basket

## Sheet (the owner judges the design by it)

2 x 2 panels, review colours, objects drawn in strong colours (bricks red, yellow, blue):
1. HERO: the whole robot carrying a basket with several bricks in it, a tool fitted, three-quarter view from above;
2. PICK: a leg (or the chassis tool) lifting a brick from the floor over the basket, with the body shift visible;
3. SWAP: the robot docking or picking up a tool by itself (or, if by hand only, the tool set laid out);
4. PULLED APART: chassis, basket, tool storage and one leg.
Title line: the idea in one sentence. Header lines: the headline numbers. Plus the free-space plan from the adapter.

## Final report

Under 350 words plus the labelled numbers. First line: did the idea work, and did pick-to-basket and the tool
swap check out. State what you checked, what you did not and every assumption. List the files.
Work on your own, do not ask questions, edit nothing outside your folder, do not use git.
