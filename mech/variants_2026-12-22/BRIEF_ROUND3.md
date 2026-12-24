# Round 3, 2026-12-23: five leg types for the stacked-knee chassis

Read `/home/pstecklein/repos/nanobot/mech/variants_2026-12-22/BRIEF.md` first, then `BRIEF_ROUND2.md`. Everything
in them still applies (hardware facts, assumed servo dimensions, house rules, how to work, gotchas, final message
format), with the changes below.

## What the owner decided after round 2

He picked the chassis style of `sprawl_stacked_knee`: hip servo lying flat in a tub pocket with a vertical shaft,
the knee servo lying on its side directly ON TOP of the hip servo and turning with the hip, both boards in a bay
between the front and rear hip pockets under a flat lid. He now wants five different LEG designs for that chassis,
each with its brackets and its tool mounts, to compare.

Still fixed: sprawling quadruped, every leg at least three servo joints, legs must accept tools, a leg gripper is
wanted soon, appearance matters, printed nylon parts with clearance holes and captive nuts (no threads in nylon).

## The stock design you start from (do not edit it)

`/home/pstecklein/repos/nanobot/mech/variants_2026-12-22/sprawl_stacked_knee/sprawl_stacked_knee.py` and its sheet
`sprawl_stacked_knee.png`. Read the script's docstring and look at the sheet before designing. Import the script as
a module and reuse its chassis (`tub`, `deck`, `rail_nose`, `board`, `pillars`), its frames, helpers, clash check,
stance search and fold search. Importing it builds nothing.

Keep the CHASSIS and the HIP SERVO position unchanged, and keep the knee servo stacked on the hip servo unless your
task says otherwise. If your leg really needs a chassis change, make the smallest one, draw it, and say exactly
what changed and why. Everything from the hip bracket outward is yours.

Stock numbers to beat or trade against (from its own check):
- overall standing 279 x 229 x 102 mm; chassis 179 x 106 x 43.5; stance 229 x 179; belly 28.1; body top 71.6
- leg top 102.1 (the knee servo's top is the highest point of the robot)
- lowest crouch 79.1; tallest stand belly 51.3 (the thigh cannot drop more than 36 deg below level because the hip
  bracket is underneath); folded 185 x 133 mm from above, 128 high
- printed 309 g in 14 pieces; 48 g and 3 pieces per leg
- hip swing 51 forward / 115 backward; knee -36..+112; ankle -119..+119; knee torque 3.0 kg.cm of 17
- links: hip axis to knee axis 12 mm, thigh 56, shin 80; foot servo lies in the thigh, no servo below the ankle
- tool mounts: standard dovetail rail on the nose and one 22 mm rail on each shin

## Your job

One leg design on that chassis, drawn on the whole robot (four legs, twelve or more servos), in your own folder
`/home/pstecklein/repos/nanobot/mech/variants_2026-12-22/<your slug>/`, temp folder
`/tmp/claude-1000/s/404742289613/scratchpad/v_<slug>`. Your task text fixes the leg idea. Where it leaves a choice
open, pick what makes the idea work best and say what you picked and why. If the idea does not work as described,
do not quietly draw something else: get as close as you can and report plainly what failed.

Design every bracket of the leg (hip bracket, thigh, shin or their equivalents) AND the tool mount(s), and draw at
least two example tools on the mounts so the owner can see how a tool goes on (placeholders are fine, say so).
Hold each joint on both servo discs where you can and say where you could not.

## Numbers to print in `check` and report, with exactly these labels

All the round-2 labels (`overall standing`, `chassis`, `stance`, `belly`, `body top`, `leg top`, `lowest crouch`,
`tallest stand`, `printed`, `hip swing`, `knee range`, `ankle range`, `knee torque`, `leg height`, `gripper`), plus:

- `folded`: plan size and height with the legs folded as small as they go, resting on the belly
- `reach`: farthest the foot tip gets from the hip axis, and the highest point a front foot can touch with the
  other three feet on the floor in the drawn stance (geometry only)
- `payload`: static load at the foot tip with the leg stretched level, for the weakest joint at half its rating
- `tool mount`: where each mount is, its usable length, how a tool is fixed (screws, latch), and how many
  tools one leg can carry at once
- `per leg`: printed grams, printed pieces, pin joints, screws, and any extra servo or bought part
- `lid space`: the largest rectangle on the lid (length x width) that stays clear of everything the legs sweep over
  the lid through the full hip swing, and the height available above the lid before a payload would rise above
  the leg top in the drawn stance. Say whether your leg makes this better or worse than stock.
- `against stock`: one line per number that got better and one per number that got worse

## Why the owner picked this chassis (keep it true)

He picked it because it gives the best chance of using LEGS AS ARMS, and because the flat lid between the hips can
carry things without rising above the hip stacks. Protect both: do not shrink the free lid area or the arm
workspace without saying so plainly and by how much. Any tray or tool rack on the body goes inside the lid space.

## Sheet

2 x 2 panels: whole robot in review colours with tools fitted on at least one leg; the robot from the side or
front in standing, lowest crouch and tallest stand (or folded); one leg close up with the tool mount and the
example tools, servo orientations named in the caption; one leg pulled apart.

## Final report

As in BRIEF.md, under 350 words plus the labelled numbers. Lead with whether the idea worked. State what you
checked, what you did not check and every assumption. List the files.
