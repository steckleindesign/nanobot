# Round 2, 2026-12-22: ten sprawling chassis + leg layouts

Read `/home/pstecklein/repos/nanobot/mech/variants_2026-12-22/BRIEF.md` first. Everything in it still applies
(hardware facts, house rules, how to work, gotchas, final message format), with the changes below.

## What the owner decided after round 1

- Every leg has at least THREE servos (three independent joints). Twelve leg servos in total.
- SPRAWLING quadruped only: legs reach out sideways from the body, feet well outside the chassis. He finds that the
  most useful for working with tools and for getting around indoors in tight places.
- He wants to see DIFFERENT servo layouts for hip, knee and foot. Round 1 almost always stood the knee servo on end
  (long side vertical). He asked specifically for knee servos lying on their side, and for layouts like his current
  robot, with the hips on top.

## Geometry reminder (from the constants in chassis_concept.py)

The leg servo is a 45.2 x 24.7 mm box, 32 mm thick (assumed) between the two faces its discs sit on; the shaft is
11 mm (assumed) from one short end. So a servo with a VERTICAL shaft always lies flat (45 x 25 footprint, 32 high).
A servo with a HORIZONTAL shaft either stands on end (45 high, 25 along the leg) or lies on its side (25 high,
45 along the leg). Standing servos are why the round-1 legs were the tallest thing on the robot (106 mm).

## Round-1 work you may read and reuse (do not edit it)

All under `/home/pstecklein/repos/nanobot/mech/variants_2026-12-22/`: `chassis_inline_low` (a crouch-height search
over knee and ankle angles), `chassis_x_plates` (flat plates, diagonal hips), `leg_servo_as_link` (a servo case
used as the thigh), `leg_pushrod_ankle` (pushrod linkage), `chassis_mammal`, `leg_sprung_shin`, and the baseline in
`../chassis_concept/`. Each has a script and a sheet. Borrow code freely.

## Your job

One complete robot concept: chassis AND legs, twelve servos, in your own folder
`/home/pstecklein/repos/nanobot/mech/variants_2026-12-22/<your slug>/`, temp folder
`/tmp/claude-1000/s/404742289613/scratchpad/v_<slug>`. Your task text fixes the layout idea. Where it leaves a
choice open, pick what makes the idea work best and say what you picked and why. If the idea turns out not to work
as described, do not quietly draw something else: get as close as you can and report plainly what failed.

Every concept must: carry the 100 x 60 mm main board AND the second board of the same outline about 22 mm above it
(draw both); keep a nose tool rail and a tool rail on each shin; hold each joint on both servo discs where you can
(say where you could not); stand in a drawn pose with the legs turned out about 45 degrees.

## Numbers every round-2 design must print in `check` and report, with exactly these labels

- `overall standing`: length x width x height, no tools
- `chassis`: length x width x height
- `stance`: feet apart, length x width
- `belly`: lowest point of the chassis above the floor, standing
- `body top`: highest point of chassis and boards above the floor, standing
- `leg top`: highest point of any leg part above the floor, standing
- `lowest crouch`: smallest overall height with the feet still carrying the robot and at least 5 mm under the
  belly; say how you found it (a grid search over the joint angles is fine)
- `tallest stand`: largest belly height the legs can reach with the knee torque at or under half the servo rating
- `printed`: grams of solid nylon and number of printed pieces, whole robot and per leg
- `hip swing`: clear range forward and backward for a front leg, from the drawn pose
- `knee range`, `ankle range`: clear ranges from your clash check
- `knee torque`: static, standing in a trot (two feet down, 1.1 kg robot), against 17 kg.cm
- `leg height`: tallest dimension of one leg's moving parts in the drawn pose (this is what round 1 got wrong)
- `gripper`: does the baseline leg gripper (`../gripper_concept/leg_gripper_concept.py`) fit on your shin rail:
  yes, no, or yes with a stated change

## Sheet

2 x 2 panels: whole robot in review colours; the robot from the side or front showing standing and lowest crouch;
one leg, with the three servo orientations named in the caption; chassis and one leg pulled apart.
