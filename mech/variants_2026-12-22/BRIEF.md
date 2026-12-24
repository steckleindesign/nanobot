# Design variants, 2026-12-22: shared brief for every agent

You are one of ten agents each drawing ONE alternative mechanical concept for a small four-legged household robot
("Nanobot"). The owner wants to compare different solutions and see the trade-offs of each. Your concept is a
review drawing, not a finished part: nothing gets ordered from it. A clear, honest concept with real numbers is
worth more than a polished one with hidden problems.

## What already exists (read these first, they are your template)

- `/home/pstecklein/repos/nanobot/mech/chassis_concept/chassis_concept.py` and its two sheets
  `chassis_concept_robot.png`, `chassis_concept_leg.png`: the BASELINE chassis and leg. Look at the pictures.
- `/home/pstecklein/repos/nanobot/mech/gripper_concept/leg_gripper_concept.py` and `leg_gripper_concept.png`: the
  BASELINE leg gripper, built on the baseline leg by importing `chassis_concept`.
- `/home/pstecklein/repos/nanobot/mech/leg_concept/leg_concept.py`: only for its picture helpers (`shot`, `sheet`,
  `write_flat`), which `chassis_concept` re-exports as `cc.lc`.

Baseline in one paragraph: sprawling legs, three servos per leg. The hip servo lies ACROSS the body in a printed tub
with its shaft vertical (the hip turns the leg fore and aft). A C-shaped bracket on the hip's two discs carries the
knee servo standing on end, shaft along the body. A two-plate link joins knee and foot servos; the foot servo stands
on end inside a sleeve that continues down to a rubber tip. A lid clamps the hip servos and carries the 100 x 60 mm
board on posts. One small dovetail "tool rail" sits on the nose and on each shin. The baseline leg gripper is one
micro servo on the shin rail swinging a single finger against a flat-faced rubber foot tip.

## Hardware facts (use the constants in chassis_concept.py; do not invent better ones)

- Leg servo: Hiwonder LX-16A / HX-20L bus servo. Catalogue: 45.2 x 24.7 x 36.3 mm, 52-54 g, 17 kg.cm at 6 V and
  about 20 at 7.4 V, 240 degrees of travel. It has an output disc on one large face and a free-turning idler disc on
  the opposite face, on the same axis, so a bracket can hold a joint from both sides. It has no ears: it mounts by
  screws into its case. ASSUMED (not measured): case height 32 mm between the two disc faces, shaft 11 mm from the
  nearer short end, 20 mm discs 3 mm thick, and every screw-hole position. Three-wire bus, servos chain to each
  other; each servo has two sockets.
- Micro servo for grippers: MG90S / MG92B size, measured: body 22.5 x 12 x 25 mm, ears 31 mm tip to tip, 2 mm thick,
  2.5 mm below the case top, ear holes 28 mm apart, shaft 5 mm from the nearer end, about 13.4 g, roughly 2 kg.cm.
  It needs its own three-wire lead to the board.
- Main board: 100 x 60 x 1.6 mm, four M3 holes on a 92 x 52 mm pattern. A second board of the same outline sits
  about 22 mm above it on pillars (not drawn in the baseline). A chassis variant must carry the main board.
- Tool rail standard (keep it where your design has a nose or a shin): dovetail 9 mm wide at the root, 14 mm at the
  face, 4 mm deep, one M3 lock screw. See `dovetail_x` / `slot_x` in chassis_concept.py.

## House rules for the parts

- Printed nylon or PLA. Never thread a screw into plastic: clearance holes and captive nuts.
- Appearance matters to the owner: tidy, compact, friendly-looking. Hide leads where you can.
- Lighter is better; the robot should also get under furniture, so total height matters.
- State every assumption. Mark placeholder shapes as placeholders.

## How to work

- Work ONLY inside your own folder `/home/pstecklein/repos/nanobot/mech/variants_2026-12-22/<your slug>/`. Do not
  edit or delete any file outside it. Do not touch git, TEAM.md, or anything under `~/.claude`. No ssh, no robot
  commands. Web search is allowed only for generic part facts; never put the owner's name, project or files in a query.
- Write one script `<slug>.py` in the style of the baseline: parameters at the top, one function per part, a
  `check` mode that prints the numbers and runs the clash checks without rendering, then the picture sheet.
  Import what helps: `import chassis_concept as cc` (after adding its folder to `sys.path`) gives you the servo
  constants, `box`, `rbox`, `zc`, `yc`, `xc`, `dovetail_x`, `slot_x`, the baseline part functions, and `cc.lc.shot`,
  `cc.lc.sheet`, `cc.lc.write_flat`. Importing it builds nothing.
- Run with YOUR OWN temp folder, or your files will collide with the other agents':
  `mkdir -p /tmp/claude-1000/s/404742289613/scratchpad/v_<slug>` then
  `cd <your folder> && SHELL_TMP=/tmp/claude-1000/s/404742289613/scratchpad/v_<slug> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python <slug>.py check`
  and the same with a number (samples per pixel) instead of `check` to render.
- Nine other agents render on this machine at the same time. Run one command at a time, draft at 16-24 samples,
  finish at no more than 96, and give renders a generous timeout (up to 10 minutes).
- Never wait on a process with `pgrep -f "<name>"` or `pkill -f "<name>"` in the same shell command that contains that name: it matches its own shell and the loop never ends (a round-1 wait loop ran 27 hours this way). Wait on a PID, or write the pattern as `name[.]py`.
- Gotchas: `lc.sheet` wants an ABSOLUTE output path; cadquery fillets often fail on unions, so fillet simple boxes
  before joining them; mirrored legs are placed with matrices as in `leg_matrices()`; a part that is moved for a
  second pose needs its own mesh file name.
- LOOK at your sheet with the Read tool before you finish, and fix what is visibly wrong (parts through each other,
  parts floating, cropped views, unreadable angles).

## Deliverables in your folder

1. `<slug>.py`
2. `<slug>.png`: ONE sheet, 2 x 2 panels, with a title, two subtitle lines, a caption per panel and a colour legend,
   like the baseline sheets. Use the baseline colours for the same kinds of part so sheets can be compared.
3. `step/` with a STEP file per printed part.

## Your final message (this is what the coordinator reads; plain text, no more than 400 words)

- One sentence: what the concept is and the one idea that makes it different from the baseline.
- Numbers, as printed by your check: overall size, weight of printed parts, number of printed parts, number of
  servos, and the ones named in your task.
- Advantages over the baseline (3-5 short points) and drawbacks against it (3-5 short points). Be blunt.
- What you checked (clashes, ranges) and what you did NOT check or had to assume.
- Paths of the files you wrote.

Say only what your script actually computed or your picture actually shows. If something did not work, say so.
