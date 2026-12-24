# base_xl330: shared base for the XL330 print sets

`base_xl330.py` is the stacked-knee chassis (`sprawl_stacked_knee`) and the claw leg (`stack_leg_claw`) redrawn
round the Dynamixel XL330 / XC330 case, with real screws, nuts, lead paths and an assembly order. Importing it
builds nothing. Numbers below are what `check` printed on 2026-12-24.

```
import sys; sys.path.insert(0, ".../print_sets/_src/base_xl330"); import base_xl330 as b
SHELL_TMP=<your temp> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python base_xl330.py check   # 2 min
... python base_xl330.py 24      # the same, then step/*.step (18 files) and base_xl330.png
```

## Servo facts (named constants at the top of the module)

Sources: **[D]** ROBOTIS drawing "X330", 28-May-20 (`XL,XC-330.pdf`, e-manual XL330-M077 "Drawings", download no=1986);
**[S]** ROBOTIS STEP `XL,XC-330.stp` (no=1987), measured with cadquery; **[H]** drawing "XL330/XC330 Horn",
2022.08.22 (no=2129); **[E]** e-manual pages xl330-m077 and xl330-m288, incl. the "How to assemble" pictures.

| Constant | Value | Source |
|---|---|---|
| `W`, `L`, `HC` | case 20 x 34 x 23 (26 with horn, 29 with horn and idler) | D |
| `OFF` | shaft 9.5 from the nearer short end, on the centre line | D |
| `HR`, `HT`, `PCD_R` | horn AND idler: 16 mm disc, 3 mm proud, 4 x 1.6 holes on a 12 mm circle, 3.0 deep max, M2 tapping | D, H |
| `CASE_HX`, `CASE_H0`, `CASE_H1` | case screw holes on BOTH faces: 16 apart across, at +7.5 and -22.5 from the shaft along the case | D, S |
| `CASE_CB_HORN`, `CASE_CB_IDL` | 2.0 mm clearance bore 3.5 deep (horn face) / 4.5 deep (idler face), then 1.6 for the M2 tapping thread | D details A, B |
| `CASE_THREAD` | 4.0 usable depth of the 1.6 part | **ASSUMED** |
| `CON_*` | two JST EH 3-pin headers in notches on the IDLER face, 4-14 mm from the shaft, 6.1-9.9 either side of the centre line, mouth 3.1 inside the face; the plug goes in from the idler face | S, E |
| idler | idler horn + cap + M2.6x6 tapping screw on the rear boss | E picture, D "[X330 IDLER]" |
| `RATED_KNEE` | 5.3 kg.cm stall at 5 V (XL330-M288, 0.52 N.m); XC330-M288 would be 9.5 | E |
| `RATED_M077` | 2.19 kg.cm stall at 5 V (0.215 N.m) | E |
| `SERVO_G` / `STRONG_G` | 18 g / 23 g | E |
| plate on a horn | 3 mm plate + PHS M2x6 tapping (M2x8 goes too deep) | E picture |

Micro servo (finger): MG92B as measured by the owner (`mL` ... `MTQ`, copied from `stack_leg_claw.py`).

## How each joint is held and how each servo goes in

Every joint has the horn on one side and the **ROBOTIS X330 idler horn on the other (ASSUMED fitted: 12 sets)**.
On the idler side the printed plate stands 5 mm off the case (`IDL_GAP`) on a 2 mm boss, so a plugged lead can
turn inside the gap. Horn screw holes are on the part's own axes (0/90/180/270): set the joint zero in software.

| Joint | Servo | Fixed by | Horn side | Idler side |
|---|---|---|---|---|
| hip | XL330-M077 flat in a tub pocket, horn UP | 2 x M2x10 tapping from below into the inner case holes (heads sunk in the pocket floor); walls on three sides; the deck lies on it | `coxa` platform, 4 x M2x6 from above, heads sunk under the knee servo | `coxa` bottom arm, 4 x M2x8 from below |
| knee | strong X330 on its side in the `coxa` cradle, body inward, horn +y | 4 x M2x10 tapping through the cradle walls into the inner case holes of both faces | `link` plate, 4 x M2x6 | `link` plate + boss, 4 x M2x8 |
| ankle | XL330-M077 on its side between the `link` pads, horn +y | 2 x M2x10 (horn side) + 2 x M2x12 (idler side) through plate and pad, 3 mm under the head | `shin` / `cshin` ring, 4 x M2x6 | ring + boss, 4 x M2x8 |
| finger | MG92B in the `cshin` head | ears: 2 x M2x10 + nuts under the ears; `cap` with 1 x M2x8 + nut | finger on the servo's own horn | finger's printed journal in the cheek |

Other fasteners: deck 4 x M3x10 countersunk into nuts in side slots; boards on 4 x M3x8 from below (heads sunk in
the belly) into 22 mm M3 female standoffs, second board with 4 x M3x6; rail locks M3 + nut in a slot.

**Assembly order** (each step proved with solids by `assembly_check`, each driver path by `driver_check`):
1 hip servo with its idler down into the pocket, 2 screws from below, plug its lead from below, lead through the
wall window into the bay. 2 `coxa` slid on from outside over horn and idler, 4 + 4 screws. 3 knee servo (horn,
idler, both leads plugged) down into the cradle, 4 screws. 4 `link` slid on along its own line, 4 + 4 screws.
5 foot servo down between the pads, 4 screws. 6 shin pushed up over the ankle discs, 4 + 4. 7 (claw) horn into
the finger, finger sideways into the cheek, THEN the micro servo in from the open side, horn screw through the
journal, ear screws, cap. 8 boards, deck.

**Leads.** Hip: the bay-side header only; window in the bay end wall. Knee: its own lead from the board, out of
the bay through the window between the hips, up through the deck hole at X = +-`LEADX`, free loop to the notch in
the cradle's tail, lower header. Knee upper header -> over the `link` cross bar (slot) -> foot servo's upper
header. Micro servo: notch at the outer end of the housing and cap, then along the same path. The red `plug_*`
solids are the keep-out for the plugged leads and are in every clash and range check.

## API (same names as the two concept scripts where possible)

- Helpers: `box rbox zc yc xc dovetail_x slot_x` (from chassis_concept), `Rz Ry_up Tr mv tf hull_plate hexz ext
  mirror_y disc_holes_y heads_y pcd at`, `lc` (picture helpers), `TMP`.
- Bought parts: `servo_hip horn_hip servo_knee servo_foot discs_y(x, z) plug_hip plug_knee plug_foot micro board(z)
  pillars screws_coxa screws_link screws_shin` (screw heads that stand proud).
- Printed: `tub deck coxa link shin boot cshin cap finger shoe fpad` (`rail_nose` is part of `tub`; the function
  remains only as a name). Hand L as drawn (front left, also rear right); `mirror_y(part)` is hand R.
- Layout constants: `XH YH XE XO XI NX YW YG YIN YB ZF0 FLR BZ B2Z PILLAR DZ0 DZ1 WINX WINY POSTS TOPSCREWS LEADX`,
  `XK KZ FEM TIB A0 PSI0 XA0 ZA0 FLOOR SPLAY PY0 PY1 PI0 PI1 RING U0 UE UI NECK BAR0 BAR1 COL RZ0 RZ1`, claw
  `PX PZ YT XS0 XS1 HX0 HX1 HZ0 HZ1 HY0 HY1 JW XFJ XT1 XM RP ZPT ZPF XSH ZSH RA XB ZTD YR0 YR1 CRZ0 CRZ1 SOLE_X`.
  NEW against the concepts: the idler-side plates are at `PI0..PI1` (not symmetric with `PY0..PY1`).
- Assembly: `GROUPS_S` (stock leg), `GROUPS_C` (claw leg), `use(groups)`, `BODY`, `LEGS`, `leg_mats(theta, alpha,
  psi, phi)`, `M_thigh`, `M_shin`, `Rd(phi)`, `leg_items`, `robot_items`, `solids()`, `meshes(s, pre)`, `build()`,
  `PRINTED`, `export_step(sol, path)` (writes, re-imports, checks one valid solid), `COLOURS`.
- Checks: `vol bb boxed hits(A, B)` (honours `SKIP`), `leg_placed`, `pose_hits(s, body, theta, alpha, psi,
  others, only, phi)`, `sweep`, `finger_hits`, `foot_xz`, `torque(alpha, psi, kg, x)` -> (knee, ankle) kg.cm,
  `slide_check` (assembly proof for your own parts), `assembly_check(s)`, `driver_check(s)`, `extent`, `grams`.
- To add a part to the leg: put its solid in your dict, add its name to a group tuple (`dict(b.GROUPS_C,
  thigh=b.GROUPS_C["thigh"] + ("mypart",))`), call `b.use(...)`; body parts go in the `body` dict you pass.

Frames and angles are in the module docstring (leg: x outward, z up, hip axis = z, z = 0 = underside of the hip
servo; chassis X forward, Y left; theta / alpha / psi / phi as the concepts).

## Numbers (check output)

- Hips at X +-64.8, Y +-36; knee axis 7.5 outboard and 41.2 up; thigh 46; ankle to floor 70.
- Chassis 167 x 91 x 38.5; standing 253 x 185 x 91 mm (left claw open 60 deg); stance 204 x 147; belly 23.8; deck top 62.3 above the floor.
- Bay 101 x 61: main board 4 mm above the pan, second board 22 above it, 4.8 mm from its top to the lid (window above).
- Printed 243 g solid in 24 pieces; servos 216 g (236 with XC330 knees) + 27 g micro.
- Torque, 0.70 kg, trot (two feet down), drawn stance: knee 1.59 kg.cm = 30 % of 5.3; ankle 0.04 kg.cm on the
  claw's sole; hip 0.55 kg.cm = 25 % of 2.19 for a sideways push of 0.3 of the foot load. The knee stays under half
  of stall while the foot is within 76 mm of the knee axis in plan, the ankle while the sole is within 31 mm of
  the ankle axis.
- Ranges, clash-checked with solids (servos, lead keep-outs, screw heads included), 1 degree:
  hip theta -6..+154 (drawn 45); knee alpha -31..+118 (claw leg), -40..+118 (stock); ankle psi -97..+106 (claw),
  -106..+118 (stock; +112 with the thigh as drawn). Finger: unobstructed by its own claw; opens 45 deg in the drawn
  stance and 85 deg with the thigh 30 up (then it meets the hip bracket).
- Drawn pose: no clash in either leg, leg against chassis and boards, or between chassis parts.

## Assumed, and not checked

- ASSUMED: idler sets are fitted on all 12 servos; `CASE_THREAD`; the knee servo is the XL330-M288 (5.3 kg.cm);
  the EH plug with its lead turns inside the 5 mm gap (3.1 mm notch + gap); the MG92B horn fit in the finger
  (recess 1.8 deep, 5.2 wide, 14 long: measure the horn); tower 11.8 mm, spline 4 mm; board connector positions
  (bay windows are placeholders); robot mass 0.70 kg.
- NOT checked: wall thickness is by construction, not measured by the script (thinnest drawn: 1.6 housing wall,
  2.5 cradle and deck, 2.7 web); strength; neighbouring legs against each other in the hip sweep; the lead loops
  themselves (only their keep-outs at the plugs); crouch, fold and grasp searches of the concepts were not ported;
  the ear nuts of the micro servo are loose nuts reached through the open pocket, not captive.
