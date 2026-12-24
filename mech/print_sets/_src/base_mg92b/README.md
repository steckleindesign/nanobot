# base_mg92b: shared base for the MG92B print sets

`base_mg92b.py` is the stacked-knee chassis (`sprawl_stacked_knee`) and the claw leg (`stack_leg_claw`) redrawn round
the MG92B / MG90S micro servo, with screws, nuts, bushes and leads drawn as solids. Importing builds nothing.

```python
sys.path.insert(0, ".../print_sets/_src/base_mg92b")
import base_mg92b as bm
s = bm.solids()                      # dict name -> cadquery solid, each in its own part frame
files, info, pts = bm.meshes(s, pre="mine")   # meshes for lc.shot; pass your own prefix
```
Run: `SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python base_mg92b.py check`
(about 3 minutes; a number instead of `check` also writes `step/` and `base_mg92b.png`). The numbers quoted below are
printed by `check`; the last run is whatever `check` prints, not this file.

## Frames and angles (same as the concept scripts)
- Leg: x outward, y across, z up; hip axis = z axis; z = 0 = underside of the hip servo.
- Thigh: knee axis at the origin, u = x along the thigh. Shin: ankle axis at the origin, stick along -z, floor at z = -TIB.
- Chassis: X forward, Y left, same z. Pictures: add `-FLOOR` to stand on z = 0.
- `std`: a servo's own frame: shaft = +z through the origin, case bottom z = 0, body towards -x, ears z 20.5-22.5.
  `M_side(x, z)`, `MK` (knee, leg frame), `MF` (foot servo, thigh frame), `M0`, `MC` (claw servo, shin frame),
  `F_HIP` (hip, chassis) place std things.
- theta hip (0 ahead, 90 out, drawn `SPLAY` 45), alpha thigh above level (drawn `A0` -10), psi shin from the thigh's
  line (drawn `PSI0` 80 = plumb), phi finger opening.
- The front-left leg is drawn. Front-right and rear-left are mirror images, rear-right is the drawn leg turned half a
  turn. `tf(solid, M)` accepts mirroring matrices. A mirrored assembly is valid because the servo is symmetric about
  its long mid-plane.

## Servo constants
Measured by the owner: `L, W, HC` 22.5 x 12 x 25; ears `EZ0..EZ1` 20.5-22.5 above the bottom, `EO` 4.25 past each end,
holes `EH` 2.75 from the case end; shaft `OFF` 5; gear casing `CAS_R` 5.9 x `CAS_H` 4; spline tip `SPL_H` 9 above the
case top; horn 16.5 long, arm 2 thick, 6 wide at the hub, 3.5 at the tip; 13.6 g.
ASSUMED: `ARM_Z0` 7 (horn arm's near face above the case top); `LEAD_AT_SHAFT_END` (lead leaves the short end nearest
the shaft, at the bottom); `STALL` 2.5 kg.cm; that the case top carries nothing but the round casing.

## How every joint is built ("plate + bush")
- Horn side: `horn_cut(ang)` (arm pocket + hub hole) and `slot_cut(ang)` (5.2 mm slot for the bare spline) cut a
  4.85 mm plate that lies between the gear casing and the horn arm (`PZI`, `PZF`, `PZO` in std; `PY0`, `PY1` in side
  frames). The plate slides on past the spline, the horn drops in afterwards, the horn's own screw holds it.
- Far side: `pivot_cut()` in a 4.2 mm pad on the part that holds the servo (M3 nut pocket from the servo side, 1.6 mm solid
  under it; no register recess), `bush()` (printed), `pin()` (M3 x 8 + nut). The moving part's 2.5 mm plate (`NY0`, `NY1`) has an
  8.4 mm bore.
- Hip: bush under the tub's tongue. Knee: pad on the hip bracket. Ankle: pad on the thigh's back plate.
- Finger: cantilevered on the claw servo's horn, no far-side pivot.
- Servo fixing: `ear_cut()` (M2 clearance + nut slot running along the servo from beyond the ear tip), `ear_screws()`
  (M2 x 12 + nut), on 5.1 mm lugs (`LUGT`) that run `LUGX` 1.5 mm past the ear tips; ear holes are 2.2 mm (`M2E`). `ear_drivers()`, `horn_driver()`, `pin_driver()` are tool-access
  solids for your own checks.

## API (names kept from the concept scripts where they exist)
Parts: `tub`, `rail_nose`, `deck`, `board(z)`, `pillars`, `hw_body`, `coxa`, `link`, `fork`, `shin`, `rail_shin`,
`boot`, `cshin`, `shoe`, `finger`, `fpad`, `micro`, `bush`, `servo`, `horn`, `lead_hip/knee/foot/claw`.
There is NO `cap`: the claw servo drops into an open-topped head and is held by its ears.
Outlines: `poly_thumb`, `poly_core`, `poly_finger`, `poly_root`, `poly_housing`, `FIXED2D`, `FINGER2D`.
Layout: `XH`, `YH`, `XE`, `XO`, `XI`, `NX`, `YW`, `YB`, `ZF0`, `TZ`, `BZ`, `B2Z`, `DZ0`, `DZ1`, `XK`, `KZ`, `FEM`,
`TIB`, `FLOOR`, `XA0`, `ZA0`, `PX`, `PZ`, `SOLE_X`, `RSW`, `LIDFREE`, `POSTS`, `TOPSCREWS`.
Assembly: `GROUPS_C` (claw leg), `GROUPS_S` (stock leg), `use(groups)`, `BODY`, `PRINTED`, `leg_mats(theta, alpha,
psi, phi)`, `leg_items`, `robot_items`, `M_thigh`, `M_shin`, `Rd`.
Checks: `vol`, `bb`, `boxed`, `hits` (skips the pairs in `SKIP`), `leg_placed`, `pose_hits`, `sweep`, `path`,
`assembly_proof`, `analysis`, `extent`. Numbers: `mass(info, extra_g)`, `torque`, `ankle_torque`, `carry_kg`,
`foot_xz`. Export: `export_step(s, folder)` writes both hands and re-imports each file.
`ROBOT_KG` is a module value that `torque()` reads: set it to your own mass estimate.

To add something to the tub or lid, union or cut the solid returned by `bm.tub()` / `bm.deck()` in chassis
coordinates. Keep anything taller than the lid out of the `RSW` circles round the hip axes (the knee cradles pass
0.9 mm above the lid), or inside `LIDFREE`.

## Assembly order (proved with solids for the front-left leg by `assembly_proof`)
1. M3 nut into the tongue's pocket, hip servo into the tub pocket, lead in the groove, two M2 from above.
2. Hip bracket slides on from outside. 3. Hip horn onto the spline, horn screw. 4. Hip bush + M3 from below.
5. M3 nut into the knee pad, knee servo into the cradle, two M2. 6. Foot servo into the thigh on the bench, two M2
(the inner nut goes in through the cross bar). 7. Thigh slides onto the knee. 8. Knee horn. 9. Knee bush + M3.
10. Claw servo into the shin's head, two M2. 11. Finger, claw horn. 12. Shin slides up onto the ankle.
13. Ankle horn, ankle bush + M3. Boards and lid last.
The hip horn screw is under the knee servo afterwards, and the knee servo's outer ear screw is under the thigh.

## Leads
Each servo's lead is a solid in its part's frame for the drawn stance: hip (notch, groove along the flank, lead well
between the two hips, window into the bay between the boards), knee (over the servo's top, clip at the cradle's tail),
foot (over the servo's top, clip on the thigh's bar), claw (hook on the head). The free loops across the joints and
from the cradle tails down into the lead wells are NOT drawn and their slack is not computed.

## What is assumed or not checked
- Everything marked ASSUMED above. If the lead leaves the other end, the knee, foot and claw routes need redrawing
  (the hip is fine: that end opens into the lead well).
- Many MG90S have a second, lower gear bump beside the round casing. The plates sit above the casing's height, so a
  bump no taller than 4 mm is harmless; a taller one is not allowed for.
- Boards 60 g and fasteners 28 g are guesses. Print masses are solid volume, no infill saving.
- Ranges are for the claw leg with its neighbours standing; they stop on leads in places, which are flexible.
- No strength calculation.
- Thin sections (2026-12-24): walls were measured by casting rays through each part's mesh. Every nylon part is now at
  least 1.6 mm and every TPU part at least 2 mm, except 1.35 mm of plastic between each M2 ear hole and the servo's
  end face (the servo's hole is 2.75 mm from its case end, so this cannot reach 1.6) a 1.54 mm reading at a
  slanted corner of the finger, and the lid's four countersinks (0.9 mm rim at the surface, 1.0 mm land), kept because
  the design sets need flush lid screws. `carry` is now about 123 g (base 474 g). The M3 x 8 pivot screw now engages about 1.8 mm of its nut.
- Horn spline indexing (about 15 degrees a tooth) is left to servo trim.
- No battery is drawn or counted.
