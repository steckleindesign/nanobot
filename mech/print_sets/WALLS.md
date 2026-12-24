# Wall thickness of the printed parts, measured on the STEP solids

Written 2026-12-24 11:06 by `_src/wall_probe/wall_probe.py --report` from 420 STEP files in 18 sets. Measurement only: no STEP, script or PARTS.md was changed. Rule applied by file name: TPU (`tpu_`) 2.0 mm, tools (`tool_`, `gripper`, `scoop`, `duster`, `mop`; not docks) 1.2 mm, everything else 1.6 mm; every part at least 2 x 2 x 10 mm. A reading up to 0.03 mm under the rule passes (mesh and sampling error).

## Method and limits
- Each solid is meshed by OpenCascade (deflection 0.01 mm, 0.1 rad). About 16 points per mm2 are scattered over the whole surface, plus one per triangle; from each a ray goes into the material along the inward normal and the distance to where it leaves the solid is the thickness there. The thinnest places are sampled again at 600 points per mm2.
- Readings are sorted by the angle between the entry and exit faces. **wall** (under 20 deg, faces back to back) counts against the rule. **edge** (20-60 deg, faces converging: countersink land, chamfered end, wedge, acute corner) is listed apart and does not make a part fail by itself. Rays leaving through a face more than 60 deg off (square corners, grazing hits on curved faces, fillets) are ignored.
- Checks: 15 test solids of known thickness (2 mm plate, hole 1 mm from an edge, two holes 0.05 mm apart, 1 mm tube, 0.4 mm fin, filleted cube, chamfered plates, countersink leaving 0.5 mm, sharp and blunt wedges of 12 and 30 deg, 75 deg prism) all read within 0.01 mm with no false alarm (`--selftest`). Every listed spot is tested again on the exact B-rep solid, without the mesh: the middle of the section must be inside and 0.02 mm beyond each face outside. Mesh volume matched solid volume for every file.
- Limits. (1) It measures along the normal: a web that is thin only obliquely between two non-facing surfaces can read thicker than it is. (2) A sliver smaller than about 0.25 mm across can fall between samples. (3) It knows nothing of intent: a spring tongue, a clip finger or a thin soft pad reads as a thin wall. (4) Every sharp edge with faces under 60 deg apart reads 0 at the edge; edges of 60 deg or more are not reported at all, so a 58 deg dovetail is listed and a 62 deg one is not. (5) Accuracy about 0.02 mm; pin-point location about 0.3 mm. (6) Slots, gaps and hole sizes are not checked, only solid sections. (7) Spots closer than 3 mm are merged into the thinnest one.
- Columns: *min wall* = thinnest back-to-back section; *where* = middle of that section in the STEP file's own coordinates, and the two faces (hole = concave cylinder, with its diameter; +x etc. = direction the face looks); *thin area* = surface area of the part reading under the rule, wall and edge readings together (a wall is counted from both sides, so a part that passes can show an area from its edge strips); *edge* = thinnest converging-face reading, if under the rule.

## Summary

| set | parts | wall under rule | edge finding only | pass | under 2 x 2 x 10 | worst wall (mm) | worst part |
|---|---|---|---|---|---|---|---|
| boards_in_belly_lx16a | 24 | **4** | 6 | 14 | 1 | 0.35 | `tub.step` |
| boards_in_belly_mg92b | 25 | **14** | 3 | 8 | 0 | 0.01 | `tub.step` |
| boards_in_belly_xl330 | 26 | **8** | 5 | 13 | 0 | 0.35 | `cshin_R.step` |
| boards_on_edge_lx16a | 26 | **5** | 8 | 13 | 1 | 0.11 | `tub.step` |
| boards_on_edge_mg92b | 26 | **9** | 3 | 14 | 0 | 0.01 | `tub.step` |
| boards_on_edge_xl330 | 28 | **2** | 10 | 16 | 0 | 1.59 | `cshin_L.step` |
| claw_basket_lx16a | 22 | **1** | 7 | 14 | 0 | 1.21 | `tool_scoop.step` |
| claw_basket_mg92b | 24 | **9** | 3 | 12 | 0 | 0.01 | `tub.step` |
| claw_basket_xl330 | 26 | **2** | 8 | 16 | 0 | 1.21 | `tool_scoop.step` |
| low_drawer_lx16a | 16 | **4** | 3 | 9 | 1 | 0.58 | `pan.step` |
| low_drawer_mg92b | 20 | **11** | 1 | 8 | 0 | 0.20 | `low_drawer_mg92b_coxa_L.step` |
| low_drawer_xl330 | 16 | **8** | 2 | 6 | 1 | 0.20 | `pan.step` |
| mini_lx16a | 19 | **6** | 4 | 9 | 0 | 0.40 | `shin_claw.step` |
| mini_mg92b | 28 | **19** | 4 | 5 | 0 | 0.01 | `tub.step` |
| mini_xl330 | 21 | **13** | 1 | 7 | 0 | 0.10 | `tpu_shoe_L.step` |
| side_holsters_lx16a | 21 | **9** | 4 | 8 | 0 | 0.00 | `side_holsters_lx16a_tool_walk.step` |
| side_holsters_mg92b | 25 | **11** | 3 | 11 | 0 | 0.01 | `tub.step` |
| side_holsters_xl330 | 27 | **11** | 3 | 13 | 0 | 0.35 | `cshin_R.step` |
| **all** | 420 | **146** | 78 | 196 | 4 | | |

Parts with a wall under the rule, by how thin the worst wall is:

| set | under 0.1 mm (sliver) | 0.1 - 0.8 | 0.8 - rule |
|---|---|---|---|
| boards_in_belly_lx16a | 0 | 1 | 3 |
| boards_in_belly_mg92b | 1 | 3 | 10 |
| boards_in_belly_xl330 | 0 | 2 | 6 |
| boards_on_edge_lx16a | 0 | 1 | 4 |
| boards_on_edge_mg92b | 1 | 0 | 8 |
| boards_on_edge_xl330 | 0 | 0 | 2 |
| claw_basket_lx16a | 0 | 0 | 1 |
| claw_basket_mg92b | 1 | 0 | 8 |
| claw_basket_xl330 | 0 | 0 | 2 |
| low_drawer_lx16a | 0 | 1 | 3 |
| low_drawer_mg92b | 0 | 2 | 9 |
| low_drawer_xl330 | 0 | 3 | 5 |
| mini_lx16a | 0 | 2 | 4 |
| mini_mg92b | 1 | 5 | 13 |
| mini_xl330 | 0 | 5 | 8 |
| side_holsters_lx16a | 5 | 3 | 1 |
| side_holsters_mg92b | 1 | 0 | 10 |
| side_holsters_xl330 | 0 | 2 | 9 |

## Worst twenty wall spots (one per part; left / right twins and the same part repeated in other sets are merged)

| # | mm | part | sets | where | thin area near spot (mm2) | opinion |
|---|---|---|---|---|---|---|
| 1 | 0.00 | `tool_walk.step` | side_holsters_lx16a | (3.5, -1.6, -50.9) flat face +x to flat face -x, converging 12 deg | 8.8 | feather edge (12 deg), real knife edge |
| 2 | 0.00 | `mop_leg.step` | side_holsters_lx16a | (3.5, 0.7, -50.9) flat face +x to flat face -x, converging 12 deg | 9.1 | feather edge (12 deg), real knife edge |
| 3 | 0.00 | `duster.step` | side_holsters_lx16a | (3.5, 0.9, -50.9) flat face +x to flat face -x, converging 12 deg | 7.7 | feather edge (12 deg), real knife edge |
| 4 | 0.00 | `gripper_leg_body.step` | side_holsters_lx16a | (3.5, -0.6, -50.9) flat face -x to flat face +x, converging 12 deg | 19.0 | feather edge (12 deg), real knife edge |
| 5 | 0.00 | `gripper_leg_finger.step` | side_holsters_lx16a | (27.0, 19.4, -73.3) round outside dia 3.0 (axis y) to flat face -x, converging 11 deg | 0.1 | feather edge (11 deg), real knife edge |
| 6 | 0.01 | `tub.step` | boards_in_belly_mg92b, boards_on_edge_mg92b, mini_mg92b | (-53.0, -31.4, 0.7) flat face +x to flat face -x | 8.6 | real sliver / membrane |
| 7 | 0.01 | `tub.step` | claw_basket_mg92b, side_holsters_mg92b | (-53.0, -31.6, 0.6) flat face -x to flat face +x | 9.9 | real sliver / membrane |
| 8 | 0.10 | `tpu_shoe_L.step`, `tpu_shoe_R.step` | mini_xl330 | (-1.1, -6.0, -61.4) flat face -x to hole dia 3.0 (axis y) | 53.9 | the whole part is a thin sheet or pad (intent?) |
| 9 | 0.11 | `tub.step` | boards_on_edge_lx16a | (46.0, -33.4, 55.2) flat face +y to flat face -y | 3.2 | real |
| 10 | 0.15 | `claw_shin_L.step`, `claw_shin_R.step` | mini_mg92b | (-0.3, -9.1, 3.1) hole dia 4.6 (axis z) to flat face +y | 23.2 | real |
| 11 | 0.20 | `pan.step` | low_drawer_xl330 | (-52.3, -53.6, 30.0) flat face -x to flat face +x | 0.1 | very small spot |
| 12 | 0.20 | `coxa_L.step` | low_drawer_mg92b | (15.2, -5.5, 30.9) flat face -z to flat face +z | 2.7 | real |
| 13 | 0.20 | `coxa_R.step` | low_drawer_mg92b | (15.2, 5.4, 30.9) flat face +z to flat face -z | 3.6 | real |
| 14 | 0.25 | `latch_hook.step` | side_holsters_lx16a | (-12.7, 0.8, -53.1) flat face +z to flat face -z | 8.1 | real |
| 15 | 0.30 | `cshin_L.step` | mini_xl330 | (2.0, 17.4, -15.2) flat face -y to flat face +y | 26.1 | real |
| 16 | 0.30 | `cshin_R.step` | mini_xl330 | (-2.8, -17.4, -14.6) flat face +y to flat face -y | 26.0 | real |
| 17 | 0.30 | `thigh.step` | low_drawer_xl330 | (63.0, -14.4, 26.6) flat face +x to hole dia 4.4 (axis y) | 6.1 | real |
| 18 | 0.35 | `tub.step` | boards_in_belly_lx16a | (-50.3, 19.8, 6.7) flat face -z to hole dia 2.3 (axis x) | 5.1 | real |
| 19 | 0.35 | `cshin_R.step` | boards_in_belly_xl330, side_holsters_xl330 | (-12.4, -3.9, -22.8) hole dia 12.4 (axis y) to hole dia 2.4 (axis y) | 10.8 | real |
| 20 | 0.35 | `cshin_L.step` | boards_in_belly_xl330, side_holsters_xl330 | (-12.4, 6.7, -22.8) hole dia 2.4 (axis y) to hole dia 12.4 (axis y) | 9.9 | real |

86 distinct part / thickness findings in all; the per-set tables below hold the rest.

## boards_in_belly_lx16a

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 112.0 x 88.0 x 56.4 | 1.6 | 1.60 | (38.9, 22.5, 65.4) round outside dia 70.2 (axis z) to hole dia 67.0 (axis z) | 0 |  | pass |
| `cap_L.step` | 35.6 x 22.8 x 31.3 | 1.6 | 1.80 | (-17.6, -14.7, -12.4) flat face +z to hole dia 2.4 (axis y) | 0 |  | pass |
| `cap_R.step` | 35.6 x 22.8 x 31.3 | 1.6 | 1.80 | (-17.6, 16.1, -12.4) flat face +z to hole dia 2.4 (axis y) | 0 |  | pass |
| `coxa.step` | 48.5 x 38.6 x 69.7 | 1.6 | 1.60 | (2.8, 2.9, 39.2) hole dia 6.4 (axis z) to hole dia 4.4 (axis z) | 0 |  | pass |
| `cshin_L.step` | 35.6 x 49.0 x 89.0 | 1.6 | 1.58 | (-20.5, -10.8, -13.1) flat face +x to flat face -x | 88 | sharp 58 deg corner at (12.0, -7.0, -53.3), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `cshin_R.step` | 35.6 x 49.0 x 89.0 | 1.6 | 1.58 | (-20.5, 10.0, -13.1) flat face +x to flat face -x | 87 | sharp 58 deg corner at (12.0, 7.0, -60.3), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `deck.step` | 166.6 x 110.0 x 3.0 | 1.6 | 2.50 | (-38.2, -28.5, 33.0) round outside dia 66.4 (axis z) to hole dia 61.4 (axis z) | 9 | land 1.36 under a countersink at (1.5, 50.8, 32.7), flat face -z to countersink / inner cone 44 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `duster_L.step` | 42.4 x 46.0 x 25.0 | 1.2 | 1.68 | (37.9, -20.9, 0.8) flat face +z to flat face -z | 0 |  | pass |
| `finger_L.step` | 15.0 x 35.2 x 57.5 | 1.6 | 2.00 | (-11.2, 21.2, -30.4) flat face -y to flat face +y | 0 | edge land 0.10, faces 59 deg apart at (-6.5, 20.2, -31.9), round outside dia 13.0 (axis y) to flat face -x: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `finger_R.step` | 15.0 x 35.2 x 57.5 | 1.6 | 2.00 | (-8.1, -21.2, -32.0) flat face -y to flat face +y | 0 | edge land 0.17, faces 59 deg apart at (-6.5, -20.2, -31.9), round outside dia 13.0 (axis y) to flat face -x: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `gripper_chassis_body.step` | 105.0 x 24.0 x 62.5 | 1.2 | 2.50 | (203.2, -4.0, -14.7) flat face -x to flat face +x | 0 |  | pass |
| `gripper_chassis_finger.step` | 40.5 x 22.5 x 9.7 | 1.2 | 2.00 | (171.5, 15.0, -23.8) flat face +y to flat face -y | 0 |  | pass |
| `handle.step` | 45.5 x 84.0 x 7.0 | 1.6 | 1.90 | (-1.2, 41.6, 64.3) round outside dia 7.0 (axis y) to hole dia 3.2 (axis y) | 0 |  | pass |
| `link.step` | 55.0 x 49.0 x 23.4 | 1.6 | 1.80 | (-3.5, -21.9, -3.5) hole dia 8.0 (axis y) to hole dia 2.4 (axis y) | 0 |  | pass |
| `mop_chassis.step` | 95.2 x 84.0 x 72.0 | 1.2 | 2.50 | (146.0, -5.3, -11.4) flat face -x to flat face +x | 0 |  | pass |
| `mop_leg_R.step` | 48.4 x 46.0 x 25.0 | 1.2 | 2.47 | (41.9, 31.3, 25.0) hole dia 6.2 (axis z) to curved face +y, converging 10 deg | 0 |  | pass |
| `pan.step` | 127.0 x 81.0 x 14.4 | 1.6 | 1.80 | (48.0, -27.6, -13.6) round outside dia 7.0 (axis z) to hole dia 3.4 (axis z) | 0 |  | pass |
| `scoop.step` | 99.2 x 84.0 x 63.5 | 1.2 | 1.21 | (198.8, -21.9, -32.9) flat face -z to flat face +z, converging 5 deg | 0 |  | pass |
| `shin.step` | 22.0 x 49.0 x 85.0 | 1.6 | 1.80 | (3.5, 22.4, -3.5) hole dia 8.0 (axis y) to hole dia 2.4 (axis y) | 86 | sharp 58 deg corner at (11.0, 7.0, -49.0), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tool_dock.step` | 27.2 x 46.3 x 40.1 | 1.6 | 1.20 | (109.0, -9.7, 3.6) flat face -z to flat face +z; 9 separate thin places | 161 | sharp 58 deg corner at (103.3, -7.0, 25.0), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `tpu_boot.step` | 17.0 x 17.0 x 17.0 | 2.0 | 2.42 | (-3.1, -6.2, -74.0) hole dia 11.4 (axis z) to sphere r 8.5, converging 17 deg | 0 |  | pass |
| `tpu_fpad.step` | 1.5 x 25.0 x 31.5 **UNDER 2 x 2 x 10** | 2.0 | 1.50 | (-3.8, -9.8, -56.7) flat face +x to flat face -x; 24+ separate thin places | 1573 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_shoe.step` | 12.5 x 26.0 x 40.0 | 2.0 | 1.49 | (8.7, -10.5, -74.1) flat face +x to flat face -x; 24+ separate thin places | 2665 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tub.step` | 178.6 x 107.0 x 43.6 | 1.6 | 0.35 | (-50.3, 19.8, 6.7) flat face -z to hole dia 2.3 (axis x) | 253 | sharp 58 deg corner at (94.8, -7.0, 18.0), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |

## boards_in_belly_mg92b

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 78.4 x 64.2 x 36.0 | 1.6 | 2.00 | (23.8, 31.1, 32.0) flat face +y to flat face -y | 0 |  | pass |
| `bush.step` | 11.0 x 11.0 x 4.6 | 1.6 | 1.60 | (5.0, -2.0, -8.3) flat face -z to flat face +z | 0 |  | pass |
| `coxa_A.step` | 34.9 x 32.0 x 59.0 | 1.6 | 1.35 | (-9.5, 7.5, 42.6) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 14 |  | **UNDER RULE** real |
| `coxa_B.step` | 34.9 x 32.0 x 59.0 | 1.6 | 1.35 | (15.0, -3.5, 42.6) flat face -x to hole dia 2.2 (axis y); 4 separate thin places | 15 |  | **UNDER RULE** real |
| `cshin_L.step` | 37.5 x 41.5 x 74.1 | 1.6 | 1.35 | (-16.0, 1.5, -21.7) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 90 | sharp 58 deg corner at (12.0, 7.0, -38.9), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `cshin_R.step` | 37.5 x 41.5 x 74.1 | 1.6 | 1.35 | (-16.0, -1.5, -21.7) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 90 | sharp 58 deg corner at (12.0, 7.0, -32.4), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `deck.step` | 106.0 x 81.0 x 2.5 | 1.6 | 2.50 | (-42.2, -11.3, 27.2) flat face -z to flat face +z | 40 | land 0.91 under a countersink at (-28.4, 35.8, 26.5), flat face -z to countersink / inner cone 43 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `dock.step` | 23.8 x 39.6 x 28.7 | 1.6 | 1.27 | (80.4, -3.0, -7.7) flat face -x to curved face +x, converging 12 deg; 2 separate thin places | 74 | sharp 58 deg corner at (88.0, -7.0, 12.7), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `duster_L.step` | 28.7 x 32.7 x 36.3 | 1.2 | 1.60 | (-25.9, -22.3, -64.7) flat face +x to flat face -x | 0 |  | pass |
| `finger_L.step` | 15.0 x 30.1 x 50.3 | 1.6 | 1.54 | (-5.2, -4.4, -37.2) flat face oblique to flat face -z, converging 15 deg; 5 separate thin places | 2 |  | **UNDER RULE** real |
| `finger_R.step` | 15.0 x 30.1 x 50.3 | 1.6 | 1.54 | (-5.2, -2.7, -37.2) flat face oblique to flat face -z, converging 15 deg; 6 separate thin places | 2 |  | **UNDER RULE** real |
| `gripper_chassis_body.step` | 92.1 x 24.0 x 46.9 | 1.2 | 0.60 | (95.2, 11.1, 6.1) flat face -x to flat face +x; 2 separate thin places | 17 |  | **UNDER RULE** real |
| `gripper_chassis_finger.step` | 40.5 x 22.5 x 9.7 | 1.2 | 2.00 | (143.4, 15.0, -17.2) flat face +y to flat face -y | 0 |  | pass |
| `link_A.step` | 59.8 x 41.5 x 17.9 | 1.6 | 1.35 | (22.5, 6.8, -0.0) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 15 | edge land 1.51, faces 60 deg apart at (-7.4, 17.5, 3.4), flat face -z to round outside dia 17.0 (axis y): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `link_B.step` | 59.8 x 41.5 x 17.9 | 1.6 | 1.35 | (47.0, -3.6, -0.0) flat face -x to hole dia 2.2 (axis y); 4 separate thin places | 15 | edge land 1.51, faces 60 deg apart at (-7.4, -18.5, -3.4), flat face +z to round outside dia 17.0 (axis y): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `mop_chassis.step` | 82.4 x 84.0 x 56.4 | 1.2 | 0.60 | (95.2, 11.1, 6.1) flat face -x to flat face +x; 2 separate thin places | 18 |  | **UNDER RULE** real |
| `mop_leg_R.step` | 28.7 x 32.7 x 36.3 | 1.2 | 2.51 | (-23.9, 21.2, -48.1) hole dia 6.2 (axis z) to curved face -x, converging 11 deg | 0 |  | pass |
| `pan.step` | 130.0 x 77.8 x 12.7 | 1.6 | 1.37 | (50.4, -31.2, -11.7) flat face +y to round outside dia 8.0 (axis z), converging 18 deg | 84 | edge land 1.17, faces 32 deg apart at (50.8, -31.0, -11.9), round outside dia 8.0 (axis z) to flat face +y: real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `scoop.step` | 86.4 x 84.0 x 47.9 | 1.2 | 0.60 | (95.2, 11.1, 6.1) flat face -x to flat face +x; 2 separate thin places | 18 |  | **UNDER RULE** real |
| `shin_L.step` | 27.7 x 41.5 x 71.1 | 1.6 | 1.70 | (4.2, -4.6, -45.9) flat face -x to flat face +x | 80 | sharp 58 deg corner at (9.0, -7.0, -45.6), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `shin_R.step` | 27.7 x 41.5 x 71.1 | 1.6 | 1.70 | (4.2, 4.6, -44.1) flat face -x to flat face +x | 80 | sharp 58 deg corner at (9.0, 7.0, -48.6), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tpu_boot.step` | 11.2 x 11.2 x 12.0 | 2.0 | 2.04 | (-4.4, 1.1, -63.2) sphere r 5.6 to hole dia 7.0 (axis z), converging 10 deg | 0 |  | pass |
| `tpu_fpad.step` | 2.0 x 19.0 x 25.5 | 2.0 | 2.00 | (-4.0, 3.9, -48.3) flat face +x to flat face -x | 0 |  | pass |
| `tpu_shoe.step` | 13.0 x 20.0 x 34.0 | 2.0 | 1.99 | (5.8, 8.4, -66.7) flat face oblique to flat face oblique | 0 |  | pass |
| `tub.step` | 149.5 x 89.5 x 34.0 | 1.6 | 0.01 | (-53.0, -31.4, 0.7) flat face +x to flat face -x; 11+ separate thin places | 551 | sharp 58 deg corner at (79.5, -7.0, 2.2), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real sliver / membrane |

## boards_in_belly_xl330

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 104.0 x 88.0 x 44.6 | 1.6 | 2.00 | (40.8, -21.6, 50.8) round outside dia 58.0 (axis z) to hole dia 54.0 (axis z) | 0 |  | pass |
| `cap_L.step` | 35.6 x 2.2 x 24.6 | 1.6 | 2.20 | (-6.4, -20.9, -29.3) flat face +y to flat face -y | 0 |  | pass |
| `cap_R.step` | 35.6 x 2.2 x 24.6 | 1.6 | 2.20 | (-12.3, 20.9, -21.2) flat face -y to flat face +y | 0 |  | pass |
| `coxa_L.step` | 37.3 x 28.6 x 60.7 | 1.6 | 1.30 | (0.0, -7.8, 26.6) round outside dia 17.0 (axis z) to hole dia 2.4 (axis z); 4 separate thin places | 14 |  | **UNDER RULE** real |
| `coxa_R.step` | 37.3 x 28.6 x 60.7 | 1.6 | 1.30 | (0.0, 7.8, 26.5) round outside dia 17.0 (axis z) to hole dia 2.4 (axis z); 4 separate thin places | 13 |  | **UNDER RULE** real |
| `cshin_L.step` | 35.6 x 37.3 x 77.5 | 1.6 | 0.35 | (-12.4, 6.7, -22.8) hole dia 2.4 (axis y) to hole dia 12.4 (axis y); 2+ separate thin places | 544 | sharp 58 deg corner at (12.0, -7.0, -38.5), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `cshin_R.step` | 35.6 x 37.3 x 77.5 | 1.6 | 0.35 | (-12.4, -3.9, -22.8) hole dia 12.4 (axis y) to hole dia 2.4 (axis y); 2+ separate thin places | 549 | sharp 58 deg corner at (12.0, 7.0, -50.5), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `deck.step` | 154.9 x 80.0 x 2.5 | 1.6 | 1.80 | (-0.0, 39.1, 23.1) hole dia 3.4 (axis z) to flat face +y | 57 | land 0.32 under a countersink at (0.1, 39.8, 25.5), flat face +y to countersink / inner cone 43 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `dock.step` | 28.5 x 44.0 x 42.0 | 1.6 | 2.00 | (103.0, 7.7, -3.4) flat face -z to flat face +z | 103 | sharp 58 deg corner at (98.1, -7.0, 15.6), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `duster_L.step` | 34.0 x 30.0 x 22.5 | 1.2 | 1.60 | (-29.2, -25.4, -62.8) flat face +y to flat face -y | 0 |  | pass |
| `finger_L.step` | 14.0 x 29.7 x 50.7 | 1.6 | 0.96 | (-5.1, -5.4, -66.0) flat face oblique to flat face +z, converging 16 deg; 2 separate thin places | 104 | feather edge, faces 27 deg apart at (-3.0, 0.7, -65.5), flat face oblique to flat face +z: real knife edge | **UNDER RULE** real |
| `finger_R.step` | 14.0 x 29.7 x 50.7 | 1.6 | 0.96 | (-5.1, -10.0, -66.0) flat face oblique to flat face +z, converging 16 deg; 3 separate thin places | 104 | feather edge, faces 27 deg apart at (-3.0, -3.3, -65.5), flat face +z to flat face oblique: real knife edge | **UNDER RULE** real |
| `gripper_chassis_body.step` | 89.8 x 24.0 x 56.5 | 1.2 | 2.50 | (182.8, -4.0, -13.2) flat face -x to flat face +x | 0 |  | pass |
| `gripper_chassis_finger.step` | 40.5 x 22.5 x 9.7 | 1.2 | 2.00 | (151.1, 15.0, -22.3) flat face +y to flat face -y | 0 |  | pass |
| `link_L.step` | 38.5 x 37.0 x 23.6 | 1.6 | 1.60 | (21.0, -17.7, -9.7) round outside dia 7.6 (axis y) to hole dia 4.4 (axis y) | 0 |  | pass |
| `link_R.step` | 38.5 x 37.0 x 23.6 | 1.6 | 1.60 | (21.0, 17.7, -9.7) round outside dia 7.6 (axis y) to hole dia 4.4 (axis y) | 0 |  | pass |
| `mop_chassis.step` | 80.0 x 84.0 x 66.0 | 1.2 | 2.50 | (159.7, -4.0, -39.3) flat face +z to flat face -z | 0 |  | pass |
| `mop_leg_R.step` | 39.0 x 30.0 x 23.0 | 1.2 | 2.50 | (-16.9, 11.7, -67.1) flat face +z to flat face -z | 0 |  | pass |
| `scoop.step` | 84.0 x 84.0 x 57.5 | 1.2 | 1.21 | (178.3, -17.6, -31.4) flat face -z to flat face +z, converging 5 deg | 0 |  | pass |
| `shin_L.step` | 20.5 x 37.0 x 73.5 | 1.6 | 2.10 | (0.0, -15.5, 8.2) round outside dia 18.6 (axis y) to hole dia 2.4 (axis y) | 77 | sharp 58 deg corner at (11.0, 7.0, -50.3), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `shin_R.step` | 20.5 x 37.0 x 73.5 | 1.6 | 2.10 | (0.0, 15.3, 8.2) round outside dia 18.6 (axis y) to hole dia 2.4 (axis y) | 79 | sharp 58 deg corner at (11.0, 7.0, -40.0), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tpu_boot.step` | 17.0 x 17.0 x 16.0 | 2.0 | 2.42 | (6.8, -1.0, -64.0) hole dia 11.4 (axis z) to sphere r 8.5, converging 17 deg | 0 |  | pass |
| `tpu_fpad.step` | 2.0 x 25.0 x 25.4 | 2.0 | 2.00 | (-4.0, -9.8, -50.3) flat face +x to flat face -x | 0 |  | pass |
| `tpu_shoe_L.step` | 12.5 x 26.0 x 33.9 | 2.0 | 1.49 | (8.7, -2.1, -64.1) flat face +x to flat face -x; 24+ separate thin places | 2352 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_shoe_R.step` | 12.5 x 26.0 x 33.9 | 2.0 | 1.49 | (8.7, -7.9, -64.1) flat face +x to flat face -x; 24+ separate thin places | 2357 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tub.step` | 167.2 x 80.0 x 45.5 | 1.6 | 1.60 | (3.7, 36.1, 15.0) flat face -x to flat face +x | 94 | sharp 58 deg corner at (89.1, -7.0, 4.0), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |

## boards_on_edge_lx16a

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 139.8 x 100.0 x 70.1 | 1.6 | 1.60 | (50.9, -46.9, 59.6) round outside dia 8.0 (axis z) to hole dia 4.8 (axis z) | 0 |  | pass |
| `cap_L.step` | 35.6 x 22.8 x 31.3 | 1.6 | 1.80 | (-17.6, -14.7, -12.4) flat face +z to hole dia 2.4 (axis y) | 0 |  | pass |
| `cap_R.step` | 35.6 x 22.8 x 31.3 | 1.6 | 1.80 | (-17.6, 16.1, -12.4) flat face +z to hole dia 2.4 (axis y) | 0 |  | pass |
| `cover_L.step` | 104.4 x 20.2 x 65.3 | 1.6 | 1.15 | (49.7, 50.0, 50.5) hole dia 6.3 (axis y) to flat face +x; 4+ separate thin places | 16 | edge land 1.08, faces 60 deg apart at (-51.4, 50.5, 55.2), flat face -y to curved face oblique: real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `cover_R.step` | 104.4 x 20.2 x 65.3 | 1.6 | 1.15 | (-49.7, -50.0, 50.5) flat face -x to hole dia 6.3 (axis y); 4+ separate thin places | 15 | edge land 1.08, faces 59 deg apart at (51.4, -50.5, 55.2), flat face +y to curved face oblique: real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `coxa.step` | 48.5 x 38.6 x 69.7 | 1.6 | 1.60 | (2.8, 2.9, 39.2) hole dia 6.4 (axis z) to hole dia 4.4 (axis z) | 0 |  | pass |
| `cshin_L.step` | 35.6 x 49.0 x 89.0 | 1.6 | 1.58 | (-20.5, -10.1, -13.0) flat face +x to flat face -x | 90 | sharp 58 deg corner at (12.0, 7.0, -46.3), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `cshin_R.step` | 35.6 x 49.0 x 89.0 | 1.6 | 1.58 | (-20.5, 10.6, -13.0) flat face +x to flat face -x | 88 | sharp 58 deg corner at (12.0, 7.0, -44.0), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `dock.step` | 43.7 x 50.5 x 44.9 | 1.6 | 1.75 | (138.8, 15.0, 0.4) flat face oblique to flat face -z, converging 10 deg | 0 |  | pass |
| `duster_L.step` | 74.0 x 31.2 x 21.4 | 1.2 | 2.40 | (-17.8, -23.2, -77.4) flat face -y to flat face +y | 0 |  | pass |
| `finger_L.step` | 15.0 x 35.2 x 57.5 | 1.6 | 2.00 | (-11.2, 21.2, -30.4) flat face -y to flat face +y | 0 | edge land 0.10, faces 59 deg apart at (-6.5, 20.2, -31.9), round outside dia 13.0 (axis y) to flat face -x: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `finger_R.step` | 15.0 x 35.2 x 57.5 | 1.6 | 2.00 | (-8.1, -21.2, -32.0) flat face -y to flat face +y | 0 | edge land 0.17, faces 59 deg apart at (-6.5, -20.2, -31.9), round outside dia 13.0 (axis y) to flat face -x: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `gripper_chassis_body.step` | 58.6 x 38.2 x 65.6 | 1.2 | 1.75 | (114.8, -6.9, 26.3) flat face -x to flat face +x | 0 |  | pass |
| `gripper_chassis_finger.step` | 46.5 x 13.0 x 10.0 | 1.2 | 1.70 | (134.5, 9.7, -25.8) flat face +y to flat face -y | 0 |  | pass |
| `handle.step` | 71.2 x 96.0 x 6.8 | 1.6 | 1.60 | (-1.4, 47.2, 65.3) round outside dia 6.6 (axis y) to hole dia 3.4 (axis y) | 0 |  | pass |
| `hipcap_front.step` | 28.3 x 58.0 x 3.0 | 1.6 | 1.80 | (74.2, 0.0, 32.0) hole dia 3.4 (axis z) to flat face -x | 12 | land 0.32 under a countersink at (73.5, 0.0, 35.0), flat face -x to countersink / inner cone 43 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `hipcap_rear.step` | 29.3 x 58.0 x 3.0 | 1.6 | 1.80 | (-74.2, 0.0, 32.6) flat face +x to hole dia 3.4 (axis z) | 12 | land 0.32 under a countersink at (-73.5, 0.1, 35.0), flat face +x to countersink / inner cone 43 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `link.step` | 55.0 x 49.0 x 23.4 | 1.6 | 1.80 | (-3.5, -21.9, -3.5) hole dia 8.0 (axis y) to hole dia 2.4 (axis y) | 0 |  | pass |
| `mop_chassis.step` | 56.3 x 83.0 x 62.6 | 1.2 | 2.40 | (151.9, -9.2, -31.4) flat face -z to flat face +z | 0 |  | pass |
| `mop_leg_R.step` | 66.0 x 31.2 x 21.4 | 1.2 | 2.40 | (16.2, 15.8, -76.8) flat face -z to flat face +z | 0 |  | pass |
| `scoop.step` | 63.3 x 84.0 x 66.1 | 1.2 | 2.00 | (119.9, 23.5, -22.2) flat face oblique to flat face oblique | 67 | edge land 0.61, faces 45 deg apart at (173.2, 32.3, -35.8), flat face -z to flat face oblique: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `shin.step` | 22.0 x 49.0 x 85.0 | 1.6 | 1.80 | (3.5, 22.4, -3.5) hole dia 8.0 (axis y) to hole dia 2.4 (axis y) | 86 | sharp 58 deg corner at (11.0, 7.0, -49.0), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tpu_boot.step` | 17.0 x 17.0 x 17.0 | 2.0 | 2.42 | (-3.1, -6.2, -74.0) hole dia 11.4 (axis z) to sphere r 8.5, converging 17 deg | 0 |  | pass |
| `tpu_fpad.step` | 1.5 x 25.0 x 31.5 **UNDER 2 x 2 x 10** | 2.0 | 1.50 | (-3.8, -9.8, -56.7) flat face +x to flat face -x; 24+ separate thin places | 1573 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_shoe.step` | 12.5 x 26.0 x 40.0 | 2.0 | 1.49 | (8.7, -10.5, -74.1) flat face +x to flat face -x; 24+ separate thin places | 2665 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tub.step` | 216.3 x 100.0 x 63.8 | 1.6 | 0.11 | (46.0, -33.4, 55.2) flat face +y to flat face -y; 4+ separate thin places | 459 | sharp 58 deg corner at (113.7, -7.0, 12.6), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |

## boards_on_edge_mg92b

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 103.0 x 66.9 x 63.2 | 1.6 | 1.60 | (-50.6, -25.1, 41.4) round outside dia 6.0 (axis z) to hole dia 2.8 (axis z) | 0 |  | pass |
| `bush.step` | 11.0 x 11.0 x 4.6 | 1.6 | 1.60 | (5.0, -2.0, -8.3) flat face -z to flat face +z | 0 |  | pass |
| `cover_L.step` | 105.2 x 16.1 x 66.0 | 1.6 | 1.80 | (46.5, 34.9, 48.4) round outside dia 7.0 (axis y) to hole dia 3.4 (axis y) | 0 |  | pass |
| `cover_R.step` | 105.2 x 16.1 x 66.0 | 1.6 | 1.80 | (46.5, -34.9, 53.6) round outside dia 7.0 (axis y) to hole dia 3.4 (axis y) | 0 |  | pass |
| `coxa_A.step` | 34.9 x 32.0 x 59.0 | 1.6 | 1.35 | (-9.5, 7.5, 42.6) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 14 |  | **UNDER RULE** real |
| `coxa_B.step` | 34.9 x 32.0 x 59.0 | 1.6 | 1.35 | (15.0, -3.5, 42.6) flat face -x to hole dia 2.2 (axis y); 4 separate thin places | 15 |  | **UNDER RULE** real |
| `cshin_L.step` | 37.5 x 41.5 x 74.1 | 1.6 | 1.35 | (-16.0, 1.5, -21.7) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 90 | sharp 58 deg corner at (12.0, 7.0, -38.9), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `cshin_R.step` | 37.5 x 41.5 x 74.1 | 1.6 | 1.35 | (-16.0, -1.5, -21.7) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 90 | sharp 58 deg corner at (12.0, 7.0, -32.4), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `dock.step` | 39.1 x 40.9 x 15.8 | 1.6 | 1.60 | (123.5, 11.8, 9.6) flat face +z to flat face -z | 0 |  | pass |
| `duster_L.step` | 46.0 x 39.0 x 25.0 | 1.2 | 1.82 | (-11.0, -25.6, -40.0) hole dia 6.2 (axis z) to curved face -x, converging 10 deg | 0 |  | pass |
| `finger_L.step` | 15.0 x 30.1 x 50.3 | 1.6 | 1.54 | (-5.2, -4.4, -37.2) flat face oblique to flat face -z, converging 15 deg; 5 separate thin places | 2 |  | **UNDER RULE** real |
| `finger_R.step` | 15.0 x 30.1 x 50.3 | 1.6 | 1.54 | (-5.2, -2.7, -37.2) flat face oblique to flat face -z, converging 15 deg; 6 separate thin places | 2 |  | **UNDER RULE** real |
| `gripper_chassis_body.step` | 58.6 x 38.2 x 46.5 | 1.2 | 1.75 | (95.1, -7.2, 3.1) flat face -x to flat face +x | 0 |  | pass |
| `gripper_chassis_finger.step` | 46.5 x 13.0 x 9.0 | 1.2 | 1.70 | (118.1, 9.7, -23.5) flat face +y to flat face -y | 0 |  | pass |
| `handle.step` | 99.0 x 30.4 x 10.0 | 1.6 | 1.87 | (-47.4, 2.5, 50.9) flat face oblique to round outside dia 10.0 (axis x), converging 19 deg | 0 |  | pass |
| `link_A.step` | 59.8 x 41.5 x 17.9 | 1.6 | 1.35 | (22.5, 6.8, -0.0) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 15 | edge land 1.51, faces 60 deg apart at (-7.4, 17.5, 3.4), flat face -z to round outside dia 17.0 (axis y): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `link_B.step` | 59.8 x 41.5 x 17.9 | 1.6 | 1.35 | (47.0, -3.6, -0.0) flat face -x to hole dia 2.2 (axis y); 4 separate thin places | 15 | edge land 1.51, faces 60 deg apart at (-7.4, -18.5, -3.4), flat face +z to round outside dia 17.0 (axis y): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `mop_chassis.step` | 46.3 x 62.9 x 43.5 | 1.2 | 1.80 | (98.7, -0.1, 14.1) hole dia 6.4 (axis x) to flat face +z | 0 |  | pass |
| `mop_leg_R.step` | 28.0 x 39.0 x 25.0 | 1.2 | 1.81 | (-7.3, 30.0, -40.0) hole dia 6.2 (axis z) to curved face +y, converging 10 deg | 0 |  | pass |
| `scoop.step` | 50.3 x 64.0 x 47.0 | 1.2 | 1.80 | (98.7, -0.1, 14.1) hole dia 6.4 (axis x) to flat face +z | 52 | edge land 0.61, faces 45 deg apart at (140.5, -1.0, -31.7), flat face -z to flat face oblique: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `shin_L.step` | 27.7 x 41.5 x 71.1 | 1.6 | 1.70 | (4.2, -4.6, -45.9) flat face -x to flat face +x | 80 | sharp 58 deg corner at (9.0, -7.0, -45.6), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `shin_R.step` | 27.7 x 41.5 x 71.1 | 1.6 | 1.70 | (4.2, 4.6, -44.1) flat face -x to flat face +x | 80 | sharp 58 deg corner at (9.0, 7.0, -48.6), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tpu_boot.step` | 11.2 x 11.2 x 12.0 | 2.0 | 2.04 | (-4.4, 1.1, -63.2) sphere r 5.6 to hole dia 7.0 (axis z), converging 10 deg | 0 |  | pass |
| `tpu_fpad.step` | 2.0 x 19.0 x 25.5 | 2.0 | 2.00 | (-4.0, 3.9, -48.3) flat face +x to flat face -x | 0 |  | pass |
| `tpu_shoe.step` | 13.0 x 20.0 x 34.0 | 2.0 | 1.99 | (5.8, 8.4, -66.7) flat face oblique to flat face oblique | 0 |  | pass |
| `tub.step` | 178.5 x 89.5 x 64.0 | 1.6 | 0.01 | (67.5, -30.1, 4.2) flat face +x to flat face -x; 12+ separate thin places | 534 | sharp 58 deg corner at (94.0, 7.0, 19.7), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real sliver / membrane |

## boards_on_edge_xl330

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 124.5 x 96.0 x 71.0 | 1.6 | 1.70 | (-0.7, 47.7, 58.0) round outside dia 7.8 (axis y) to hole dia 4.4 (axis y) | 0 |  | pass |
| `cap_L.step` | 35.6 x 2.2 x 24.6 | 1.6 | 2.20 | (-6.4, -20.9, -29.3) flat face +y to flat face -y | 0 |  | pass |
| `cap_R.step` | 35.6 x 2.2 x 24.6 | 1.6 | 2.20 | (-12.3, 20.9, -21.2) flat face -y to flat face +y | 0 |  | pass |
| `cover.step` | 105.2 x 19.9 x 67.7 | 1.6 | 1.80 | (-43.7, 36.4, 45.2) round outside dia 7.0 (axis y) to hole dia 3.4 (axis y) | 118 | edge land 0.43, faces 60 deg apart at (-51.8, 28.3, 48.9), flat face -z to curved face oblique: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `coxa_L.step` | 37.3 x 28.6 x 60.7 | 1.6 | 1.60 | (-13.0, -13.6, 33.2) flat face +x to hole dia 2.4 (axis y) | 0 |  | pass |
| `coxa_R.step` | 37.3 x 28.6 x 60.7 | 1.6 | 1.60 | (-13.0, 12.4, 33.2) flat face +x to hole dia 2.4 (axis y) | 0 |  | pass |
| `cshin_L.step` | 35.6 x 37.3 x 77.5 | 1.6 | 1.59 | (13.1, 6.6, -23.7) flat face -y to flat face +y | 290 | sharp 58 deg corner at (12.0, -7.0, -46.8), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `cshin_R.step` | 35.6 x 37.3 x 77.5 | 1.6 | 1.59 | (12.6, -6.6, -23.2) flat face -y to flat face +y | 292 | sharp 58 deg corner at (12.0, 7.0, -49.0), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `dock.step` | 29.6 x 40.5 x 34.6 | 1.6 | 1.60 | (117.5, 10.5, 3.6) flat face +z to flat face -z | 0 |  | pass |
| `duster_L.step` | 53.0 x 31.2 x 20.5 | 1.2 | 2.40 | (-18.3, -23.2, -66.9) flat face -y to flat face +y | 0 |  | pass |
| `finger_L.step` | 14.0 x 29.4 x 50.7 | 1.6 | 1.80 | (-10.6, 9.9, -22.8) flat face -x to hole dia 7.4 (axis y) | 0 | edge land 1.29, faces 52 deg apart at (-2.8, 11.0, -28.6), flat face -x to flat face oblique: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `finger_R.step` | 14.0 x 29.4 x 50.7 | 1.6 | 1.80 | (-10.6, -10.5, -22.8) flat face -x to hole dia 7.4 (axis y) | 0 | edge land 1.29, faces 52 deg apart at (-2.8, -10.4, -28.6), flat face -x to flat face oblique: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `gripper_chassis_body.step` | 58.6 x 38.2 x 61.3 | 1.2 | 1.75 | (105.4, -6.3, 20.9) flat face +x to flat face -x | 0 |  | pass |
| `gripper_chassis_finger.step` | 46.5 x 13.0 x 10.0 | 1.2 | 1.70 | (125.1, 9.7, -26.0) flat face +y to flat face -y | 0 |  | pass |
| `handle.step` | 50.0 x 95.8 x 4.0 | 1.6 | 4.00 | (0.1, -46.4, 55.0) round outside dia 4.0 (axis y) to round outside dia 4.0 (axis y) | 0 |  | pass |
| `hip_cap.step` | 25.3 x 51.0 x 2.5 | 1.6 | 2.50 | (71.3, -19.2, 24.2) flat face -z to flat face +z | 19 | land 0.91 under a countersink at (74.8, 0.7, 23.5), flat face -z to countersink / inner cone 43 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `link_L.step` | 38.5 x 37.0 x 23.8 | 1.6 | 1.70 | (0.0, -16.0, -8.1) round outside dia 17.8 (axis y) to hole dia 2.4 (axis y) | 0 |  | pass |
| `link_R.step` | 38.5 x 37.0 x 23.8 | 1.6 | 1.70 | (-0.0, 16.4, 8.1) round outside dia 17.8 (axis y) to hole dia 2.4 (axis y) | 0 |  | pass |
| `mop_chassis.step` | 53.3 x 75.2 x 58.3 | 1.2 | 2.40 | (143.5, 2.6, -31.6) flat face -z to flat face +z | 0 |  | pass |
| `mop_leg_R.step` | 45.0 x 31.2 x 20.5 | 1.2 | 2.40 | (18.9, 23.1, -66.8) flat face -z to flat face +z | 0 |  | pass |
| `scoop.step` | 58.3 x 76.0 x 61.8 | 1.2 | 2.00 | (155.4, 35.9, -33.0) flat face oblique to flat face oblique | 62 | edge land 0.61, faces 45 deg apart at (158.8, 29.7, -36.0), flat face -z to flat face oblique: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `shin_L.step` | 20.5 x 37.0 x 73.5 | 1.6 | 1.70 | (-0.0, -15.9, 8.1) round outside dia 17.8 (axis y) to hole dia 2.4 (axis y) | 79 | sharp 58 deg corner at (11.0, -7.0, -48.3), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `shin_R.step` | 20.5 x 37.0 x 73.5 | 1.6 | 1.70 | (0.0, 15.7, 8.1) round outside dia 17.8 (axis y) to hole dia 2.4 (axis y) | 79 | sharp 58 deg corner at (11.0, 7.0, -40.3), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tpu_boot.step` | 17.0 x 17.0 x 16.0 | 2.0 | 2.42 | (6.8, -1.0, -64.0) hole dia 11.4 (axis z) to sphere r 8.5, converging 17 deg | 0 |  | pass |
| `tpu_fpad.step` | 2.0 x 25.0 x 25.4 | 2.0 | 2.00 | (-4.3, -9.8, -50.3) flat face +x to flat face -x | 0 |  | pass |
| `tpu_shoe_L.step` | 13.1 x 26.0 x 33.9 | 2.0 | 1.79 | (8.9, 8.2, -64.1) flat face +x to flat face -x; 24+ separate thin places | 2277 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_shoe_R.step` | 13.1 x 26.0 x 33.9 | 2.0 | 1.79 | (8.9, -6.7, -64.1) flat face +x to flat face -x; 24+ separate thin places | 2277 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tub.step` | 197.6 x 92.0 x 65.7 | 1.6 | 1.60 | (75.3, -3.7, 16.6) flat face +y to flat face -y | 98 | sharp 58 deg corner at (104.3, -7.0, 9.0), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |

## claw_basket_lx16a

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 112.0 x 88.0 x 33.2 | 1.6 | 1.60 | (38.9, 22.5, 44.6) round outside dia 70.2 (axis z) to hole dia 67.0 (axis z) | 0 |  | pass |
| `cap_L.step` | 35.6 x 22.8 x 31.3 | 1.6 | 1.80 | (-17.6, -14.7, -12.4) flat face +z to hole dia 2.4 (axis y) | 0 |  | pass |
| `cap_R.step` | 35.6 x 22.8 x 31.3 | 1.6 | 1.80 | (-17.6, 16.1, -12.4) flat face +z to hole dia 2.4 (axis y) | 0 |  | pass |
| `coxa.step` | 48.5 x 38.6 x 69.7 | 1.6 | 1.60 | (2.8, 2.9, 39.2) hole dia 6.4 (axis z) to hole dia 4.4 (axis z) | 0 |  | pass |
| `cshin_L.step` | 35.6 x 49.0 x 89.0 | 1.6 | 1.58 | (-20.5, -10.1, -13.0) flat face +x to flat face -x | 90 | sharp 58 deg corner at (12.0, 7.0, -46.3), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `cshin_R.step` | 35.6 x 49.0 x 89.0 | 1.6 | 1.58 | (-20.5, 10.6, -13.0) flat face +x to flat face -x | 88 | sharp 58 deg corner at (12.0, 7.0, -44.0), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `deck.step` | 166.6 x 83.0 x 3.0 | 1.6 | 3.00 | (5.8, 23.1, 33.5) flat face -z to flat face +z | 9 | land 1.36 under a countersink at (-1.5, -37.4, 32.7), flat face -z to countersink / inner cone 44 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `finger_L.step` | 15.0 x 35.2 x 57.5 | 1.6 | 2.00 | (-11.8, 21.2, -32.2) flat face -y to flat face +y | 0 | edge land 0.17, faces 59 deg apart at (-6.5, 20.2, -31.9), round outside dia 13.0 (axis y) to flat face -x: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `finger_R.step` | 15.0 x 35.2 x 57.5 | 1.6 | 2.00 | (-11.4, -21.2, -30.8) flat face +y to flat face -y | 0 | edge land 0.17, faces 59 deg apart at (-6.5, -20.2, -31.9), round outside dia 13.0 (axis y) to flat face -x: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `handle.step` | 45.5 x 84.0 x 7.0 | 1.6 | 1.90 | (-1.2, 41.6, 64.3) round outside dia 7.0 (axis y) to hole dia 3.2 (axis y) | 0 |  | pass |
| `link.step` | 55.0 x 49.0 x 23.4 | 1.6 | 1.80 | (-3.5, -21.9, -3.5) hole dia 8.0 (axis y) to hole dia 2.4 (axis y) | 0 |  | pass |
| `shin.step` | 22.0 x 49.0 x 85.0 | 1.6 | 1.80 | (-3.5, -23.8, 3.5) hole dia 8.0 (axis y) to hole dia 2.4 (axis y) | 86 | sharp 58 deg corner at (11.0, -7.0, -60.8), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tool_duster.step` | 69.8 x 20.0 x 22.0 | 1.2 | 1.75 | (12.1, -0.0, -48.5) flat face +x to flat face -x | 0 |  | pass |
| `tool_gripper_body.step` | 49.7 x 37.9 x 63.1 | 1.2 | 1.30 | (108.7, -11.4, -15.9) flat face +y to hole dia 2.4 (axis z) | 0 |  | pass |
| `tool_gripper_jaw.step` | 37.5 x 11.4 x 7.5 | 1.2 | 1.60 | (116.4, 10.4, -30.4) flat face +y to flat face -y | 0 |  | pass |
| `tool_mop_chassis.step` | 46.8 x 96.0 x 62.6 | 1.2 | 2.00 | (113.8, 45.3, -31.6) flat face -z to flat face +z | 0 |  | pass |
| `tool_mop_leg.step` | 42.8 x 42.0 x 35.5 | 1.2 | 1.75 | (12.1, -0.4, -54.3) flat face -x to flat face +x | 0 |  | pass |
| `tool_scoop.step` | 56.8 x 84.0 x 65.6 | 1.2 | 1.21 | (147.8, -28.7, -35.0) flat face -z to flat face +z, converging 8 deg | 0 |  | pass |
| `tpu_boot.step` | 17.0 x 17.0 x 17.0 | 2.0 | 2.42 | (-3.1, -6.2, -74.0) hole dia 11.4 (axis z) to sphere r 8.5, converging 17 deg | 0 |  | pass |
| `tpu_fpad.step` | 2.0 x 25.0 x 31.5 | 2.0 | 2.00 | (-4.0, -9.8, -56.7) flat face +x to flat face -x | 0 |  | pass |
| `tpu_shoe.step` | 12.5 x 26.0 x 40.0 | 2.0 | 1.49 | (8.7, -10.5, -74.1) flat face +x to flat face -x; 24+ separate thin places | 2665 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tub.step` | 178.6 x 80.0 x 43.5 | 1.6 | 1.60 | (-3.7, -38.2, 23.5) flat face -x to flat face +x | 143 | sharp 58 deg corner at (94.8, -7.0, 5.6), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |

## claw_basket_mg92b

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 74.0 x 76.0 x 25.8 | 1.6 | 2.00 | (-34.9, -35.8, 50.2) round outside dia 10.0 (axis z) to hole dia 6.0 (axis z) | 0 |  | pass |
| `bush.step` | 11.0 x 11.0 x 4.6 | 1.6 | 1.60 | (5.0, -2.0, -8.3) flat face -z to flat face +z | 0 |  | pass |
| `coxa_A.step` | 34.9 x 32.0 x 59.0 | 1.6 | 1.35 | (-9.5, 7.5, 42.6) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 14 |  | **UNDER RULE** real |
| `coxa_B.step` | 34.9 x 32.0 x 59.0 | 1.6 | 1.35 | (15.0, -3.5, 42.6) flat face -x to hole dia 2.2 (axis y); 4 separate thin places | 15 |  | **UNDER RULE** real |
| `cshin_L.step` | 37.5 x 41.5 x 74.1 | 1.6 | 1.35 | (-16.0, 1.5, -21.7) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 90 | sharp 58 deg corner at (12.0, 7.0, -38.9), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `cshin_R.step` | 37.5 x 41.5 x 74.1 | 1.6 | 1.35 | (-16.0, -1.5, -21.7) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 90 | sharp 58 deg corner at (12.0, 7.0, -32.4), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `deck.step` | 106.0 x 78.2 x 2.5 | 1.6 | 2.00 | (30.0, 38.1, 26.2) hole dia 3.4 (axis z) to flat face +y | 42 | land 0.71 under a countersink at (-29.9, -38.7, 28.5), flat face -y to countersink / inner cone 41 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `finger_L.step` | 15.0 x 30.1 x 50.3 | 1.6 | 1.54 | (-5.2, -4.4, -37.2) flat face oblique to flat face -z, converging 15 deg; 5 separate thin places | 2 |  | **UNDER RULE** real |
| `finger_R.step` | 15.0 x 30.1 x 50.3 | 1.6 | 1.54 | (-5.2, -2.7, -37.2) flat face oblique to flat face -z, converging 15 deg; 6 separate thin places | 2 |  | **UNDER RULE** real |
| `handle.step` | 39.4 x 71.2 x 10.0 | 1.6 | 1.87 | (2.5, 32.8, 43.2) flat face oblique to round outside dia 10.0 (axis y), converging 20 deg | 0 |  | pass |
| `link_A.step` | 59.8 x 41.5 x 17.9 | 1.6 | 1.35 | (22.5, 6.8, -0.0) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 15 | edge land 1.51, faces 60 deg apart at (-7.4, 17.5, 3.4), flat face -z to round outside dia 17.0 (axis y): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `link_B.step` | 59.8 x 41.5 x 17.9 | 1.6 | 1.35 | (47.0, -3.6, -0.0) flat face -x to hole dia 2.2 (axis y); 4 separate thin places | 15 | edge land 1.51, faces 60 deg apart at (-7.4, -18.5, -3.4), flat face +z to round outside dia 17.0 (axis y): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `shin_L.step` | 27.7 x 41.5 x 71.1 | 1.6 | 1.70 | (4.2, -4.6, -45.9) flat face -x to flat face +x | 80 | sharp 58 deg corner at (9.0, -7.0, -45.6), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `shin_R.step` | 27.7 x 41.5 x 71.1 | 1.6 | 1.70 | (4.2, 4.6, -44.1) flat face -x to flat face +x | 80 | sharp 58 deg corner at (9.0, 7.0, -48.6), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tool_duster.step` | 46.3 x 20.0 x 20.0 | 1.2 | 2.00 | (12.7, -7.0, -47.0) flat face +y to flat face -y | 0 |  | pass |
| `tool_gripper_body.step` | 40.7 x 37.9 x 44.0 | 1.2 | 1.30 | (90.4, -11.4, -12.2) flat face +y to hole dia 2.4 (axis z) | 0 |  | pass |
| `tool_gripper_jaw.step` | 31.5 x 11.4 x 7.5 | 1.2 | 1.60 | (98.1, 10.4, -26.4) flat face +y to flat face -y | 0 |  | pass |
| `tool_mop_chassis.step` | 32.2 x 64.0 x 43.5 | 1.2 | 2.00 | (80.9, -31.2, -27.5) flat face +z to flat face -z | 0 |  | pass |
| `tool_mop_leg.step` | 27.8 x 26.0 x 29.0 | 1.2 | 2.00 | (18.2, 2.5, -63.0) flat face -z to flat face +z | 0 |  | pass |
| `tool_scoop.step` | 40.2 x 60.0 x 46.5 | 1.2 | 1.21 | (115.9, 1.8, -30.9) flat face -z to flat face +z, converging 8 deg | 0 |  | pass |
| `tpu_boot.step` | 11.2 x 11.2 x 12.0 | 2.0 | 2.04 | (-4.4, 1.1, -63.2) sphere r 5.6 to hole dia 7.0 (axis z), converging 10 deg | 0 |  | pass |
| `tpu_fpad.step` | 2.0 x 19.0 x 25.5 | 2.0 | 2.00 | (-4.0, 3.9, -48.3) flat face +x to flat face -x | 0 |  | pass |
| `tpu_shoe.step` | 13.0 x 20.0 x 34.0 | 2.0 | 1.99 | (5.8, 8.4, -66.7) flat face oblique to flat face oblique | 0 |  | pass |
| `tub.step` | 149.5 x 89.5 x 34.0 | 1.6 | 0.01 | (-53.0, -31.6, 0.6) flat face -x to flat face +x; 10+ separate thin places | 319 | sharp 58 deg corner at (79.5, 7.0, 17.4), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real sliver / membrane |

## claw_basket_xl330

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 106.0 x 80.0 x 31.0 | 1.6 | 2.00 | (41.1, -22.1, 29.4) round outside dia 57.0 (axis z) to hole dia 53.0 (axis z) | 0 |  | pass |
| `cap_L.step` | 35.6 x 2.2 x 24.6 | 1.6 | 2.20 | (-6.4, -20.9, -29.3) flat face +y to flat face -y | 0 |  | pass |
| `cap_R.step` | 35.6 x 2.2 x 24.6 | 1.6 | 2.20 | (-12.3, 20.9, -21.2) flat face -y to flat face +y | 0 |  | pass |
| `coxa_L.step` | 37.3 x 28.6 x 60.7 | 1.6 | 1.60 | (-13.0, -13.6, 33.2) flat face +x to hole dia 2.4 (axis y) | 0 |  | pass |
| `coxa_R.step` | 37.3 x 28.6 x 60.7 | 1.6 | 1.60 | (-13.0, 12.4, 33.2) flat face +x to hole dia 2.4 (axis y) | 0 |  | pass |
| `cshin_L.step` | 35.6 x 37.3 x 77.5 | 1.6 | 1.59 | (13.1, 6.6, -23.7) flat face -y to flat face +y | 290 | sharp 58 deg corner at (12.0, -7.0, -46.8), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `cshin_R.step` | 35.6 x 37.3 x 77.5 | 1.6 | 1.59 | (12.6, -6.6, -23.2) flat face -y to flat face +y | 292 | sharp 58 deg corner at (12.0, 7.0, -49.0), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `deck.step` | 154.9 x 80.0 x 2.5 | 1.6 | 1.80 | (0.0, -39.1, 23.1) hole dia 3.4 (axis z) to flat face -y | 56 | land 0.31 under a countersink at (-0.1, -39.8, 25.5), flat face -y to countersink / inner cone 43 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `finger_L.step` | 14.0 x 29.4 x 50.7 | 1.6 | 1.80 | (-10.6, 9.9, -22.8) flat face -x to hole dia 7.4 (axis y) | 0 | edge land 1.29, faces 52 deg apart at (-2.8, 11.0, -28.6), flat face -x to flat face oblique: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `finger_R.step` | 14.0 x 29.4 x 50.7 | 1.6 | 1.80 | (-10.6, -10.5, -22.8) flat face -x to hole dia 7.4 (axis y) | 0 | edge land 1.29, faces 52 deg apart at (-2.8, -10.4, -28.6), flat face -x to flat face oblique: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `handle.step` | 47.0 x 75.2 x 10.0 | 1.6 | 1.87 | (-2.5, 34.0, 45.4) flat face oblique to round outside dia 10.0 (axis y), converging 20 deg | 0 |  | pass |
| `link_L.step` | 38.5 x 37.0 x 23.8 | 1.6 | 1.70 | (0.0, -16.0, -8.1) round outside dia 17.8 (axis y) to hole dia 2.4 (axis y) | 0 |  | pass |
| `link_R.step` | 38.5 x 37.0 x 23.8 | 1.6 | 1.70 | (-0.0, 16.4, 8.1) round outside dia 17.8 (axis y) to hole dia 2.4 (axis y) | 0 |  | pass |
| `shin_L.step` | 20.5 x 37.0 x 73.5 | 1.6 | 1.70 | (-0.0, -15.9, 8.1) round outside dia 17.8 (axis y) to hole dia 2.4 (axis y) | 79 | sharp 58 deg corner at (11.0, -7.0, -48.3), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `shin_R.step` | 20.5 x 37.0 x 73.5 | 1.6 | 1.70 | (0.0, 15.7, 8.1) round outside dia 17.8 (axis y) to hole dia 2.4 (axis y) | 79 | sharp 58 deg corner at (11.0, 7.0, -40.3), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tool_duster.step` | 62.8 x 20.0 x 20.0 | 1.2 | 1.95 | (12.2, 1.8, -44.4) flat face +x to flat face -x | 0 |  | pass |
| `tool_gripper_body.step` | 47.7 x 37.9 x 58.8 | 1.2 | 1.30 | (103.0, -11.4, -19.4) hole dia 2.4 (axis z) to flat face +y | 0 |  | pass |
| `tool_gripper_jaw.step` | 35.5 x 11.4 x 7.5 | 1.2 | 1.60 | (110.7, 10.4, -30.6) flat face +y to flat face -y | 0 |  | pass |
| `tool_mop_chassis.step` | 40.8 x 80.0 x 58.3 | 1.2 | 2.00 | (110.1, 8.3, -31.8) flat face -z to flat face +z | 0 |  | pass |
| `tool_mop_leg.step` | 36.8 x 36.0 x 33.5 | 1.2 | 1.95 | (12.2, 1.8, -44.4) flat face +x to flat face -x | 0 |  | pass |
| `tool_scoop.step` | 48.8 x 70.0 x 61.3 | 1.2 | 1.21 | (134.1, 30.7, -35.2) flat face -z to flat face +z, converging 8 deg | 0 |  | pass |
| `tpu_boot.step` | 17.0 x 17.0 x 16.0 | 2.0 | 2.42 | (6.8, -1.0, -64.0) hole dia 11.4 (axis z) to sphere r 8.5, converging 17 deg | 0 |  | pass |
| `tpu_fpad.step` | 2.0 x 25.0 x 25.4 | 2.0 | 2.00 | (-4.3, -9.8, -50.3) flat face +x to flat face -x | 0 |  | pass |
| `tpu_shoe_L.step` | 13.1 x 26.0 x 33.9 | 2.0 | 1.79 | (8.9, 8.2, -64.1) flat face +x to flat face -x; 24+ separate thin places | 2277 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_shoe_R.step` | 13.1 x 26.0 x 33.9 | 2.0 | 1.79 | (8.9, -6.7, -64.1) flat face +x to flat face -x; 24+ separate thin places | 2277 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tub.step` | 167.2 x 80.0 x 38.5 | 1.6 | 1.60 | (-73.0, 3.7, 14.5) flat face -y to flat face +y | 99 | sharp 58 deg corner at (89.1, 7.0, 12.7), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |

## low_drawer_lx16a

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `coxa.step` | 57.5 x 38.6 x 47.0 | 1.6 | 1.60 | (39.4, -17.1, 12.4) flat face -y to flat face +y | 9 | edge land 1.49, faces 45 deg apart at (21.5, -16.8, 15.8), flat face oblique to flat face +x: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `drawer.step` | 69.0 x 118.0 x 40.4 | 1.6 | 1.00 | (50.0, -3.4, -8.5) flat face -z to flat face +z; 24+ separate thin places | 1484 |  | **UNDER RULE** real |
| `drawer_door.step` | 36.2 x 108.0 x 34.4 | 1.6 | 1.80 | (40.4, 50.5, -5.5) flat face +y to flat face -y | 0 |  | pass |
| `duster.step` | 134.5 x 10.2 x 27.2 | 1.2 | 1.60 | (126.8, -28.2, 16.2) flat face -z to flat face +z | 0 |  | pass |
| `gripper_chassis.step` | 91.0 x 24.3 x 39.4 | 1.2 | 1.25 | (58.6, -0.0, 9.9) flat face +x to hole dia 2.4 (axis z) | 0 |  | pass |
| `gripper_finger.step` | 55.5 x 18.3 x 9.5 | 1.2 | 0.90 | (6.5, 3.2, 4.0) flat face -y to flat face +y, converging 5 deg; 2 separate thin places | 14 |  | **UNDER RULE** real |
| `gripper_leg.step` | 102.5 x 32.1 x 31.3 | 1.2 | 1.25 | (137.1, -43.3, 8.4) flat face +x to hole dia 2.4 (axis z) | 0 |  | pass |
| `lid.step` | 139.5 x 181.3 x 3.0 | 1.6 | 3.00 | (46.1, 2.2, 33.5) flat face +z to flat face -z | 0 |  | pass |
| `link.step` | 49.0 x 49.0 x 31.3 | 1.6 | 1.80 | (78.9, -20.4, 8.1) hole dia 2.4 (axis y) to flat face -x | 0 |  | pass |
| `mop_chassis.step` | 44.3 x 106.0 x 46.4 | 1.2 | 2.40 | (59.5, 10.7, -10.3) flat face +y to flat face -y | 0 |  | pass |
| `mop_leg.step` | 109.5 x 40.0 x 29.3 | 1.2 | 1.60 | (125.8, -27.9, 16.2) flat face -z to flat face +z | 0 |  | pass |
| `pan.step` | 143.5 x 181.3 x 44.0 | 1.6 | 0.58 | (-0.7, -71.3, 24.1) flat face -y to flat face +y | 662 | sharp 50 deg corner at (51.7, -87.7, 13.9), flat face +y to round outside dia 16.0 (axis z): FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `shin.step` | 22.0 x 49.0 x 67.0 | 1.6 | 1.80 | (108.1, 21.7, 4.7) hole dia 8.0 (axis y) to hole dia 2.4 (axis y) | 89 | sharp 58 deg corner at (122.5, -7.0, -27.7), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `socket.step` | 18.8 x 7.5 x 23.0 | 1.6 | 1.65 | (119.5, -28.7, 3.2) hole dia 4.4 (axis y) to flat face +x | 12 | feather edge, faces 40 deg apart at (114.8, -29.2, 4.6), flat face -x to hole dia 4.4 (axis y): real knife edge | pass (edge note) |
| `tpu_boot.step` | 17.0 x 17.0 x 17.0 | 2.0 | 2.42 | (118.3, -1.0, -47.9) hole dia 11.4 (axis z) to sphere r 8.5, converging 17 deg | 0 |  | pass |
| `tpu_door_lip.step` | 1.2 x 100.0 x 4.0 **UNDER 2 x 2 x 10** | 2.0 | 1.20 | (47.2, -16.7, -5.8) flat face +x to flat face -x; 24+ separate thin places | 790 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |

## low_drawer_mg92b

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `low_drawer_mg92b_coxa_L.step` | 56.3 x 27.6 x 36.0 | 1.6 | 0.20 | (15.2, -5.5, 30.9) flat face -z to flat face +z; 5 separate thin places | 116 | feather edge, faces 35 deg apart at (13.0, 4.8, 31.6), flat face -x to hole dia 2.4 (axis z): real knife edge | **UNDER RULE** real |
| `low_drawer_mg92b_coxa_R.step` | 56.3 x 27.6 x 36.0 | 1.6 | 0.20 | (15.2, 5.4, 30.9) flat face +z to flat face -z; 4 separate thin places | 117 | feather edge, faces 35 deg apart at (13.0, 4.8, 31.8), flat face -x to hole dia 2.4 (axis z): real knife edge | **UNDER RULE** real |
| `low_drawer_mg92b_drawer.step` | 76.5 x 101.2 x 35.2 | 1.6 | 0.80 | (75.0, 4.5, 0.5) flat face -z to flat face oblique, converging 15 deg; 24+ separate thin places | 697 |  | **UNDER RULE** real |
| `low_drawer_mg92b_drawer_door.step` | 26.1 x 94.6 x 25.7 | 1.6 | 1.60 | (58.4, 14.4, 28.4) flat face -z to flat face +z | 0 |  | pass |
| `low_drawer_mg92b_drawer_peg.step` | 10.0 x 10.0 x 9.0 | 1.6 | 2.00 | (65.4, -2.3, 38.8) flat face -z to flat face +z | 0 |  | pass |
| `low_drawer_mg92b_duster.step` | 90.0 x 8.4 x 24.4 | 1.2 | 1.60 | (34.5, -6.9, 13.6) flat face -z to flat face +z | 0 |  | pass |
| `low_drawer_mg92b_gripper_chassis.step` | 85.0 x 34.9 x 34.3 | 1.2 | 1.25 | (98.9, 0.0, 16.4) flat face -x to hole dia 2.4 (axis z) | 0 |  | pass |
| `low_drawer_mg92b_gripper_finger.step` | 55.5 x 18.3 x 9.5 | 1.2 | 0.90 | (6.5, 3.2, 4.0) flat face -y to flat face +y, converging 5 deg; 2 separate thin places | 14 |  | **UNDER RULE** real |
| `low_drawer_mg92b_gripper_leg.step` | 72.0 x 30.3 x 31.4 | 1.2 | 1.25 | (46.9, -23.2, -0.7) flat face -x to hole dia 2.4 (axis z) | 0 |  | pass |
| `low_drawer_mg92b_hip_cap.step` | 28.0 x 19.0 x 6.4 | 1.6 | 1.05 | (3.7, 2.0, 38.9) flat face -z to flat face +z; 10 separate thin places | 137 |  | **UNDER RULE** real |
| `low_drawer_mg92b_lid.step` | 133.0 x 122.8 x 2.0 | 1.6 | 2.00 | (-16.9, -16.5, 36.8) flat face -z to flat face +z | 0 |  | pass |
| `low_drawer_mg92b_mop_chassis.step` | 47.8 x 94.0 x 45.8 | 1.2 | 2.40 | (84.0, 42.2, -9.3) flat face -z to flat face +z | 0 |  | pass |
| `low_drawer_mg92b_mop_leg.step` | 65.0 x 40.0 x 29.4 | 1.2 | 1.60 | (36.5, -11.1, 13.6) flat face +z to flat face -z | 0 |  | pass |
| `low_drawer_mg92b_pan.step` | 203.0 x 164.0 x 35.8 | 1.6 | 0.90 | (-63.6, -46.0, 1.7) round outside dia 7.2 (axis z) to hole dia 5.4 (axis z); 24+ separate thin places | 699 |  | **UNDER RULE** real |
| `low_drawer_mg92b_shin_L.step` | 48.0 x 40.5 x 15.8 | 1.6 | 1.20 | (39.6, -0.7, -4.4) flat face +x to flat face -x; 11 separate thin places | 77 | sharp 59 deg corner at (-6.5, -18.2, 3.7), flat face -z to round outside dia 15.0 (axis y): FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `low_drawer_mg92b_shin_R.step` | 48.0 x 40.5 x 15.8 | 1.6 | 1.20 | (39.6, 0.5, 4.4) flat face +x to flat face -x; 13 separate thin places | 76 | sharp 59 deg corner at (-6.5, 18.6, 3.7), round outside dia 15.0 (axis y) to flat face -z: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `low_drawer_mg92b_shin_tool_L.step` | 48.0 x 40.5 x 15.9 | 1.2 | 1.20 | (2.5, -17.2, 3.7) flat face -y to flat face +y | 8 | sharp 59 deg corner at (-6.5, -17.9, 3.7), flat face -z to round outside dia 15.0 (axis y): FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `low_drawer_mg92b_thigh_L.step` | 58.3 x 40.5 x 15.8 | 1.6 | 1.20 | (2.6, -17.2, 3.1) flat face +y to flat face -y; 6 separate thin places | 113 | sharp 59 deg corner at (-6.5, -18.5, -3.7), flat face +z to round outside dia 15.0 (axis y): FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `low_drawer_mg92b_thigh_R.step` | 58.3 x 40.5 x 15.8 | 1.6 | 1.20 | (3.9, 17.2, -0.8) flat face -y to flat face +y; 7 separate thin places | 112 | sharp 59 deg corner at (-6.5, 17.8, 3.7), round outside dia 15.0 (axis y) to flat face -z: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `low_drawer_mg92b_tpu_foot.step` | 11.8 x 13.0 x 13.0 | 2.0 | 1.76 | (40.5, 5.5, -0.2) curved face +y to hole dia 9.3 (axis x), converging 11 deg; 13 separate thin places | 120 |  | **UNDER RULE** real |

## low_drawer_xl330

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `coxa.step` | 36.5 x 28.4 x 35.6 | 1.6 | 1.60 | (-9.0, 0.0, 34.8) round outside dia 19.6 (axis z) to hole dia 4.4 (axis z) | 72 | sharp 45 deg corner at (16.4, 14.1, 0.8), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `door_socket.step` | 18.0 x 7.5 x 23.0 | 1.6 | 1.56 | (90.4, -25.0, 14.4) flat face +x to hole dia 4.4 (axis y); 6 separate thin places | 8 |  | **UNDER RULE** real |
| `drawer.step` | 63.5 x 102.2 x 35.2 | 1.6 | 0.61 | (65.0, -2.9, 0.3) flat face -z to flat face +z, converging 8 deg; 24+ separate thin places | 1297 |  | **UNDER RULE** real |
| `drawer_door.step` | 33.7 x 91.0 x 25.8 | 1.6 | 1.53 | (58.1, -42.8, 12.7) flat face oblique to flat face oblique; 22 separate thin places | 361 |  | **UNDER RULE** real |
| `duster.step` | 122.5 x 10.2 x 26.4 | 1.2 | 1.60 | (99.0, -24.1, 20.5) flat face +z to flat face -z | 0 |  | pass |
| `gripper_chassis.step` | 85.0 x 24.3 x 34.2 | 1.2 | 1.25 | (73.6, 0.0, 18.0) flat face +x to hole dia 2.4 (axis z) | 0 |  | pass |
| `gripper_finger.step` | 55.5 x 18.3 x 9.5 | 1.2 | 0.90 | (6.5, 3.2, 4.0) flat face -y to flat face +y, converging 5 deg; 2 separate thin places | 14 |  | **UNDER RULE** real |
| `gripper_leg.step` | 90.5 x 32.1 x 26.6 | 1.2 | 1.25 | (120.9, -36.6, 17.4) flat face -x to hole dia 2.4 (axis z) | 0 |  | pass |
| `lid.step` | 130.0 x 152.2 x 8.1 | 1.6 | 1.00 | (-47.6, -75.6, 37.0) hole dia 6.0 (axis z) to flat face -y; 4 separate thin places | 57 |  | **UNDER RULE** real |
| `mop_chassis.step` | 38.3 x 90.0 x 41.2 | 1.2 | 2.40 | (77.0, 10.7, 4.1) flat face -y to flat face +y | 0 |  | pass |
| `mop_leg.step` | 97.5 x 40.0 x 26.4 | 1.2 | 1.60 | (97.9, -21.3, 20.5) flat face -z to flat face +z | 0 |  | pass |
| `pan.step` | 135.4 x 152.2 x 36.2 | 1.6 | 0.20 | (-52.3, -53.6, 30.0) flat face -x to flat face +x; 4+ separate thin places | 231 | sharp 58 deg corner at (-69.0, -7.0, 13.4), flat face -x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** very small spot |
| `shin.step` | 20.1 x 35.6 x 56.8 | 1.6 | 1.60 | (76.8, 17.7, 24.9) hole dia 4.4 (axis y) to round outside dia 19.6 (axis y) | 56 | sharp 58 deg corner at (95.2, -7.0, -15.5), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `thigh.step` | 37.3 x 35.6 x 28.6 | 1.6 | 0.30 | (63.0, -14.4, 26.6) flat face +x to hole dia 4.4 (axis y); 4 separate thin places | 32 | edge land 0.89, faces 58 deg apart at (60.8, 17.4, 8.0), hole dia 4.4 (axis y) to round outside dia 5.0 (axis x): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `tpu_door_lip.step` | 1.2 x 85.0 x 5.0 **UNDER 2 x 2 x 10** | 2.0 | 1.20 | (62.0, -33.4, 4.9) flat face +x to flat face -x; 24+ separate thin places | 850 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_foot_tip.step` | 13.0 x 13.0 x 9.5 | 2.0 | 2.00 | (78.1, 1.9, -28.4) fillet r 3.0 to hole dia 9.0 (axis z) | 0 |  | pass |

## mini_lx16a

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 76.0 x 80.0 x 33.0 | 1.6 | 1.60 | (-29.4, -17.7, 33.8) round outside dia 9.2 (axis z) to hole dia 6.0 (axis z) | 95 | sharp 60 deg corner at (-18.2, -33.4, 57.8), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `finger.step` | 23.2 x 40.2 x 34.9 | 1.6 | 0.60 | (12.5, 13.8, -61.7) flat face -z to hole dia 2.4 (axis y); 2 separate thin places | 21 | sharp 58 deg corner at (-5.3, 16.2, -47.7), flat face oblique to flat face +z: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `finger_cap.step` | 23.2 x 3.8 x 26.9 | 1.6 | 1.65 | (2.2, 21.5, -47.6) flat face -y to flat face +y | 0 |  | pass |
| `hip_bracket.step` | 47.0 x 37.6 x 76.3 | 1.6 | 0.80 | (3.1, 3.1, 39.5) hole dia 8.0 (axis z) to hole dia 4.4 (axis z); 8 separate thin places | 62 |  | **UNDER RULE** real |
| `lid.step` | 175.6 x 80.0 x 2.5 | 1.6 | 1.80 | (-30.0, 39.1, 32.4) flat face +y to hole dia 3.4 (axis z) | 66 | land 0.31 under a countersink at (-87.6, 0.0, 34.5), flat face -x to countersink / inner cone 45 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `shin_claw.step` | 24.7 x 47.0 x 83.5 | 1.6 | 0.40 | (-8.7, -10.0, -29.4) flat face +y to flat face -y; 11 separate thin places | 76 | edge land 0.13, faces 58 deg apart at (-8.4, 4.0, -21.5), flat face -z to round outside dia 4.0 (axis y): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `shin_rear.step` | 22.0 x 47.0 x 80.5 | 1.6 | 1.80 | (3.4, 23.0, -3.5) hole dia 8.0 (axis y) to hole dia 2.4 (axis y) | 0 |  | pass |
| `thigh.step` | 53.0 x 47.0 x 34.3 | 1.6 | 1.60 | (23.3, -2.7, 18.9) flat face +z to flat face -z | 0 |  | pass |
| `tool_duster_L.step` | 18.7 x 88.0 x 6.0 | 1.2 | 2.00 | (-3.1, 11.4, -71.6) flat face -y to flat face +y | 0 |  | pass |
| `tool_gripper_chassis.step` | 61.7 x 32.3 x 38.2 | 1.2 | 1.25 | (11.3, 11.5, 18.3) flat face +x to hole dia 2.4 (axis z) | 0 |  | pass |
| `tool_gripper_chassis_cap.step` | 22.6 x 20.6 x 2.2 | 1.2 | 2.20 | (42.5, 3.1, 4.9) flat face +z to flat face -z | 0 |  | pass |
| `tool_gripper_chassis_finger.step` | 38.5 x 20.6 x 15.4 | 1.2 | 1.55 | (40.4, 8.2, 1.8) flat face +y to flat face -y, converging 7 deg | 0 |  | pass |
| `tool_mop_chassis.step` | 50.0 x 64.0 x 37.7 | 1.2 | 2.38 | (44.0, -29.5, -19.2) flat face oblique to flat face oblique | 0 |  | pass |
| `tool_mop_leg_R.step` | 24.0 x 80.0 x 6.0 | 1.2 | 2.00 | (-1.9, -11.4, -66.6) flat face +y to flat face -y | 0 |  | pass |
| `tool_scoop.step` | 46.0 x 64.0 x 30.2 | 1.2 | 1.93 | (17.1, -30.6, -2.5) flat face oblique to flat face oblique, converging 5 deg | 13 | edge land 0.98, faces 45 deg apart at (45.9, -19.3, -12.5), flat face -z to flat face oblique: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `tpu_boot.step` | 15.0 x 15.0 x 15.0 | 2.0 | 1.60 | (-3.1, -3.0, -64.5) flat face +z to flat face -z; 8 separate thin places | 37 |  | **UNDER RULE** real |
| `tpu_fpad.step` | 10.7 x 20.0 x 12.5 | 2.0 | 1.40 | (0.2, -4.2, -70.5) flat face oblique to flat face oblique; 24+ separate thin places | 883 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_shoe.step` | 8.7 x 20.0 x 17.5 | 2.0 | 1.40 | (-9.5, -0.9, -65.3) flat face +x to flat face -x; 24+ separate thin places | 1241 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tub.step` | 180.1 x 117.0 x 36.0 | 1.6 | 1.60 | (-33.7, 37.4, 24.7) flat face +x to flat face -x | 119 | sharp 58 deg corner at (92.3, 7.0, 6.8), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |

## mini_mg92b

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 77.0 x 61.0 x 33.7 | 1.6 | 1.50 | (34.8, -20.6, 26.0) hole dia 30.0 (axis z) to round outside dia 33.0 (axis z); 24+ separate thin places | 16917 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `claw_shin_L.step` | 30.2 x 71.6 x 45.6 | 1.6 | 0.15 | (-0.3, -9.1, 3.1) hole dia 4.6 (axis z) to flat face +y; 22+ separate thin places | 462 | edge land 0.69, faces 32 deg apart at (13.7, -29.4, 1.1), flat face oblique to flat face oblique: real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `claw_shin_R.step` | 30.2 x 71.6 x 45.6 | 1.6 | 0.15 | (-0.3, -9.1, 43.1) hole dia 4.6 (axis z) to flat face +y; 21+ separate thin places | 461 | edge land 0.67, faces 28 deg apart at (13.7, -29.4, 43.9), flat face oblique to flat face -x: real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `coxa_L.step` | 34.8 x 28.1 x 51.8 | 1.6 | 0.39 | (10.9, -6.9, 17.1) flat face +y to flat face -y; 21+ separate thin places | 225 | feather edge, faces 35 deg apart at (13.5, -7.0, 40.3), flat face -y to hole dia 2.4 (axis z): real knife edge | **UNDER RULE** very small spot |
| `coxa_R.step` | 34.8 x 28.1 x 51.8 | 1.6 | 0.39 | (10.9, 6.9, 17.1) flat face -y to flat face +y; 21+ separate thin places | 229 | feather edge, faces 35 deg apart at (13.5, 7.0, 40.5), flat face +y to hole dia 2.4 (axis z): real knife edge | **UNDER RULE** very small spot |
| `coxa_arm.step` | 27.5 x 14.0 x 3.0 | 1.6 | 1.30 | (10.5, 6.3, 0.4) flat face +y to hole dia 2.4 (axis z); 2 separate thin places | 16 |  | **UNDER RULE** real |
| `finger_L.step` | 22.4 x 33.6 x 30.7 | 1.6 | 1.05 | (-2.4, -5.5, 0.5) flat face +z to flat face -z; 19 separate thin places | 193 |  | **UNDER RULE** real |
| `finger_R.step` | 22.4 x 33.6 x 30.7 | 1.6 | 1.05 | (1.6, -2.7, 30.2) flat face +z to flat face -z; 18 separate thin places | 193 |  | **UNDER RULE** real |
| `holster_L.step` | 28.5 x 19.0 x 17.3 | 1.6 | 1.35 | (5.5, -2.9, 7.0) hole dia 68.3 (axis z) to flat face -x, converging 10 deg; 3+ separate thin places | 146 | sharp 60 deg corner at (-9.6, -9.5, 10.3), flat face -y to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `holster_R.step` | 28.5 x 19.0 x 17.3 | 1.6 | 1.35 | (5.5, 2.9, 13.6) hole dia 68.3 (axis z) to flat face -x, converging 10 deg; 3 separate thin places | 143 | sharp 60 deg corner at (-9.6, 9.5, 6.6), flat face oblique to flat face +y: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `horn_cap.step` | 20.6 x 18.4 x 2.0 | 1.6 | 1.80 | (9.4, -5.9, 0.9) flat face +x to hole dia 2.4 (axis z) | 12 | land 0.91 under a countersink at (9.8, 5.8, 2.0), flat face +x to countersink / inner cone 45 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `lid.step` | 120.0 x 79.2 x 2.4 | 1.6 | 2.05 | (-0.0, 38.6, 2.4) hole dia 2.9 (axis z) to flat face +y | 0 |  | pass |
| `pivot_bush.step` | 10.0 x 10.0 x 9.2 | 1.6 | 1.60 | (-1.9, -3.8, 0.8) flat face +z to flat face -z | 0 |  | pass |
| `shin_rear_L.step` | 32.0 x 71.9 x 45.6 | 1.6 | 1.05 | (5.3, -28.5, 45.1) flat face +z to flat face -z; 20 separate thin places | 215 | edge land 0.67, faces 32 deg apart at (14.6, -29.5, 45.2), flat face oblique to flat face oblique: real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `shin_rear_R.step` | 32.0 x 71.9 x 45.6 | 1.6 | 1.05 | (4.0, -30.1, 0.5) flat face +z to flat face -z; 22+ separate thin places | 212 | edge land 0.67, faces 28 deg apart at (14.6, -29.5, 1.1), flat face oblique to flat face -x: real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `thigh_L.step` | 53.9 x 45.6 x 18.4 | 1.6 | 1.05 | (-4.2, -22.3, 10.4) flat face +y to flat face -y; 14+ separate thin places | 286 | feather edge, faces 30 deg apart at (-10.7, 20.7, 1.4), hole dia 4.6 (axis y) to flat face -z: real knife edge | **UNDER RULE** real |
| `thigh_R.step` | 53.9 x 45.6 x 18.4 | 1.6 | 1.05 | (-2.9, 22.3, 9.7) flat face +y to flat face -y; 14+ separate thin places | 284 | feather edge, faces 30 deg apart at (-10.7, -21.1, 1.4), hole dia 4.6 (axis y) to flat face -z: real knife edge | **UNDER RULE** real |
| `tool_duster_L.step` | 21.2 x 83.5 x 7.2 | 1.2 | 1.60 | (-5.7, 9.9, 3.2) flat face -y to flat face +y | 16 | sharp 46 deg corner at (-10.6, 41.8, 5.4), hole dia 61.3 (axis z) to flat face +y: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tool_gripper_chassis.step` | 63.9 x 32.3 x 46.1 | 1.2 | 0.47 | (-28.1, -9.8, 27.0) flat face -z to flat face +z; 10 separate thin places | 117 | edge land 0.94, faces 24 deg apart at (-21.8, 7.2, 29.9), hole dia 2.4 (axis z) to flat face -x: real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `tool_gripper_chassis_cap.step` | 22.6 x 20.6 x 2.2 | 1.2 | 2.20 | (8.0, -8.4, 1.1) flat face +z to flat face -z | 0 |  | pass |
| `tool_gripper_chassis_finger.step` | 38.5 x 20.6 x 15.4 | 1.2 | 1.55 | (-2.0, 3.3, 2.1) flat face -y to flat face +y, converging 7 deg | 0 |  | pass |
| `tool_mop_chassis.step` | 50.0 x 64.0 x 55.1 | 1.2 | 2.38 | (19.0, -15.8, 1.4) flat face oblique to flat face oblique | 0 |  | pass |
| `tool_mop_leg_R.step` | 22.8 x 75.5 x 7.2 | 1.2 | 1.60 | (-5.6, -6.0, 2.8) flat face +y to flat face -y | 16 | sharp 46 deg corner at (-11.4, -37.8, 5.3), hole dia 61.3 (axis z) to flat face -y: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tool_scoop.step` | 46.0 x 64.0 x 47.6 | 1.2 | 1.99 | (22.0, -14.4, 1.2) flat face -z to flat face oblique, converging 12 deg | 53 | sharp 56 deg corner at (-13.3, 12.7, 29.0), flat face oblique to flat face -x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tpu_boot.step` | 12.4 x 12.4 x 9.5 | 2.0 | 1.34 | (0.3, -2.1, 1.0) flat face +z to sphere r 6.2, converging 18 deg; 12 separate thin places | 258 | edge land 0.11, faces 42 deg apart at (-2.8, -3.1, 1.7), sphere r 6.2 to flat face +z: real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `tpu_finger_pad.step` | 5.4 x 18.4 x 10.7 | 2.0 | 0.90 | (-0.1, -7.3, 0.5) flat face +z to flat face -z; 24+ separate thin places | 866 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_shoe.step` | 8.4 x 17.4 x 13.0 | 2.0 | 0.90 | (2.8, 0.6, 6.0) flat face -x to hole dia 2.6 (axis y); 24+ separate thin places | 1029 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tub.step` | 138.2 x 88.5 x 34.2 | 1.6 | 0.01 | (52.7, 30.2, 7.8) flat face +x to flat face -x; 10+ separate thin places | 1521 | sharp 58 deg corner at (64.0, 7.0, 16.4), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real sliver / membrane |

## mini_xl330

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 83.6 x 67.6 x 33.6 | 1.6 | 1.60 | (-34.9, -26.3, 35.6) round outside dia 37.2 (axis z) to hole dia 34.0 (axis z) | 0 |  | pass |
| `coxa.step` | 32.4 x 28.6 x 57.6 | 1.6 | 1.30 | (-7.8, -0.0, -4.5) round outside dia 17.0 (axis z) to hole dia 2.4 (axis z); 5 separate thin places | 47 | edge land 0.81, faces 48 deg apart at (-12.1, 14.3, 33.1), hole dia 2.4 (axis y) to round outside dia 38.0 (axis z): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `cshin_L.step` | 17.0 x 36.5 x 74.0 | 1.6 | 0.30 | (2.0, 17.4, -15.2) flat face -y to flat face +y; 20+ separate thin places | 230 | sharp 54 deg corner at (-4.3, 14.2, -15.6), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `cshin_R.step` | 17.0 x 36.5 x 74.0 | 1.6 | 0.30 | (-2.8, -17.4, -14.6) flat face +y to flat face -y; 20+ separate thin places | 233 | sharp 54 deg corner at (4.3, -12.8, -15.6), flat face oblique to flat face -x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `deck.step` | 151.2 x 79.0 x 3.0 | 1.6 | 0.80 | (70.8, 12.9, 24.1) flat face -y to hole dia 2.4 (axis z) | 48 | land 0.31 under a countersink at (-29.9, -39.3, 26.0), flat face -y to countersink / inner cone 43 deg (axis z): real, harmless: hole rim, thickens 1:1 | **UNDER RULE** real |
| `finger_L.step` | 17.3 x 25.2 x 31.1 | 1.6 | 0.94 | (6.8, -14.3, -56.8) flat face -z to flat face +z; 12 separate thin places | 152 | feather edge, faces 24 deg apart at (4.8, -14.4, -55.0), flat face oblique to flat face -x: real knife edge | **UNDER RULE** real |
| `finger_R.step` | 17.3 x 25.2 x 31.1 | 1.6 | 0.94 | (6.8, 14.0, -56.8) flat face -z to flat face +z; 12 separate thin places | 155 | feather edge, faces 24 deg apart at (4.8, 14.7, -55.0), flat face -x to flat face oblique: real knife edge | **UNDER RULE** real |
| `shin_rear.step` | 17.0 x 35.2 x 71.5 | 1.6 | 1.30 | (-7.8, -15.4, 0.0) round outside dia 17.0 (axis y) to hole dia 2.4 (axis y); 7 separate thin places | 134 | sharp 58 deg corner at (8.5, -7.0, -39.2), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `thigh.step` | 33.1 x 35.2 x 21.0 | 1.6 | 1.29 | (-7.8, -15.8, 0.1) flat face -x to hole dia 2.4 (axis y); 10 separate thin places | 77 |  | **UNDER RULE** real |
| `tool_duster_L.step` | 15.6 x 77.0 x 7.2 | 1.2 | 2.00 | (8.4, 9.3, -64.2) flat face +y to flat face -y | 0 |  | pass |
| `tool_gripper_chassis.step` | 61.7 x 32.3 x 44.4 | 1.2 | 1.25 | (11.3, 11.5, 7.6) flat face +x to hole dia 2.4 (axis z) | 0 |  | pass |
| `tool_gripper_chassis_cap.step` | 22.6 x 20.6 x 2.2 | 1.2 | 2.20 | (42.5, 3.1, -2.8) flat face +z to flat face -z | 0 |  | pass |
| `tool_gripper_chassis_finger.step` | 38.5 x 20.6 x 15.4 | 1.2 | 1.56 | (40.4, 8.2, -5.9) flat face +y to flat face -y, converging 7 deg | 0 |  | pass |
| `tool_mop_chassis.step` | 50.0 x 64.0 x 53.4 | 1.2 | 2.38 | (44.0, 14.5, -26.9) flat face oblique to flat face oblique | 0 |  | pass |
| `tool_mop_leg_R.step` | 22.0 x 71.0 x 7.2 | 1.2 | 2.00 | (-0.8, -9.3, -61.9) flat face -y to flat face +y | 0 |  | pass |
| `tool_scoop.step` | 46.0 x 64.0 x 45.9 | 1.2 | 1.93 | (17.1, 30.6, -13.5) flat face oblique to flat face oblique, converging 5 deg | 12 | edge land 0.98, faces 45 deg apart at (45.9, -29.5, -20.2), flat face -z to flat face oblique: real blunt taper (chamfer / ramp end) | pass (edge note) |
| `tpu_boot.step` | 13.0 x 13.0 x 14.0 | 2.0 | 1.40 | (4.5, 3.1, -63.4) sphere r 6.5 to hole dia 9.6 (axis z), converging 18 deg; 18 separate thin places | 189 | edge land 1.41, faces 21 deg apart at (-3.8, -3.9, -63.5), sphere r 6.5 to hole dia 9.6 (axis z): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `tpu_fpad.step` | 9.6 x 16.0 x 10.5 | 2.0 | 0.40 | (6.3, 4.2, -65.7) hole dia 1.6 (axis y) to flat face oblique; 24+ separate thin places | 497 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_shoe_L.step` | 8.3 x 16.0 x 15.1 | 2.0 | 0.10 | (-1.1, -6.0, -61.4) flat face -x to hole dia 3.0 (axis y); 22+ separate thin places | 871 | feather edge, faces 38 deg apart at (-5.7, 7.0, -52.9), flat face +z to hole dia 5.2 (axis y): real knife edge | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_shoe_R.step` | 8.3 x 16.0 x 15.1 | 2.0 | 0.10 | (-1.1, -0.4, -61.4) flat face -x to hole dia 3.0 (axis y); 22+ separate thin places | 872 | feather edge, faces 38 deg apart at (-2.6, -7.0, -52.9), flat face +z to hole dia 5.2 (axis y): real knife edge | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tub.step` | 155.2 x 115.2 x 32.5 | 1.6 | 1.10 | (-33.5, -33.9, 18.9) flat face -x to flat face +x | 687 | feather edge, faces 36 deg apart at (8.7, 54.2, -9.5), flat face -z to curved face oblique: real knife edge | **UNDER RULE** real |

## side_holsters_lx16a

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `side_holsters_lx16a_basket.step` | 116.4 x 67.4 x 41.4 | 1.6 | 1.60 | (44.0, 13.4, 41.1) round outside dia 75.2 (axis z) to hole dia 72.0 (axis z) | 0 |  | pass |
| `side_holsters_lx16a_deck.step` | 166.6 x 80.0 x 3.0 | 1.6 | 1.80 | (0.0, -39.1, 32.1) flat face -y to hole dia 3.4 (axis z) | 23 | land 0.31 under a countersink at (-0.1, 39.8, 35.0), flat face +y to countersink / inner cone 43 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `side_holsters_lx16a_duster.step` | 18.5 x 17.0 x 60.2 | 1.2 | 0.00 | (3.5, 0.9, -50.9) flat face +x to flat face -x, converging 12 deg; 7 separate thin places | 43 | edge land 0.92, faces 20 deg apart at (2.8, -8.0, -63.7), flat face -y to hole dia 16.2 (axis z): real blunt taper (chamfer / ramp end) | **UNDER RULE** feather edge (12 deg), real knife edge |
| `side_holsters_lx16a_gripper_chassis_body.step` | 64.9 x 44.5 x 69.8 | 1.2 | 1.80 | (92.8, 5.0, 36.1) flat face -z to flat face +z | 0 |  | pass |
| `side_holsters_lx16a_gripper_chassis_finger.step` | 57.0 x 14.0 x 8.0 | 1.2 | 2.00 | (113.4, 17.6, -27.6) flat face -y to flat face +y | 0 |  | pass |
| `side_holsters_lx16a_gripper_leg_body.step` | 39.5 x 17.0 x 46.8 | 1.2 | 0.00 | (3.5, -0.6, -50.9) flat face -x to flat face +x, converging 12 deg; 14+ separate thin places | 178 | sharp 46 deg corner at (3.6, 2.6, -51.4), flat face -x to curved face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** feather edge (12 deg), real knife edge |
| `side_holsters_lx16a_gripper_leg_clip.step` | 16.8 x 2.0 x 19.5 | 1.2 | 1.60 | (32.6, 18.4, -68.0) flat face +x to hole dia 2.4 (axis y) | 0 |  | pass |
| `side_holsters_lx16a_gripper_leg_finger.step` | 16.8 x 32.4 x 34.0 | 1.2 | 0.00 | (27.0, 19.4, -73.3) round outside dia 3.0 (axis y) to flat face -x, converging 11 deg; 2 separate thin places | 19 | edge land 0.32, faces 30 deg apart at (16.8, 22.6, -68.0), flat face -x to flat face oblique: real blunt taper (chamfer / ramp end) | **UNDER RULE** feather edge (11 deg), real knife edge |
| `side_holsters_lx16a_hip_bracket.step` | 48.5 x 38.6 x 69.7 | 1.6 | 1.80 | (3.4, 3.5, -6.1) hole dia 8.0 (axis z) to hole dia 2.4 (axis z) | 5 | land 0.91 under a countersink at (3.2, 3.1, 40.5), hole dia 8.0 (axis z) to countersink / inner cone 42 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `side_holsters_lx16a_holster_L.step` | 48.5 x 61.0 x 74.4 | 1.6 | 0.44 | (-13.0, 79.2, 48.2) flat face oblique to flat face oblique, converging 20 deg; 7+ separate thin places | 110 | sharp 54 deg corner at (-16.5, 71.6, 47.4), countersink / inner cone 37 deg (axis z) to countersink / inner cone 53 deg (axis z): FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `side_holsters_lx16a_holster_R.step` | 48.5 x 61.0 x 74.4 | 1.6 | 0.44 | (-10.4, -78.2, 50.3) flat face oblique to flat face oblique, converging 20 deg; 7 separate thin places | 107 | feather edge, faces 28 deg apart at (-29.7, -82.3, 60.6), flat face oblique to flat face oblique: real knife edge | **UNDER RULE** real |
| `side_holsters_lx16a_latch_hook.step` | 9.8 x 8.0 x 12.5 | 1.6 | 0.25 | (-12.7, 0.8, -53.1) flat face +z to flat face -z; 4 separate thin places | 23 |  | **UNDER RULE** real |
| `side_holsters_lx16a_mop_chassis.step` | 44.8 x 80.0 x 66.8 | 1.2 | 1.80 | (93.9, -3.5, 36.1) flat face +z to flat face -z | 0 |  | pass |
| `side_holsters_lx16a_mop_leg.step` | 32.0 x 30.0 x 36.2 | 1.2 | 0.00 | (3.5, 0.7, -50.9) flat face +x to flat face -x, converging 12 deg; 6 separate thin places | 40 | sharp 46 deg corner at (3.5, -2.5, -50.9), curved face oblique to flat face -x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** feather edge (12 deg), real knife edge |
| `side_holsters_lx16a_scoop.step` | 51.8 x 72.0 x 72.5 | 1.2 | 1.59 | (142.5, -33.8, -34.6) flat face -z to flat face +z | 0 |  | pass |
| `side_holsters_lx16a_shin.step` | 24.5 x 49.0 x 74.5 | 1.6 | 1.60 | (-11.2, -6.1, -58.0) flat face -x to hole dia 4.2 (axis y) | 181 | feather edge, faces 23 deg apart at (-5.5, 0.0, -29.0), flat face -z to flat face oblique: real knife edge | pass (edge note) |
| `side_holsters_lx16a_thigh.step` | 55.0 x 49.0 x 23.4 | 1.6 | 1.50 | (21.1, -4.2, 8.4) flat face -y to flat face +y; 3 separate thin places | 7 |  | **UNDER RULE** real |
| `side_holsters_lx16a_tool_walk.step` | 18.5 x 17.0 x 34.2 | 1.2 | 0.00 | (3.5, -1.6, -50.9) flat face +x to flat face -x, converging 12 deg; 7 separate thin places | 46 | edge land 0.88, faces 20 deg apart at (2.8, -8.1, -63.7), flat face -y to hole dia 16.2 (axis z): real blunt taper (chamfer / ramp end) | **UNDER RULE** feather edge (12 deg), real knife edge |
| `side_holsters_lx16a_tpu_boot.step` | 17.0 x 17.0 x 17.0 | 2.0 | 2.42 | (-3.1, -6.2, -83.0) hole dia 11.4 (axis z) to sphere r 8.5, converging 17 deg | 0 |  | pass |
| `side_holsters_lx16a_tpu_palm.step` | 18.5 x 18.0 x 17.0 | 2.0 | 2.42 | (-2.8, 6.3, -83.0) hole dia 11.4 (axis z) to sphere r 8.5, converging 16 deg | 0 |  | pass |
| `side_holsters_lx16a_tub.step` | 178.6 x 80.0 x 43.5 | 1.6 | 1.60 | (-36.7, 37.9, 26.1) flat face -x to flat face +x | 174 | feather edge, faces 43 deg apart at (-33.4, 38.1, 19.9), hole dia 3.4 (axis z) to flat face oblique: real knife edge | pass (edge note) |

## side_holsters_mg92b

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 78.4 x 64.2 x 30.6 | 1.6 | 2.00 | (-34.5, -17.2, 27.7) round outside dia 9.4 (axis z) to hole dia 5.4 (axis z) | 0 |  | pass |
| `bush.step` | 11.0 x 11.0 x 4.6 | 1.6 | 1.60 | (5.0, -2.0, -8.3) flat face -z to flat face +z | 0 |  | pass |
| `coxa_A.step` | 34.9 x 32.0 x 59.0 | 1.6 | 1.35 | (-9.5, 7.5, 42.6) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 14 |  | **UNDER RULE** real |
| `coxa_B.step` | 34.9 x 32.0 x 59.0 | 1.6 | 1.35 | (15.0, -3.5, 42.6) flat face -x to hole dia 2.2 (axis y); 4 separate thin places | 15 |  | **UNDER RULE** real |
| `cshin_L.step` | 37.5 x 41.5 x 74.1 | 1.6 | 1.35 | (-16.0, 1.5, -21.7) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 90 | sharp 58 deg corner at (12.0, 7.0, -38.9), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `cshin_R.step` | 37.5 x 41.5 x 74.1 | 1.6 | 1.35 | (-16.0, -1.5, -21.7) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 90 | sharp 58 deg corner at (12.0, 7.0, -32.4), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `deck.step` | 106.0 x 78.2 x 2.5 | 1.6 | 1.80 | (6.0, -38.0, 28.2) hole dia 3.4 (axis z) to flat face -y | 40 | land 0.71 under a countersink at (30.1, -38.7, 28.5), flat face -y to countersink / inner cone 41 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `duster_L.step` | 27.1 x 52.6 x 31.0 | 1.2 | 1.84 | (-17.0, 28.3, -54.5) round outside dia 88.2 (axis z) to hole dia 6.2 (axis oblique) | 0 |  | pass |
| `finger_L.step` | 15.0 x 30.1 x 50.3 | 1.6 | 1.54 | (-5.2, -4.4, -37.2) flat face oblique to flat face -z, converging 15 deg; 5 separate thin places | 2 |  | **UNDER RULE** real |
| `finger_R.step` | 15.0 x 30.1 x 50.3 | 1.6 | 1.54 | (-5.2, -2.7, -37.2) flat face oblique to flat face -z, converging 15 deg; 6 separate thin places | 2 |  | **UNDER RULE** real |
| `gripper_chassis_body.step` | 64.9 x 44.5 x 52.0 | 1.2 | 1.80 | (79.0, 3.8, 21.6) flat face +z to flat face -z | 0 |  | pass |
| `gripper_chassis_finger.step` | 57.0 x 14.0 x 8.0 | 1.2 | 2.00 | (105.4, 13.1, -24.5) flat face -x to flat face +x | 0 |  | pass |
| `holster_L.step` | 34.0 x 22.0 x 47.0 | 1.6 | 1.10 | (30.0, 33.1, 30.7) hole dia 3.4 (axis z) to flat face -y; 2 separate thin places | 20 |  | **UNDER RULE** real |
| `holster_R.step` | 34.0 x 22.0 x 47.0 | 1.6 | 1.10 | (6.0, -33.1, 29.3) flat face +y to hole dia 3.4 (axis z); 2 separate thin places | 22 |  | **UNDER RULE** real |
| `link_A.step` | 59.8 x 41.5 x 17.9 | 1.6 | 1.35 | (22.5, 6.8, -0.0) flat face +x to hole dia 2.2 (axis y); 4 separate thin places | 15 | edge land 1.51, faces 60 deg apart at (-7.4, 17.5, 3.4), flat face -z to round outside dia 17.0 (axis y): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `link_B.step` | 59.8 x 41.5 x 17.9 | 1.6 | 1.35 | (47.0, -3.6, -0.0) flat face -x to hole dia 2.2 (axis y); 4 separate thin places | 15 | edge land 1.51, faces 60 deg apart at (-7.4, -18.5, -3.4), flat face +z to round outside dia 17.0 (axis y): real blunt taper (chamfer / ramp end) | **UNDER RULE** real |
| `mop_chassis.step` | 44.8 x 68.0 x 49.0 | 1.2 | 1.80 | (77.6, 3.2, 21.6) flat face +z to flat face -z | 0 |  | pass |
| `mop_leg_R.step` | 34.6 x 41.0 x 26.9 | 1.2 | 1.84 | (-17.0, -28.3, -54.5) round outside dia 88.2 (axis z) to hole dia 6.2 (axis oblique) | 0 |  | pass |
| `scoop.step` | 44.8 x 64.0 x 54.6 | 1.2 | 1.59 | (120.2, 29.3, -31.3) flat face -z to flat face +z | 0 |  | pass |
| `shin_L.step` | 27.7 x 41.5 x 71.1 | 1.6 | 1.70 | (4.2, -4.6, -45.9) flat face -x to flat face +x | 80 | sharp 58 deg corner at (9.0, -7.0, -45.6), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `shin_R.step` | 27.7 x 41.5 x 71.1 | 1.6 | 1.70 | (4.2, 4.6, -44.1) flat face -x to flat face +x | 80 | sharp 58 deg corner at (9.0, 7.0, -48.6), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tpu_boot.step` | 11.2 x 11.2 x 12.0 | 2.0 | 2.04 | (-4.4, 1.1, -63.2) sphere r 5.6 to hole dia 7.0 (axis z), converging 10 deg | 0 |  | pass |
| `tpu_fpad.step` | 2.0 x 19.0 x 25.5 | 2.0 | 2.00 | (-4.0, 3.9, -48.3) flat face +x to flat face -x | 0 |  | pass |
| `tpu_shoe.step` | 13.0 x 20.0 x 34.0 | 2.0 | 1.99 | (5.8, 8.4, -66.7) flat face oblique to flat face oblique | 0 |  | pass |
| `tub.step` | 149.5 x 89.5 x 34.0 | 1.6 | 0.01 | (53.0, 31.8, 1.6) flat face -x to flat face +x; 11+ separate thin places | 406 | sharp 58 deg corner at (79.5, -7.0, 14.4), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real sliver / membrane |

## side_holsters_xl330

| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |
|---|---|---|---|---|---|---|---|
| `basket.step` | 104.0 x 88.0 x 35.9 | 1.6 | 2.00 | (-40.8, 21.6, 36.0) round outside dia 58.0 (axis z) to hole dia 54.0 (axis z) | 0 |  | pass |
| `cap_L.step` | 35.6 x 2.2 x 24.6 | 1.6 | 2.20 | (-6.4, -20.9, -29.3) flat face +y to flat face -y | 0 |  | pass |
| `cap_R.step` | 35.6 x 2.2 x 24.6 | 1.6 | 2.20 | (-12.3, 20.9, -21.2) flat face -y to flat face +y | 0 |  | pass |
| `coxa_L.step` | 37.3 x 28.6 x 60.7 | 1.6 | 1.30 | (0.0, -7.8, 26.6) round outside dia 17.0 (axis z) to hole dia 2.4 (axis z); 4 separate thin places | 14 |  | **UNDER RULE** real |
| `coxa_R.step` | 37.3 x 28.6 x 60.7 | 1.6 | 1.30 | (0.0, 7.8, 26.5) round outside dia 17.0 (axis z) to hole dia 2.4 (axis z); 4 separate thin places | 13 |  | **UNDER RULE** real |
| `cshin_L.step` | 35.6 x 37.3 x 77.5 | 1.6 | 0.35 | (-12.4, 6.7, -22.8) hole dia 2.4 (axis y) to hole dia 12.4 (axis y); 2+ separate thin places | 544 | sharp 58 deg corner at (12.0, -7.0, -38.5), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `cshin_R.step` | 35.6 x 37.3 x 77.5 | 1.6 | 0.35 | (-12.4, -3.9, -22.8) hole dia 12.4 (axis y) to hole dia 2.4 (axis y); 2+ separate thin places | 549 | sharp 58 deg corner at (12.0, 7.0, -50.5), flat face oblique to flat face +x: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `deck.step` | 154.9 x 80.0 x 2.5 | 1.6 | 1.80 | (0.0, -39.1, 23.1) hole dia 3.4 (axis z) to flat face -y | 56 | land 0.31 under a countersink at (-0.1, -39.8, 25.5), flat face -y to countersink / inner cone 43 deg (axis z): real, harmless: hole rim, thickens 1:1 | pass (edge note) |
| `duster_L.step` | 39.7 x 35.8 x 35.0 | 1.2 | 1.89 | (-34.8, 33.8, -52.1) hole dia 6.2 (axis z) to flat face oblique | 0 |  | pass |
| `finger_L.step` | 14.0 x 29.7 x 50.7 | 1.6 | 0.96 | (-5.1, -5.4, -66.0) flat face oblique to flat face +z, converging 16 deg; 2 separate thin places | 104 | feather edge, faces 27 deg apart at (-3.0, 0.7, -65.5), flat face oblique to flat face +z: real knife edge | **UNDER RULE** real |
| `finger_R.step` | 14.0 x 29.7 x 50.7 | 1.6 | 0.96 | (-5.1, -10.0, -66.0) flat face oblique to flat face +z, converging 16 deg; 3 separate thin places | 104 | feather edge, faces 27 deg apart at (-3.0, -3.3, -65.5), flat face +z to flat face oblique: real knife edge | **UNDER RULE** real |
| `gripper_chassis_body.step` | 64.9 x 44.5 x 61.3 | 1.2 | 1.80 | (85.7, 1.4, 26.6) flat face -z to flat face +z | 0 |  | pass |
| `gripper_chassis_finger.step` | 57.0 x 14.0 x 8.0 | 1.2 | 2.00 | (107.7, 17.6, -28.6) flat face -y to flat face +y | 0 |  | pass |
| `holster_L.step` | 18.2 x 33.2 x 11.7 | 1.6 | 1.50 | (24.0, 34.0, 2.9) hole dia 3.4 (axis z) to flat face -y | 66 | sharp 60 deg corner at (23.9, 66.5, 5.0), round outside dia 102.0 (axis z) to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `holster_R.step` | 18.2 x 33.2 x 11.7 | 1.6 | 1.50 | (24.0, -34.0, 2.7) flat face +y to hole dia 3.4 (axis z) | 66 | sharp 60 deg corner at (23.9, -66.5, 2.2), round outside dia 102.0 (axis z) to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |
| `link_L.step` | 38.5 x 37.0 x 23.6 | 1.6 | 1.60 | (21.0, -17.7, -9.7) round outside dia 7.6 (axis y) to hole dia 4.4 (axis y) | 0 |  | pass |
| `link_R.step` | 38.5 x 37.0 x 23.6 | 1.6 | 1.60 | (21.0, 17.7, -9.7) round outside dia 7.6 (axis y) to hole dia 4.4 (axis y) | 0 |  | pass |
| `mop_chassis.step` | 44.8 x 80.0 x 58.3 | 1.2 | 1.80 | (86.6, -2.4, 26.6) flat face -z to flat face +z | 0 |  | pass |
| `mop_leg_R.step` | 50.7 x 52.2 x 25.9 | 1.2 | 1.89 | (-34.8, -33.8, -51.7) flat face oblique to hole dia 6.2 (axis z) | 0 |  | pass |
| `scoop.step` | 51.8 x 72.0 x 63.9 | 1.2 | 1.59 | (136.8, 14.1, -35.6) flat face -z to flat face +z | 0 |  | pass |
| `shin_L.step` | 20.5 x 37.0 x 73.5 | 1.6 | 2.10 | (0.0, -15.5, 8.2) round outside dia 18.6 (axis y) to hole dia 2.4 (axis y) | 77 | sharp 58 deg corner at (11.0, 7.0, -50.3), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `shin_R.step` | 20.5 x 37.0 x 73.5 | 1.6 | 2.10 | (0.0, 15.3, 8.2) round outside dia 18.6 (axis y) to hole dia 2.4 (axis y) | 79 | sharp 58 deg corner at (11.0, 7.0, -40.0), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | pass (edge note) |
| `tpu_boot.step` | 17.0 x 17.0 x 16.0 | 2.0 | 2.42 | (6.8, -1.0, -64.0) hole dia 11.4 (axis z) to sphere r 8.5, converging 17 deg | 0 |  | pass |
| `tpu_fpad.step` | 2.0 x 25.0 x 25.4 | 2.0 | 2.00 | (-4.0, -9.8, -50.3) flat face +x to flat face -x | 0 |  | pass |
| `tpu_shoe_L.step` | 12.5 x 26.0 x 33.9 | 2.0 | 1.49 | (8.7, -2.1, -64.1) flat face +x to flat face -x; 24+ separate thin places | 2352 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tpu_shoe_R.step` | 12.5 x 26.0 x 33.9 | 2.0 | 1.49 | (8.7, -7.9, -64.1) flat face +x to flat face -x; 24+ separate thin places | 2357 |  | **UNDER RULE** the whole part is a thin sheet or pad (intent?) |
| `tub.step` | 167.2 x 80.0 x 38.5 | 1.6 | 1.10 | (23.2, -33.0, -3.8) flat face +y to flat face -y; 4 separate thin places | 101 | sharp 58 deg corner at (89.1, 7.0, 12.5), flat face +x to flat face oblique: FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide | **UNDER RULE** real |

