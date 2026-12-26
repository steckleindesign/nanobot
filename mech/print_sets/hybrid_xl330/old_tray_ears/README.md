# Hybrid, XL330: changed parts (2026-12-24)

Low drawer body + open top tray + claw legs, ONE camera, from the owner's website studies. CAD only, nothing printed.
Only the parts that CHANGE are here; the rest comes from `low_drawer_xl330` (pan, lid, coxa, thigh, rear shin) and
`boards_on_edge_xl330` (cshin, finger, shoe, pad). The camera bracket, tray supports and the lid as rendered on the website have
no CAD source on this machine: only meshes.

| File | Qty | Change |
|---|---|---|
| tray.step | 1 | front corners extended over the front hips so a claw can reach in; PA12 |
| cap_paddle_left_leg / right_leg.step | 1 each | claw side cover with a sweeping paddle, 12 mm out from the old cover |
| drawer.step | 1 | floor reaches 13 mm further forward, bevelled to 0.8 mm; no flap |

SWAP THE CLAWS: fit cshin_R, finger_R, shoe_R on the LEFT leg and the L parts on the RIGHT. The moving finger is then on the outside
when standing and underneath when folded over the tray, so opening it lets the object fall.

Checked with the solids / meshes (`_src/hybrid_xl330/check.py`, `reach.py`): see TEAM.md "HYBRID". Rebuild: `build.py`, `render.py`.
