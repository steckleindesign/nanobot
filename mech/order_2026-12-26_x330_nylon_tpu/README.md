# X330 prints for the JLCPCB order (2026-12-26): rev F robot + simple X330 walker

Copies of the top-level STEP files of `print_sets/hybrid_xl330/` (rev F) and `print_sets/simple_x330/`, renamed so the two pans and
lids cannot be mixed up. `both_` files are used by both robots; their quantity is the sum. 22 files, 40 pieces.

| File | Qty | Material |
|---|---|---|
| revF_pan.step | 1 | PA12 nylon |
| revF_lid.step | 1 | PA12 nylon |
| revF_tray.step | 1 | PA12 nylon |
| revF_drawer.step | 1 | PA12 nylon |
| revF_coxa_L.step | 2 | PA12 nylon |
| revF_coxa_R.step | 2 | PA12 nylon |
| revF_cshin_L.step | 1 | PA12 nylon |
| revF_cshin_R.step | 1 | PA12 nylon |
| revF_cap_L.step | 1 | PA12 nylon |
| revF_cap_R.step | 1 | PA12 nylon |
| revF_finger_L.step | 1 | PA12 nylon |
| revF_finger_R.step | 1 | PA12 nylon |
| simple_pan.step | 1 | PA12 nylon |
| simple_lid.step | 1 | PA12 nylon |
| both_link_L.step | 4 | PA12 nylon (2 rev F + 2 simple) |
| both_link_R.step | 4 | PA12 nylon (2 rev F + 2 simple) |
| both_shin_L.step | 3 | PA12 nylon (1 rev F + 2 simple) |
| both_shin_R.step | 3 | PA12 nylon (1 rev F + 2 simple) |
| revF_tpu_shoe_L.step | 1 | TPU 95A |
| revF_tpu_shoe_R.step | 1 | TPU 95A |
| revF_tpu_fpad.step | 2 | TPU 95A |
| both_tpu_boot.step | 6 | TPU 95A (2 rev F + 4 simple) |

## TPU: JLCPCB's smallest TPU part is 10 x 10 x 30 mm (found 2026-12-26)

`revF_tpu_fpad.step` and `both_tpu_boot.step` are refused as single parts. Upload instead, in TPU, quantity 1:

| File | Qty | What is in it |
|---|---|---|
| tpu_joined_6_boots_2_fpads.step | 1 | 6 foot tips (rim down) + 2 finger pads (flat) on one 3 x 2 mm bar, 43.6 x 122 x 16 mm; cut the parts off the bar |

The two shoes (`revF_tpu_shoe_L/R`) are big enough and stay separate. Made by `print_sets/_src/tpu_tree.py` (run it in this folder).

## 2026-12-27: JLCPCB review results (note added after ordering; no part file changed)

- **`tpu_joined_6_boots_2_fpads.step` REFUSED.** Their TPU 95A is FDM, and their review says connected parts are not printed in FDM, SLM, WJP or BJ. With the 10 x 10 x 30 mm minimum this means JLCPCB cannot make the boots (17 dia x 16, bore 11.4 x 10 deep, dome sole) or the finger pads (plain 2 x 25 x 25.4 plate) in TPU at all. The two shoes are unaffected. Get the 6 boots and 2 pads elsewhere: pads cut from 2 mm rubber sheet; boots printed on another machine from `both_tpu_boot.step`, or rubber end caps.
- **"< 0.8 mm wall thickness" warnings** on `revF_lid`, `revF_pan`, `simple_pan` (and `femtobot_tray_revC`, `hip_bracket_revC_A` / `_B_mirror` in the other order folders). Measured on these files: no wall under 0.8 mm in any of them. Lid: only the 72 deg front edges of the LED pads. Pan: only the 58 deg dovetail edges of the tail rail. Simple pan: thinnest wall 1.60, nothing found. Femtobot tray: 1.65, nothing found. Hip bracket rev C: thinnest wall 1.30 mm (2.3 mm hole to the face), under our own 1.6 rule but above theirs. Advice given to Paul: accept the risk.
- **Paul's decision, 2026-12-27:** TPU left out of this order; he will source it elsewhere. Still to get: 6 boots (`both_tpu_boot.step`), 2 finger pads (2 mm rubber sheet will do), and, if the shoes were dropped too, the 2 claw-leg shoes (`revF_tpu_shoe_L/R.step`, shaped parts that need printing).
- **2026-12-28, JLCPCB email on `revF_tray`, `revF_lid`, `revF_pan`, `revF_drawer`:** "high risk of deformation and warping" from the geometry and "stripe lines" because the parts are large; they ask whether to proceed with the files as they are. Measured on the order files: the drawer has 0.30 mm free travel each side in its bay (102 mm wide), 0.30 down, 1.00 up; the lid has 0.55 mm side play on the pan and is pulled down by its screws; the tray only rests on the lid. So the fit at risk is the drawer (it may bind and need its sides sanded, or a narrower reprint) and the drawer's thin lip (1.6 mm tapering to 0.8, may curl). Advice given to Paul: accept and proceed; ask them to orient the large flat faces to limit warping.
