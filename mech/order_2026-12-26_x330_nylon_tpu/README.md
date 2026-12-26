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
