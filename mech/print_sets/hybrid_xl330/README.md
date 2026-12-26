# Hybrid, XL330: full print set, first version (2026-12-24)

CAD only, nothing printed. One Pi Zero 2 W, one AI Camera, one main board, plain open tray, claws in front, no paddles.
Open front: slide-out drawer, a full wall behind it, main board and Pi in the closed bay at the rear. Hip leads run in closed side channels.
20 STEP files, 26 pieces. Picture: assembly.png (bottom right = lid, tray and cover off).

| File | Qty | Material | Note |
|---|---|---|---|
| pan, lid, tray, drawer | 1 each | PA12 | body: `_src/hybrid_xl330/body.py`; drawer = low_drawer's with a 33 mm longer lip (ends 98 mm from the centre: a front leg sweeps things onto it), 0.8 mm at its edge on purpose; the shorter one is in old_short_lip |
| coxa_L / R, link_L / R | 2 each | PA12 | L: front left + rear right; R: front right + rear left |
| shin_L / R | 1 each | PA12 | L rear right, R rear left |
| cshin, cap, finger _L / _R | 1 each | PA12 | **SWAPPED: R set on the LEFT leg, L set on the RIGHT** |
| tpu_shoe_L / R | 1 each | TPU 95A | swapped too |
| tpu_fpad, tpu_boot | 2 each | TPU 95A | |

Leg parts are unchanged copies from `boards_on_edge_xl330`. All walls pass 1.6 mm (pan: thin only on run-out edges).
Main board: rev F, 72 x 56 mm (`hardware/rev_f`), on four 4 mm posts at the rear, M2.5 screws from below, nuts on top. The Pi plugs onto it face down; two 11 mm M2.5 standoffs hold its free edge.
Rear opening (46 x 8 mm, low in the back wall): XT30, USB-C power, legs switch (2.4 mm inside the wall: use a fingernail or pen), USB-C for the main board. The tail rail now starts above it (z 15.4-32, screw at 23.7).
Camera ribbon: back on the lid under the tray, one flat fold, down through the slot on the robot's LEFT to the Pi; path about 140 mm.
Not done: battery mount (no free bay for one now), front tool rail
(the chassis gripper, scoop, dock and mop of boards_on_edge have no place on this body yet), screw list.
Earlier versions: `old_tray_ears/`, `old_paddles/`, `old_closed_front/`.

Joint ranges (solids only, no cables or torque; `stack_range.py`): hip front -53..+91, rear -69..+91 standing (0 = along the body, 45 = drawn, 90 = sideways);
knee -40..+116 (thigh above level, standing at -32: only 8 deg spare downward, so belly max about 46 mm); ankle front +-100 (+84 at the standing thigh), rear +-116;
finger 150. Straight step per foot: about 59 mm at belly 41, 81 mm at belly 25. Walk lower than 41 (about 35: 17 deg spare).

Wiring (drawn 2026-12-24, `_src/hybrid_xl330/wires.py`): wiring_robot / wiring_leg / wiring_board / wiring_hip_from_below / wiring_diagram.png.
CHAINED 2026-12-25 (no Y-cable): one port per leg, J11-J14 -> hip inner header (about 105 mm) ; hip outer header -> knee header 1 (91-138 mm over the joint ranges: use 150 or more) ; knee header 2 -> ankle header 1 (40-69: about 80). Three plain 3-pin leads per leg.
The pan has a cross groove under each hip servo (x 62-67.5, 5 mm above the belly) so that the outer header is open from below; its lead crosses under the servo behind the bracket's hub, shares the inner lead's slot back to the side channel and goes up beside the tray as the knee lead did. Old pan: `old_two_leads_per_leg/`.
Plugs go in from the servo's back (idler) face and sit about flush (Paul, 2026-12-25); the brackets' idler-side plates stand 5 mm off that face. Tested with 4.3 mm of room for the wires to turn under every header, over each joint's whole range: clear (`scratch joints test`; plates pass over the hip outer header at hip 61-91, the knee upper header at thigh 45-116, the ankle upper header at -100..-92). Both hip leads drawn 3 mm thick stay 1.0 mm or more from the hip bracket over hip -53..91.
Claw lead 225-293 (about 300, likely an extension).
Routes clear of printed parts in the standing pose only; the slack (nearly 50 mm at the hip) was NOT checked for snagging. Lid has four new cable holes beside the tray.
Wiring pictures redrawn 2026-12-24 from the real board (`hardware/rev_f/heights.json`): Pi plugged onto the board, no Pi cable, leg plugs enter from the board's sides, rear-leg cables run forward beside the board to the wall window.

Front lights (2026-12-25, Paul: the camera must see in the dark): the lid has two pads on its front edge, either side of the camera (|y| 15.5..39, 23.5 x 11 mm faces tilted 18 deg down as the camera is; picture `led_pads.png`). Each takes a piece of stick-on 5 V white LED strip up to 10 mm wide and 23 mm long, WITH its own resistors (the board's J24 / J25 give +5 V through a PTC and switch the return, 0.5 A each, JST PH 2-pin). Leads: back on the lid under the tray, down the existing cable hole beside the tray, along the side channel to the board. Checked: no front-leg pose on a 4 / 6 / 8 deg grid touches a pad, leads clear, lid vs tray no overlap, wall probe 1.6 pass, `check.py` unchanged. Old lid: `old_no_led_pads/`. Not chosen: the LED strip itself; light level not estimated.
