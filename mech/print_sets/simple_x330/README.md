# Simple X330 walker (2026-12-25, hips moved to the end walls 2026-12-26)

A plain walking Nanobot on the rev F main board: no tray, drawer or claws. Each leg uses one of each ROBOTIS frame Paul owns.
Picture: `assembly.png`. Scripts: `_src/simple_x330/` (`simple_x330.py` body, `rig.py` joint ranges, `picture.py`).

Leg, from the body outward:
- FPX330-S101 screwed to the FRONT or REAR wall (8 holes offered, M2 x 6 from inside the pan into the nuts that came with the S101, in the
  plate's pockets); the hip servo lies in it across the body, shaft end at the corner and flush with the body's side, shaft vertical,
  IDLER UP so its two sockets face up. (2026-12-26: moved here from the side walls, where the robot was 154 mm wide across the servos;
  the old pan and lid are in `old_hips_on_side_walls/`.)
- FPX330-H101 on the hip servo's horn and idler: the hip hinge. Hip axis to knee axis 44.5 mm.
- FPX330-S102 on the hinge's base, turned a quarter; the knee servo's TAIL end screws into it, shaft level.
- rev F thigh (link) on the knee servo, ankle servo in the thigh, rev F plain shin and TPU tip. Thigh 46 mm, shin 70 mm.
- Hands: front right and rear left take link_L + shin_L; front left and rear right take link_R + shin_R.

Numbers (collision test with ROBOTIS' own frame models, the camera and the rear plugs with 40 mm of cable, `rig.py`):
- Hip: 0 = straight out of the wall (ahead for the front legs, back for the rear ones), + = outwards to the side. Clear -18..+60 with all
  S101 screws fitted; -18..+108 if the two screws at the servo's shaft end of each S101 are left out (the hinge arms sweep over their
  heads). At -20 the hinge meets its own servo; at 110 it meets the body's side.
- The two front legs (or the two rear ones) turned inwards together: clear to the -18 limit. Front and rear leg of one side turned
  towards each other by the same angle: clear up to 105 each; one at 108 with the other standing at 45 is clear.
- Thigh -90..+66 with the shin plumb; ankle unrestricted in the tested -120..+150.
- Standing at hip 45 (legs on the diagonals), thigh +20, shin plumb: underside 37 mm above the floor, feet 221 mm apart front to rear and
  224 mm apart side to side; the whole robot 259 x 265 x 83 mm.
- Hip axes at x +17.9 and -79.0, y +-50 (body frame of rev F), 17.5 mm above the underside.

Body: pan 74.9 x 119.0 x 32, lid 2 mm; 119 mm is also the width across the hip servos. Board on four posts, M2.5 from below; it sits
3.4 mm to the robot's right of the middle so that the rear opening (XT30, both USB-C, legs switch; 48.8 x 9.2 mm) is centred between
the rear hip servos, whose tails end 1.1 mm outside it. Plugs through the opening: XT30 0.9 mm clear, USB-C 1.3 mm (0.55 for a 14 x 8 plug).
Camera Module 3 on four 4 mm standoffs on the front wall between the front hip servos (12 mm to each), connector edge UP (picture upside
down: flip it in software), M2 x 10 from the front, nuts inside; its ribbon goes over the front wall through a 18 x 1.6 mm notch under
the lid to the Pi. Lid: 4 x M3 x 10 pan head into nuts that slide into the bosses from inside.
Leads: one chain per leg as in rev F. Board plug (J11-J14) -> up through the lid slot beside the hip servo -> hip servo -> knee -> ankle.
Build order: screw the four S101 plates to the end walls before the board goes in (their screw heads are behind the board's ends).

NOT checked / assumed:
- Confirmed by Paul with parts in hand (2026-12-26): M2 nuts in the S101, S102 on a servo's tail end, lead room under the hinge arm.
- The lead routes in `assembly.png` are drawn by hand, not tested. Whether the front legs show in the camera's picture when turned inwards.
- Cable lengths, the ribbon's fold, weight, torque margins, any gait. No firmware exists for this leg geometry.
- Nothing here has been printed.
