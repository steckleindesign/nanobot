Shell order. ORDERED by Paul 2026-12-14 from Makelab; ready for pickup 2026-12-18. Units: mm.

Part                    File                    Qty   Size (mm)        Note
Rev D cover             shell_revD.stl          1     119 x 70 x 32    1.2 mm wall, about 20 g in nylon PA12 (24 g PLA)
Rev D spacer ring       shell_revD_ring.stl     2     7 dia x 5        stand in for the scoop's feet at the back
Rev E Cab shell         shell_cab_revE.stl      1     126 x 86 x 61    1.2 mm wall, about 33 g in nylon PA12 (41 g PLA)
Rev E shell post        shell_post_revE.stl     3     13 x 7.5 x 18.2  stand on the deck's lidar holes

STEP files of the same parts are alongside. Thin walls (1.2 mm): ask for a process that holds them
(MJF or SLS nylon; FDM only with at least three perimeters).
Rev D cover: 30 mm of room above the board (Paul). Rev E shell: drawn from nominal dimensions, stack never assembled.
Screws and nuts are from stock: M2 x 12 and M2 nuts (4 for rev D, 6 for rev E).

Checked 2026-12-14 against the drawings (not against the real robot):
- rev D cover vs cam_bracket_for_revD.step and scoop_for_revD_tray.step: no overlap in place, none coming straight down;
  posts sit on the four feet at (4, 4) mm in from each corner, as in the fabricated board file (holes 92 x 52 mm).
- rev E shell vs cam_bracket_revB.step, boards, Pi and its three posts: no overlap in place. It does NOT go on straight
  down (the face leans over the camera plate): bring it down 4.5 mm forward of its place, then push it back.
