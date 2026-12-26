# Hybrid, XL330, stacked-knee legs: changed parts (2026-12-24)

Low drawer body + plain open top tray + stacked-knee legs (knee servo on top of the hip servo), claws in front, ONE camera.
CAD only, nothing printed. Pictures: assembly.png. The earlier version with tray "ears" is in `old_tray_ears/` (owner disliked the look).

- Here: tray, cap_paddle_left_leg / right_leg (1 each), drawer (longer bevelled lip, 0.8 mm at its edge on purpose).
- From `boards_on_edge_xl330`: coxa, link, shin, boot, cshin, finger, shoe, fpad. SWAP THE CLAWS: R claw parts on the left leg, L on the right.
- NOT DONE: body. The hip servos sit 4.4 mm higher than in the website body (bracket must clear the floor), so pan and lid need new
  hip mounts; lid, camera bracket and tray supports have no CAD here, only meshes.
- Scripts in `_src/hybrid_xl330`: stack.py, sreach.py, stack_clash.py, stack_sweep.py, stack_path_balance.py, build_stack.py, render_stack.py.
