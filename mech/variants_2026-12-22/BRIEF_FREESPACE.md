# Free top space for every chassis, 2026-12-23

The owner wants every chassis on the comparison page to SHOW the area on top of the chassis that is free to put
things on: the space the legs' joints never reach through their full range of motion. One shared tool measures and
draws it the same way for every design:

    /home/pstecklein/repos/nanobot/mech/variants_2026-12-22/freespace.py

Read its docstring first: it defines the method, the two levels (clear of the hip stacks / never reached by any leg
part) and the adapter interface. A finished, working example adapter (copy its pattern):

    /home/pstecklein/repos/nanobot/mech/variants_2026-12-22/sprawl_stacked_knee/freespace_sprawl_stacked_knee.py

and its output `sprawl_stacked_knee_freespace.png` / `.json` in the same folder. Look at that picture.

## Your job, for each design you are given

1. Read the design's script (docstring, its leg-placement function, its GROUPS / parts, its clear joint ranges as
   its own `check` printed them; the numbers are also in the script's docstring or sheet header). Do NOT edit the
   design's script or any other existing file.
2. Write ONE new file in that design's folder: `freespace_<slug>.py`, an adapter that imports the design script as a
   module, builds the solids (without rendering), and calls `freespace.run(...)` with:
   - `body`: the chassis solids (everything fixed to the body, boards included), as meshes in the chassis frame;
   - `drawn`: all four legs in the design's drawn stance, as meshes;
   - `legs`: one entry per leg (four; mirror with a diagonal matrix as the example does when the design is
     symmetric; use the real front and rear legs where they differ). Group transforms must be in the SAME frame as
     `body`. `dep` per group = how many joint angles, in order, the group's placement depends on. The first joint
     is whatever joint is closest to the body in that design (for `sprawl_lift_first` it is the lift joint);
   - `ranges`: the design's own clear joint ranges, in its own angle convention, steps of about 3 deg for joint 1
     and 4-7 deg for joints 2 and 3 (keep a run under about 6 minutes). For a fourth joint (wrist) or a linkage that
     depends on two joints, fold it into the group transforms (dep 3) and say how in a note;
   - `top_z`, `top`: the chassis's TOP surface (the highest flat surface someone would put things on: lid, top plate
     or top board) as its own meshes (preferred) or an outline polygon, and its height in the same frame. If boards
     stand above the lid (e.g. a second board on pillars on top), the top surface is that top board: say so;
   - `ref_z`, `ref_label`: the height things on top may rise to without exceeding the hips: the highest point of the
     hip stacks (dep 0 and 1 groups) in the drawn stance. Name it plainly;
   - `title`: "<the design's name on the page>: free top space"; `notes`: where the ranges came from, and any
     simplification you made.
3. Run it: `SHELL_TMP=/tmp/claude-1000/s/404742289613/scratchpad/v_<slug> uv run -q --with cadquery --with mitsuba
   --with numpy --with scipy --with pillow --with matplotlib python freespace_<slug>.py` from the design's folder.
4. LOOK at the picture. Check: the chassis outline and the four drawn legs look like the design's own sheet seen
   from above, nose at the top; the top surface is the right part; the red area sits where the hip stacks swing.
   If something is wrong, fix the adapter, not the shared tool. If the shared tool itself is wrong, do not edit it:
   say exactly what is wrong in your report.

## Report (under 200 words per design)

Per design: the `free top` line as printed, which part is the top surface and why, what was simplified, and
whether the picture looked right. List the files written. Do not edit anything except your new adapter files, do
not use git, do not ask questions.
