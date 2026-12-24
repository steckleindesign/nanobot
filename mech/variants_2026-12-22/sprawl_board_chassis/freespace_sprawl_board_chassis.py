"""Free top space of sprawl_board_chassis through the full joint ranges (shared method: ../freespace.py).
Pattern of ../sprawl_stacked_knee/freespace_sprawl_stacked_knee.py.

Joints in the design's own convention: hip = degrees forward of straight out (front leg, drawn 45); knee = link above level
(drawn 15); ankle = shin leaning outward from vertical (drawn 0, an absolute angle in the leg frame, as the design's SM()).
Frame: the design's leg frame (z = 0 = underside of the hip servos), chassis X forward, Y left, i.e. robot_items with dz = 0.
Top surface: the second board, on 22 mm pillars above the main board (the main board is the chassis top plate, but the
second board is the highest flat surface)."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_board_chassis as d
import freespace as fs

def rng(lo, hi, approx):             # equal steps of about `approx` that land on both ends
    return (lo, hi, (hi - lo) / max(1, round((hi - lo) / approx)))

P = d.parts()
m = {n: fs.mesh_of(v) for n, v in P.items()}
body = [(n, *m[n]) for n in d.BODY]
drawn = [(fs.mv(M if np.ndim(M) == 2 else d.Tr(*M), m[n][0]), m[n][1]) for n, M in d.robot_items(dz=0.0, body=())]
GROUPS = dict(fixed=("hip",), leg=d.G_LEG, thigh=d.G_THIGH, shin=d.G_SHIN)
DEP = dict(fixed=0, leg=1, thigh=2, shin=3)
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}

def leg_entry(name, sx, sy):
    def mats(h, k, a):
        MR = d.leg_M(sx, sy, h, 0.0)
        return dict(fixed=d.leg_M(sx, sy, 0.0, 0.0), leg=MR, thigh=MR @ d.KM(k), shin=MR @ d.SM(k, a))
    return dict(name=name, parts=parts, dep=DEP, mats=mats)

legs = [leg_entry("front left", 1, 1), leg_entry("front right", 1, -1), leg_entry("rear left", -1, 1), leg_entry("rear right", -1, -1)]
top_z = float(m["board2"][0][:, 2].max())
print(f"second board top {top_z:.1f}, main board top {float(m['board'][0][:, 2].max()):.1f} (leg frame z)")
M0 = legs[0]["mats"](d.SPLAY, d.A, 0.0)
ref_z = max(float(fs.mv(M0[g], V)[:, 2].max()) for g in ("fixed", "leg") for V, _ in parts[g])
fs.run(slug="sprawl_board_chassis", title="The circuit board is the chassis: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[rng(-61.0, 96.0, 3.0), rng(-59.0, 59.0, 5.0), rng(-29.0, 150.0, 7.0)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["board2"]], top_label="second board (on pillars above the main board)",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "sprawl_board_chassis_freespace.png"),
       notes=["Ranges: the design's check (hip -61..+96 = 51 fwd / 106 back of 45; knee -59..+59; ankle -29..+150 from vertical, found at knee 15).",
              "Top: the second board on 22 mm pillars, 19.5 mm ABOVE the hip stacks, so nothing passes over it. On the main board instead: 71.1 of 71.8 cm2, 116 x 55 mm, 4.1 mm high."])
