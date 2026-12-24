"""Free top space of sprawl_lift_first through the full joint ranges (shared method: ../freespace.py).
Joint 1 is the LIFT servo (in the body), joint 2 the fore-aft SWING, joint 3 the SHIN."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_lift_first as d
import freespace as fs
cc = d.cc

def rng(lo, hi, n):                  # n equal steps from lo to hi, both ends on the grid
    return (lo, hi, (hi - lo) / n * (1 - 1e-9))

dl, ds, dk = d.discs()
s = dict(s_lift=d.servo_lift(), s_swing=d.servo_swing(), s_shin=d.servo_shin(), d_lift=dl, d_swing=ds, d_shin=dk, lift=d.lift_bracket(),
         thigh=d.thigh(), shin=d.shin(), rail_shin=d.rail_shin(), boot=d.to_shin(cc.boot()), tub=d.tub(), rail_nose=d.rail_nose(), deck=d.deck(),
         board=d.board(d.BZ), board2=d.board(d.B2Z), pillars=d.pillars())
m = {n: fs.mesh_of(v) for n, v in s.items()}
body = [(n, *m[n]) for n in d.BODY]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.leg_items(dz=0.0)]          # chassis frame: z = 0 at the lift axes
GROUPS = dict(fixed=d.LEG_FIXED, lift=d.G_LIFT, thigh=d.G_THIGH, shin=d.G_SHIN)
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}

def leg_mats(B, phi, psi, k):        # the design's own leg placement (leg_base) and joint chain (pose)
    A1, A2, A3 = d.pose(phi, psi, k)
    return dict(fixed=B, lift=B @ A1, thigh=B @ A2, shin=B @ A3)

legs = []
for name, sx, sy in d.LEGS:
    B = d.leg_base(sx, sy, dz=0.0)
    legs.append(dict(name=name, parts=parts, dep=dict(fixed=0, lift=1, thigh=2, shin=3),
                     mats=(lambda B: lambda p, w, k: leg_mats(B, p, w, k))(B)))
top_z = float(m["board2"][0][:, 2].max())
mats0 = leg_mats(d.leg_base(1.0, 1.0, dz=0.0), 0.0, d.SPLAY, 0.0)
ref_z = max(float(fs.mv(mats0[g], m[n][0])[:, 2].max()) for g in ("fixed", "lift") for n in GROUPS[g])
fs.run(slug="sprawl_lift_first", title="Lift first, then swing: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[rng(-90.0, 44.0, 45), rng(-22.0, 111.0, 19), rng(-25.0, 120.0, 29)],
       joint_names=("lift", "swing", "shin"), top_z=top_z, top=[m["board2"]], top_label="second board (top board)",
       ref_z=ref_z, ref_label="top of the lift brackets (hip stacks), drawn stance",
       out=os.path.join(HERE, "sprawl_lift_first_freespace.png"),
       notes=["Ranges: the design's own sweeps (lift + = raised, down capped at -90; swing 0 = straight out, drawn 45; shin 0 = down, capped at +120 by servo travel).",
              "Hip stacks = lift bracket + swing servo. Top surface: the second board on pillars above the deck, the highest part of the body.",
              f"Height is negative: the top board already stands {top_z - ref_z:.0f} mm above the hip stacks."])
