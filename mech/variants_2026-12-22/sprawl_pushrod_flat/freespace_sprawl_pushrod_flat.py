"""Free top space of sprawl_pushrod_flat through the full joint ranges (shared method: ../freespace.py).
Pattern of ../sprawl_stacked_knee/freespace_sprawl_stacked_knee.py.

Joints in the design's own convention: hip = swing, degrees forward of straight out (front leg, drawn 45); knee = th, thigh
above level; ankle = ph, shin from vertical (+ = foot outward). Both servos of the stack ride on the hip bracket (dep 1).
Crank and rod depend on knee AND ankle through the four-bar: the design's own `mats(th, ph)` solves the linkage, so they are
dep 3 groups. A (th, ph) the rod cannot reach at all is not a pose: its dep-3 parts are left out (moved far below the
surface). Poses the linkage reaches but outside the design's lever-arm limit are kept (conservative)."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_pushrod_flat as d
import freespace as fs
cc = d.cc

def rng(lo, hi, approx):             # equal steps of about `approx` that land on both ends
    return (lo, hi, (hi - lo) / max(1, round((hi - lo) / approx)))

s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], bracket=d.bracket(), knee=d.servo_lying(d.KZ), ankle=d.servo_lying(d.CZ),
         disc_knee=d.discs(d.KZ), disc_ankle=d.discs(d.CZ), tub=cc.tub(), rail_nose=cc.rail_nose(), deck=cc.deck(), board=cc.board(),
         board2=d.board2(), pillars=d.pillars())
s.update({n: f() for n, f in d.BASE.items()})                 # thigh, crank, rod, shin, rail, boot in the frames they are drawn in
m = {n: fs.mesh_of(v) for n, v in s.items()}
body = [(n, *m[n]) for n in d.BODY]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.robot_items(0.0) if n not in d.BODY]

GROUPS = dict(fixed=d.LEG_FIXED, stack=d.LEG_STILL, thigh=("thigh",), crank=("crank",), rod=("rod",), shin=("shin", "rail", "boot"))
DEP = dict(fixed=0, stack=1, thigh=2, crank=3, rod=3, shin=3)
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}
AWAY = np.eye(4); AWAY[2, 3] = -1.0e4                         # an unreachable linkage pose: nothing of it lands on the top
unreached = set()

def leg_entry(name):
    i = [f[0] for f in d.leg_frames(0.0)].index(name)
    def mats(h, k, a):
        _, M, MR = d.leg_frames(0.0, swing=h)[i]
        out = dict(fixed=M, stack=MR, thigh=MR @ d.Tr(d.XK, 0, d.KZ) @ d.Ry(-k))
        if d.solve(k, a) is None:
            unreached.add((round(k, 1), round(a, 1)))
            out.update(crank=AWAY, rod=AWAY, shin=AWAY)
        else:
            Mp = d.mats(k, a)
            out.update(crank=MR @ Mp["crank"], rod=MR @ Mp["rod"], shin=MR @ Mp["shin"])
        return out
    return dict(name=name, parts=parts, dep=DEP, mats=mats)

legs = [leg_entry(n) for n in ("front left", "front right", "rear left", "rear right")]
top_z = float(m["board2"][0][:, 2].max())
print(f"second board top {top_z:.1f}, main board top {float(m['board'][0][:, 2].max()):.1f}, deck top {float(m['deck'][0][:, 2].max()):.1f} (leg frame z)")
_, M0, MR0 = d.leg_frames(0.0)[0]
ref_z = max(max(float(fs.mv(M0, m[n][0])[:, 2].max()) for n in d.LEG_FIXED), max(float(fs.mv(MR0, m[n][0])[:, 2].max()) for n in d.LEG_STILL))
ranges = [rng(-70.0, 90.0, 3.0), rng(-45.0, 75.0, 5.0), rng(-20.0, 80.0, 5.0)]
res = fs.run(slug="sprawl_pushrod_flat", title="Pushrod ankle, slimmed: free top space",
             body=body, drawn=drawn, legs=legs, ranges=ranges, joint_names=("hip", "knee", "ankle"),
             top_z=top_z, top=[m["board2"]], top_label="second board (on pillars above the lid and main board)",
             ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance",
             out=os.path.join(HERE, "sprawl_pushrod_flat_freespace.png"),
             notes=["Ranges: the design's check (hip -70..+90 = 45 fwd / 115 back of 45; knee -45..+75; ankle -20..+80, its range at the drawn thigh). Crank, rod: dep 3 (four-bar).",
                    "Top: the second board on pillars, 22.7 mm ABOVE the hip stacks, so nothing passes over it. On the lid instead: 66.6 of 68.3 cm2, 116 x 47 mm, 2.5 mm high."])
print(f"knee/ankle pairs the linkage cannot reach (skipped): {len(unreached)}")
