"""Free top space of sprawl_double_thigh through the full joint ranges (shared method: ../freespace.py).
Both boards stand on top of the plate chassis, so the top surface is the second (top) board."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_double_thigh as d
import freespace as fs
cc = d.cc

def rng(lo, hi, n):                  # n equal steps from lo to hi, both ends on the grid
    return (lo, hi, (hi - lo) / n * (1 - 1e-9))

hip_discs = d.zc(0, 0, d.HR, d.HC + d.HG, d.HC + d.ARM0).union(d.zc(0, 0, d.HR, -d.ARM0, -d.HG))
s = dict(hip=cc.servo_hip(), horn_hip=hip_discs, coxa=d.coxa(), horn_knee=d.discs_y(d.COXA, d.KZ), sleeve=d.sleeve(), knee=d.servo_flat(d.COXA, d.KZ, 1.0),
         foot=d.servo_flat(d.XA0, d.KZ, -1.0), shin=d.shin(), rail_shin=d.rail_shin(), boot=d.boot(), horn_foot=d.discs_y(d.XA0, d.KZ),
         plate_bot=d.plate(-d.PT, False), plate_top=d.plate(d.HC, True), spacers=d.tubes(0, d.HC, d.BOLTS + [d.TAIL]), posts=d.tubes(d.HC + d.PT, d.BZ, d.BOLTS),
         nose=d.nose(), rail_nose=d.rail_nose(), board=d.board(d.BZ), board2=d.board(d.B2Z), pillars=d.pillars(), bolts=d.bolts(), battery=d.battery())
m = {n: fs.mesh_of(v) for n, v in s.items()}
body = [(n, *m[n]) for n in d.CHASSIS + ("battery",)]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.leg_items(dz=0.0)]          # chassis frame: z = 0 = underside of the hip servos
GROUPS = dict(fixed=d.HIPFIX, coxa=d.G_COXA, thigh=d.G_THIGH, shin=d.G_SHIN)
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}

def leg_mats(M, h, k, a):            # h = hip swing (+ = front legs to the nose), k = thigh above level, a = ankle angle phi (shin to thigh)
    K, S = d.pose(k, a + k)          # the design's pose() takes beta = shin from vertical = phi + alpha
    MS = M @ d.Rz(-h)
    return dict(fixed=M, coxa=MS, thigh=MS @ K, shin=MS @ S)

legs = []
for name, M in d.leg_mats(0.0):      # the design's own placement: diagonal mirror of the front left leg
    legs.append(dict(name=name, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3),
                     mats=(lambda M: lambda h, k, a: leg_mats(M, h, k, a))(M)))
top_z = float(m["board2"][0][:, 2].max())
mats0 = leg_mats(d.leg_mats(0.0)[0][1], 0.0, d.A, d.B - d.A)
ref_z = max(float(fs.mv(mats0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in GROUPS[g])
fs.run(slug="sprawl_double_thigh", title="Two servos in one thigh: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[rng(-94.0, 61.0, 52), rng(-96.0, 88.0, 40), rng(-91.0, 104.0, 30)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["board2"]], top_label="second board (top board)",
       ref_z=ref_z, ref_label="top of the hip brackets (hip stacks), drawn stance",
       out=os.path.join(HERE, "sprawl_double_thigh_freespace.png"),
       notes=["Ranges: the design's own check (hip swing from the drawn 45, + forward; knee = thigh above level; ankle = shin to thigh, 0 = square).",
              "Top surface: the second board. Both boards stand on posts above the hip brackets' sweep, so the top board is the top of the robot.",
              f"Height is negative: the top board already stands {top_z - ref_z:.0f} mm above the hip stacks."])
