"""Free top space of stack_leg_toolfoot through the full joint ranges (shared method: ../freespace.py).
The lid rack and the two tools parked in it count as chassis body; the top surface is still the lid, and the share of
it that the rack covers is measured on the same raster and reported in a note and in the JSON (rack_*)."""
import os, sys, json, hashlib
import numpy as np
from PIL import ImageDraw
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import stack_leg_toolfoot as d
import freespace as fs
sk, cc = d.sk, d.cc

# ---- the rack's place comes from the design's own reach search (its cached `check`); the values below are what it found
POSE = dict(theta=36.0, alpha=112.0, psi=-113.0)
HIP, KNEE, ANKLE = (-6.0, 159.0), (-36.0, 112.0), (-119.0, 119.0)
cache = os.path.join(d.TMP, "slt_analysis.json")
key = hashlib.md5(open(d.__file__).read().split("# ---------------------------------------------------------------- main")[0].encode()).hexdigest()
if os.path.exists(cache) and json.load(open(cache)).get("key") == key:
    R = json.load(open(cache))
    POSE = {k: R["reach"][k] for k in ("theta", "alpha", "psi")}
    HIP, KNEE, ANKLE = tuple(R["hip"][:2]), tuple(R["knee"][:2]), tuple(R["ankle"][:2])
    print("ranges and rack pose from the design's current check cache")
else:
    print("WARNING: no current check cache of the design; using the values recorded in this adapter")
Mp = d.leg_mats(POSE["theta"], POSE["alpha"], POSE["psi"])["shin"]

s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(d.XK, d.KZ), link=sk.link(),
         foot=sk.servo_foot(), horn_foot=sk.discs_y(d.FEM, 0), shin=d.shin(), rail_shin=d.rail_shin(), pogo=d.pogo(), lead=d.lead(),
         t_walk=d.t_walk(), boot=d.boot(), ring=d.ring(), t_hook=d.t_hook(), t_pad=d.t_pad(), pad=d.pad(),
         tub=sk.tub(), rail_nose=sk.rail_nose(), deck=sk.deck(), board=sk.board(d.BZ), board2=sk.board(d.B2Z), pillars=sk.pillars(), rack=d.rack(Mp))
m = {n: fs.mesh_of(v) for n, v in s.items()}
RACKSET = [("rack", np.eye(4)), ("t_hook", Mp), ("ring", Mp), ("t_pad", d.ROT @ Mp), ("pad", d.ROT @ Mp), ("ring", d.ROT @ Mp)]
rackm = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in RACKSET]
body = [(n, *m[n]) for n in d.BODY] + [(f"rack {n}", V, F) for (n, _), (V, F) in zip(RACKSET, rackm)]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.robot_items(dz=0.0, body=())]   # walking tool on all four legs
parts = {g: [m[n] for n in names] for g, names in d.GROUPS.items()}
legs = []
for name, sx, sy in d.LEGS:
    S = np.diag([sx, sy, 1.0, 1.0])
    legs.append(dict(name=name, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3),
                     mats=(lambda S: lambda h, k, a: {g: S @ M for g, M in d.leg_mats(h, k, a).items()})(S)))
top_z = float(m["deck"][0][:, 2].max())
mats0 = d.leg_mats(d.SPLAY, d.A0, d.PSI0)
ref_z = max(float(fs.mv(mats0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in d.GROUPS[g])
rack_top = max(float(V[:, 2].max()) for V, _ in rackm)

_draw = fs.draw
def draw(R, body_, drawn_, S, free_s, free_a, res, title, out, notes):
    """Measure the rack's footprint on the lid on the tool's own raster, then draw as usual."""
    im = R.img()
    dr = ImageDraw.Draw(im)
    for V, F in rackm:
        P = (V[:, :2] - [R.x0, R.y0]) / fs.RES
        for t in F:
            dr.polygon([tuple(P[i]) for i in t], fill=1)
    K = R.arr(im) & S
    cm2 = lambda a: round(float(a.sum()) * fs.RES * fs.RES / 100, 1)
    left = free_s & ~K
    area, r0, c0, nr, nc = fs.largest_rect(left)
    res.update(rack_cm2=cm2(K), rack_pct_of_lid=round(100 * K.sum() / S.sum()), rack_on_clear_cm2=cm2(free_s & K),
               clear_of_stacks_and_rack_cm2=cm2(left), rect_clear_of_stacks_and_rack_mm=[round(nc * fs.RES, 1), round(nr * fs.RES, 1)],
               rack_top_above_lid_mm=round(rack_top - top_z, 1))
    line = (f"Rack: {res['rack_cm2']} cm² ({res['rack_pct_of_lid']} %) of the lid, {res['rack_on_clear_cm2']} cm² of it stack-clear; stack-clear and rack-free "
            f"{res['clear_of_stacks_and_rack_cm2']} cm², largest {res['rect_clear_of_stacks_and_rack_mm'][0]:.0f} x {res['rect_clear_of_stacks_and_rack_mm'][1]:.0f} mm; "
            f"parked tools {res['rack_top_above_lid_mm']:.0f} mm up ({rack_top - ref_z:+.0f} vs knee servos).")
    print("rack: " + line)
    _draw(R, body_, drawn_, S, free_s, free_a, res, title, out, list(notes) + [line])
fs.draw = draw

fs.run(slug="stack_leg_toolfoot", title="Quick-change tool foot: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[(HIP[0], HIP[1], 3.0), (KNEE[0], KNEE[1], 4.0), (ANKLE[0], ANKLE[1], 7.0)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["deck"]], top_label="lid",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "stack_leg_toolfoot_freespace.png"),
       notes=["Design's check ranges with the rack fitted; walking tool on all shins. Body includes the lid rack and the hook and pad parked in it."])
