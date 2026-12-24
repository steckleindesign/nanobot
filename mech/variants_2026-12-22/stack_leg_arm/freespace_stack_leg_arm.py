"""Free top space of stack_leg_arm through the full joint ranges (shared method: ../freespace.py).
Front legs (arm legs, four joints) and rear legs (stock) are separate entries. The wrist roll is folded into the
shin group: the turning parts together (post, both rails, horn, rubber tip) are replaced by the hull of their copies turned about
the shin axis through the wrist's 300 deg travel (15 deg steps), so the group depends on hip, knee and ankle only (dep 3).
The lid tray counts as chassis body; the top surface is still the lid, and the tray's footprint is reported in a note."""
import os, sys, json, hashlib
import numpy as np
from PIL import ImageDraw
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import stack_leg_arm as d
import freespace as fs
sk, cc = d.sk, d.cc

# ---- clear ranges as the design's own check found them (front = arm leg, rear = stock leg recomputed there)
FRONT = dict(hip=(-6.0, 168.0), knee=(-32.0, 112.0), ankle=(-120.0, 120.0))
REAR = dict(hip=(-6.0, 160.0), knee=(-36.0, 112.0), ankle=(-119.0, 119.0))
cache = os.path.join(d.TMP, "sla_analysis.json")
src = open(d.__file__).read().split("if __name__")[0] + open(sk.__file__).read()
if os.path.exists(cache) and json.load(open(cache)).get("key") == hashlib.md5(src.encode()).hexdigest():
    R = json.load(open(cache))
    FRONT = dict(hip=tuple(R["hip"][:2]), knee=tuple(R["knee"][:2]), ankle=tuple(R["ankle"][:2]))
    REAR = dict(hip=tuple(R["hip_s"][:2]), knee=tuple(R["knee_s"][:2]), ankle=tuple(R["ankle_s"][:2]))
    print("ranges from the design's current check cache")
else:
    print("WARNING: no current check cache of the design; using the ranges recorded in this adapter")
WRIST = (-195.0, 105.0, 15.0)        # 300 deg of servo travel centred on rho -45 (design's choice); the bare post is clear all round

s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(d.XK, d.KZ), link=sk.link(),
         foot=sk.servo_foot(), horn_foot=sk.discs_y(d.FEM, 0), shin=sk.shin(), rail_shin=sk.rail_shin(), boot=sk.from_cc_shin(cc.boot()),
         shin_a=d.shin_a(), wservo=d.wservo(), keepers=d.keepers(), post=d.post(), rail_a=d.rail(1.0), rail_b=d.rail(-1.0), whorn=d.whorn(),
         boot_a=d.to_post(cc.boot()), tray=d.tray(),
         tub=sk.tub(), rail_nose=sk.rail_nose(), deck=sk.deck(), board=sk.board(sk.BZ), board2=sk.board(sk.B2Z), pillars=sk.pillars())
m = {n: fs.mesh_of(v) for n, v in s.items()}
BODY = tuple(d.BODY) + ("tray",)
body = [(n, *m[n]) for n in BODY]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.robot_items(dz=0.0) if n not in BODY]

def swept(V):                       # copies turned about the shin axis (post frame z) through the wrist travel
    return np.vstack([fs.mv(d.Rz(r), fs.hull_of(V)[0]) for r in np.arange(WRIST[0], WRIST[1] + 1e-9, WRIST[2])])
NOF = np.zeros((0, 3), int)
front_parts = {g: [m[n] for n in d.GROUPS_A[g]] for g in ("fixed", "coxa", "thigh", "shin")}
front_parts["shin"].append((swept(np.vstack([m[n][0] for n in d.GROUPS_A["post"]])), NOF))   # the whole turning lower shin as one swept hull
rear_parts = {g: [m[n] for n in names] for g, names in sk.GROUPS.items()}
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)
clamp = lambda v, r: min(max(v, r[0]), r[1])

def mats(S, fn, rg):                # union grid below; each leg's angles clamped to its own range (a clamped pose is a pose inside it)
    def f(h, k, a):
        M = fn(clamp(h, rg["hip"]), clamp(k, rg["knee"]), clamp(a, rg["ankle"]))
        return {g: S @ M[g] for g in DEP}
    return f
legs = []
for name, sx, sy in sk.LEGS:
    S = np.diag([sx, sy, 1.0, 1.0])
    front = sx > 0
    legs.append(dict(name=name, parts=front_parts if front else rear_parts, dep=DEP,
                     mats=mats(S, (lambda h, k, a: d.arm_mats(h, k, a, 0.0)) if front else sk.leg_mats, FRONT if front else REAR)))
U = {j: (min(FRONT[j][0], REAR[j][0]), max(FRONT[j][1], REAR[j][1])) for j in FRONT}
import math
ASTEP = (U["ankle"][1] - U["ankle"][0]) / math.ceil((U["ankle"][1] - U["ankle"][0]) / 7.0 - 1e-9)
top_z = float(m["deck"][0][:, 2].max())
ref_z = max(float(fs.mv(M[g], m[n][0])[:, 2].max()) for M in (d.arm_mats(d.SPLAY, d.AF, d.PSIF), sk.leg_mats(d.SPLAY, d.A0, d.PSI0))
            for g in ("fixed", "coxa") for n in sk.GROUPS[g])

_draw = fs.draw
def draw(R, body_, drawn_, S, free_s, free_a, res, title, out, notes):
    """Measure the tray's footprint on the lid on the tool's own raster, then draw as usual."""
    im = R.img()
    dr = ImageDraw.Draw(im)
    V, F = m["tray"]
    P = (V[:, :2] - [R.x0, R.y0]) / fs.RES
    for t in F:
        dr.polygon([tuple(P[i]) for i in t], fill=1)
    from scipy.ndimage import binary_fill_holes
    K = binary_fill_holes(R.arr(im)) & S
    cm2 = lambda a: round(float(a.sum()) * fs.RES * fs.RES / 100, 1)
    res.update(tray_cm2=cm2(K), tray_pct_of_lid=round(100 * K.sum() / S.sum()), tray_clear_of_stacks_cm2=cm2(free_s & K),
               tray_clear_of_stacks_pct=round(100 * (free_s & K).sum() / max(K.sum(), 1)))
    line = (f"Lid tray (body) {2 * d.TRAY_HL:.0f} x {2 * d.TRAY_HW:.0f} mm: {res['tray_cm2']} cm² ({res['tray_pct_of_lid']} %) of the lid, "
            f"{res['tray_clear_of_stacks_pct']} % of it clear of the hip stacks.")
    print("tray: " + line)
    _draw(R, body_, drawn_, S, free_s, free_a, res, title, out, list(notes) + [line])
fs.draw = draw

fs.run(slug="stack_leg_arm", title="Arm leg: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[(U["hip"][0], U["hip"][1], 3.0), (U["knee"][0], U["knee"][1], 4.0), (U["ankle"][0], U["ankle"][1], ASTEP)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["deck"]], top_label="lid",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "stack_leg_arm_freespace.png"),
       notes=["Ranges from the design's check; front (arm) and rear (stock) legs each clamped to their own. Wrist: the turning lower shin swept about its axis over 300 deg."])
