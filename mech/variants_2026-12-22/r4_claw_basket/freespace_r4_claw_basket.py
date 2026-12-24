"""Free top space of r4_claw_basket (shared method: ../freespace.py). Adapter copied from freespace_stack_leg_claw.py: same legs,
same clear ranges (basket OFF, from the claw's own check cache), finger folded into the shin group as a swept hull.
The top surface is the stock lid; the basket, handle and sweep blade count as body, and the basket's rectangle goes in a note."""
import os, sys, json, hashlib
import numpy as np
from PIL import ImageDraw
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_claw_basket as b
d = b.d
import freespace as fs
sk, cc = d.sk, d.cc

# ---- clear ranges as the design's own check found them (front = claw leg; rear = stock leg, the stock numbers the design uses)
FRONT = dict(hip=(-6.0, 158.0), knee=(-36.0, 112.0), ankle=(-111.0, 85.0))
REAR = dict(hip=(d.SPLAY - d.STOCK["hip"][0], d.SPLAY + d.STOCK["hip"][1]), knee=(-36.0, 112.0), ankle=(-119.0, 119.0))
FING = 125.0                         # the finger's clear opening against its own shin and thigh (52 with the leg standing as drawn)
cache = os.path.join(d.TMP, f"{d.PRE}_analysis.json")
key = hashlib.md5(open(d.__file__).read().split('if __name__ == "__main__":')[0].encode()).hexdigest()
if os.path.exists(cache) and json.load(open(cache)).get("key") == key:
    R = json.load(open(cache))
    FRONT = dict(hip=tuple(R["hip"][:2]), knee=tuple(R["knee"][:2]), ankle=tuple(R["ankle"][:2]))
    FING = float(R["finger_own"][0])
    print("ranges from the design's current check cache")
else:
    print("WARNING: no current check cache of the design; using the ranges recorded in this adapter")

s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(d.XK, d.KZ), link=sk.link(),
         foot=sk.servo_foot(), horn_foot=sk.discs_y(d.FEM, 0), shin=sk.shin(), rail_shin=sk.rail_shin(), boot=sk.from_cc_shin(cc.boot()),
         cshin=d.cshin(), cap=d.cap(), shoe=d.shoe(), micro=d.micro(), finger=d.finger(), fpad=d.fpad(), basket=b.basket(), handle=b.handle(), blade=b.blade(),
         tub=sk.tub(), rail_nose=sk.rail_nose(), deck=sk.deck(), board=sk.board(d.BZ), board2=sk.board(d.B2Z), pillars=sk.pillars())
m = {n: fs.mesh_of(v) for n, v in s.items()}
BODY = tuple(d.BODY) + ("basket", "handle", "blade")
body = [(n, *m[n]) for n in BODY]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.robot_items(dz=0.0, hook=False, tools=False) if n not in BODY]   # claws shut, no pod, no hook

def swept(V):                       # copies turned about the finger pivot through its clear opening
    return np.vstack([fs.mv(d.Rd(p), fs.hull_of(V)[0]) for p in np.append(np.arange(0.0, FING, 5.0), FING)])
NOF = np.zeros((0, 3), int)
front_parts = {g: [m[n] for n in d.GROUPS_C[g]] for g in ("fixed", "coxa", "thigh")}
front_parts["shin"] = [m[n] for n in d.CLAW_FIXED] + [(swept(np.vstack([m[n][0] for n in d.CLAW_MOVING])), NOF)]   # finger + pad as one swept hull
rear_parts = {g: [m[n] for n in names] for g, names in d.GROUPS_S.items()}
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)
clamp = lambda v, r: min(max(v, r[0]), r[1])

def mats(S, rg):                    # union grid below; each leg's angles clamped to its own range (a clamped pose is a pose inside it)
    def f(h, k, a):
        M = sk.leg_mats(clamp(h, rg["hip"]), clamp(k, rg["knee"]), clamp(a, rg["ankle"]))
        return {g: S @ M[g] for g in DEP}
    return f
legs = []
for name, sx, sy in sk.LEGS:
    front = sx > 0
    legs.append(dict(name=name, parts=front_parts if front else rear_parts, dep=DEP, mats=mats(np.diag([sx, sy, 1.0, 1.0]), FRONT if front else REAR)))
U = {j: (min(FRONT[j][0], REAR[j][0]), max(FRONT[j][1], REAR[j][1])) for j in FRONT}
import math
ASTEP = (U["ankle"][1] - U["ankle"][0]) / math.ceil((U["ankle"][1] - U["ankle"][0]) / 7.0 - 1e-9)
top_z = float(m["deck"][0][:, 2].max())
M0 = sk.leg_mats(d.SPLAY, d.A0, d.PSI0)                         # front and rear stand alike in the drawn pose
ref_z = max(float(fs.mv(M0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in d.GROUPS_S[g])

_draw = fs.draw
def draw(R, body_, drawn_, S, free_s, free_a, res, title, out, notes):
    """Measure the basket's footprint on the lid on the tool's own raster, then draw as usual."""
    im = R.img()
    dr = ImageDraw.Draw(im)
    V, F = m["basket"]
    P = (V[:, :2] - [R.x0, R.y0]) / fs.RES
    for t in F:
        dr.polygon([tuple(P[i]) for i in t], fill=1)
    from scipy.ndimage import binary_fill_holes
    K = binary_fill_holes(R.arr(im)) & S
    cm2 = lambda a: round(float(a.sum()) * fs.RES * fs.RES / 100, 1)
    res.update(basket_cm2=cm2(K), basket_pct_of_lid=round(100 * K.sum() / S.sum()), basket_clear_of_stacks_cm2=cm2(free_s & K),
               basket_clear_of_stacks_pct=round(100 * (free_s & K).sum() / max(K.sum(), 1)))
    line = (f"Basket (body) {2 * b.HX:.0f} x {2 * b.HW:.0f} mm outside, scalloped round the hip stacks, {b.RIM - d.DZ1:.0f} high: covers {res['basket_cm2']} cm² ({res['basket_pct_of_lid']} %) of the lid, "
            f"{res['basket_clear_of_stacks_pct']} % of that clear of the hip stacks. Free rectangle with it lifted off: {res['rect_clear_of_stacks_mm'][0]:.0f} x {res['rect_clear_of_stacks_mm'][1]:.0f} mm.")
    print("basket: " + line)
    _draw(R, body_, drawn_, S, free_s, free_a, res, title, out, list(notes) + [line])
fs.draw = draw

fs.run(slug="r4_claw_basket", title="Claw legs and lift-off basket: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[(U["hip"][0], U["hip"][1], 3.0), (U["knee"][0], U["knee"][1], 4.0), (U["ankle"][0], U["ankle"][1], ASTEP)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["deck"]], top_label="lid",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "r4_claw_basket_freespace.png"),
       notes=[f"Ranges from the design's check; front (claw) and rear (stock) legs each clamped to their own. Finger: swept about its pivot, shut to {FING:.0f} deg open."])
