"""The hybrid as posed assemblies for phasealignrobotics.com: geometry.js for the 3D viewer. Every pose is clash-checked here.
Run: python site_model.py <out dir>"""
import sys, json, base64
from sreach import *; from sreach import _O
from reach import mesh, W0, ids
import wires as WR
Z = lambda n: tm(cq.importers.importStep(str(_O / (n + ".step"))), .12)
_c = {m[0]: (m[1], m[2]) for m in DATA["meshes"]}
G = lambda n, d=None: _c.get(n, d or ("#242729", "#242729"))
E_ = np.eye(4); BOX = WR.cbox
BODY = [("pan", Z("pan"), G("pan")), ("lid", Z("lid"), G("monolid")), ("drawer", Z("drawer"), G("drawer")), ("tray", Z("tray"), G("traywide"))]
for j in range(14):
    n = NAMES[ids[j]]
    if n in ("cam_tool", "lens", "rim"): BODY.append((n, mesh(j, W0[j]), G(n)))
BODY += [("board", BOX((-33.5, 0, 6.8), (56, 72, 1.6)), ("#1d6b3a",)*2), ("pi", BOX((-20.1, 0, 19.35), (30, 65, 1.5)), ("#2f8f57",)*2), ("ribbon", WR.ribbon(), ("#e9e4d2",)*2)]      # real rev F board, Pi plugged onto it
BODY += [("chip", trimesh.util.concatenate([BOX((x, y, 7.6+h/2), (a, b, h)) for n, (x, y, a, b, h, sd) in WR.PARTS_B.items() if sd == "T" and h >= 1 and n[0] in "ULC"]), ("#17191b",)*2)]
BODY += [("conn", trimesh.util.concatenate([BOX((x, y, 7.6+h/2), (a, b, h)) for n, (x, y, a, b, h, sd) in WR.PARTS_B.items() if sd == "T" and n[0] == "J"]), ("#e8e6df",)*2)]
BRICK = trimesh.creation.box((15.8, 31.8, 9.6))
RG = Rig(1, tm(cq.importers.importStep(str(_O / "tray.step")))); SH = float(RG.shut)
def tilt(pitch, roll): return trimesh.transformations.rotation_matrix(-pitch*D, (0, 1, 0)) @ trimesh.transformations.rotation_matrix(roll*D, (1, 0, 0))    # + pitch = nose up, + roll = left side up
def floor_of(P): return T(0, 0, P["belly"]) @ tilt(P.get("pitch", 0), P.get("roll", 0))
FOOT = {0: [K.PARTS["cshin"][1], K.PARTS["shoe"][1]], 2: [K.PARTS["shin"][1], K.PARTS["boot"][1]]}
def stand(P, leg, hip, op=24.0, lift=0.0, bend=90.0):
    """Knee angle that puts the foot's lowest point `lift` above the floor, shin square to the deck (bend = 90)."""
    F = floor_of(P); ms = [m.vertices * ([1, 1, -1] if leg < 2 else [1, 1, 1]) * ([1, -1, 1] if leg in (1, 2) else [1, 1, 1]) for m in FOOT[0 if leg < 2 else 2]]
    def z(t): M = F @ frames(leg, hip, t, t+bend)[2]; return min((v @ M[2, :3] + M[2, 3]).min() for v in ms) - lift
    lo, hi = -40.0, 75.0; assert z(lo) < 0.05 < z(hi), (P["label"], leg, z(lo), z(hi))
    for _ in range(40): mid = (lo+hi)/2; lo, hi = (mid, hi) if z(mid) < 0 else (lo, mid)
    return (float(hip), hi, hi+bend, op)
def pose(label, view, belly, desc, hips=(45, 45, 45, 45), fixed={}, lifts={}, **kw):
    P = dict(label=label, view=view, belly=belly, desc=desc, **kw)
    P["legs"] = [fixed.get(l) or stand(P, l, hips[l], lift=lifts.get(l, 0)) for l in range(4)]; return P
POSES = [pose("Standing", "Angle", 41.4, "The front claws double as front feet."),
         pose("Crouched", "Side", 22, "The body stays level as the knees fold upward."),
         pose("Tall", "Angle", 45, "The highest stance the knees allow."),
         pose("Nose down", "Side", 34, "The front lowers and the camera looks farther down.", pitch=-5),
         pose("Nose up", "Side", 34, "The front rises and the camera looks farther ahead.", pitch=5),
         pose("Left tilt", "Front", 34, "The left side lowers and the right side rises.", roll=-5),
         pose("Right tilt", "Front", 34, "The right side lowers and the left side rises.", roll=5),
         pose("Wide stance", "Top", 35, "The legs swing out to the sides. The body stays level.", (70,)*4),
         pose("Long stance", "Top", 35, "The legs swing toward the front and rear, narrowing the footprint.", (20,)*4),
         pose("Load the tray", "Angle", 35, "One claw swings a toy brick up and over, then opens to let it drop into the tray. Balance on three feet is still to be tested.", fixed={0: (32., 104., -64., 60.)}, brick="tray"),
         pose("Reach forward", "Top", 35, "One claw stretches out ahead of the body, above the floor. Balance on three feet is still to be tested.", (5, 50, 60, 35), fixed={0: (5., -14., 22., 60.)}),
         pose("Diagonal step", "Angle", 38, "Two opposite feet lift together, as in a trot. Balance while moving is still to be tested.", (24, 60, 25, 60), lifts={0: 13, 3: 13})]
def assembly(P):
    """-> [(mesh id, name, base mesh, colours, 4x4 in floor coordinates)]"""
    out = []; F = floor_of(P)
    for n, m, c in BODY: out.append((n, n, m, c, F @ (T(P.get("drawer", 0), 0, .8 if P.get("drawer") else 0) if n == "drawer" else E_)))
    for leg, q in enumerate(P["legs"]):
        mir = leg in (1, 2); fr = frames(leg, *q[:3]); H = T((1,1,-1,-1)[leg]*HX, (1,-1,1,-1)[leg]*HY, HB) @ RZ((0,0,180,180)[leg])
        for n, (f, m) in K.PARTS.items():
            if (leg < 2 and n in ("shin", "boot")) or (leg > 1 and n in CLAW): continue
            key = n + ("_m" if mir else ""); g = np.diag([1, -1 if mir else 1, -1 if n in CLAW else 1, 1.])
            M = H if f == "fixed" else fr[f]
            if n in ("finger", "fpad"): M = M @ openby(q[3], -1)          # symmetric in y, so the same turn serves both hands
            base = m.copy(); base.apply_transform(g)
            out.append((key, n, base, G({"shin": "cshin", "boot": "shoe", "fpad": "shoe"}.get(n, n), G("link")), F @ M))
    if P.get("brick") == "held": b = RG.L["brick"][1]; o = b.bounds.mean(0); out.append(("brick", "brick", BRICK, ("#c22318",)*2, F @ frames(0, *P["legs"][0][:3])[2] @ T(*o)))
    if P.get("brick") == "tray": out.append(("brick", "brick", BRICK, ("#c22318",)*2, F @ T(18, 22, 48.7) @ RZ(35)))
    return out
def world(m, M): w = m.copy(); w.apply_transform(M); return w
LEGN = ["coxa", "knee", "horn_knee", "link", "foot", "horn_foot", "cshin", "cap", "shoe", "micro", "finger", "fpad", "shin", "boot"]
def clashes(A):
    body = R.cm({n: world(m, M) for k, n, m, c, M in A if n in ("pan", "lid", "drawer", "tray", "cam_tool")}); legs = []
    for k, n, m, c, M in A:
        if n == "hip": legs.append({})                                  # K.PARTS starts with the hip servo
        elif n in LEGN: legs[-1][n] = world(m, M)
    cms = [R.cm(l) for l in legs]; bad = set()
    for i, cm in enumerate(cms):
        bad |= {(i,)+tuple(sorted(x)) for x in body.in_collision_other(cm, return_names=True)[1]}
        for j in range(i): bad |= {(i, j)+tuple(sorted(x)) for x in cm.in_collision_other(cms[j], return_names=True)[1]}
        own = {"coxa": 0, "knee": 0, "horn_knee": 0, "link": 1, "foot": 1, "horn_foot": 1}
        bad |= {(i,)+tuple(sorted(x)) for x in cm.in_collision_internal(return_names=True)[1] if own.get(x[0], 2) != own.get(x[1], 2)}
    return {b for b in bad if not any(n.startswith("horn") for n in b if isinstance(n, str))}
def simplify_ok(m): return len(m.vertices) < 65000
if __name__ == "__main__":
    out = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else None
    MS, IDX, PO, RIG_, TEST = [], {}, [], [], []
    for pi, P in enumerate(POSES):
        A = assembly(P); bad = clashes(A); W = np.vstack([world(m, M).bounds for k, n, m, c, M in A if n != "brick"]); dims = (W.max(0)-W.min(0)).round().tolist()
        print(P["label"], "clash", bad, "size", dims, "lowest", W[:, 2].min().round(2), flush=True)
        leg, rig = -1, []
        for k, n, m, c, M in A:
            if n == "hip": leg += 1
            f = -1 if n in {b[0] for b in BODY} | {"brick"} else 4 if n in ("hip", "horn_hip") else 3 if n in ("finger", "fpad") else K.PARTS[n][0]
            if k not in IDX:
                m2 = m.copy(); m2.merge_vertices(); assert simplify_ok(m2)
                IDX[k] = len(MS); MS.append([n, c[0], c[1], base64.b64encode(np.round(m2.vertices*100).astype("<i2").tobytes()).decode(), base64.b64encode(m2.faces.astype("<u2").tobytes()).decode()])
            rig.append([IDX[k], leg if f >= 0 else -1, f])                # group: -1 body, 4 hip servo, 0 bracket, 1 thigh, 2 shin, 3 finger
        if pi == 0: RIG_ = rig
        PO.append(dict(label=P["label"], desc=P["desc"], view=P["view"], pitch=P.get("pitch", 0), roll=P.get("roll", 0), joints=[[round(float(v), 3) for v in q] for q in P["legs"]], brick=int("brick" in P)))
        TEST.append(dict(dims=dims, h=P["belly"], parts=[[IDX[k], np.round(M.T.ravel(), 5).tolist()] for k, n, m, c, M in A]))
    k = dict(HX=HX, HY=HY, HB=HB, XK=K.XK, KZ=K.KZ0, FEM=K.FEM, PIV=[PIV[0]-8, PIV[1]])
    LIM = json.loads((out / "limits.json").read_text())
    (out / "geometry.js").write_text("const robot=" + json.dumps(dict(meshes=MS, rig=RIG_, brick=[IDX["brick"], np.round((T(18, 22, 48.7) @ RZ(35)).T.ravel(), 5).tolist()], k=k, limits=LIM, poses=PO), separators=(",", ":")))
    (out / "test.json").write_text(json.dumps(TEST)); print("bytes", (out / "geometry.js").stat().st_size, "meshes", len(MS))
