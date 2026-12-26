"""Simple X330 walker: bought parts placed, joint ranges by collision test. Run: python rig.py
Each leg is built in its own MOUNT frame: hip axis at x = y = 0, +x along the hip servo towards its shaft end, +y out of the wall it is screwed to,
z as the body's. place(leg) puts that frame on the body: the hip servos lie across the body on the front and rear walls, shaft ends outside.
Hip angle: 0 = straight out of the wall (ahead for the front legs, back for the rear ones), + = outwards, to the robot's side."""
import sys, os, pathlib, numpy as np, trimesh, cadquery as cq
H = pathlib.Path(__file__).resolve().parent; sys.path[:0] = [str(H.parent / "hybrid_xl330")]
import stack as K, simple_x330 as S
from kin import T, RZ, PITCH
def tm(s, t=.1): v, f = s.val().tessellate(t); return trimesh.Trimesh([p.toTuple() for p in v], f)
def step(n): return tm(cq.importers.importStep(str(H / "robotis" / n)))
def M3(rows, t=(0, 0, 0)): m = np.eye(4); m[:3, :3] = rows; m[:3, 3] = t; assert abs(np.linalg.det(m[:3, :3]) - 1) < 1e-9; return m
def cyl(r, h, c, ax): m = trimesh.creation.cylinder(r, h, sections=20); m.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], ax)); m.apply_translation(c); return m
def bx(lo, hi): m = trimesh.creation.box(np.subtract(hi, lo)); m.apply_translation(np.add(lo, hi) / 2); return m
def moved(m, M): m = m.copy(); m.apply_transform(M); return m
OUT = S.OUT; ZS, L1 = S.ZS, S.L1
LEGN = ("front left", "front right", "rear left", "rear right")
def place(leg):
    """mount frame -> body frame. Legs 0 and 3 are mirror images (they take the _R thigh and shin), 1 and 2 are not (_L)."""
    sx, sy = (1, 1, -1, -1)[leg], (1, -1, 1, -1)[leg]; m = np.eye(4); m[:2, :2] = [[0, sx], [sy, 0]]; m[:2, 3] = S.XA[0 if sx > 0 else 1], sy * S.YA; return m
H101, S101, S102 = step("fpx330-h101.stp"), step("fpx330-s101.stp"), step("fpx330-s102.stp")
M_H = M3([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], (14, 0, 0))                       # hinge -> leg frame: axis at the origin, pointing +x, base's outer face at x = 17
M_S2 = M3([[0, -1, 0], [0, 0, 1], [-1, 0, 0]], (20, 0, 0))                     # S102 on the hinge base, turned a quarter so the knee shaft is level
M_S1 = M3([[1, 0, 0], [0, -1, 0], [0, 0, -1]], (-7.5, -10.0, ZS))              # S101 between the wall (y = -13) and the servo
MK = T(L1 - K.XK, 0, -K.KZ0)                                                   # rev F knee servo, horn and thigh meshes -> this leg frame (knee axis at x = L1, z = 0)
def frames(h, thigh, ankle):
    A = T(0, 0, ZS) @ RZ(90 - h); B = A @ T(L1, 0, 0) @ PITCH(thigh); return A, B, B @ T(K.FEM, 0, 0) @ PITCH(-ankle)
MOUNT = dict(hip_servo=bx((-24.5, -10, ZS - 11.5), (9.5, 10, ZS + 11.5)), s101=moved(S101, M_S1))
for i, (dx, sz) in enumerate([(a, b) for a in (15, -15) for b in (1, -1)]):   # S101 lug screws (M2 pan heads on the horn and idler faces); 0, 1 = the pair at the servo's shaft end
    MOUNT["s101_screw_%s%d" % ("head" if dx > 0 else "tail", i)] = cyl(1.9, 1.55, (-7.5 + dx, -8, ZS + sz * 15.13), [0, 0, 1])
CAMX = S.XF + S.CAM_STAND
BODY = dict(pan=tm(cq.importers.importStep(str(OUT / "pan.step")), .2), lid=tm(cq.importers.importStep(str(OUT / "lid.step")), .2),
            cam=bx((CAMX, -12.5, S.CAM_Z - 14.4), (CAMX + 1, 12.5, S.CAM_Z + 9.46)), lens=cyl(4.2, 9, (CAMX + 5.5, 0, S.CAM_Z), [1, 0, 0]),
            xt30_plug=bx((S.XR - 40, 14.95 + S.SHIFT, 7.7), (S.XR + 2.9, 25.15 + S.SHIFT, 12.9)),            # power plug and 40 mm of cable straight back
            usb_power_plug=bx((S.XR - 40, 7.45 + S.SHIFT - 6.2, 6.0), (S.XR + 2.7, 7.45 + S.SHIFT + 6.2, 12.5)),
            usb_mcu_plug=bx((S.XR - 40, -12.25 + S.SHIFT - 6.2, 6.0), (S.XR + 2.7, -12.25 + S.SHIFT + 6.2, 12.5)))
LEGA = dict(h101=moved(H101, M_H), s102=moved(S102, M_S2), knee=moved(K.PARTS["knee"][1], MK), horn_knee=moved(K.PARTS["horn_knee"][1], MK))
for i, (sy, z) in enumerate([(a, b) for a in (1, -1) for b in (8, -8)]): LEGA["s102_screw%d" % i] = cyl(1.9, 1.55, (22, sy * 15.13, z), [0, 1, 0])
G1 = {n: K.PARTS[n][1] for n in ("link", "foot", "horn_foot")}; G2 = {n: K.PARTS[n][1] for n in ("shin", "boot")}
def cm(d, M=None):
    c = trimesh.collision.CollisionManager()
    for n, m in d.items(): c.add_object(n, m if M is None else moved(m, M))
    return c
def base(n): return n.split("_screw")[0] + "_screw" if "_screw" in n else n
OKPAIR = {("knee", "link"), ("horn_knee", "link"), ("knee", "s102"), ("h101", "s102"), ("s102", "s102_screw"), ("knee", "s102_screw"), ("h101", "s102_screw")}
class Leg:
    """One leg's collision set against the body, its own mount and the plugs."""
    def __init__(s, leg):
        s.P = place(leg); st = dict(BODY); st.update({n: moved(m, s.P) for n, m in MOUNT.items()}); s.CS = cm(st); s.m = [cm(LEGA), cm(G1), cm(G2)]
    def pose(s, h, thigh, ankle):
        for mgr, d, F in zip(s.m, (LEGA, G1, G2), frames(h, thigh, ankle)):
            for n in d: mgr.set_transform(n, s.P @ F)
    def hits(s, h, thigh, ankle, skip=()):
        s.pose(h, thigh, ankle); a, b, c = s.m; out = set()
        for x, y in ((a, s.CS), (b, s.CS), (c, s.CS), (b, a), (c, a)):
            _, nm = x.in_collision_other(y, return_names=True)
            for p in nm:
                q = tuple(sorted(base(u) for u in p))
                if q in OKPAIR or any(k in n for k in skip for n in p): continue
                out.add(tuple(sorted(p)))
        return out
    def against(s, o):
        return any(x.in_collision_other(y) for x in s.m for y in o.m)
def span(vals):
    vals = sorted(vals); st = min(np.diff(vals)) if len(vals) > 1 else 1; return "none" if not vals else "%d..%d" % (vals[0], vals[-1]) if len(vals) == (vals[-1] - vals[0]) // st + 1 else str(vals)
STAND = (45, 20, 110)                                                      # hip 45 (legs on the diagonals), thigh up 20, shin plumb
if __name__ == "__main__":
    assert OKPAIR == {tuple(sorted(p)) for p in OKPAIR}
    print("knee servo in the leg frame", LEGA["knee"].bounds.round(1).tolist(), "| hinge", LEGA["h101"].bounds.round(1).tolist(), "| s102", LEGA["s102"].bounds.round(1).tolist())
    ST = STAND[1:]; SK = ("s101_screw_head",)
    for leg in (1, 2):                                                    # the two that are not mirror images; front one meets the camera, rear one the plugs
        L = Leg(leg)
        for label, skip in (("all S101 screws fitted", ()), ("shaft-end S101 screws left out", SK)):
            good = [h for h in range(-90, 181, 2) if not L.hits(h, *ST, skip)]; lo = max(h for h in range(0, -91, -2) if h not in good) + 2; hi = min(h for h in range(0, 181, 2) if h not in good) - 2
            print(LEGN[leg], "hip range clear,", label + ": %d..%d" % (lo, hi), "| stopped by", {h: sorted(L.hits(h, *ST, skip)) for h in (lo - 2, hi + 2)})
        for h in (0, 45, 90):
            print(LEGN[leg], "hip %d: thigh range clear with the shin plumb:" % h, span([t for t in range(-90, 121, 3) if not L.hits(h, t, t + 90, SK)]),
                  "| ankle range at thigh 20:", span([a for a in range(-120, 151, 3) if not L.hits(h, 20, a, SK)]))
    A, B, C = frames(*STAND); P = place(1); tip = P @ C @ [K.TIB, 0, 0, 1]; lowest = min((moved(m, C).vertices[:, 2].min() for m in G2.values())); hi_ = max(moved(m, F).vertices[:, 2].max() for d, F in ((LEGA, A), (G1, B), (G2, C)) for m in d.values())
    print("standing (hip 45, thigh +20, shin plumb): front right foot tip at x %.0f y %.0f (rear: x %.0f), lowest point z %.1f -> belly %.0f mm above the floor; highest leg point z %.1f" % (tip[0], tip[1], 2 * S.XC - tip[0], lowest, -lowest, hi_))
    Ls = [Leg(i) for i in range(4)]
    def pair(i, j, hi, hj): Ls[i].pose(hi, *ST); Ls[j].pose(hj, *ST); return Ls[i].against(Ls[j])
    print("front pair, both turned inwards by the same angle: clear down to hip", min(h for h in range(0, -61, -3) if not pair(0, 1, h, h)), "| checked to -60")
    print("front + rear leg of one side, both turned towards each other by the same angle: clear up to hip", max(h for h in range(60, 151, 3) if not pair(1, 3, h, h)), "| checked 60..150")
    print("   front at its outward limit against the rear one standing (45):", "touch" if pair(1, 3, 108, 45) else "clear")
