"""Tiny leg gripper CONCEPT for the bus-servo leg in mech/chassis_concept (2026-12-21). FOR REVIEW ONLY.

Paul's brief (2026-12-21): a tiny gripper that fits on a Nanobot leg.

Idea: the foot is one jaw. A single micro servo (MG90S / MG92B size, which Paul has) rides on the shin's tool rail
and swings one finger down and in, pressing the object against a flat-faced rubber tip that replaces the round one.
No second finger, no gears. Folded up, the lowest part of the finger is 23 mm above the floor, so the leg walks as usual.

Three printed parts and a rubber tip:
  base    slides up the shin rail, holds the servo by its two ears (2 x M2 + nuts), locked by one M3 from the side
  finger  clamps the servo's stock horn; a 32 mm wide blade with a rubber pad
  palm    push-on rubber foot tip with a flat face towards the finger (replaces the round tip on that leg)

Micro servo size is Paul's MG92B caliper measurement (2026-12-02), as in mech/leg_concept. The leg it sits on is
itself a concept with assumed servo dimensions (see chassis_concept.py).
Axes: the leg frame of chassis_concept.py (x outward, y along the body, z up). Finger angle: 0 = straight down,
positive = swung outward.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python leg_gripper_concept.py [spp] [check]
  -> leg_gripper_concept.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "chassis_concept"))
import chassis_concept as cc
from chassis_concept import box, rbox, yc, zc, lc, XA, FLOOR, COL, RZ0, RZ1
TMP = lc.TMP

# ---- micro servo, MG92B as measured (MG90S is the same size class) ----
mL, mW, mH = 22.5, 12.0, 25.0        # length, width, bottom to the flat case top
mEO, mET, mED = 4.25, 2.0, 2.5       # ear overhang past each end, ear thickness, ear below the case top
mOFF, mHOLE = 5.0, 28.0              # shaft from the nearer end; ear hole spacing
SERVO_G = 13.4
# ---- layout ----
SX0 = XA + 19.0                      # servo face nearest the shin
XP, ZP = SX0 + mW / 2, FLOOR + 30.0  # finger pivot (the servo's shaft), shaft along +y
R_IN, R_TIP = 13.0, 28.5             # finger blade, from the pivot
BY0, BY1 = -9.0, 23.0                # blade width
PALM_X = XA + 10.0                   # the palm's flat face
STOW, OPEN = 135.0, 90.0
BRICK = (16.0, 32.0, 9.6)            # sample object: a 2 x 4 Lego brick lying flat

def servo():
    s = box(SX0, SX0 + mW, -mH / 2, mH / 2, ZP - mOFF, ZP + mL - mOFF)
    s = s.union(box(SX0, SX0 + mW, mH / 2 - mED - mET, mH / 2 - mED, ZP - mOFF - mEO, ZP + mL - mOFF + mEO))
    return s.union(yc(XP, ZP, 5.9, mH / 2, mH / 2 + 4.0)).union(yc(XP, ZP, 2.4, mH / 2, mH / 2 + 9.0))

def base():
    zl = (RZ0 + RZ1) / 2
    b = rbox(XA + COL + 0.2, XA + 16.2, -10, 10, RZ0, RZ1, 1.5).cut(cc.slot_x(XA + COL, 0, RZ0 - 1, RZ1 + 1))
    ye = mH / 2 - mED - mET - 0.3                                           # tabs sit behind the ears
    b = b.union(box(XA + 16.2, SX0 - 0.3, -10, ye, ZP - mOFF - mEO - 1.0, ZP + mL - mOFF + mEO + 1.0))        # spine against the servo
    zc_ = ZP - mOFF + mL / 2
    for z0, z1, zh in ((ZP - mOFF - mEO - 1.0, ZP - mOFF - 0.3, zc_ - mHOLE / 2), (ZP + mL - mOFF + 0.3, ZP + mL - mOFF + mEO + 1.0, zc_ + mHOLE / 2)):
        b = b.union(box(XA + 16.2, SX0 + mW, 2.5, ye, z0, z1)).cut(yc(XP, zh, 1.15, 1.5, ye + 1))             # ear tab, M2 + nut
    b = b.cut(yc(XA + 9.3, zl, 1.7, -11, -4)).cut(box(XA + 7.5, XA + 11.1, -8.6, -6.0, zl - 2.9, RZ1 + 1))    # side lock: M3 + nut
    return b

def finger(ang):
    f = yc(XP, ZP, 6.5, 17.0, 23.0).union(box(XP - 4, XP + 4, 17.0, 23.0, ZP - R_IN - 3, ZP))
    f = f.union(rbox(XP - 2, XP + 2, BY0, BY1, ZP - R_TIP, ZP - R_IN, 1.5, "|Y")).cut(yc(XP, ZP, 2.6, 16, 24))
    return f.rotate((XP, 0, ZP), (XP, 1, ZP), -ang)

def pad(ang):
    p = box(XP - 3.0, XP - 2.0, BY0 + 1, 9.0, ZP - R_TIP + 0.5, ZP - R_IN - 2)
    return p.rotate((XP, 0, ZP), (XP, 1, ZP), -ang)

def palm():
    p = cc.boot().union(rbox(XA + 2.0, PALM_X, -9, 9, FLOOR + 3.0, FLOOR + 17.0, 2.0, "|Y"))
    return p.cut(zc(XA, 0, 5.7, FLOOR + 6.0, FLOOR + 18.0))

def brick(x0):
    return box(x0, x0 + BRICK[0], -BRICK[1] / 2, BRICK[1] / 2, FLOOR, FLOOR + BRICK[2])

def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def close_on(target, start, others=()):
    """Swing the finger in from `start` until its pad meets `target`; returns the angle one step before contact."""
    a = start
    while a > -60:
        if vol(pad(a - 1), target) > 0.05 or vol(finger(a - 1), target) > 0.05 or any(vol(finger(a - 1), o) > 0.05 for o in others):
            return a
        a -= 1
    return a

def tip_height(ang):                 # lowest point of the blade above the floor, foot standing on the floor
    return finger(ang).val().BoundingBox().zmin - FLOOR

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 128
    fixed = dict(g_servo=servo(), g_base=base(), g_palm=palm(), shin=cc.shin(), rail_shin=cc.rail_shin(), foot=cc.servo_side(cc.XA, cc.ZA))
    held = brick(PALM_X + 0.2)
    a_brick = close_on(held, 60)
    a_empty = close_on(fixed["g_palm"], 30, (fixed["g_base"], fixed["shin"]))
    poses = dict(stow=STOW, open=OPEN, hold=a_brick)
    s = dict(fixed, brick_held=held, brick_out=brick(PALM_X + 6.0))
    for k, a in poses.items():
        s[f"g_finger_{k}"], s[f"g_pad_{k}"] = finger(a), pad(a)
    print(f"finger: stowed {STOW:.0f} deg, open {OPEN:.0f}, closed on the brick {a_brick:.0f}, closed empty on the palm {a_empty:.0f}; servo travel used {STOW - a_empty:.0f} deg")
    print(f"blade tip above the floor (foot on the floor): stowed {tip_height(STOW):.1f}, straight down {tip_height(0):.1f}, on the brick {tip_height(a_brick):.1f} mm")
    print(f"widest gap, palm to the finger hanging straight down: {XP - 3.0 - PALM_X:.1f} mm; pivot {ZP - FLOOR:.0f} mm above the floor")
    bad = []
    hard = ("g_servo", "g_base", "g_palm", "shin", "rail_shin", "foot")
    for i, a in enumerate(hard):
        for b in hard[i + 1:]:
            if {a, b} in ({"shin", "rail_shin"}, {"shin", "g_palm"}, {"shin", "foot"}):
                continue
            if vol(s[a], s[b]) > 0.3:
                bad.append((a, b, round(vol(s[a], s[b]), 1)))
    for ang in range(int(a_empty), int(STOW) + 1, 3):
        f = finger(ang)
        for b in hard:
            if vol(f, s[b]) > 0.3:
                bad.append((f"finger at {ang}", b, round(vol(f, s[b]), 1)))
    print("clashes:", bad if bad else "none, finger checked every 3 deg from closed to stowed")
    vb, vf = s["g_base"].val().Volume() / 1000, s["g_finger_stow"].val().Volume() / 1000
    print(f"base {vb * 1.01:.1f} g, finger {vf * 1.01:.1f} g nylon; servo {SERVO_G} g; about {vb * 1.01 + vf * 1.01 + SERVO_G + 3:.0f} g with screws and the pad")
    bb = s["g_base"].union(s["g_servo"]).union(s["g_finger_stow"]).val().BoundingBox()
    print(f"gripper folded: {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm; it reaches {bb.xmax - (XA + COL):.0f} mm out from the shin's face")
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, sol in (("base", s["g_base"]), ("finger", finger(0)), ("palm_tip", s["g_palm"])):
        cq.exporters.export(sol, os.path.join(HERE, "step", f"concept_leg_gripper_{n}.step"))
    files = {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        files[name] = os.path.join(TMP, f"lg_{name}.ply")
        lc.write_flat(files[name], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
    legsol = dict(hip=cc.servo_hip(), knee=cc.servo_side(cc.COXA, cc.KZ), coxa=cc.coxa(), link=cc.link())
    legsol["horn_hip"], legsol["horn_knee"], legsol["horn_foot"] = cc.horns()
    for name, sol in legsol.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        files[name] = os.path.join(TMP, f"lg_{name}.ply")
        lc.write_flat(files[name], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
    COL_ = dict(cc.COLOURS, g_servo="#2f5fc0", g_base="#f2c230", g_palm="#141416", brick_held="#c8372d", brick_out="#c8372d")
    for k in poses:
        COL_[f"g_finger_{k}"], COL_[f"g_pad_{k}"] = "#e9e4d8", "#141416"
    lc.ROUGH.update(g_palm=0.5, brick_held=0.18, brick_out=0.18, **{f"g_pad_{k}": 0.5 for k in poses})

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    FOOT = ["foot", "horn_foot", "shin", "rail_shin", "g_palm", "g_base", "g_servo"]
    grip = lambda k: [(n, None) for n in FOOT + [f"g_finger_{k}", f"g_pad_{k}"]]
    WHOLE = [(n, None) for n in ("hip", "horn_hip", "coxa", "knee", "horn_knee", "link")]
    t = (55, 0, 0)
    p1 = lc.shot("lg_1.png", files, WHOLE + grip("stow"), cam=at(t, (0.50, 0.78, 0.30), 600), target=t, fov=24, colours=COL_, floor=FLOOR, spp=spp)
    t = (XA + 16, 4, FLOOR + 22)
    view = (0.42, 0.86, 0.28)
    p2 = lc.shot("lg_2.png", files, grip("open") + [("brick_out", None)], cam=at(t, view, 300), target=t, fov=24, colours=COL_, floor=FLOOR, spp=spp)
    p3 = lc.shot("lg_3.png", files, grip("hold") + [("brick_held", None)], cam=at(t, view, 300), target=t, fov=24, colours=COL_, floor=FLOOR, spp=spp)
    t = (XA + 26, 6, FLOOR + 26)
    apart = [(n, None) for n in ("foot", "horn_foot", "shin", "rail_shin")] + [("g_palm", (0, 0, -20)), ("g_base", (16, 0, -16)), ("g_servo", (36, 0, -16)),
                                                                                 ("g_finger_stow", (58, 14, -16)), ("g_pad_stow", (58, 14, -16))]
    p4 = lc.shot("lg_4.png", files, apart, cam=at(t, view, 420), target=t, fov=24, colours=COL_, floor=FLOOR - 22, spp=spp)
    g = vb * 1.01 + vf * 1.01 + SERVO_G + 3
    lc.sheet(os.path.join(HERE, "leg_gripper_concept.png"), "Concept: a tiny leg gripper. The foot is one jaw, one finger is the other",
             [f"One micro servo (MG90S size) on the shin's tool rail swings a finger down and in, pressing the object against a flat-faced rubber foot tip. About {g:.0f} g.",
              f"Folded, the finger is {tip_height(STOW):.0f} mm above the floor and the leg walks as usual. Sample object: a 2 x 4 Lego brick. The leg itself is a concept with assumed servo sizes."],
             [(p1, "On the leg, finger folded up\nThis is how it rides while the robot walks."),
              (p2, "Open, beside an object\nThe finger sweeps down and inward and gathers anything in its path."),
              (p3, "Closed\nThe brick is pressed against the flat face of the foot tip. The leg can now lift it."),
              (p4, "Pulled apart\nRubber tip, base that slides up the rail, micro servo, finger on the servo's own horn.")],
             [("gripper base", COL_["g_base"]), ("micro servo", COL_["g_servo"]), ("finger", COL_["g_finger_stow"]), ("rubber: foot tip and finger pad", COL_["g_palm"]),
              ("foot piece", COL_["shin"]), ("sample object", COL_["brick_out"])], cols=2)
    print("sheet written")
