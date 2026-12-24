"""Printable stacked-knee leg and claw for the LX-16A sets (2026-12-23). Imports the concept scripts and rebuilds their leg
parts (sprawl_stacked_knee: coxa, link, shin; stack_leg_claw: cshin, cap, finger, shoe, fpad) with what a print needs:
M2 clearance holes at 2.4, sunk heads where a servo lies on them, nut pockets, the finger-to-horn joint, lead windows and
tie slots, and every screw as a solid so the clash checks see it. The same file is copied into each script folder that
uses this leg. Importing builds nothing.

Frames are the concepts': leg (x outward, z up, hip axis = z), thigh (knee axis at the origin, u = x along the thigh),
shin (ankle axis at the origin, stick along -z). The claw is modelled as the LEFT front leg; the right is its mirror image."""
import sys, os, math
import numpy as np
import cadquery as cq
V22 = "/home/pstecklein/repos/nanobot/mech/variants_2026-12-22"
for p in ("", "stack_leg_claw", "sprawl_stacked_knee", "r4_claw_basket"):
    q = os.path.join(V22, p)
    if q not in sys.path:
        sys.path.insert(0, q)
import stack_leg_claw as d
import lxkit as K
from lxkit import Scr
sk, cc, lc = d.sk, d.cc, d.lc
from stack_leg_claw import box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv

# ================================================================ parameters
# ---- LX-16A / HX-20L: everything here is ASSUMED until a servo is measured (catalogue gives only 45.2 x 24.7 x 36.3) ----
L, W, HC, OFF = cc.L, cc.W, cc.HC, cc.OFF          # case length, width; height between the disc faces; shaft from the near end
HG, HT, HR = cc.HG, cc.HT, cc.HR                   # case -> disc gap, disc thickness, disc radius (output disc and idler alike)
DISC_PCD_R, DISC_N, DISC_A0 = 7.0, 4, 45.0         # disc screw circle radius, count, first hole angle
DISC_SCREW = 2.0                                   # M2 machine screw into the disc's own thread
SHAFT_R = 4.0                                      # access hole over the disc's centre screw
SHAFT_R_COXA = 3.2                                 # the same in the hip bracket, where the disc screws' heads are sunk
CASE_SCREW = 2.0                                   # M2 into the case (the concepts' hole positions are kept, see each part)
LEAD_W, LEAD_H = 10.0, 8.5                         # window for one bus plug (plug taken as 8 x 5) at the tail end face
LEAD_EXIT = "tail end face, both sockets"          # where the two bus sockets are taken to be
SERVO_G, RATED = 53.0, 17.0                        # g; kg.cm at 6 V (catalogue)
# ---- MG92B / MG90S micro servo, measured by the owner (stack_leg_claw.py); horn and spline ASSUMED ----
SPL_H = 3.2                                        # spline above the tower
HORN_BOSS_R, HORN_BOSS_H = 3.5, 4.0                # single-arm horn: boss
HORN_ARM_L, HORN_W0, HORN_W1, HORN_T = 14.5, 6.0, 4.2, 1.6   # centre to the last hole, width at the boss and at the tip, arm thickness
HORN_FIT = 0.2
MICRO_LEAD = (5.0, 2.2)                            # notch for its flat 3-wire lead
# ---- print rules ----
CB = 2.0                                           # depth of a sunk M2 head
JR, JL = 6.5, 2.0                                  # finger journal: radius, length past the root arm
CHK_R = 8.7                                        # cheek boss round the journal bore
FSLIDE = 1.9                                       # sideways move that seats the finger's journal in the cheek
TIE = (1.6, 3.2)                                   # tie slot


def disc_pts():
    return [(DISC_PCD_R * math.cos(math.radians(DISC_A0 + 360.0 * k / DISC_N)), DISC_PCD_R * math.sin(math.radians(DISC_A0 + 360.0 * k / DISC_N))) for k in range(DISC_N)]


# ================================================================ screws (each list is in the frame of its group)
def scr_coxa():
    s = []
    for x, y in disc_pts():
        s.append(Scr("hip disc, top", DISC_SCREW, (x, y, cc.ZT1 - CB), (0, 0, -1), 5, ("coxa",), cb=CB, shown=cc.T - CB, hole=cc.T - CB, into="servo disc", later=("knee", "horn_knee")))
        s.append(Scr("hip disc, bottom", DISC_SCREW, (x, y, cc.ZB0 + CB), (0, 0, 1), 5, ("coxa",), cb=CB, shown=cc.T - CB, hole=cc.T - CB, into="servo disc"))
    for x in (sk.XK - 18.0, sk.XK - 30.0):
        for sy in (1.0, -1.0):
            s.append(Scr("knee case", CASE_SCREW, (x, sy * sk.PW, sk.KZ), (0, -sy, 0), 6, ("coxa",), shown=sk.PW - cc.HY - 0.05, hole=sk.PW - cc.HY, into="servo case"))
    return s


def scr_link():
    s = []
    for x, z in disc_pts():
        for sy in (1.0, -1.0):
            s.append(Scr("knee disc", DISC_SCREW, (x, sy * sk.PY1, z), (0, -sy, 0), 6, ("link",), shown=cc.T, hole=cc.T, into="servo disc"))
    for u in (sk.FEM - 17.0, sk.FEM - 29.0):
        for sy in (1.0, -1.0):
            s.append(Scr("foot case", CASE_SCREW, (u, sy * sk.PY1, 0.0), (0, -sy, 0), 12, ("link",), shown=sk.PY1 - cc.HY - 0.05, hole=sk.PY1 - cc.HY, into="servo case"))
    return s


def scr_ankle(part):
    s = []
    for x, z in disc_pts():
        for sy in (1.0, -1.0):
            s.append(Scr("foot disc", DISC_SCREW, (x, sy * sk.PY1, z), (0, -sy, 0), 6, (part,), shown=cc.T, hole=cc.T, into="servo disc"))
    return s


def ear_x():
    xh = (d.XS0 + d.XS1) / 2
    return (xh - d.mHOLE / 2, xh + d.mHOLE / 2)


CAP_Y0 = -11.3                       # near face of the cap screws' nuts
BOSS = (8.0, 6.0, 8.3)               # lug on top of the housing's inner end for the cap's second screw: along x, up, deep


def cap_pts():                       # the cap's two screws (x, z, the side their nut slot opens to)
    return [(d.CAPS_AT[0], d.CAPS_AT[1], (1, 0, 0), d.XT1 - d.CAPS_AT[0] + 0.6), (d.HX0 + BOSS[0] / 2, d.HZ1 + BOSS[1] / 2, (0, 0, 1), BOSS[1] / 2 + 0.6)]


def scr_claw():
    """No screws in the claw servo's ears: a nut beside the inner ear would stand in the servo's tower. The ears are held between
    the ends of their slots and four prongs on the cap; the cap has two M2 screws with nuts in slots."""
    s = scr_ankle("cshin")
    for cx, cz, u, reach in cap_pts():
        s.append(Scr("cap", 2.0, (cx, d.HY0 - d.CAPT, cz), (0, 1, 0), 8, ("cap", "cshin"), nut=("slot", CAP_Y0 - (d.HY0 - d.CAPT), u, reach), nut_in="cshin"))
    return s


def scr_horn():                      # the screw that comes with the servo, into its metal shaft; reached through the journal
    return [Scr("claw horn", 2.0, (d.PX, d.YT + 4.0 + 0.3 + HORN_BOSS_H, d.PZ), (0, -1, 0), 5, (), shown=0.01, into="servo shaft")]


def scr_tool(part, x_seat, zl, length=12, nut_x1=4.2, hole_to=1.0, cb=2.0, nut_in="shin", reach=8.0, relief=0.0):
    """M3 lock screw of a rail tool, shin frame: from the tool's outer face into the nut slot in the shin (the concept's slot,
    cut again here 0.4 mm longer at its closed end so the nut's corner goes in)."""
    return [Scr("tool lock", 3.0, (x_seat, 0.0, zl), (-1, 0, 0), length, (part,), nut=("slot", x_seat - nut_x1, (0, 1, 0), reach), nut_in=nut_in,
                cb=cb, hole=x_seat - hole_to, relief=relief)]


# ================================================================ printed parts
def coxa():
    p = sk.coxa()                    # holes, sunk heads: scr_coxa(). The lead notch in the end wall is the concept's
    for z0, z1 in ((cc.ZT0, cc.ZT1), (cc.ZB0, cc.ZB1)):                    # shaft access 8 -> 6.4 mm, so 1.6 mm stays between it and the sunk heads
        p = p.union(zc(0, 0, SHAFT_R + 0.2, z0, z1)).cut(zc(0, 0, SHAFT_R_COXA, z0 - 1, z1 + 1))
    return p


def link():
    k = sk.link()
    return k.cut(box(sk.U0 - 1, sk.U0 + 4.2, -LEAD_W / 2, LEAD_W / 2, -4.0, -3.0 + LEAD_H))      # lead window through the cross bar, at the foot servo's tail


def shin():                          # rear leg: stick, rail, nut slot as drawn
    return sk.shin().union(sk.rail_shin())


def arm_dir():                       # the horn's arm lies along the finger's root arm
    v = np.array([(d.XB - 4.0) / 2 - d.PX, d.ZPF - 2.0 - d.PZ])
    return v / np.linalg.norm(v)


def arm_poly(grow=0.0):
    a = arm_dir()
    tip = (d.PX + a[0] * HORN_ARM_L, d.PZ + a[1] * HORN_ARM_L)
    return d.hull2(d.circ(d.PX, d.PZ, HORN_W0 / 2 + grow), d.circ(tip[0], tip[1], HORN_W1 / 2 + grow))


def cshin():
    s = d.cshin()
    PY0, PY1 = sk.PY0, sk.PY1
    # cheek: a bigger boss, a bigger bore for the finger's ring journal (the horn goes through the middle of it)
    s = s.union(d.ext(d.hull2(d.circ(0, 0, 11.0), d.circ(d.PX, d.PZ, CHK_R)), PY0, PY1))
    s = sk.disc_holes_y(s, 0, 0, PY0 - 0.5, PY1 + 1)
    s = s.cut(yc(d.PX, d.PZ, JR + 0.25, PY0 - 0.5, PY1 + 1))
    # pad under the cap's tab (the tab stood 1.3 mm off the thumb)
    s = s.union(box(d.XFJ, d.XT1, d.HY0, -d.JW + 0.1, d.HZ0 - 8.0, d.HZ0 + 0.1))
    for x in ear_x():                                                      # the concept's ear screw holes are not used: filled (one left 0.45 mm beside the tower hole)
        s = s.union(yc(x, d.PZ, 1.3, d.YT - d.mED + 0.3, d.HY1))
    for x0, x1 in ((d.HX0, d.HX0 + 6.0), (d.HX1 - 6.0, d.HX1)):            # squarer lower corners on the housing: the 4 mm radius left 1.2 mm at the pocket's corners
        s = s.union(rbox(x0, x1, d.HY0, d.HY1, d.HZ0, d.HZ0 + 6.0, 2.0, "|Y").cut(box(d.XS0 - d.mEO - 0.3, d.XS1 + d.mEO + 0.3, d.HY0 - 1, d.YT - d.mED + 0.3, d.PZ - d.mW / 2 - 0.3, d.PZ + d.mW / 2 + 0.3)))
    # lug for the cap's second screw, on top of the housing's inner end (outside the 16.5 mm sweep of the foot servo's end)
    s = s.union(box(d.HX0 + 0.3, d.HX0 + BOSS[0], d.HY0, d.HY0 + BOSS[2], d.HZ1 - 1.0, d.HZ1 + BOSS[1]))
    # the servo's way in: under the cross bar and the fork plate on the open side, and for the tower's overhang past the case end
    s = s.cut(box(-sk.NECK - 0.1, sk.NECK + 0.1, -PY1 - 1, d.HY0, d.PZ - d.mW / 2 - 0.3, d.PZ + d.mW / 2 + 0.3))
    s = s.cut(yc(d.PX, d.PZ, 6.2, d.YT - d.mED + 0.2, d.YT))
    # lead notches for the claw servo's flat lead, one at each end of the pocket (which end it leaves at is not known)
    w, h = MICRO_LEAD
    for x0, x1 in ((d.HX0 - 1, d.XS0 - d.mEO), (d.XS1 + d.mEO, d.HX1 + 1)):
        s = s.cut(box(x0, x1, d.HY0 - 0.1, d.HY0 + h, d.PZ - w / 2, d.PZ + w / 2))
    # tie slots through the fork plate on the cap side: the lead is tied here before it crosses the ankle
    for x in (-3.0, 3.0):
        s = s.cut(box(x - TIE[0] / 2, x + TIE[0] / 2, -PY1 - 1, -PY0 + 1, -16.4, -16.4 + TIE[1]))
    return s


def cap():
    p = d.cap().union(box(d.HX0 + 0.3, d.HX0 + BOSS[0], d.HY0 - d.CAPT, d.HY0, d.HZ1 - 1.0, d.HZ1 + BOSS[1]))
    y1 = d.YT - d.mED - d.mET - 0.2                                        # just under the ears
    for x0, x1 in ((d.XS0 - d.mEO - 0.3, d.XS0 - 0.3), (d.XS1 + 0.3, d.XS1 + d.mEO + 0.3)):    # four prongs up the ear slots: hold the ears, locate the cap, leave the lead's way free
        for z0, z1 in ((d.PZ + 3.0, d.PZ + d.mW / 2 + 0.1), (d.PZ - d.mW / 2 - 0.1, d.PZ - 3.0)):
            p = p.union(box(x0 + 0.2, x1 - 0.2, d.HY0 - 0.05, y1, z0, z1))
    return p


def finger():
    """As the concept, but the root arm has a through slot that takes the servo's single-arm horn (form fit, no screw into plastic),
    and a ring journal round it that turns in the cheek. The horn's own screw holds horn and finger on the shaft."""
    f = d.ext(d.poly_finger(), -d.JW, d.JW).cut(box(d.XM - d.RP, d.XM + 1, -d.JW - 1, d.JW + 1, d.ZTD + 1.0, d.ZPF + 0.01))
    f = f.cut(box(d.XM - d.RP - 0.01, d.XM + 1, -d.JW - 1, d.JW + 1, d.ZTD - 1, d.ZTD + 1.01))    # the 1 mm lip under the pad was a knife edge
    f = f.union(d.ext(d.poly_root(), d.YR0, d.YR1)).union(box(d.XB, -4.0, d.JW - 0.5, d.YR0 + 0.5, d.ZPF - 4.0, d.ZPF))
    f = f.union(yc(d.PX, d.PZ, JR, d.YR1 - 0.2, d.YR1 + JL))
    f = f.cut(yc(d.PX, d.PZ, HORN_BOSS_R + HORN_FIT, d.YR0 - 1, d.YR1 + JL + 1))
    return f.cut(d.ext(arm_poly(HORN_FIT), d.YR0 - 1, d.YR1 + 0.001))


def micro():                         # the concept's placeholder with a full-height spline
    return d.micro().union(yc(d.PX, d.PZ, 2.4, d.YT + 4.0, d.YT + 4.0 + SPL_H))


def horn_micro():
    y0 = d.YT + 4.0 + 0.3
    h = yc(d.PX, d.PZ, HORN_BOSS_R, y0, y0 + HORN_BOSS_H).union(d.ext(arm_poly(), y0 + HORN_BOSS_H - HORN_T, y0 + HORN_BOSS_H))
    return h.cut(yc(d.PX, d.PZ, 2.5, y0 - 1, d.YT + 4.0 + SPL_H + 0.1))


def tool_hole(tool, screws):
    G = K.apply_screws({screws[0].parts[0]: tool}, screws)
    return G[screws[0].parts[0]]


# ================================================================ one leg's solids, by group
CLAW = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee", "scr_coxa"), thigh=("link", "foot", "horn_foot", "scr_link"),
            shin=("cshin", "cap", "tpu_shoe", "micro", "scr_claw"), finger=("finger", "tpu_fpad", "horn_micro", "scr_horn"))
STOCK = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee", "scr_coxa"), thigh=("link", "foot", "horn_foot", "scr_link"),
             shin=("shin", "tpu_boot", "scr_shin"))
# solids that touch or sit in each other by design (same leg)
ALLOW = {frozenset(p) for p in (("shin", "tpu_boot"), ("cshin", "tpu_shoe"), ("finger", "tpu_fpad"), ("micro", "horn_micro"), ("hip", "horn_hip"), ("knee", "horn_knee"),
                                ("foot", "horn_foot"))}


def build_leg():
    """-> (solids by name, screws by group name). Printed parts have their screws' holes and pockets cut."""
    S = dict(coxa=scr_coxa(), link=scr_link(), shin=scr_ankle("shin"), claw=scr_claw(), horn=scr_horn())
    G = dict(coxa=coxa(), link=link(), shin=shin(), cshin=cshin(), cap=cap(), finger=finger())
    for k in ("coxa", "link", "shin", "claw"):
        K.apply_screws(G, S[k])
    G.update(tpu_shoe=d.shoe(), tpu_fpad=d.fpad(), tpu_boot=sk.from_cc_shin(cc.boot()))
    G.update(hip=cc.servo_hip(), horn_hip=cc.horns()[0], knee=sk.servo_knee(), horn_knee=sk.discs_y(sk.XK, sk.KZ), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(sk.FEM, 0), micro=micro(), horn_micro=horn_micro())
    G.update(scr_coxa=K.screw_solid(S["coxa"]), scr_link=K.screw_solid(S["link"]), scr_shin=K.screw_solid(S["shin"]), scr_claw=K.screw_solid(S["claw"]),
             scr_horn=K.screw_solid(S["horn"]))
    return G, S


MIRR = dict(FL=np.eye(4), FR=np.diag([1.0, -1.0, 1.0, 1.0]), RL=np.diag([-1.0, 1.0, 1.0, 1.0]), RR=np.diag([-1.0, -1.0, 1.0, 1.0]))
AX = dict(FL=(), FR=("XZ",), RL=("YZ",), RR=("XZ", "YZ"))


def place_leg(G, leg, pose, groups, extra=None, only=None):
    """Solids of one leg in the chassis frame, named 'FL:coxa' and so on. pose = (theta, alpha, psi[, phi]).
    extra: {group: (names...)} added to that group (tools on the shin). The mirrored legs are mirror images of the solids."""
    m = d.leg_mats(*pose) if len(pose) == 4 else sk.leg_mats(*pose)
    out = {}
    for g, names in groups.items():
        if only and g not in only:
            continue
        for n in tuple(names) + tuple((extra or {}).get(g, ())):
            w = K.tf(G[n], m[g])
            for a in AX[leg]:
                w = w.mirror(a)
            out[f"{leg}:{n}"] = w
    return out


def leg_test(G, body, others, pose, groups, extra=None, allow=ALLOW):
    """What the front left leg, at this pose, runs into: its own other groups, the body, the other legs (boxed dicts)."""
    P = {g: K.boxed(place_leg(G, "FL", pose, groups, extra, only=(g,))) for g in groups}
    out, gs = [], list(groups)
    for i, a in enumerate(gs):
        for b in gs[i + 1:]:
            out += K.hits(P[a], P[b], allow)
    for g in gs[1:]:
        out += K.hits(P[g], body)
        if others:
            out += K.hits(P[g], others)
    return [f"{a}/{b}" for a, b, _ in out]


def torque_knee(kg, foot_x):         # kg.cm, static, trot: two feet carry the robot
    return kg / 2 * abs(foot_x - sk.XK) / 10.0


def driver_report(G, screws, group_names, frame_of=None):
    """Driver path of every screw against the other solids of its own rigid group, leaving out what is fitted later.
    -> list of (screw name, blocked by)."""
    bad = []
    for s in screws:
        dr = K.boxed({"driver": s.driver()})
        A = K.boxed({n: G[n] for n in group_names if n not in s.later and not n.startswith("scr_")})
        for a, b, v in K.hits(dr, A, tol=0.5):
            bad.append((s.name, b, v))
    return bad


# ================================================================ checks shared by the designs that use this leg
def legs_placed(G, front, rear, extra=None):
    """All four legs in the chassis frame. front = (theta, alpha, psi, phi) for both claws, rear = (theta, alpha, psi).
    extra: {leg: {group: names}} for tools worn."""
    extra = extra or {}
    out = {}
    for leg in ("FL", "FR"):
        out.update(place_leg(G, leg, front, CLAW, extra.get(leg)))
    for leg in ("RL", "RR"):
        out.update(place_leg(G, leg, rear, STOCK, extra.get(leg)))
    return out


def leg_insertions(G, chassis_in_leg=None):
    """Can each servo and part be put in? Every row: (what, direction, mm of travel checked, what it hit on the way)."""
    rows = []
    hip = {"hip": G["hip"], "horn_hip": G["horn_hip"]}
    if chassis_in_leg:
        hip.update(chassis_in_leg)
    rows.append(("hip bracket (coxa) pushed onto the hip servo's two discs from outside, leg straight out", "-x", 40, K.insertion(G["coxa"], hip, (-1, 0, 0), 40)))
    knee = G["knee"].union(G["horn_knee"])
    rows.append(("knee servo with its discs lowered into the cradle", "-z", 30, K.insertion(knee, {"coxa": G["coxa"], "scr_coxa": G["scr_coxa"]}, (0, 0, -1), 30)))
    Ti = np.linalg.inv(sk.M_thigh(0.0))
    kn = {n: K.tf(G[n], Ti) for n in ("knee", "horn_knee", "coxa")}
    rows.append(("thigh pushed onto the knee servo's discs from outside, thigh level", "-u", 40, K.insertion(G["link"], kn, (-1, 0, 0), 40)))
    foot = G["foot"].union(G["horn_foot"])
    rows.append(("foot servo with its discs pushed into the thigh from its outer end", "-u", 40, K.insertion(foot, {"link": G["link"]}, (-1, 0, 0), 40)))
    Si = np.linalg.inv(Tr(sk.FEM, 0, 0) @ Ry_up(90.0))
    th = {n: K.tf(G[n], Si) for n in ("link", "foot", "horn_foot", "scr_link")}
    for n in ("shin", "cshin"):
        rows.append((f"{'rear shin' if n == 'shin' else 'claw shin'} pushed onto the foot servo's discs, shin in line with the thigh", "+z", 40, K.insertion(G[n], th, (0, 0, 1), 40)))
    f0 = G["finger"].union(G["horn_micro"]).translate((0, -FSLIDE, 0))
    rows.append((f"finger with the horn in its slot slid in between housing and cheek, {FSLIDE} mm towards the housing", "+x", 45, K.insertion(f0, {"cshin": G["cshin"]}, (1, 0, 0), 45, steps=15)))
    rows.append(("finger moved sideways so its journal enters the cheek", "+y", FSLIDE, K.insertion(G["finger"].union(G["horn_micro"]), {"cshin": G["cshin"]}, (0, 1, 0), FSLIDE, steps=4)))
    rows.append(("claw servo pushed into its pocket from the open side, spline into the horn", "+y", 30, K.insertion(G["micro"], {n: G[n] for n in ("cshin", "finger", "horn_micro")}, (0, 1, 0), 30, steps=10)))
    rows.append(("cap with its four prongs onto the pocket", "+y", 25, K.insertion(G["cap"], {n: G[n] for n in ("cshin", "micro")}, (0, 1, 0), 25, steps=10, start=0.5)))
    return rows


def leg_drivers(G, S):
    bad = driver_report(G, S["coxa"], ("coxa", "knee", "horn_knee", "hip", "horn_hip"))
    bad += driver_report(G, S["link"], ("link", "foot", "horn_foot"))
    bad += driver_report(G, S["shin"], ("shin", "tpu_boot"))
    bad += driver_report(G, S["claw"], ("cshin", "cap", "micro", "tpu_shoe"))
    bad += driver_report(G, S["horn"], ("cshin", "finger", "horn_micro", "micro"))
    return bad


def ranges(G, body, body_rear, others, walk, rear, extra_fl=None, log=print):
    """Clear ranges with solids, screws included. body / body_rear: boxed chassis solids as the front left / a rear leg sees them."""
    R = {}
    th, al, ps, ph = walk
    R["hip"] = d.sweep(lambda t: leg_test(G, body, others, (t, al, ps, 0.0), CLAW, extra_fl), th)
    log("  hip", R["hip"][:2])
    R["knee"] = d.sweep(lambda x: leg_test(G, body, None, (th, x, ps, 0.0), CLAW, extra_fl), al)
    log("  knee", R["knee"][:2])
    R["ankle"] = d.sweep(lambda x: leg_test(G, body, None, (th, al, x, 0.0), CLAW, extra_fl), ps, span=235)
    log("  ankle", R["ankle"][:2])
    R["finger"] = d.sweep(lambda x: leg_test(G, body, None, (th, al, ps, x), CLAW, extra_fl), 0.0)
    R["finger_own"] = d.sweep(lambda x: leg_test(G, {}, None, (th, al, ps, x), {g: CLAW[g] for g in ("shin", "finger")}), 0.0)
    log("  finger", R["finger"][:2], R["finger_own"][:2])
    R["hip_rear"] = d.sweep(lambda t: leg_test(G, body_rear, None, (t,) + tuple(rear[1:]), STOCK), rear[0])
    R["knee_rear"] = d.sweep(lambda x: leg_test(G, body_rear, None, (rear[0], x, rear[2]), STOCK), rear[1])
    R["ankle_rear"] = d.sweep(lambda x: leg_test(G, body_rear, None, (rear[0], rear[1], x), STOCK), rear[2], span=235)
    log("  rear", R["hip_rear"][:2], R["knee_rear"][:2], R["ankle_rear"][:2])
    return R


def colour(name):
    n = name.split(":")[-1]
    if n.startswith("scr_"):
        return "#8d9095"
    if n.startswith("tpu_"):
        return "#19191c"
    C = dict(coxa="#e8891f", link="#1f9488", shin="#8a63cf", cshin="#8a63cf", cap="#a183dc", finger="#e9e4d8", hip="#24272c", knee="#24272c", foot="#24272c",
             micro="#2f5fc0", horn_hip="#c4c7cb", horn_knee="#c4c7cb", horn_foot="#c4c7cb", horn_micro="#f2f2f0", tub="#cfcbc2", deck="#b3aea3", board="#1d4a31",
             board2="#3f7d58", pillars="#8d9095", basket="#f7f3e8", handle="#2c3644")
    if n.startswith("tool_"):
        return "#7fb2e5"
    for k, v in C.items():
        if n == k or n.startswith(k + "_"):
            return v
    return "#c9c5bc"
