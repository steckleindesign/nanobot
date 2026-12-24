"""Leg variant "sprung shin" for the baseline bus-servo Nanobot (2026-12-22). FOR REVIEW ONLY: nothing is fitted or ordered.

Idea: a leg with give that feels the floor and hides its leads. The Hiwonder servo does not report load, so the
baseline robot cannot feel a foot touching down. Here the baseline chassis, servos and servo orientations are kept
and the leg below the ankle is split in two:

  socket   foot piece. The baseline sleeve round the foot servo, but the square leg under it is a hollow guide.
           It carries the tool rail, a pocket for a micro switch, and a closed "spine" up its inner face in
           which the foot servo's plug and the switch lead sit.
  slider   sprung lower shin. A square bar that slides TRAVEL mm in the guide against a compression spring that
           sits in a pocket in the bar. A cross screw through a slot holds it in and sets the preload; the
           square section stops it turning. A ramp on its top pushes the switch pin sideways, so the switch
           never carries the foot load. The baseline push-on rubber tip goes on its peg unchanged.
  link     baseline knee-to-foot bracket with the middle of its hood made into a closed duct for the leads.
  coxa     baseline hip-to-knee bracket, geometry unchanged.
  cap      new: snaps over the top arm of the coxa. Under it the leads run to the hip axis and leave straight
           up, so turning the hip only twists them. It also hides the four horn screws.

ASSUMED, on top of everything chassis_concept.py assumes:
  - servo sockets: one on each 45.2 x 32 mm side face, 6 mm from the end away from the shaft (not found in any
    drawing; with this assumption the baseline sleeve and shelf lips cover the sockets too)
  - switch: Omron D2HW size (sealed, long-stroke pin plunger). Looked up: over-travel 1.4 mm, release force 0.1 N.
    From memory, not checked: body 13.3 x 5.3 x 7.0 mm, operating force 0.75 N max, pre-travel, pin height.
  - spring: generic stainless compression spring 0.5 wire x 5 OD x 20 free, 8 active coils. Rate from the usual
    formula k = G d^4 / (8 D^3 n) with G = 71 GPa; no catalogue part was looked up.
  - friction nylon on nylon 0.25. Stock Hiwonder lead 200 mm (one shop listing).
Axes: the leg frame of chassis_concept.py (x outward, y along the body, z up, hip axis = z axis).
Knee angle: + raises the link from the drawn pose. Ankle angle: + swings the foot tip outward.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python leg_sprung_shin.py [spp] [check]
  -> leg_sprung_shin.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
import chassis_concept as cc
from chassis_concept import box, rbox, zc, yc, xc, lc, L, W, OFF, HY, c, XA, ZA, KZ, COXA, A, FLOOR, SZ0, SZ1, XH, YH, RAIL_D
TMP = lc.TMP

# ---- loads ----
ROBOT_KG = 1.1
F_TROT, F_STAND = ROBOT_KG * 9.81 / 2, ROBOT_KG * 9.81 / 4      # per foot: two feet down, four feet down
MU = 0.25                            # ASSUMED: nylon on nylon
# ---- sprung shin ----
TRAVEL = 4.0
BAR, GAP = 11.0, 0.2                 # square slider bar; clearance to the bore on every side
BARH, BH = BAR / 2, BAR / 2 + GAP
WALL, WALL_R = 2.5, 4.5              # guide walls; the wall behind the tool rail (holds the rail's lock nut)
GY, GXN, GXP = BH + WALL, BH + WALL, BH + WALL_R
GB = FLOOR + 17.0 + TRAVEL + 1.0     # mouth of the guide: 1 mm above the rubber tip at full travel
TP0 = SZ0 - 6.0                      # the guide widens into the sleeve from here
RZ0, RZ1 = GB + 1.0, GB + 23.0       # tool rail, 22 mm long as in the baseline
BT = SZ0 - TRAVEL                    # top of the bar, foot in the air. The bore's ceiling (SZ0) is the hard stop.
# ---- spring (generic, see the notes above) ----
SP_D, SP_OD, SP_L0, SP_N = 0.5, 5.0, 20.0, 8.0                  # wire, outer diameter, free length, active coils
G_SS = 71000.0                       # MPa, stainless spring wire (from memory)
SP_K = G_SS * SP_D ** 4 / (8 * (SP_OD - SP_D) ** 3 * SP_N)      # N/mm
PRELOAD = 0.5                        # N, foot in the air
SP_LI = SP_L0 - PRELOAD / SP_K       # installed length
PKT_R, PKT_Z = SP_OD / 2 + 0.3, SZ0 - SP_LI                     # spring pocket in the bar: radius, bottom
ZP = PKT_Z - 3.9                     # cross screw (M3 x 20 + nut) through the guide; the bar has a slot for it
# ---- switch: Omron D2HW size ----
SW = (13.3, 5.3, 7.0)                # body along y, z, x (pin towards +x, terminals towards -x)
SW_P, SW_PT, SW_OT, SW_MD, SW_OF = 1.6, 0.6, 1.4, 0.25, 0.75    # pin height (ASSUMED), pre-travel (ASSUMED), over-travel, differential, force
SW_TOL = 0.3                         # from memory: operating position tolerance
DEP, RAMP, T0 = 1.3, 45.0, 0.3       # pin pushed in this far on the bar's flat; ramp angle; travel before the ramp meets the pin
REC = SW_P - DEP - GAP               # switch face this far behind the bore wall
ZS = BT - 1.3                        # height of the pin
PZ0 = ZS - SW[1] / 2 - 0.1           # floor of the switch pocket
# ---- spine on the inner face of the sleeve ----
PLUG, CAV = 5.0, 9.0                 # ASSUMED: plug stands this proud of the servo; depth of the spine cavity
SOCK_Z = ZA - (L - OFF) + 6.0        # ASSUMED socket height
SPX0 = XA - W / 2 - c - CAV - 1.5    # outer face of the spine
SPY, SPYO = 6.5, 8.0
# ---- duct in the link (link frame: u along the link, v up from it) ----
DUCT_U, DUCT_V, DUCT_Y = (13.0, 39.0), (12.5, cc.HV1 - 0.5), 7.5
CH_V, CH_Y = (14.0, 19.0), 6.0       # the channel: 12 x 5 mm, passes a plug
# ---- cap over the hip bracket's top arm ----
CAP_Z0, CAP_Z1, CAP_R = cc.ZT1, cc.ZT1 + 6.5, 10.5
# ---- leads ----
R_BUS, R_SW, DY_SW = 1.5, 1.0, 3.2   # drawn radius of the three-wire bus lead and of the two-wire switch lead
WORK = 45.0                          # leads are given slack for this much knee and ankle movement either way
STOCK_LEAD = 200.0

def lp(u, y, v):
    a = math.radians(A)
    return np.array([COXA + u * math.cos(a) - v * math.sin(a), y, KZ + u * math.sin(a) + v * math.cos(a)])

def uv(p):
    a = math.radians(A)
    dx, dz = p[0] - COXA, p[2] - KZ
    return dx * math.cos(a) + dz * math.sin(a), -dx * math.sin(a) + dz * math.cos(a)

# ---------------------------------------------------------------- printed parts
def socket():
    wx, wy = W / 2 + c + 3.0, HY + c + 3.0
    s = rbox(XA - wx, XA + wx, -wy, wy, SZ0, SZ1, 3.0)
    cx = (GXP - GXN) / 2
    taper = (cq.Workplane("XY").workplane(offset=TP0).center(XA + cx, 0).rect(GXN + GXP, 2 * GY)
             .workplane(offset=SZ0 - TP0).center(-cx, 0).rect(2 * wx, 2 * wy).loft())
    s = s.union(taper).union(box(XA - GXN, XA + GXP, -GY, GY, GB, TP0 + 0.5))
    s = s.union(rbox(SPX0, XA - wx + 2.0, -SPYO, SPYO, PZ0 - 1.5, SZ1, 2.0))                 # spine and switch house
    s = s.cut(box(XA - W / 2 - c, XA + W / 2 + c, -HY - c, HY + c, SZ0 + 3.0, SZ1 + 1))      # the foot servo
    s = s.cut(box(XA - BH, XA + BH, -BH, BH, GB - 1, SZ0))                                   # bore; its ceiling is the stop
    s = s.cut(box(SPX0 + 1.5, XA - W / 2 - c + 0.1, -SPY, SPY, PZ0, SZ1 + 1))                # spine cavity, closed by the servo's face
    s = s.cut(box(XA - W / 2 - c - 0.1, XA - BH + 0.1, -SW[0] / 2 - 0.2, SW[0] / 2 + 0.2, PZ0, SZ0 + 3.1))   # switch pocket, in from above
    s = s.union(zc(XA, 0, 1.6, SZ0 - 3.0, SZ0 + 0.1))                                        # peg that centres the spring
    s = s.cut(yc(XA, ZP, 1.7, -GY - 1, GY + 1))                                              # cross screw
    zl = (RZ0 + RZ1) / 2                                                                     # tool lock: M3 through the rail, nut in from the side
    s = s.cut(xc(0, zl, 1.7, XA + BH + 0.5, XA + GXP + 1)).cut(box(XA + GXP - 3.9, XA + GXP - 1.2, -GY - 1, 2.9, zl - 2.9, zl + 2.9))
    for y in (-11.0, 11.0):                                                                  # ASSUMED: screws into the foot servo's case
        for z in (ZA - 18.0, ZA - 30.0):
            s = s.cut(xc(y, z, 1.15, XA - wx - 1, XA + wx + 1))
    return s.cut(box(XA + W / 2, XA + wx + 1, -5, 5, SOCK_Z - 3.5, SOCK_Z + 3.5))             # window: the spare socket, for a tool

def rail():
    zl = (RZ0 + RZ1) / 2
    return cc.dovetail_x(XA + GXP, 0, RZ0, RZ1).cut(xc(0, zl, 1.7, XA + GXP - 1, XA + GXP + RAIL_D + 1))

def ramp_zr():
    return ZS - T0 + 0.1 / math.tan(math.radians(RAMP))

def slider(t=0.0):
    s = box(XA - BARH, XA + BARH, -BARH, BARH, FLOOR + 17.0, BT).union(zc(XA, 0, 5.5, FLOOR + 6.0, FLOOR + 17.0))
    s = s.cut(zc(XA, 0, PKT_R, PKT_Z, BT + 1))                                               # spring pocket
    s = s.cut(box(XA - 1.7, XA + 1.7, -BARH - 1, BARH + 1, ZP - 1.7 - TRAVEL - 0.3, ZP + 1.7))    # slot for the cross screw
    xf, n, tn, zr = XA - BARH, DEP + 0.1, math.tan(math.radians(RAMP)), ramp_zr()
    pts = [(xf - 0.5, BT + 0.5), (xf + n, BT + 0.5), (xf + n, zr), (xf, zr - n / tn), (xf - 0.5, zr - n / tn)]
    s = s.cut(cq.Workplane("XZ").polyline(pts).close().extrude(-(BAR + 2)).translate((0, -BARH - 1, 0)))   # relief and ramp for the switch pin
    return s.translate((0, 0, t))

def link():
    duct = cc.to_leg(box(DUCT_U[0], DUCT_U[1], -DUCT_Y, DUCT_Y, DUCT_V[0], DUCT_V[1]))
    ch = cc.to_leg(box(DUCT_U[0] - 1, DUCT_U[1] + 0.5, -CH_Y, CH_Y, CH_V[0], CH_V[1]))
    return cc.link().union(duct).cut(ch)

def cap():
    p = zc(0, 0, CAP_R, CAP_Z0, CAP_Z1).union(box(0, cc.XW1, -CAP_R, CAP_R, CAP_Z0, CAP_Z1))
    p = p.cut(zc(0, 0, CAP_R - 1.5, CAP_Z0 - 0.1, CAP_Z1 - 1.5).union(box(0, cc.XW1 + 1, -CAP_R + 1.5, CAP_R - 1.5, CAP_Z0 - 0.1, CAP_Z1 - 1.5)))
    p = p.cut(rbox(-3.0, 3.0, -2.7, 5.9, CAP_Z1 - 2, CAP_Z1 + 1, 2.5))                       # the leads leave here, on the hip axis
    for sy in (1.0, -1.0):                                                                   # two snap hooks under the edges of the arm
        for y0, y1, z0, z1 in ((CAP_R - 0.5, 13.7, CAP_Z0, CAP_Z0 + 0.9), (12.2, 13.7, cc.ZT0 - 1.1, CAP_Z0 + 0.9), (11.4, 13.7, cc.ZT0 - 1.1, cc.ZT0 - 0.2)):
            a, b = sorted((sy * y0, sy * y1))
            p = p.union(box(12.0, 18.0, a, b, z0, z1))
    return p

# ---------------------------------------------------------------- bought parts (placeholder shapes)
def switch():
    x1 = XA - BH - REC
    s = box(x1 - SW[2], x1, -SW[0] / 2, SW[0] / 2, ZS - SW[1] / 2, ZS + SW[1] / 2)
    for y in (-DY_SW, DY_SW):
        s = s.union(box(x1 - SW[2] - 2.5, x1 - SW[2], y - 0.4, y + 0.4, ZS - 1.0, ZS + 1.0))
    return s

def switch_pin(pressed=0.0):
    x1 = XA - BH - REC
    return xc(0, ZS, 0.9, x1 - 0.5, x1 + SW_P - pressed)

def plug():
    return box(XA - W / 2 - PLUG, XA - W / 2, -3.75, 3.75, SOCK_Z - 2.25, SOCK_Z + 2.25)

def cross_screw():
    return yc(XA, ZP, 1.5, -GY - 0.1, GY + 2.4).union(yc(XA, ZP, 2.75, -GY - 2.0, -GY)).union(yc(XA, ZP, 3.1, GY, GY + 2.4))

def spring_mesh(t=0.0):
    z0, z1, r, n, k = PKT_Z + t + SP_D / 2, SZ0 - SP_D / 2, (SP_OD - SP_D) / 2, int(SP_N + 2), 20
    pts = [(XA + r * math.cos(2 * math.pi * i / k), r * math.sin(2 * math.pi * i / k), z0 + (z1 - z0) * i / (n * k)) for i in range(n * k + 1)]
    return lc.tube_mesh(pts, SP_D / 2, n=8, sub=1)

# ---------------------------------------------------------------- leads
def fillet_path(pts, radii, step=1.0):
    """Polyline through pts with corner i rounded to radii[i]. Returns points about `step` apart and the tightest radius used."""
    P = [np.asarray(p, float) for p in pts]
    out, rmin, rwhere = [P[0]], 1e9, None
    for i in range(1, len(P) - 1):
        u, v = P[i - 1] - P[i], P[i + 1] - P[i]
        lu, lv = np.linalg.norm(u), np.linalg.norm(v)
        u, v = u / lu, v / lv
        ang = math.acos(max(-1.0, min(1.0, float(u @ v))))
        if ang > math.pi - 1e-3:
            out.append(P[i])
            continue
        r = radii[i]
        d = r / math.tan(ang / 2)
        room = min(lu * (0.95 if i == 1 else 0.5), lv * (0.95 if i == len(P) - 2 else 0.5))   # neighbouring corners share a run
        if d > room:
            d = room
            r = d * math.tan(ang / 2)
        if r < rmin:
            rmin, rwhere = r, i
        w = (u + v) / np.linalg.norm(u + v)
        ctr = P[i] + w * (r / math.sin(ang / 2))
        w1, w2, tot = P[i] + u * d - ctr, P[i] + v * d - ctr, math.pi - ang
        n = max(2, int(r * tot / step) + 1)
        for k in range(n + 1):
            t = k / n
            out.append(ctr + (math.sin((1 - t) * tot) * w1 + math.sin(t * tot) * w2) / math.sin(tot))
    out.append(P[-1])
    Q = [out[0]]
    for p in out[1:]:                                                      # fill the straight runs
        gap = np.linalg.norm(p - Q[-1])
        for k in range(1, int(gap / step) + 1):
            if k * step < gap - 1e-6:
                Q.append(Q[-1 - (k - 1)] + (p - Q[-1 - (k - 1)]) * (k * step / gap))
        if gap > 1e-6:
            Q.append(p)
    return np.array(Q), rmin, rwhere

def inside(p):
    """Which closed channel a point of a lead is in, or None where the lead is in the open."""
    x, y, z = p
    if SPX0 <= x <= XA - BH + 0.5 and abs(y) <= SPYO and PZ0 - 1.5 <= z <= SZ1:
        return "spine"
    u, v = uv(p)
    if DUCT_U[0] <= u <= DUCT_U[1] and DUCT_V[0] <= v <= DUCT_V[1] and abs(y) <= DUCT_Y:
        return "duct"
    if CAP_Z0 <= z <= CAP_Z1 and -CAP_R <= x <= cc.XW1 and abs(y) <= CAP_R:
        return "cap"
    return None

def runs(Q):
    """Lengths of the stretches in the open, in order from the foot, and the total length."""
    out, cur, tot = [], 0.0, 0.0
    for a, b in zip(Q[:-1], Q[1:]):
        d = float(np.linalg.norm(b - a))
        tot += d
        if inside((a + b) / 2) is None:
            cur += d
        elif cur > 0:
            out.append(cur)
            cur = 0.0
    if cur > 0:
        out.append(cur)
    return out, tot

E1 = np.array([XA - W / 2 - c - CAV + R_BUS + 0.1, 0.0, SZ1])              # where the leads leave the spine (fixed to the foot piece)
E2 = lp(DUCT_U[1], 0, (CH_V[0] + CH_V[1]) / 2)                             # foot-end mouth of the duct (fixed to the link)
E3 = lp(DUCT_U[0], 0, (CH_V[0] + CH_V[1]) / 2)                             # knee-end mouth of the duct
E4 = np.array([cc.XW1, 0.0, CAP_Z0 + 2.7])                                 # mouth of the cap (fixed to the hip bracket)

def chord(p, q, x0, z0, ang):
    """Distance from p to q after p is turned by ang degrees (+ = raising / swinging outward) about the y axis through (x0, z0)."""
    a = math.radians(ang)
    dx, dz = p[0] - x0, p[2] - z0
    pr = np.array([x0 + dx * math.cos(a) - dz * math.sin(a), p[1], z0 + dx * math.sin(a) + dz * math.cos(a)])
    return float(np.linalg.norm(pr - q))

def lead_points(ba, bk):
    """Corner points and radii of the bus lead; ba and bk are the sizes of the slack bows at the ankle and the knee."""
    zv = (CH_V[0] + CH_V[1]) / 2
    xq = E2[0] + 4.2                                                       # the lead comes up between the duct's end and the foot servo
    uq = (xq - COXA + zv * math.sin(math.radians(A))) / math.cos(math.radians(A))
    cq_ = lp(uq, 0, zv)
    e1 = E1 + [0, 0, 1.5]
    q0 = np.array([xq, 0, cq_[2] - 7.0])
    belly = (e1 + q0) / 2 + [-ba, 0, 0]
    k0, k1 = lp(DUCT_U[0] - 1.5, 0, zv), E4 + [2.2, 0, 0.5]
    arch = (k0 + k1) / 2 + [0, 0, bk]
    pts = [(XA - W / 2 - PLUG, 0, SOCK_Z), (E1[0], 0, SOCK_Z), e1, belly, q0, cq_, k0, arch, k1, (0, 0, k1[2]), (0, 0, CAP_Z1 + 8.0),
           (-17.5, 3.0, CAP_Z1 + 8.0), (-17.5, 3.0, cc.BZ + 1.6 + R_BUS)]
    rad = [0, 2.6, 5.0, 7.0, 6.0, 3.0, 5.0, 8.0, 5.0, 3.0, 6.0, 6.0, 0]
    names = ["", "at the plug, in the spine", "leaving the spine", "ankle slack bow", "beside the foot servo", "turning into the duct", "leaving the duct",
             "knee slack bow", "entering the cap", "turning up inside the cap", "above the hip", "over the board", ""]
    return [np.asarray(p, float) for p in pts], rad, names

def leads(sa, sk):
    """Bus and switch lead centre lines with the ankle and knee slack bows sized to give free lengths sa and sk."""
    ba = bk = 8.0
    for _ in range(3):
        for which in (0, 1):
            lo, hi = 0.0, 30.0
            for _ in range(24):
                mid = (lo + hi) / 2
                pts, rad, _n = lead_points(mid if which == 0 else ba, mid if which == 1 else bk)
                r, _t = runs(fillet_path(pts, rad)[0])
                if r[which] < (sa, sk)[which]:
                    lo = mid
                else:
                    hi = mid
            if which == 0:
                ba = (lo + hi) / 2
            else:
                bk = (lo + hi) / 2
    pts, rad, names = lead_points(ba, bk)
    bus, rmin, rw = fillet_path(pts, rad)
    x1 = XA - BH - REC - SW[2]
    spts = [np.array([x1 - 2.0, DY_SW, ZS]), np.array([E1[0] + 1.4, DY_SW, ZS])] + [p + [1.4 if i == 2 else 0, DY_SW, 0] for i, p in enumerate(pts) if i >= 2]
    spts[-1] = spts[-1] + [0, 0, R_SW - R_BUS]
    swl, rmin2, rw2 = fillet_path(spts, [0, 2.5] + rad[2:])
    snames = ["", "at the switch, in the spine"] + names[2:]
    return dict(bus=bus, swl=swl, tight=(rmin, names[rw]) if rmin <= rmin2 else (rmin2, snames[rw2]), bows=(ba, bk))

def cut_at(Q, test):
    for i, p in enumerate(Q):
        if test(p):
            return Q[:i + 1]
    return Q

# ---------------------------------------------------------------- checks
def bbx(s):
    b = s.val().BoundingBox()
    return b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax

def vol(a, b):
    A_, B_ = bbx(a), bbx(b)
    if A_[0] > B_[1] or B_[0] > A_[1] or A_[2] > B_[3] or B_[2] > A_[3] or A_[4] > B_[5] or B_[4] > A_[5]:
        return 0.0
    return cc.vol(a, b)

def turn(sol, knee=0.0, ankle=0.0, foot=True):
    if foot and ankle:
        sol = sol.rotate((XA, 0, ZA), (XA, 1, ZA), -ankle)
    return sol.rotate((COXA, 0, KZ), (COXA, 1, KZ), -knee) if knee else sol

def body_in_leg_frame(sol):                # the chassis as seen from the front left leg held straight out
    return sol.translate((-XH, -YH, 0)).rotate((0, 0, 0), (0, 0, 1), -90)

def clear_range(movers, static, lim=120, step=5):
    """Largest stretch of angles around the drawn pose without a clash. movers(angle) -> [(name, solid)]."""
    def hit(a):
        for n, m in movers(a):
            for sn, ss in static:
                if vol(m, ss) > 0.5:
                    return f"{n} meets {sn}"
        return None
    out = []
    for sgn in (-1, 1):
        ok, why = 0, f"not checked past {lim}"
        for a in range(step, lim + 1, step):
            h = hit(sgn * a)
            if h:
                why = h
                break
            ok = sgn * a
        out += [ok, why]
    return out

def joint_ranges(leg, body):
    """leg: dict with link, foot, shin parts (list of names), and the fixed parts. Returns knee and ankle clear ranges."""
    fixed = [(n, leg[n]) for n in ("coxa", "cap", "knee", "hip") if n in leg] + body
    shin_names = leg["_shin"]
    knee = clear_range(lambda a: [("link", turn(leg["link"], a, foot=False))] + [(n, turn(leg[n], a)) for n in shin_names], fixed)
    ankle = clear_range(lambda a: [(n, turn(leg[n], 0, a)) for n in shin_names], fixed + [("link", leg["link"])])
    return knee, ankle

def swing_check(leg, body):
    out = {}
    for sw in (-90, -75, -60, -45, -30, 0, 30, 45, 60, 75, 90):
        hits = []
        for a in [n for n in ("coxa", "cap", "knee", "link") if n in leg] + leg["_shin"]:
            m = cc.front_left(leg[a], sw)
            for b, bs in body:
                if vol(m, bs) > 0.5:
                    hits.append(f"{a}/{b}")
        out[sw] = hits
    return out

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    hh, hk, hf = cc.horns()
    s = dict(hip=cc.servo_hip(), knee=cc.servo_side(COXA, KZ), foot=cc.servo_side(XA, ZA), horn_hip=hh, horn_knee=hk, horn_foot=hf, coxa=cc.coxa(), cap=cap(),
             link=link(), socket=socket(), rail=rail(), slider=slider(), boot=cc.boot(), sw=switch(), sw_pin=switch_pin(), plug=plug(), screw=cross_screw())
    base = dict(hip=s["hip"], knee=s["knee"], foot=s["foot"], coxa=s["coxa"], link=cc.link(), shin=cc.shin().union(cc.rail_shin()), boot=s["boot"], _shin=["foot", "shin", "boot"])
    mine = dict(s, socket=s["socket"].union(s["rail"]), _shin=["foot", "socket", "slider", "boot"])
    body_robot = [("tub", cc.tub()), ("deck", cc.deck()), ("board", cc.board())]
    body_leg = [(n, body_in_leg_frame(b)) for n, b in body_robot]

    # --- sizes and weights
    g = lambda sol: sol.val().Volume() / 1000 * 1.01
    parts = [("coxa", "hip-to-knee bracket (baseline, unchanged)", s["coxa"]), ("cap", "lead cap on the bracket", s["cap"]), ("link", "knee-to-foot bracket with duct", s["link"]),
             ("socket", "foot piece with guide, spine and rail", mine["socket"]), ("slider", "sprung lower shin", s["slider"])]
    print(f"ankle ({XA:.1f}, {ZA:.1f}); floor {-FLOOR:.1f} below the hip servo's underside; ankle to floor {cc.TIB:.0f} with the foot in the air, {cc.TIB - TRAVEL:.0f} on the stop")
    leg_g = 0.0
    for n, what, sol in parts:
        b = bbx(sol)
        leg_g += g(sol)
        print(f"  {n:7s} {g(sol):5.1f} g nylon   {b[1] - b[0]:.0f} x {b[3] - b[2]:.0f} x {b[5] - b[4]:.0f} mm   {what}")
    base_g = g(cc.coxa()) + g(cc.link()) + g(cc.shin())
    base_rail = g(cc.rail_shin())
    print(f"  printed leg {leg_g:.1f} g solid nylon in 5 parts, rail included; baseline {base_g:.1f} g in 3 parts without its rail, {base_g + base_rail:.1f} g with it: "
          f"{leg_g - base_g - base_rail:+.1f} g per leg")
    for n, bsol in (("link", cc.link()), ("foot piece + rail", cc.shin().union(cc.rail_shin()))):
        print(f"    baseline {n}: {g(bsol):.1f} g")
    chassis_g = g(cc.tub()) + g(cc.deck())
    print(f"  whole robot: printed {chassis_g + 4 * leg_g:.0f} g in {2 + 4 * 5} parts (baseline {chassis_g + 4 * base_g:.0f} g in 14), 12 servos {12 * cc.SERVO_G:.0f} g; "
          f"about 2.5 g of bought parts per leg on top (spring, switch, M3 screw and nut: ASSUMED weights)")
    bbs = [bbx(s[n]) for n in ("hip", "coxa", "cap", "knee", "link", "foot", "socket", "rail", "slider", "boot")]
    lo, hi = np.min([[b[0], b[2], b[4]] for b in bbs], 0), np.max([[b[1], b[3], b[5]] for b in bbs], 0)
    a = math.radians(cc.SPLAY)
    fx, fy = XH + XA * math.sin(a), YH + XA * math.cos(a)
    print(f"one leg, drawn pose: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2] - lo[2]:.0f} mm; top of the link {hi[2] - FLOOR:.0f} mm above the floor (baseline the same), "
          f"top of the cap {CAP_Z1 - FLOOR:.0f}, top of the board {cc.BZ + 1.6 - FLOOR:.0f}")
    print(f"robot unchanged from the baseline: chassis {2 * cc.XE:.0f} x {2 * (YH + OFF):.0f} mm, feet {2 * fx:.0f} x {2 * fy:.0f} mm apart, belly {-3 - FLOOR:.0f} mm above the floor")
    print(f"guide {GXN + GXP:.1f} x {2 * GY:.1f} mm outside (baseline leg 14 x 14); rail face {GXP - cc.COL:.1f} mm further out and rail {RZ0 - cc.RZ0:.1f} mm higher than the baseline's; "
          f"spine stands {XA - W / 2 - c - 3.0 - SPX0:.1f} mm proud of the sleeve")

    # --- spring and switch
    tn = math.tan(math.radians(RAMP))
    t_trip, t_flat = T0 + SW_PT / tn, T0 + DEP / tn
    f_trip = PRELOAD + SP_K * t_trip + SW_OF * tn
    f_stop = PRELOAD + SP_K * TRAVEL
    x_stand = (F_STAND - PRELOAD) / SP_K
    energy = PRELOAD * TRAVEL + 0.5 * SP_K * TRAVEL ** 2
    tau = 8 * f_stop * (SP_OD - SP_D) / (math.pi * SP_D ** 3)
    print(f"spring {SP_D} wire x {SP_OD:.0f} OD x {SP_L0:.0f} free, {SP_N:.0f} active coils: rate {SP_K:.2f} N/mm (formula); installed {SP_LI:.1f} long = {PRELOAD:.1f} N preload; "
          f"{f_stop:.1f} N at the stop after {TRAVEL:.0f} mm; solid at {(SP_N + 2) * SP_D:.0f} mm, shortest in use {SP_LI - TRAVEL:.1f}; wire stress {tau:.0f} MPa uncorrected")
    print(f"loads: {ROBOT_KG} kg x 9.81 = {ROBOT_KG * 9.81:.1f} N; trot, two feet down: {F_TROT:.2f} N per foot; standing on four: {F_STAND:.2f} N per foot")
    print(f"  standing on four: {'on the stop' if x_stand >= TRAVEL else f'spring {x_stand:.1f} mm in, {TRAVEL - x_stand:.1f} mm short of the stop'}; "
          f"trot: {'on the stop, the stop carries ' + format(F_TROT - f_stop, '.1f') + ' N' if F_TROT > f_stop else 'floating'}; "
          f"energy taken before the stop {energy:.1f} mJ = a 100 g foot (ASSUMED) arriving at {math.sqrt(2 * energy / 1000 / 0.1):.2f} m/s")
    print(f"switch (D2HW size {SW[0]} x {SW[1]} x {SW[2]}): pin at z {ZS - FLOOR:.1f} mm above the floor, {BT - ZS:.1f} mm below the bar's top, pointing outward from a pocket under the foot servo")
    print(f"  ramp {RAMP:.0f} deg: closes after {t_trip:.1f} mm of travel at {f_trip:.1f} N ({PRELOAD:.1f} preload + {SP_K * t_trip:.1f} spring + {SW_OF * tn:.2f} switch) = "
          f"{100 * f_trip / F_STAND:.0f}% of a foot's share on four feet, {100 * f_trip / F_TROT:.0f}% in a trot; opens again at {t_trip - SW_MD / tn:.1f} mm")
    print(f"  pin fully on the flat after {t_flat:.1f} mm, pushed in {DEP:.1f} mm = {DEP - SW_PT:.1f} mm of its {SW_OT:.1f} mm over-travel; the remaining {TRAVEL - t_flat:.1f} mm of travel slides past it")
    print(f"  tolerance: switch +-{SW_TOL} and bar play +-{GAP} move the closing point by +-{(SW_TOL + GAP) / tn:.1f} mm of travel: {t_trip - (SW_TOL + GAP) / tn:.1f} to {t_trip + (SW_TOL + GAP) / tn:.1f} mm, "
          f"force {f_trip - SP_K * (SW_TOL + GAP) / tn:.1f} to {f_trip + SP_K * (SW_TOL + GAP) / tn:.1f} N")
    eng, arm = PZ0 - GB, GB - FLOOR
    r1, r2 = (arm + eng) / eng, arm / eng
    drag = MU * (r1 + r2)
    print(f"slide: bar {BAR:.0f} mm square in a {2 * BH:.1f} mm bore, {BT - GB:.1f} mm of it in the guide ({eng:.1f} mm below the switch window); "
          f"turning play +-{math.degrees(2 * GAP / BAR):.1f} deg; held in by an M3 cross screw in a {TRAVEL + 3.7:.1f} mm slot")
    print(f"  side load at the tip, {arm:.0f} mm below the guide: bore reactions {r1:.2f} and {r2:.2f} x the load, drag {drag:.2f} x the load at friction {MU}; "
          f"the slide locks when the floor force is more than {math.degrees(math.atan(1 / drag)):.0f} deg off the shin's axis")
    print(f"  example: 5 N sideways on the tip -> {5 * r1:.1f} N and {5 * r2:.1f} N on the bore, {5 * drag:.1f} N of drag. The rail is on the unsprung foot piece: a tool's side load never reaches the slide,")
    print(f"  but the tip moves up to {TRAVEL:.0f} mm past a tool on the rail when the foot is loaded")

    # --- clashes
    names = ("hip", "horn_hip", "coxa", "cap", "knee", "horn_knee", "link", "foot", "horn_foot", "socket", "rail", "slider", "boot", "sw", "plug", "screw")
    touching = ({"socket", "rail"}, {"slider", "boot"})
    bad = []
    for i, a_ in enumerate(names):
        for b_ in names[i + 1:]:
            if {a_, b_} in touching:
                continue
            v = vol(s[a_], s[b_])
            if v > 0.3:
                bad.append((a_, b_, round(v, 1)))
    for b_ in ("socket", "sw", "screw"):
        v = vol(slider(TRAVEL), s[b_])
        if v > 0.3:
            bad.append(("slider at full travel", b_, round(v, 1)))
    v = vol(cc.boot().translate((0, 0, TRAVEL)), s["socket"])
    if v > 0.3:
        bad.append(("boot at full travel", "socket", round(v, 1)))
    print("clashes in the drawn pose, slider out and in:", bad if bad else "none")
    kn, an = joint_ranges(mine, body_leg)
    kb, ab = joint_ranges(base, body_leg)
    print(f"knee clear {kn[0]:+d} to {kn[2]:+d} deg ({kn[1]}; {kn[3]}); baseline {kb[0]:+d} to {kb[2]:+d} ({kb[1]}; {kb[3]})")
    print(f"ankle clear {an[0]:+d} to {an[2]:+d} deg ({an[1]}; {an[3]}); baseline {ab[0]:+d} to {ab[2]:+d} ({ab[1]}; {ab[3]})")
    print("  (5 deg steps, hip straight out, one joint moved at a time, leads not included)")

    # --- leads
    wa = (max(-WORK, an[0]), min(WORK, an[2]))
    wk = (max(-WORK, kn[0]), min(WORK, kn[2]))
    ca = [chord(E1, E2, XA, ZA, t) for t in np.arange(wa[0], wa[1] + 0.1, 1.0)]
    ck = [chord(E3, E4, COXA, KZ, t) for t in np.arange(wk[0], wk[1] + 0.1, 1.0)]
    sa, sk = max(ca) + 4.0, max(ck) + 4.0
    ld = leads(sa, sk)
    (ra, rk, rh), tot_bus = runs(ld["bus"])
    (_qa, _qk, _qh), tot_sw = runs(ld["swl"])
    print(f"leads: bus lead {tot_bus:.0f} mm from the foot servo's plug to the board (stock lead {STOCK_LEAD:.0f}), switch lead {tot_sw:.0f} mm")
    print(f"  in closed channels {tot_bus - ra - rk - rh:.0f} mm (spine, duct {DUCT_U[1] - DUCT_U[0]:.0f}, cap); in the open {ra:.0f} at the ankle, {rk:.0f} at the knee, {rh:.0f} from the hip axis to the board "
          f"= {100 * (ra + rk + rh) / tot_bus:.0f}%")
    print(f"  ankle: fixed points {min(ca):.0f} to {max(ca):.0f} mm apart over {wa[0]:+.0f}..{wa[1]:+.0f} deg, {chord(E1, E2, XA, ZA, 0):.0f} as drawn -> free length {sa:.0f}, slack bow {ld['bows'][0]:.0f} mm as drawn")
    print(f"  knee: fixed points {min(ck):.0f} to {max(ck):.0f} mm apart over {wk[0]:+.0f}..{wk[1]:+.0f} deg, {chord(E3, E4, COXA, KZ, 0):.0f} as drawn -> free length {sk:.0f}, slack bow {ld['bows'][1]:.0f} mm as drawn")
    print(f"  hip: the leads leave on the hip axis, so swinging the hip only twists them; tightest bend radius {ld['tight'][0]:.1f} mm, {ld['tight'][1]}")
    print(f"  top of the slack loops as drawn: {max(ld['bus'][:, 2]) + R_BUS - FLOOR:.0f} mm above the floor")
    if "check" in sys.argv:
        sm, sb = swing_check(mine, body_robot), swing_check(base, body_robot)
        for k, v in sm.items():
            print(f"  hip swing {k}: {', '.join(v) if v else 'clear'}; baseline: {', '.join(sb[k]) if sb[k] else 'clear'}")
        raise SystemExit

    # --- STEP
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _what, sol in parts:
        cq.exporters.export(sol, os.path.join(HERE, "step", f"sprung_shin_{n}.step"))

    # --- meshes
    files = {}
    def mesh(name, sol):
        vs, ts = sol.val().tessellate(0.03, 0.15)
        files[name] = os.path.join(TMP, f"lss_{name}.ply")
        lc.write_flat(files[name], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
    def tube(name, V, F):
        files[name] = os.path.join(TMP, f"lss_{name}.ply")
        lc.write_flat(files[name], V, F)
    for n, sol in s.items():
        mesh(n, sol)
    half = box(-500, 500, -500, 0, -500, 500)
    for n in ("socket", "rail", "slider", "boot", "foot", "sw", "plug"):
        mesh(n + "_c", s[n].cut(half))
    mesh("sw_pin_in", switch_pin(DEP))
    near = box(-500, 500, -500, -R_BUS - 0.5, -500, 500)                       # for the lead picture: the near half of each bracket is shown see-through
    for n in ("coxa", "cap", "link", "socket"):
        mesh(n + "_n", s[n].intersect(near))
        mesh(n + "_f", s[n].cut(near))
    keep = box(XH - 28, cc.XE + 0.01, 4, 60, -20, 90)                          # a corner of the chassis, for context
    for n, b in body_robot:
        mesh(n, b.intersect(keep))
    tube("spring", *spring_mesh(0.0))
    tube("spring_in", *spring_mesh(TRAVEL))
    for n, r in (("bus", R_BUS), ("swl", R_SW)):
        Q = ld[n]
        tube(n, *lc.tube_mesh(Q, r, n=12, sub=1))
        tube(n + "_leg", *lc.tube_mesh(cut_at(Q, lambda p: abs(p[0]) < 1.0 and p[2] > CAP_Z1 + 4.0), r, n=12, sub=1))
        tube(n + "_foot", *lc.tube_mesh(cut_at(Q, lambda p: p[2] > SZ1 + 4.0), r, n=12, sub=1))

    COL = dict(cc.COLOURS, cap="#f4bb62", socket=cc.COLOURS["shin"], rail=cc.COLOURS["rail_shin"], slider="#cdb8f2", sw="#2fa84f", sw_pin="#f2f2f0", plug="#efe9d8",
               screw="#c4c7cb", spring="#c4c7cb", bus="#e02020", swl="#1463ff")
    for n in list(files):
        for suf in ("_c", "_in", "_leg", "_foot", "_n", "_f"):
            if n.endswith(suf) and n[:-len(suf)] in COL:
                COL[n] = COL[n[:-len(suf)]]
    lc.ROUGH.update(screw=0.12, spring=0.12, spring_in=0.12, bus=0.35, swl=0.35, bus_leg=0.35, swl_leg=0.35, bus_foot=0.35, swl_foot=0.35, boot_c=0.5, sw=0.3, sw_c=0.3)

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    SERVOS = ["hip", "horn_hip", "knee", "horn_knee", "foot", "horn_foot"]
    LEG = SERVOS + ["coxa", "cap", "link", "socket", "rail", "slider", "boot", "screw"]
    # 1: the leg, same view as the baseline's leg sheet
    t = (45, 0, 4)
    p1 = lc.shot("lss_1.png", files, [(n, None) for n in LEG + ["bus_leg", "swl_leg"]], cam=at(t, (0.45, -0.80, 0.34), 580), target=t, fov=24, colours=COL, floor=FLOOR, spp=spp)
    # 2: cut through the shin, foot in the air (left) and pressed onto its stop (right)
    DX = 50.0
    cut = []
    for dx, dz, spring_, pin_ in ((0.0, 0.0, "spring", "sw_pin"), (DX, -TRAVEL, "spring_in", "sw_pin_in")):
        cut += [(n, (dx, 0.0, dz)) for n in ("socket_c", "rail_c", "foot_c", "sw_c", "plug_c", "screw", "bus_foot", "swl_foot", spring_, pin_)]
        cut += [(n, (dx, 0.0, 0.0)) for n in ("slider_c", "boot_c")]
    t = (XA + DX / 2 - 3, 0, 6)
    p2 = lc.shot("lss_2.png", files, cut, cam=at(t, (-0.10, -1.0, 0.10), 360), target=t, fov=24, colours=COL, floor=FLOOR, spp=spp)
    # 3: the lead path
    Binv = np.array([[0, 1, 0, -YH], [-1, 0, 0, XH], [0, 0, 1, 0], [0, 0, 0, 1.0]])
    ghost = ("coxa_n", "cap_n", "link_n", "socket_n")
    halves = [n + h for n in ("coxa", "cap", "link", "socket") for h in ("_n", "_f")]
    t = (30, 2, 8)
    mat0 = lc.mat                                                              # a lighter see-through than the helper's own, for this picture only
    lc.mat = lambda name, colours, ghost=(): {"type": "mask", "opacity": 0.12, "bsdf": lc.plastic(colours[name], 0.26)} if name in ghost else mat0(name, colours, ghost)
    p3 = lc.shot("lss_3.png", files, [(n, None) for n in SERVOS + halves + ["rail", "slider", "boot", "screw", "sw", "sw_pin", "plug", "bus", "swl"]] + [(n, Binv) for n in ("tub", "deck", "board")],
                 cam=at(t, (-0.22, -0.90, 0.38), 480), target=t, fov=24, colours=COL, ghost=ghost, floor=FLOOR, spp=spp)
    lc.mat = mat0
    # 4: pulled apart
    up = dict(hip=(0, 0, 0), horn_hip=(0, 0, 0), coxa=(26, 0, 0), cap=(14, 0, 34), knee=(26, 0, 50), horn_knee=(26, 0, 50), link=(40, -62, 30), foot=(70, 0, 44),
              horn_foot=(70, 0, 44), plug=(58, 0, 44), socket=(70, 0, -4), rail=(70, 0, -4), sw=(46, 0, -14), sw_pin=(46, 0, -14), screw=(70, -24, -4),
              spring=(106, 0, 30), slider=(106, 0, 4), boot=(106, 0, -14))
    t = (88, -10, 12)
    p4 = lc.shot("lss_4.png", files, [(n, v) for n, v in up.items()], cam=at(t, (0.45, -0.80, 0.34), 840), target=t, fov=24, colours=COL, floor=FLOOR - 14.5, spp=spp)
    lc.sheet(os.path.join(HERE, "leg_sprung_shin.png"), "Variant: a sprung shin that feels the floor and hides its leads",
             [f"The lower shin slides {TRAVEL:.0f} mm in the foot piece on a {SP_D} x {SP_OD:.0f} x {SP_L0:.0f} mm spring ({SP_K:.2f} N/mm, {PRELOAD:.1f} N preload). A ramp on it closes a sealed micro switch "
              f"(Omron D2HW size) after {t_trip:.1f} mm, at {f_trip:.1f} N.",
              f"A {ROBOT_KG} kg robot puts {F_TROT:.1f} N on a foot in a trot and {F_STAND:.1f} N standing; the slide is on its stop above {f_stop:.1f} N. Printed leg {leg_g:.0f} g (baseline {base_g + base_rail:.0f} g). "
              f"Socket positions, switch and spring data are assumed."],
             [(p1, "One leg, review colours, same view as the baseline\nNew: cap on the hip bracket, duct under the link's hood, sprung shin. Leads show at the joints."),
              (p2, f"Cut through the shin: foot in the air, and pressed {TRAVEL:.0f} mm onto its stop\nThe spring sits inside the bar. A ramp pushes the switch pin sideways, so the switch carries no foot load."),
              (p3, f"Lead path (near half of the brackets and foot piece see-through)\nBus lead {tot_bus:.0f} mm, switch lead {tot_sw:.0f} mm. Only {100 - 100 * (ra + rk + rh) / tot_bus:.0f}% is inside; slack bows at ankle, knee and hip are open."),
              (p4, "Pulled apart\nFive printed parts per leg (baseline three) plus spring, switch, cross screw and rubber tip.")],
             [("hip-to-knee bracket", COL["coxa"]), ("its lead cap", COL["cap"]), ("knee-to-foot bracket", COL["link"]), ("foot piece", COL["socket"]), ("sprung shin", COL["slider"]),
              ("tool rail", COL["rail"]), ("switch", COL["sw"]), ("bus lead", COL["bus"]), ("switch lead", COL["swl"]), ("spring, screw, discs", COL["spring"]), ("servos", COL["hip"])], cols=2)
    print("sheet written")
