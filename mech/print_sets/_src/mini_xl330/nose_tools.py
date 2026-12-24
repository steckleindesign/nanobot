"""Nose-rail tools shared by the three `mini` print sets (2026-12-24 tool set change). The SAME file is copied into
_src/mini_xl330, _src/mini_mg92b and _src/mini_lx16a; only the numbers handed to NT() differ.

Three tools for the house dovetail rail on the nose (9 mm root, 14 mm face, 4 mm deep, one M3 lock into the rail's nut), one at a time:
  gripper_chassis  body + finger + finger cap, one MG92B (shaft DOWN, in from below, ears on two M2 into nuts in slots);
                   fixed jaw on the right, moving jaw on the servo's single-arm horn, clamped between finger and cap by two M2x6 and nuts
                   (the owner's proven femur fit: horn arm in a pocket, 0.3 mm clearance), the horn's own screw reached from below.
  scoop            dustpan, floor tilted 10 deg, lip on the floor when the robot squats.
  mop_chassis      pad plate ahead of the nose with a ski tip; hook-and-loop tape and a microfibre pad under it (bought).
RAIL FRAME used here: x forward from the face the rail stands on, y left, z up from the rail's LOWER end.
The gripper and the scoop work in the SQUAT stance (body lowered by SQ, feet where they are); the mop works in the walking stance."""
import math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull

RAIL_R, RAIL_F, RAIL_D, RG = 9.0, 14.0, 4.0, 0.25      # house rail and the slot's clearance
BPX = 7.5                                              # back plate thickness (3.25 mm of plastic behind the slot)
BPY = 10.5                                             # back plate half width (3.25 mm beside the slot)
CAPT = 2.4                                             # stop over the rail's top end
R2, R3 = 1.2, 1.7
# MG92B, measured by the owner
mL, mW, mH, mEO, mET, mED, mOFF, mHOLE = 22.5, 12.0, 25.0, 4.25, 2.0, 2.5, 5.0, 28.0
HUB_R, HUB_T, ARM_T, ARM_L, ARM_W0, ARM_W1, ARM_UP = 3.5, 5.0, 2.0, 16.5, 6.0, 3.5, 7.0   # single-arm horn; ARM_UP ASSUMED
CAS_R, CAS_H = 5.9, 4.0
c = 0.3
YS0 = 5.5                                              # servo's right side in the rail frame (its rear end is NT.XS0)
PY = YS0 + mW / 2                                      # finger pivot = shaft, at (NT.PX, PY)
JAW0, JAW1 = 6.0, 32.0                                 # moving jaw, from / to, ahead of the pivot
JIN, JT = 3.5, 3.2                                     # jaw face inboard of the pivot line, jaw thickness
BRICK_W = 16.0
FY0, FY1 = -BRICK_W / 2 - 4.5, -BRICK_W / 2            # fixed jaw (4.5 thick)
PLT, POCK = 4.4, 2.15                                  # finger plate, horn pocket in it (2.25 left under the arm, 1.6 under the hub's end)
CAPF = 2.2                                             # finger cap
CLX, CLY = 12.0, 6.2                                   # clamp screws beside the horn arm
FR0, FR1 = mED + mET, 16.0                             # servo frame, above the shaft face: ears' seat to top
SCW, SCD, SCT, TILT = 32.0, 46.0, 2.2, 10.0            # scoop: half width, lip from the rail face, floor thickness, tilt
SCB, SCX = 17.0, 17.0                                  # scoop: half width at the back, where the full width starts
RKF = 45.0                                             # rake scoop: guide fence ahead of the lip on the right
RKFT, RKWH, RKZ0 = 1.6, 11.0, 3.6                 # rake scoop: tray floor thickness, wall top and the blade's underside above the squat floor
RKA, RKL, RKT, RKB0, RKH, RKHI = 2.6, 67.0, 3.2, 9.0, 6.0, 3.5      # rake: pivot ahead of the lip, blade length, thickness, where it starts, hook length, hook inset from the tip
MPW, MP0, MP1, MPT = 32.0, 9.0, 44.0, 2.4              # mop plate: half width, from / to, thickness


def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def zc(x, y, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))

def xc(y, z, r, x0, x1):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))

def ext(poly, y0, y1):               # polygon in x-z, from y0 to y1
    return cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in poly]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def extz(poly, z0, z1):
    return cq.Workplane("XY").polyline([tuple(map(float, p)) for p in poly]).close().extrude(z1 - z0).translate((0, 0, z0))

def circ(x, y, r, n=40):
    return [(x + r * math.cos(t), y + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n, endpoint=False)]

def hull(*P):
    P = np.vstack([np.array(p, float).reshape(-1, 2) for p in P])
    return P[ConvexHull(P).vertices]

def hexz(x, y, z0, z1, af):
    return cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).translate((x, y, z0))

def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0



class NT:
    """RL rail length, ZL lock screw above the rail's lower end, H floor below the rail's lower end in the WALKING stance,
    SQ how far the body squats, NUTX far face of the rail's nut behind the rail face, PAD mop pad thickness (ASSUMED),
    CAP stop over the rail top (needs free room above the rail), NECK_X how far ahead of the rail face the chassis stands
    proud beside the rail (hip cradles): up to there every tool stays inside the back plate's width."""
    def __init__(s, RL, ZL, H, SQ=10.0, NUTX=4.0, PAD=3.0, CAP=True, NECK_X=0.0, MOPCH=0.0):
        s.MOPCH = MOPCH                                # chamfer on the mop plate's front corners (where a front leg's tool comes close)
        s.RL, s.ZL, s.H, s.SQ, s.NUTX, s.PAD, s.CAP, s.NECK_X = RL, ZL, H, SQ, NUTX, PAD, CAP, NECK_X
        s.neck = NECK_X > 0.0
        s.x0 = max(BPX, NECK_X)                        # where a tool may grow wider than the back plate
        s.XS0 = s.x0 + 4.7                             # gripper servo's rear end
        s.PX = s.XS0 + mL - mOFF                       # finger pivot = shaft, at (PX, PY)
        s.zf = -H + SQ                                 # floor in the squat stance
        s.zw = -H                                      # floor in the walking stance
        s.jz0, s.jz1 = s.zf + 2.0, s.zf + 10.0         # jaws: 2 mm off the floor, 8 high (a brick's body is 9.6)
        s.zp0 = s.zf + 13.0                            # finger plate clears the studs (11.4)
        s.zp1 = s.zp0 + PLT
        s.cf = s.zp1 - 0.15 + ARM_UP                   # servo's shaft face (the case 'top'), facing down
        s.lock_len = min(L_ for L_ in (8, 10, 12, 16, 20) if L_ >= BPX + NUTX - 0.6)      # M3 length: head on the back plate to (nearly) the far face of the nut

    # ---- common back plate
    def back(s, y0=-BPY, y1=BPY, z0=None, z1=None):
        z0 = 0.0 if z0 is None else min(0.0, z0)
        top = s.RL + (CAPT + 0.2 if s.CAP else 0.0)
        z1 = top if z1 is None else max(top, z1)
        return box(0.0, BPX, y0, y1, z0, z1)

    def finish(s, p):                # slot for the rail and the lock hole, cut last
        g = RG
        pts = [(-0.5, RAIL_R / 2 + g), (RAIL_D + g, RAIL_F / 2 + g), (RAIL_D + g, -RAIL_F / 2 - g), (-0.5, -RAIL_R / 2 - g)]
        p = p.cut(extz(pts, -0.3, s.RL + 0.2))
        if s.neck:                                     # nothing wider than the back plate beside the chassis; the lock screw's head still sits on the back plate
            p = p.cut(box(-1, s.NECK_X, BPY + 0.01, 300, -300, 300)).cut(box(-1, s.NECK_X, -300, -BPY - 0.01, -300, 300))
            p = p.cut(xc(0, s.ZL, 3.1, BPX, s.x0 + 30.0))
        return p.cut(xc(0, s.ZL, R3, -1, BPX + 1))

    def rail(s):                     # the rail itself (for a set that has to add one)
        return extz([(-0.01, -RAIL_R / 2), (RAIL_D, -RAIL_F / 2), (RAIL_D, RAIL_F / 2), (-0.01, RAIL_R / 2)], 0.0, s.RL)

    def turn(s, sol, ang):           # the finger group turned about the pivot; + opens (towards +y)
        return sol.rotate((s.PX, PY, 0), (s.PX, PY, 1), ang)

    def lock_rod(s, L=60.0):         # M3 pan head and the driver behind it
        return xc(0, s.ZL, 2.9, BPX, BPX + 2.2).union(xc(0, s.ZL, 1.7, BPX + 2.2, BPX + L))

    def lock_screw(s):
        return xc(0, s.ZL, 2.75, BPX, BPX + 2.0).union(xc(0, s.ZL, 1.5, BPX - s.lock_len, BPX))

    # ---- gripper_chassis
    def servo(s):
        cf = s.cf
        b = box(s.XS0, s.XS0 + mL, YS0, YS0 + mW, cf, cf + mH)
        e = box(s.XS0 - mEO, s.XS0 + mL + mEO, YS0, YS0 + mW, cf + mED, cf + mED + mET)
        return b.union(e).union(zc(s.PX, PY, CAS_R, cf - CAS_H, cf))

    def arm_poly(s, g=0.0):
        tip = ARM_L - ARM_W1 / 2
        return hull(circ(0, 0, HUB_R + g), [(0, ARM_W0 / 2 + g), (0, -ARM_W0 / 2 - g)], circ(tip, 0, ARM_W1 / 2 + g))

    def horn(s):                     # at finger angle 0: arm pointing forward
        cf = s.cf
        h = zc(0, 0, HUB_R, cf - ARM_UP - ARM_T - 0.5, cf - ARM_UP - ARM_T - 0.5 + HUB_T).union(extz(s.arm_poly(), cf - ARM_UP - ARM_T, cf - ARM_UP))
        return h.translate((s.PX, PY, 0))

    def ear_x(s):
        mid = s.XS0 + mL / 2
        return (mid - mHOLE / 2, mid + mHOLE / 2)

    def gripper_body(s):
        cf = s.cf
        f0, f1 = cf + FR0, cf + FR1
        e0, e1 = s.ear_x()
        xf = e1 + 2.15 + 1.8
        y0, y1 = YS0 - c - 2.0, YS0 + mW + c + 2.0
        zb0 = min(0.0, f0)
        if s.neck:                                     # narrow shoe and spacer beside the chassis, then a cross plate
            p = s.back(-BPY, BPY, zb0, f1).union(box(BPX - 0.1, s.x0 + 3.0, -BPY, BPY, zb0, f1)).union(box(s.x0, s.x0 + 3.0, FY0, y1, zb0, f1))
            xw = s.x0
        else:
            p = s.back(FY0, y1, zb0, f1)
            xw = 2.0
        p = p.cut(box(-1, s.x0 + 4.0, BPY, y1 + 1, f1, f1 + 50))                                       # lead: from the servo's top back over the body, beside the stop cap
        p = p.union(box(s.x0 - 0.1, xf, y0, y1, f0, f1))
        p = p.cut(box(s.XS0 - c, s.XS0 + mL + c, YS0 - c, YS0 + mW + c, f0 - 1, f1 + 1))               # servo, in from below
        for x, x0, x1 in ((e0, e0 - 2.15, s.XS0 - c + 0.01), (e1, s.XS0 + mL + c - 0.01, e1 + 2.15)):
            p = p.cut(zc(x, PY, R2, f0 - 1, f0 + 7.0))                                                 # ear screws M2x8 from below
            p = p.cut(box(x0, x1, PY - 2.15, y1 + 1, f0 + 3.5, f0 + 5.4))                              # nut slots, in from the left; the servo's end keeps the nut in
        # fixed jaw: a web from the back (or cross) plate down to the floor
        web = ext(hull([(xw, zb0), (s.x0 + (3.0 if s.neck else 0.0), zb0), (s.x0 + (3.0 if s.neck else 0.0), zb0 + 14.0), (s.PX - 4.0, s.jz0), (s.PX + JAW1, s.jz0), (s.PX + JAW1, s.jz1), (s.PX - 4.0, s.jz1)]), FY0, FY1)
        return s.finish(p.union(web))

    def gripper_finger(s):           # at angle 0: closed on a 16 mm brick, jaw faces parallel
        out = hull(circ(0, 0, 6.5), circ(CLX, CLY, 4.1), circ(CLX, -CLY, 4.1), [(JAW1, -JIN), (JAW1, -JIN + JT), (JAW0, -JIN)])
        f = extz(out, s.zp0, s.zp1).union(box(JAW0, JAW1, -JIN, -JIN + JT, s.jz0, s.zp0 + 0.1))
        f = f.cut(extz(s.arm_poly(c), s.zp1 - POCK, s.zp1 + 1))                                        # horn arm, in from above
        f = f.cut(zc(0, 0, HUB_R + c, s.zp1 - POCK - 0.65, s.zp1 + 1)).cut(zc(0, 0, 2.4, s.zp0 - 1, s.zp1))   # hub's end; horn screw from below
        for sy in (1, -1):
            f = f.cut(zc(CLX, sy * CLY, R2, s.zp0 - 1, s.zp1 + 1)).cut(hexz(CLX, sy * CLY, s.zp0 - 0.01, s.zp0 + 2.4, 4.2))
        return f.translate((s.PX, PY, 0))

    def gripper_cap(s):
        k = extz(hull(circ(0, 0, 6.5), circ(CLX, CLY, 4.1), circ(CLX, -CLY, 4.1)), s.zp1, s.zp1 + CAPF).cut(zc(0, 0, HUB_R + c, s.zp1 - 1, s.zp1 + CAPF + 1))
        for sy in (1, -1):
            k = k.cut(zc(CLX, sy * CLY, R2, s.zp1 - 1, s.zp1 + CAPF + 1))
        return k.translate((s.PX, PY, 0))

    def gripper_screws(s):           # 2 ear screws (fixed) and 2 clamp screws (turn with the finger)
        e0, e1 = s.ear_x()
        fx = None
        for x in (e0, e1):
            k = zc(x, PY, 1.9, s.cf + mED - 1.5, s.cf + mED).union(zc(x, PY, 1.0, s.cf + mED, s.cf + mED + 8.0))
            fx = k if fx is None else fx.union(k)
        mvg = None
        for sy in (1, -1):
            k = zc(s.PX + CLX, PY + sy * CLY, 1.9, s.zp1 + CAPF, s.zp1 + CAPF + 1.5).union(zc(s.PX + CLX, PY + sy * CLY, 1.0, s.zp1 + CAPF - 6.0, s.zp1 + CAPF))
            mvg = k if mvg is None else mvg.union(k)
        return fx, mvg

    def brick_at(s, brick):          # a 2x4 brick on the squat floor between the jaws, long side fore and aft
        return brick.translate((s.PX + 15.0, 0.0, s.zf))

    def tip_gap(s, ang):             # between the jaw faces at the moving jaw's tip
        a = math.radians(ang)
        y = PY + JAW1 * math.sin(a) - JIN * math.cos(a)
        return y - FY1

    def grip_check(s, brick):
        """-> dict: angle closed on the brick, shut angle, widest clear opening and its gap, what the brick touches at rest"""
        body, srv, fin, cap, horn = s.gripper_body(), s.servo(), s.gripper_finger(), s.gripper_cap(), s.horn()
        fx, mvg = s.gripper_screws()
        B = s.brick_at(brick)
        grp = fin.union(cap).union(horn).union(mvg)
        fixed = body.union(srv).union(fx)
        touch = lambda q, what: vol(s.turn(grp, q), what) > 0.05
        lo, hi = -40.0, 10.0                           # closed on the brick: bisect between through-the-brick and clear
        for _ in range(14):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if touch(mid, B) else (lo, mid)
        closed = hi
        shut = closed
        while shut > -60 and not touch(shut - 1.0, fixed):
            shut -= 1.0
        op = closed
        while op < 60 and not touch(op + 1.0, fixed):
            op += 1.0
        rest = vol(fixed, B)
        fixed_gap = abs(B.val().BoundingBox().ymin - FY1)
        return dict(closed=closed, shut=shut, open=op, gap_open=s.tip_gap(op), gap_closed=s.tip_gap(closed), brick_in_body=rest, fixed_gap=fixed_gap,
                    pinch=2.0 / (JAW1 / 10.0) * 9.81)

    # ---- scoop
    def zbot(s, x):
        return s.zf + 0.5 + (SCD - x) * math.tan(math.radians(TILT))

    def scoop(s):                    # a dustpan: narrow at the back (the hip brackets swing past its corners), full width at the lip
        zb, t = s.zbot, SCT
        wt = min(4.0, s.ZL - 4.5)                      # the back wall stops under the lock screw's head
        side = [(3.5, zb(3.5)), (SCD, zb(SCD)), (SCD, zb(SCD) + 1.0), (SCD - 5.0, zb(SCD - 5.0) + t + 5.0), (BPX, wt), (3.5, wt)]
        xi, dx = s.xin(), s.x0 - BPX                   # with a neck the pan starts ahead of it
        plan = [(3.5, -SCB), (3.5, SCB), (SCX + dx, SCW), (SCD + 1, SCW), (SCD + 1, -SCW), (SCX + dx, -SCW)]
        inner = [(xi, -SCB + 0.8), (xi, SCB - 0.8), (SCX + dx + 0.8, SCW - 2.0), (SCD + 2, SCW - 2.0), (SCD + 2, -SCW + 2.0), (SCX + dx + 0.8, -SCW + 2.0)]
        outer = ext(side, -SCW, SCW).intersect(extz(plan, -200, 200))
        above = ext([(xi, zb(xi) + t), (SCD - 1.6, zb(SCD - 1.6) + t), (SCD + 2, zb(SCD) + 1.0), (SCD + 2, 200), (xi, 200)], -SCW, SCW)
        pan = outer.cut(above.intersect(extz(inner, -200, 200)))
        return s.finish(s.back().union(pan))

    def scoop_inside(s):             # (width at the lip, width at the back, depth, back wall height) of the pan
        return 2 * SCW - 4.0, 2 * SCB - 1.6, SCD - s.xin(), min(4.0, s.ZL - 4.5) - s.zbot(s.xin()) - SCT

    def xin(s):                      # where the pan's inside starts
        return s.x0 + (2.0 if s.neck else 0.0)

    # ---- scoop with a raking finger (2026-12-24, after the owner's mech/scoop/scoop.py): the tray above plus an MG92B, shaft down,
    #      beside the tray's left front corner. Finger angle 0 = blade straight ahead (open), -90 = across the mouth just ahead of the lip,
    #      further = in over the tray's floor until the object sits against the back and right walls.
    def rk_pivot(s):
        return SCD + RKA, SCW + c + mW / 2

    def _rk(s, sol):                 # a gripper-frame solid moved to the rake's pivot
        px, py = s.rk_pivot()
        return sol.translate((px - s.PX, py - PY, 0))

    def rk_turn(s, sol, ang):
        px, py = s.rk_pivot()
        return sol.rotate((px, py, 0), (px, py, 1), ang)

    def rk_servo(s):
        return s._rk(s.servo())

    def rk_horn(s):
        return s._rk(s.horn())

    def rk_screws(s):
        fx, mvg = s.gripper_screws()
        return s._rk(fx), s._rk(mvg)

    def rk_tray(s):                  # flat tray (it lies on the floor in the squat stance) + frame for the finger's servo
        cf = s.cf
        f0, f1 = cf + FR0, cf + FR1
        e0, e1 = s.ear_x()
        xr, xf = e0 - 2.15 - 1.8, e1 + 2.15 + 1.8
        y0, y1 = YS0 - c - 2.0, YS0 + mW + c + 2.0
        fr = box(xr, xf, y0, y1, f0, f1)
        fr = fr.cut(box(s.XS0 - c, s.XS0 + mL + c, YS0 - c, YS0 + mW + c, f0 - 1, f1 + 1))                # servo, in from below
        for x, x0, x1 in ((e0, e0 - 2.15, s.XS0 - c + 0.01), (e1, s.XS0 + mL + c - 0.01, e1 + 2.15)):
            fr = fr.cut(zc(x, PY, R2, f0 - 1, f0 + 7.0))                                                # ear screws M2x8 from below
            fr = fr.cut(box(x0, x1, PY - 2.15, y1 + 1, f0 + 3.5, f0 + 5.4))                             # nut slots, in from the left
        fr = s._rk(fr)
        px, py = s.rk_pivot()
        xr, yi = xr + px - s.PX, py - mW / 2 - c - 2.0                                                   # frame's rear end and inner face (= the tray's left wall, outside)
        z0, zt, zw = s.zf + 0.5, s.zf + 0.5 + RKFT, s.zf + RKWH                                          # tray underside, floor top, wall top in the front half
        wt = min(4.0, s.ZL - 4.5)                                                                        # the back wall stops under the lock screw's head
        side = [(3.5, z0), (SCD, z0), (SCD, z0 + 0.6), (SCD - 5.0, zw), (26.0, zw), (BPX, wt), (3.5, wt)]
        plan = [(3.5, -SCB), (3.5, SCB), (SCX, SCW), (SCD + 1, SCW), (SCD + 1, -SCW), (SCX, -SCW)]
        inner = [(BPX, -SCB + 0.8), (BPX, SCB - 0.8), (SCX + 0.8, SCW - 2.0), (SCD + 2, SCW - 2.0), (SCD + 2, -SCW + 2.0), (SCX + 0.8, -SCW + 2.0)]
        pan = ext(side, -SCW, SCW).intersect(extz(plan, -200, 200))
        above = ext([(BPX, zt), (SCD - 2.5, zt), (SCD, z0 + 0.6), (SCD + 2, z0 + 0.6), (SCD + 2, 200), (BPX, 200)], -SCW, SCW)       # lip: 22 deg ramp down to a 0.6 mm edge
        pan = pan.cut(above.intersect(extz(inner, -200, 200)))
        pan = pan.cut(box(px - 9.6, SCD + 2, SCW - 2.01, SCW + 1, zt, 200))                              # the left wall ends where the finger's blade swings in over the floor
        web = box(xr, px - 17.0, yi, yi + 2.0, zw - 0.2, f0 + 0.1)                                # the left wall raised to the frame, behind the finger plate's sweep
        beam = extz([(BPX - 0.1, 3.5), (BPX - 0.1, BPY), (xr + 0.1, yi + 9.0), (xr + 0.1, yi)], f0, f1)  # from the back plate to the frame; the lead lies on it
        fence = box(SCD - 0.1, SCD + RKF, -SCW, -SCW + 2.0, z0, zw)                                      # the right wall runs on ahead of the lip: what the blade pushes sideways slides along it into the tray
        return s.finish(s.back().union(pan)).union(fr).union(web).union(beam).union(fence)

    def rk_finger(s, at=True):       # angle 0: blade straight ahead from the pivot; hook at the tip on the side it sweeps to
        out = hull(circ(0, 0, 6.5), circ(CLX, CLY, 4.1), circ(CLX, -CLY, 4.1))
        f = extz(out, s.zp0, s.zp1).union(box(RKB0, RKL, -RKT / 2, RKT / 2, s.zf + RKZ0, s.zp0 + 0.1))
        f = f.union(box(RKL - RKHI - RKT, RKL - RKHI, -RKT / 2 - RKH, -RKT / 2 + 0.1, s.zf + RKZ0, s.zf + 11.0))
        f = f.cut(extz(s.arm_poly(c), s.zp1 - POCK, s.zp1 + 1))
        f = f.cut(zc(0, 0, HUB_R + c, s.zp1 - POCK - 0.65, s.zp1 + 1)).cut(zc(0, 0, 2.4, s.zp0 - 1, s.zp1))
        for sy in (1, -1):
            f = f.cut(zc(CLX, sy * CLY, R2, s.zp0 - 1, s.zp1 + 1)).cut(hexz(CLX, sy * CLY, s.zp0 - 0.01, s.zp0 + 2.4, 4.2))
        return f.translate((*s.rk_pivot(), 0))

    def rk_cap(s):
        return s._rk(s.gripper_cap())

    def rk_blade(s):                 # the part of the finger that touches things (for the sweep check)
        b = box(RKB0, RKL, -RKT / 2, RKT / 2, s.zf + RKZ0, s.zp0 + 0.1).union(box(RKL - RKHI - RKT, RKL - RKHI, -RKT / 2 - RKH, -RKT / 2 + 0.1, s.zf + RKZ0, s.zf + 11.0))
        return b.translate((*s.rk_pivot(), 0))

    def rk_sweep(s, size, ahead, da=2.0, crosswise=False, amin=-135.0):
        """The finger closes from 0 deg on a 2x4 brick (a plain block `size` = length, width, height) lying with its middle `ahead` mm
        ahead of the lip on the squat floor. Kinematic: at each step the block is moved the shortest way out of the blade (preferring
        the way the blade travels, sliding along tray walls where it must) and may ride up to the tray floor's height over the lip.
        The stroke ends when the block can no longer get out of the way (held against the walls) or at amin.
        -> dict: rows (angle, block middle ahead of the lip, left of the middle, lift), end angle, end box, inside."""
        px, py = s.rk_pivot()
        blade, tray = s.rk_blade(), s.rk_tray()
        L_, W_, H_ = (size[1], size[0], size[2]) if crosswise else size
        lift_max = RKFT + 0.6
        P = [SCD + ahead, 0.0, 0.0]
        blk = lambda q: box(q[0] - L_ / 2, q[0] + L_ / 2, q[1] - W_ / 2, q[1] + W_ / 2, s.zf + q[2], s.zf + q[2] + H_)
        def settle(q):               # lift over lip and floor if that frees it from the tray; None if a wall is in the way
            q = list(q)
            while vol(tray, blk(q)) > 0.05:
                q[2] += 0.3
                if q[2] > lift_max:
                    return None
            return q
        rows, a, held = [], 0.0, False
        while a >= amin - 1e-6:
            F = s.rk_turn(blade, a)
            ar = math.radians(a)
            n = (math.sin(ar), -math.cos(ar))                                                          # the way the blade's points travel when closing
            it = 0
            while vol(F, blk(P)) > 0.05:
                best = None
                for k in (0, 1, -1, 2, -2, 3, -3):                                                     # straight ahead of the blade first, then up to 67 deg to either side
                    d = (n[0] * math.cos(k * 0.39) - n[1] * math.sin(k * 0.39), n[0] * math.sin(k * 0.39) + n[1] * math.cos(k * 0.39))
                    q = settle([P[0] + 0.5 * d[0], P[1] + 0.5 * d[1], P[2]])
                    if q is not None:
                        best = q
                        break
                it += 1
                if best is None or it > 60:
                    held = True
                    break
                P = best
            if held:
                a += da
                break
            if abs(a / 15.0 - round(a / 15.0)) < 1e-6:
                rows.append((a, round(P[0] - SCD, 1), round(P[1], 1), round(P[2], 1)))
            a -= da
        a = max(a, amin)
        end = (round(P[0] + L_ / 2 - SCD, 1), round(P[1] - W_ / 2, 1), round(P[1] + W_ / 2, 1), round(P[2], 1))
        inside = end[0] <= 0.0 and end[1] >= -SCW + 2.0 - 0.1 and end[2] <= SCW - 2.0 + 0.1 and vol(s.rk_turn(blade, a), blk(P)) < 0.06
        return dict(rows=rows, a_end=a, held=held, end=end, pos=(round(P[0] - SCD, 1), round(P[1], 1), round(P[2], 1)), inside=bool(inside))

    def rk_stroke(s, fixed, a_end, da=5.0):
        """The whole finger (blade, plate, cap, horn, clamp screws) against named solids (rail frame) from 0 to a_end. -> worst (name, mm3), lowest point above the squat floor"""
        grp = s.rk_finger().union(s.rk_cap()).union(s.rk_horn()).union(s.rk_screws()[1])
        worst, zlow, a = ("", 0.0), 1e9, 0.0
        while a >= a_end - 1e-6:
            F = s.rk_turn(grp, a)
            bb_ = F.val().BoundingBox()
            zlow = min(zlow, bb_.zmin - s.zf)
            for name, f_ in fixed.items():
                b2 = f_.val().BoundingBox()
                if b2.xmin > bb_.xmax or b2.xmax < bb_.xmin or b2.ymin > bb_.ymax or b2.ymax < bb_.ymin or b2.zmin > bb_.zmax or b2.zmax < bb_.zmin:
                    continue
                v = vol(F, f_)
                if v > worst[1]:
                    worst = (f"{name} at {a:.0f} deg", v)
            a -= da
        return worst, zlow

    # ---- mop_chassis
    def mop(s):
        b = s.zw + s.PAD
        m0 = max(MP0, s.NECK_X + 0.3)
        pl = ext([(m0, b), (MP1, b), (MP1 + 6.0, b + 3.5), (MP1 + 5.0, b + 3.5 + MPT), (MP1 - 0.6, b + MPT), (m0, b + MPT)], -MPW, MPW)
        if s.MOPCH > 0:
            k = s.MOPCH
            for sy in (1.0, -1.0):
                pl = pl.cut(extz([(MP1 + 6.1, sy * (MPW - 0.9 * k)), (MP1 + 6.1, sy * (MPW + 1)), (MP1 + 6.1 - k, sy * (MPW + 1)), (MP1 + 6.1 - k, sy * MPW)], -300, 300))
        p = s.back().union(pl)
        for y0, y1 in ((5.0, 8.6), (-8.6, -5.0)):
            p = p.union(ext([(0.4, 0.0), (BPX, 0.0), (m0 + 14.0, b + 1.0), (m0, b + 1.0)], y0, y1))
        p = p.union(box(m0, m0 + 3.0, -MPW, MPW, b, b + MPT + 4.0))                                     # rib along the rear edge
        return s.finish(p)

    def mop_pad(s):                  # bought: hook tape and microfibre pad, drawn as one slab
        b = s.zw
        return box(max(MP0, s.NECK_X + 0.3), MP1, -MPW, MPW, b, b + s.PAD)


# ---------------------------------------------------------------- picture helpers
def project(p, cam, tgt, fov, size):
    cam, tgt, p = np.asarray(cam, float), np.asarray(tgt, float), np.asarray(p, float)
    f = (tgt - cam) / np.linalg.norm(tgt - cam)
    r = np.cross(f, [0, 0, 1.0]); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    v = p - cam
    k = size[0] / 2 / math.tan(math.radians(fov) / 2)
    return size[0] / 2 + k * (v @ r) / (v @ f), size[1] / 2 - k * (v @ u) / (v @ f)

def label(img, font, text, anchor, where, fill="#161616"):
    """Boxed label at pixel `where` (its centre) with a leader line to pixel `anchor`."""
    from PIL import ImageDraw
    d = ImageDraw.Draw(img)
    w = d.textlength(text, font=font)
    h = font.size + 6
    x0, y0 = where[0] - w / 2 - 6, where[1] - h / 2 - 3
    x0 = min(max(4, x0), img.size[0] - w - 16)
    y0 = min(max(4, y0), img.size[1] - h - 10)
    cx, cy = x0 + w / 2 + 6, y0 + h / 2 + 3
    d.line((cx, cy, anchor[0], anchor[1]), fill="#c01060", width=3)
    d.ellipse((anchor[0] - 5, anchor[1] - 5, anchor[0] + 5, anchor[1] + 5), fill="#c01060")
    d.rectangle((x0, y0, x0 + w + 12, y0 + h + 6), fill="#fffdf6", outline="#c01060", width=2)
    d.text((x0 + 6, y0 + 4), text, fill=fill, font=font)
