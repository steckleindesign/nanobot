"""The starting tool set of 2026-12-24 (BRIEF_PRINT.md, "TOOL SET CHANGE") for the claw_basket print sets.
The same file is copied into the three claw_basket sets (xl330, lx16a, mg92b); each set passes its own sizes in a
config `c` (types.SimpleNamespace), so the tools are alike in idea and sized to each robot.

Six tools:  gripper_leg (the two claw front legs, the set's own parts)      basket (the set's own)
            gripper_chassis  nose rail: body + moving jaw, one MG92B-size micro servo, shaft DOWN, jaws near the floor
            scoop            nose rail: dustpan, lip near the floor
            mop_chassis      nose rail: pad plate ahead of the nose, hook-and-loop microfibre pad on the floor
            duster           rear shin rail: slotted tongue reaching out beyond the foot, takes a microfibre strip
            mop_leg          rear shin rail: pad plate beside the foot, pad level with the sole
Nose tools are in the CHASSIS frame (X forward, Y left, z as the set's chassis), shin tools in the SHIN frame (ankle
axis at the origin, stick along -z, floor at z = -TIB, rail on the +x face).

Config fields (mm):
  nose_socket()  the set's block for the nose rail, slot and M3 lock hole cut (chassis frame)
  NX, NXF, NY    nose face; front face and half width of that block
  NZ0            underside of the block
  STX0, STX1, STZ1   strut that hangs from the block: x from, x to, top (inside the block)
  FLOOR          floor, chassis z
  DKZ            top of nose and deck
  LEAD_END       [(x, y), ...] way of the chassis gripper's lead over the deck to the hole it goes down
  ARM_Z          near face of the micro servo's horn arm above the case top (as the set's own claw assumes)
  shin_socket()  the set's block for a rear shin rail (shin frame), slot and lock hole cut
  SXR, SXF, SZ0, SZ1  the rail's face, the block's outer face and z range;  TIB;  BOOT_R  foot radius near the floor
  JL             chassis gripper jaw length from the pivot
  SCW, SCD, SCH  scoop: half width, depth, wall height
  MW, MD         chassis mop plate: half width, depth
  DL             duster tongue length;  MLX1, MLW  leg mop plate: outer end, half width
  PAD            thickness of pad + hook-and-loop (ASSUMED 4)
  CLIP_Z, LEAD_X, YCL optional (this copy, MG92B set): underside of the lead clip; x where the lead crosses the nose top; y of the lead in the clip"""
import math
from types import SimpleNamespace as NS
import numpy as np
import cadquery as cq
from chassis_concept import box, rbox, zc, yc, xc

mL, mW, mH, mEO, mET, mED, mOFF, mEH = 22.5, 12.0, 25.0, 4.25, 2.0, 2.5, 5.0, 2.75   # MG92B as measured by the owner
M2 = 1.2
GAP = 16.2                           # jaws shut: 0.2 mm each side of a 15.8 mm brick; the servo closes that
JT, JH = 5.0, 7.5                    # jaw thickness, height
JZ = 3.5                             # underside of the jaws above the floor
HUBT = 4.0                           # moving jaw's plate under the horn: 2.0 recess for the arm + 2.0
PLT = 2.4                            # servo plate (ears lie under it)
PHI_OPEN = 50.0
BRICK = (31.8, 15.8, 9.6)
RIB_W, RIB_T = 3.8, 1.3              # three-wire servo lead
PAN_T, WALL_T = 2.0, 1.6
LIP_Z, LIP_F = 1.0, 1.2              # scoop lip: underside above the floor, blunt front edge
TONGUE_W, TONGUE_T = 8.0, 2.4        # duster tongue half width, thickness


def ext_xz(pts, y0, y1):             # an x-z outline extruded from y0 to y1
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))


def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M


def Rz(deg):
    a = math.radians(deg)
    M = np.eye(4)
    M[0, 0], M[0, 1], M[1, 0], M[1, 1] = math.cos(a), -math.sin(a), math.sin(a), math.cos(a)
    return M


def geo(c):
    g = NS()
    g.JZ0, g.JZ1 = c.FLOOR + JZ, c.FLOOR + JZ + JH
    g.ZP1 = g.JZ0 + HUBT             # top of the moving jaw's plate = near face of the horn arm
    g.ZT = g.ZP1 + c.ARM_Z           # the servo's case top (faces down)
    g.ZE = g.ZT + mED + mET          # upper face of the ears = underside of the servo plate
    g.XS = c.STX1 + 0.4 + mW / 2     # servo shaft
    g.YC = -7.0                      # centre line of the grip
    g.YS = g.YC + GAP / 2 + 5.9      # shaft: the servo's long side lies across the robot, body towards -y
    g.YF0, g.YF1 = g.YC - GAP / 2 - JT, g.YC - GAP / 2          # fixed jaw
    g.EARS = (g.YS + mOFF + mEH, g.YS + mOFF - mL - mEH)        # ear screws, y
    g.XB0 = g.XS + 8.5               # the brick's near end when gripped
    g.XCL = (c.NX + 0.3 + c.NXF - 2.0) / 2                      # the lead's place in the clip
    g.YCL = getattr(c, "YCL", -c.NY - 1.2)
    return g


def M_jaw(c, phi):                   # moving jaw: 0 shut, positive opens (towards +y)
    g = geo(c)
    return Tr(g.XS, g.YS, 0) @ Rz(phi) @ Tr(-g.XS, -g.YS, 0)


def opening(c, phi=PHI_OPEN):        # gap between the jaw tips' inner faces
    g = geo(c)
    p = M_jaw(c, phi) @ np.array([g.XS + c.JL, g.YC + GAP / 2, 0, 1.0])
    return float(p[1] - g.YF1)


def gripper_body(c):
    g = geo(c)
    k = c.nose_socket().union(box(c.STX0, c.STX1, -9, 9, g.ZE, c.STZ1))
    y1 = g.EARS[0] + M2 + 1.8
    k = k.union(box(c.STX0, g.XS + 8.5, g.YF0, y1, g.ZE, g.ZE + PLT))                       # servo plate
    k = k.union(box(g.XS + 2.6, g.XS + 8.5, g.YF0, g.YF1, g.JZ0, g.ZE + PLT))               # leg down to the fixed jaw
    k = k.union(box(g.XS + 2.6, g.XS + c.JL, g.YF0, g.YF1, g.JZ0, g.JZ1))                   # fixed jaw
    k = k.cut(box(g.XS - mW / 2 - 0.25, g.XS + mW / 2 + 0.25, g.YS + mOFF - mL - 0.25, g.YS + mOFF + 0.25, g.ZE - 1, g.ZE + PLT + 1))
    for y in g.EARS:                                                                        # M2 x 8 from below through the ear, loose nut on the plate
        k = k.cut(zc(g.XS, y, M2, g.ZE - 1, g.ZE + PLT + 1))
    z = getattr(c, "CLIP_Z", c.NZ0 + 4.0)                                                   # LEAD: clip on the block's right side, open towards the nose
    yo = g.YCL - 1.3                                                                        # inner face of the clip's outer wall
    k = k.union(box(c.NXF - 2.0, c.NXF, yo - 2.0, -c.NY + 0.1, z, z + 6.0)).union(box(c.NX + 0.3, c.NXF, yo - 2.0, yo, z, z + 6.0))
    return k


def gripper_jaw(c):                  # shut. Single-arm horn in a 2 mm recess on top, the servo's own horn screw from below
    g = geo(c)
    y0 = g.YC + GAP / 2
    j = zc(g.XS, g.YS, 5.5, g.JZ0, g.ZP1).union(box(g.XS, g.XS + 16.0, y0, g.YS + 4.2, g.JZ0, g.ZP1))
    j = j.union(box(g.XS + 6.5, g.XS + c.JL, y0, y0 + JT, g.JZ0, g.JZ1))
    j = j.cut(zc(g.XS, g.YS, 3.7, g.ZP1 - 2.0, g.ZP1 + 5)).cut(box(g.XS, g.XS + 14.2, g.YS - 2.6, g.YS + 2.6, g.ZP1 - 2.0, g.JZ1 + 1))
    return j.cut(zc(g.XS, g.YS, 1.3, g.JZ0 - 1, g.ZP1))


def gripper_servo(c):                # BOUGHT: micro servo, shaft down
    g = geo(c)
    s = box(g.XS - mW / 2, g.XS + mW / 2, g.YS + mOFF - mL, g.YS + mOFF, g.ZT, g.ZT + mH)
    s = s.union(box(g.XS - mW / 2, g.XS + mW / 2, g.YS + mOFF - mL - mEO, g.YS + mOFF + mEO, g.ZT + mED, g.ZT + mED + mET))
    return s.union(zc(g.XS, g.YS, 5.9, g.ZT - 4.0, g.ZT)).union(zc(g.XS, g.YS, 2.4, g.ZP1 - 2.0, g.ZT - 4.0))


def gripper_horn(c):                 # BOUGHT: horn arm (turns with the jaw), horn screw head under the jaw, two ear screws and nuts
    g = geo(c)
    h = zc(g.XS, g.YS, 3.4, g.ZP1 - 2.0, max(g.ZT - 4.0, g.ZP1)).union(box(g.XS, g.XS + 13.5, g.YS - 2.5, g.YS + 2.5, g.ZP1 - 2.0, g.ZP1))
    return h.union(zc(g.XS, g.YS, 2.2, g.JZ0 - 1.6, g.JZ0))


def gripper_screws(c):
    g = geo(c)
    s = None
    for y in g.EARS:
        q = zc(g.XS, y, 1.9, g.ZT + mED - 1.5, g.ZT + mED).union(zc(g.XS, y, 2.3, g.ZE + PLT, g.ZE + PLT + 1.6))
        s = q if s is None else s.union(q)
    return s


def ribbon(pts):                     # a lead drawn as straight axis-parallel runs through the points
    r = None
    for (x0, y0, z0), (x1, y1, z1) in zip(pts[:-1], pts[1:]):
        if abs(z1 - z0) > 1e-6:      # upright: flat against a y face
            q = box(x0 - RIB_W / 2, x0 + RIB_W / 2, y0 - RIB_T / 2, y0 + RIB_T / 2, min(z0, z1), max(z0, z1) + RIB_T)
        elif abs(x1 - x0) > 1e-6:
            q = box(min(x0, x1) - RIB_W / 2, max(x0, x1) + RIB_W / 2, y0 - RIB_W / 2, y0 + RIB_W / 2, z0, z0 + RIB_T)
        else:
            q = box(x0 - RIB_W / 2, x0 + RIB_W / 2, min(y0, y1) - RIB_W / 2, max(y0, y1) + RIB_W / 2, z0, z0 + RIB_T)
        r = q if r is None else r.union(q)
    return r


def gripper_lead(c):                 # the drawn way of the lead: out of the case end, back to the clip, up, over the nose, along the deck
    g = geo(c)
    ye, z0, zt = g.YS + mOFF - mL, g.ZT + mH - 3.5, c.DKZ + 0.2
    pts = [(g.XS, ye - RIB_W / 2 - 0.05, z0), (g.XS, min(g.YCL, ye - 2.5), z0), (g.XCL, min(g.YCL, ye - 2.5), z0), (g.XCL, g.YCL, z0), (g.XCL, g.YCL, zt), (getattr(c, "LEAD_X", c.NX - 4.0), g.YCL, zt)]
    return ribbon(pts + [(x, y, zt) for x, y in c.LEAD_END])


def brick(c):                        # a 2x4 brick lying on the floor between the jaws
    g = geo(c)
    return box(g.XB0, g.XB0 + BRICK[0], g.YC - BRICK[1] / 2, g.YC + BRICK[1] / 2, c.FLOOR, c.FLOOR + BRICK[2]).union(
        box(g.XB0 + 1.5, g.XB0 + BRICK[0] - 1.5, g.YC - 6.4, g.YC + 6.4, c.FLOOR + BRICK[2] - 0.1, c.FLOOR + BRICK[2] + 1.7))


def scoop(c):                        # dustpan: floor, back and side walls; the lip is the floor's blunt front edge
    z0, x0, x1, w = c.FLOOR + LIP_Z, c.STX0, c.STX0 + c.SCD, c.SCW
    p = box(x0, x1, -w, w, z0, z0 + c.SCH).cut(box(x0 + WALL_T, x1 + 1, -w + WALL_T, w - WALL_T, z0 + PAN_T, z0 + c.SCH + 1))
    p = p.cut(ext_xz([(x1 - 6.0, z0 + PAN_T), (x1 + 0.1, z0 + LIP_F), (x1 + 0.1, z0 + PAN_T + 0.1)], -w + WALL_T, w - WALL_T))          # ramp up from the lip
    p = p.cut(ext_xz([(x0 + 0.45 * c.SCD, z0 + c.SCH + 0.1), (x1 + 0.1, z0 + LIP_F + 2.0), (x1 + 0.1, z0 + c.SCH + 0.1)], -w - 1, w + 1))   # side walls slope down to the lip
    k = c.nose_socket().union(box(c.STX0, c.STX1, -9, 9, z0, c.STZ1)).union(p)
    zs = z0 + c.SCH - 0.1
    for sy in (1, -1):               # two ribs from the strut out along the top of the back wall
        k = k.union(cq.Workplane("YZ").polyline([(sy * 8.9, zs), (sy * w, zs), (sy * w, zs + 2.0), (sy * 8.9, zs + 10.0)]).close().extrude(WALL_T).translate((x0, 0, 0)))
    return k


def mop_chassis(c):                  # pad plate ahead of the nose; the pad's underside is the floor when the robot stands
    z0, x0, x1, w = c.FLOOR + c.PAD, c.STX0, c.STX0 + c.MD, c.MW
    k = c.nose_socket().union(box(c.STX0, c.STX1, -9, 9, z0, c.STZ1)).union(rbox(x0, x1, -w, w, z0, z0 + 2.0, 3.0))
    for y in (-7.0, 5.0):            # gussets
        k = k.union(ext_xz([(c.STX1 - 0.1, z0 + 1.9), (min(c.STX1 + 16.0, x1 - 2.0), z0 + 1.9), (min(c.STX1 + 16.0, x1 - 2.0), z0 + 4.0), (c.STX1 - 0.1, z0 + 18.0)], y, y + 2.0))
    for sy in (1, -1):               # two windows: lighter, and a finger hole to peel the pad off
        ya, yb = sorted((sy * 14.0, sy * (w - 6.0)))
        if yb - ya > 8.0:
            k = k.cut(rbox(x0 + 8.0, x1 - 8.0, ya, yb, z0 - 1, z0 + 3, 2.5))
    return k


def pad_chassis(c):                  # BOUGHT: microfibre pad on hook-and-loop
    return box(c.STX0, c.STX0 + c.MD, -c.MW, c.MW, c.FLOOR + 0.05, c.FLOOR + c.PAD)


def duster(c):                       # shin frame: a tongue reaching out beyond the foot, three slots for a cloth strip
    x0, x1, z0 = c.SXF, c.SXF + c.DL, c.SZ0
    k = c.shin_socket().union(rbox(x0 - 0.5, x1, -TONGUE_W, TONGUE_W, z0, z0 + TONGUE_T, 3.0))
    for y in (-TONGUE_W, TONGUE_W - 2.0):                                                   # ribs either side of the lock screw's head
        k = k.union(ext_xz([(x0 - 0.1, z0 + TONGUE_T - 0.1), (x0 + 12.0, z0 + TONGUE_T - 0.1), (x0 + 12.0, z0 + TONGUE_T + 2.0), (x0 - 0.1, z0 + 12.0)], y, y + 2.0))
    n = 3
    for i in range(n):
        x = x0 + 16.0 + i * (c.DL - 24.0) / (n - 1)
        k = k.cut(rbox(x - 1.6, x + 1.6, -TONGUE_W + 2.6, TONGUE_W - 2.6, z0 - 1, z0 + TONGUE_T + 1, 1.0))
    return k


def soft_duster(c):                  # BOUGHT, PLACEHOLDER shape: microfibre strip woven through the slots and folded over the tip
    x0, x1, z0 = c.SXF + 13.0, c.SXF + c.DL + 6.0, c.SZ0
    return rbox(x0, x1, -TONGUE_W - 3.5, TONGUE_W + 3.5, z0 - 4.0, z0 + TONGUE_T + 4.0, 3.0, "|X").cut(box(x0 - 1, c.SXF + c.DL + 0.2, -TONGUE_W - 0.2, TONGUE_W + 0.2, z0 - 0.2, z0 + TONGUE_T + 0.2))


def mop_leg(c):                      # shin frame: pad plate beside the foot, pad level with the sole
    z0 = -c.TIB + c.PAD
    xa = max(c.SXR + 0.5, c.BOOT_R + 1.5)
    k = c.shin_socket().union(box(xa, max(c.SXF, xa + 4.0), -6, 6, z0, c.SZ0 + 0.5)).union(rbox(xa, c.MLX1, -c.MLW, c.MLW, z0, z0 + 2.0, 3.0))
    for y in (-6.0, 4.0):
        k = k.union(ext_xz([(max(c.SXF, xa + 4.0) - 0.1, z0 + 1.9), (c.MLX1 - 3.0, z0 + 1.9), (c.MLX1 - 3.0, z0 + 4.0), (max(c.SXF, xa + 4.0) - 0.1, z0 + 9.0)], y, y + 2.0))
    return k


def pad_leg(c):
    xa = max(c.SXR + 0.5, c.BOOT_R + 1.5)
    return box(xa, c.MLX1, -c.MLW, c.MLW, -c.TIB + 0.05, -c.TIB + c.PAD)


def solids(c):
    """name -> solid. Printed: gripper_body gripper_jaw scoop mop_chassis duster mop_leg. The rest is bought."""
    return dict(gripper_body=gripper_body(c), gripper_jaw=gripper_jaw(c), gservo=gripper_servo(c), ghorn=gripper_horn(c), gscrews=gripper_screws(c), glead=gripper_lead(c),
                gbrick=brick(c), scoop=scoop(c), mop_chassis=mop_chassis(c), pad_chassis=pad_chassis(c), duster=duster(c), soft_duster=soft_duster(c), mop_leg=mop_leg(c), pad_leg=pad_leg(c))


PRINTED = (("tool_gripper_body", "gripper_body"), ("tool_gripper_jaw", "gripper_jaw"), ("tool_scoop", "scoop"), ("tool_mop_chassis", "mop_chassis"),
           ("tool_duster", "duster"), ("tool_mop_leg", "mop_leg"))
NOSE = dict(gripper=("gripper_body", "gripper_jaw", "gservo", "ghorn", "gscrews", "glead"), scoop=("scoop",), mop=("mop_chassis", "pad_chassis"))
JAW_MOVING = ("gripper_jaw", "ghorn")
SOFT_PAIRS = (("duster", "soft_duster"), ("mop_chassis", "pad_chassis"), ("mop_leg", "pad_leg"), ("gripper_jaw", "ghorn"), ("gservo", "ghorn"), ("gripper_body", "gscrews"), ("gservo", "gscrews"), ("gservo", "glead"))
WHAT = dict(gripper_body=("CHASSIS GRIPPER body for the nose rail: rail block, servo plate (micro servo hangs shaft down), fixed jaw, lead clip", "upside down, servo plate on the bed"),
            gripper_jaw=("CHASSIS GRIPPER moving jaw, on the micro servo's horn (arm in a 2 mm recess, horn screw from below)", "recess up"),
            scoop=("SCOOP for the nose rail: dustpan, lip 1 mm above the floor", "on its back wall, mouth up"),
            mop_chassis=("CHASSIS MOP for the nose rail: plate for a hook-and-loop microfibre pad", "plate on the bed"),
            duster=("DUSTER for a rear shin rail: slotted tongue for a microfibre strip", "tongue on the bed"),
            mop_leg=("LEG MOP for a rear shin rail: pad plate beside the foot", "plate on the bed"))
COLOURS = dict(gripper_body="#7fb2e5", gripper_jaw="#f08a24", gservo="#2f5fc0", ghorn="#e9e4d8", gscrews="#8d9095", glead="#c8372d", gbrick="#d0170f", scoop="#58b368",
               mop_chassis="#c77dd1", pad_chassis="#3a6fd8", duster="#e0c020", soft_duster="#f3e36b", mop_leg="#c77dd1", pad_leg="#3a6fd8")


# ---------------------------------------------------------------- labels on a rendered panel
def project(cam, target, fov, p, size=(1040, 780)):
    cam, target, p = np.asarray(cam, float), np.asarray(target, float), np.asarray(p, float)
    d = target - cam
    d /= np.linalg.norm(d)
    r = np.cross(d, (0, 0, 1.0))
    r /= np.linalg.norm(r)
    u = np.cross(r, d)
    v = p - cam
    f = size[0] / 2 / math.tan(math.radians(fov) / 2)
    return size[0] / 2 + f * (v @ r) / (v @ d), size[1] / 2 - f * (v @ u) / (v @ d)


def label(path, cam, target, fov, marks, size=(1040, 780)):
    """marks: [(text, (x, y, z) of the thing[, "L" or "R"])]. Each name is written in the left or right margin of the
    picture (the nearer one unless told) with a line to the thing, so no label covers the robot. Draws on the file."""
    from PIL import Image, ImageDraw, ImageFont
    im = Image.open(path).convert("RGB")
    d = ImageDraw.Draw(im)
    try:
        font = ImageFont.truetype("DejaVuSans-Bold.ttf", 21)
    except OSError:
        font = ImageFont.load_default()
    W, H = size
    sides = {"L": [], "R": []}
    for m in marks:
        x, y = project(cam, target, fov, m[1], size)
        side = m[2] if len(m) > 2 and m[2] in ("L", "R") else ("L" if x < W / 2 else "R")
        sides[side].append([y, x, m[0]])
    for side, L in sides.items():
        L.sort()
        ys = [min(max(y, 30.0), H - 30.0) for y, _, _ in L]
        for i in range(1, len(ys)):                                        # push apart, then pull back inside the picture
            ys[i] = max(ys[i], ys[i - 1] + 40.0)
        for i in range(len(ys) - 1, -1, -1):
            ys[i] = min(ys[i], H - 30.0 - 40.0 * (len(ys) - 1 - i))
        for (y, x, text), ty in zip(L, ys):
            w = d.textlength(text, font=font)
            bx0 = 12 if side == "L" else W - 12 - w - 14
            bx1 = bx0 + w + 14
            ex = bx1 if side == "L" else bx0
            d.line((x, y, ex, ty), fill="#111111", width=3)
            d.ellipse((x - 6, y - 6, x + 6, y + 6), fill="#ffffff", outline="#111111", width=2)
            d.rectangle((bx0, ty - 15, bx1, ty + 15), fill="#fffbe6", outline="#111111", width=2)
            d.text((bx0 + 7, ty - 12), text, fill="#111111", font=font)
    im.save(path)
    return path
