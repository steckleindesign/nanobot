"""tool6.py (2026-12-24): the three CHASSIS tools of the owner's tool set, drawn for a standard nose rail, and a label helper for the pictures.
Shared by the three side_holsters print sets (xl330, lx16a, mg92b); each set's script gives the rail's place and the floor height.

    gripper_chassis  two fingers under the nose: one fixed jaw printed in one with the body, one finger on an MG92B-size micro servo that hangs
                     shaft DOWN under an ear plate (2 x M2 from above in U notches, loose nuts under the ears). The finger sits on the servo's own single-arm horn
                     (recess) and is clamped by the centre screw; NO second pivot (horn side only: the load is a LEGO brick).
    scoop            dustpan: floor plate with a blunt lip, two side walls, back wall. rscoop / rfinger / rmicro / rlead (XL330 sets): the same tray with a
                     raking finger on its own micro servo at the front corner, after the owner's mech/scoop/scoop.py.
    mop_chassis      pad plate held level in front of the nose; a hook-and-loop microfibre pad (bought) under it.
Every tool has the same mount: a block with the dovetail slot (slid down over the rail, a cap over the rail's top is the stop) and ONE M3 lock
screw from the front through the block and the rail into the nose's nut. Frame: chassis (X forward, Y left, z up)."""
import math
import numpy as np
import cadquery as cq
from PIL import Image, ImageDraw, ImageFont
from chassis_concept import box, zc, xc, slot_x, RAIL_D, RAIL_F, RAIL_R

mL, mW, mH = 22.5, 12.0, 25.0        # micro servo, MG92B as measured by the owner
mEO, mET, mED = 4.25, 2.0, 2.5
mOFF, mHOLE = 5.0, 28.0
M2, M3 = 1.2, 1.7
WF = 4.3                             # plastic in front of the rail's face
BH = 11.0                            # half width of the mount block (3.75 mm beside the slot)
CAP = 2.0                            # cap over the rail's top
NK = 3.5                             # neck thickness
BRICK = (31.8, 15.8, 9.6)


def ext(poly, y0, y1):               # an x-z outline extruded from y0 to y1
    return cq.Workplane("XZ").polyline(poly).close().extrude(-(y1 - y0)).translate((0, y0, 0))


def hexz(x, y, af, z0, z1):
    return cq.Workplane("XY").polygon(6, af / math.cos(math.radians(30))).extrude(z1 - z0).translate((x, y, z0))


def rotz(sol, x, y, deg):
    return sol.rotate((x, y, 0), (x, y, 1), deg)


def brick():
    k = box(-15.9, 15.9, -7.9, 7.9, 0, 9.6)
    for i in range(4):
        for j in range(2):
            k = k.union(zc(-12.0 + 8.0 * i, -4.0 + 8.0 * j, 2.4, 9.5, 11.3))
    return k


class Nose:
    """XN: x of the nose face the rail stands on; R0, R1: z of the rail's ends; ZLOCK: z of the lock screw; ZF: z of the floor in the working stance.
    light=True: windows in the mop plate and a shorter scoop (MG92B robots)."""
    def __init__(self, XN, R0, R1, ZLOCK, ZF, light=False, jaw=50.0):
        self.XN, self.R0, self.R1, self.ZLOCK, self.ZF, self.light, self.JAW, self.cs = XN, R0, R1, ZLOCK, ZF, light, jaw, -1.0
        self.XA = XN + RAIL_D + 0.8                    # back face of every neck (clear of a stop under the rail)
        self.XB = XN + RAIL_D + WF                     # front face of block and neck
        # ---- gripper
        self.xp, self.yp = self.XB + 0.6 + mW / 2, 14.0            # finger pivot = servo shaft (servo lies ACROSS, shaft end towards +y)
        self.ZC = ZF + 13.5                            # the servo's shaft face (it looks DOWN)
        self.PB = self.ZC + mED + mET                  # ear plate: its underside lies on the ears (the servo comes up from below)
        self.PT = self.PB + 3.0
        self.RB, self.RT = ZF + 4.8, ZF + 9.2          # finger root (4.4 thick: 1.8 horn recess + 2.6 web under the screw head)
        self.JZ0, self.JZ1 = ZF + 3.0, ZF + 11.0       # jaw blades
        self.JY = 8.0                                  # jaw faces at +-JY when closed on a brick (16.0 for 15.8)
        self.yc0, self.yc1 = self.yp + mOFF - mL, self.yp + mOFF
        self.PADT = 6.0                                # mop pad, compressed (ASSUMED)

    # ---------------------------------------------------------------- mount
    def block(self):
        k = box(self.XN, self.XB, -BH, BH, self.R0, self.R1 + CAP)
        k = k.cut(slot_x(self.XN, 0, self.R0 - 1, self.R1 + 0.2))
        return k.cut(xc(0, self.ZLOCK, M3, self.XN - 1, self.XB + 1))

    def neck(self, y0, y1, zbot):
        return box(self.XA, self.XB, y0, y1, zbot, self.R0 + 0.2)

    def lock_screw(self):            # head on the block's front face
        return xc(0, self.ZLOCK, 2.8, self.XB, self.XB + 2.0)

    # ---------------------------------------------------------------- gripper_chassis
    def gripper(self):
        s, ZF, xp = self, self.ZF, self.xp
        y1 = s.yc1 + mEO + 2.75
        k = s.block().union(s.neck(-12.0, y1, ZF + 12.0))                             # the neck ends above the moving finger
        k = k.union(box(s.XA, xp + 8.8, -12.0, y1, s.PB, s.PT))                        # ear plate
        k = k.union(box(s.XA, xp + s.JAW, -12.0, -s.JY, s.JZ0, s.PT))                  # FIXED jaw
        k = k.cut(box(xp - mW / 2 - 0.3, xp + mW / 2 + 0.3, s.yc0 - 0.3, s.yc1 + 0.3, s.PB - 1, s.PT + 1))     # the case comes UP through the plate
        ym = (s.yc0 + s.yc1) / 2
        for y in (ym - mHOLE / 2, ym + mHOLE / 2):                                     # ear screws M2 x 8 from above, loose nut under the ear. The holes are
            k = k.cut(zc(xp, y, M2, s.PB - 1, s.PT + 1))                               # U notches open to the case opening: no 1.2 mm web beside the case
            ya, yb = sorted((y, ym))
            k = k.cut(box(xp - M2, xp + M2, ya, yb, s.PB - 1, s.PT + 1).intersect(box(xp - 2, xp + 2, s.yc0 - mEO, s.yc1 + mEO, s.PB - 2, s.PT + 2)))
        c = s.cs                                                                        # LEAD: clip beside the block; the flat lead is pressed in through the slit
        za, zb = s.R1 - 7.0, s.R1 - 1.0
        ya, yb = sorted((c * (BH - 0.1), c * (BH + 7.5)))
        k = k.union(box(s.XN + 1.5, s.XB, ya, yb, za, zb))
        ya, yb = sorted((c * (BH + 1.4), c * (BH + 5.4)))
        k = k.cut(box(s.XN + 3.6, s.XN + 6.2, ya, yb, za - 1, zb + 1))
        ya, yb = sorted((c * (BH + 5.0), c * (BH + 8.0)))
        return k.cut(box(s.XN + 4.2, s.XN + 5.6, ya, yb, za - 1, zb + 1))

    def gfinger(self):               # closed. Horn in a 1.8 mm recess on the servo side (ASSUMED fit, as the base's claw finger); centre screw from below
        s, xp, yp = self, self.xp, self.yp
        f = zc(xp, yp, 7.0, s.RB, s.RT).union(box(xp, xp + 16.0, s.JY, yp + 4.6, s.RB, s.RT))
        f = f.union(box(xp + 9.0, xp + s.JAW, s.JY, s.JY + 3.0, s.JZ0, s.JZ1))
        f = f.cut(zc(xp, yp, 1.45, s.RB - 1, s.RT + 1))
        return f.cut(zc(xp, yp, 3.7, s.RT - 1.8, s.RT + 0.1)).cut(box(xp, xp + 14.0, yp - 2.6, yp + 2.6, s.RT - 1.8, s.RT + 0.1))

    def gmicro(self):                # bought: case, ears, tower, spline; shaft down
        s, xp = self, self.xp
        m = box(xp - mW / 2, xp + mW / 2, s.yc0, s.yc1, s.ZC, s.ZC + mH)
        m = m.union(box(xp - mW / 2, xp + mW / 2, s.yc0 - mEO, s.yc1 + mEO, s.ZC + mED, s.ZC + mED + mET))
        return m.union(zc(xp, s.yp, 5.9, s.ZC - 4.0, s.ZC)).union(zc(xp, s.yp, 2.4, s.ZC - 4.3, s.ZC - 4.0))

    def glead(self):                 # KEEP-OUT for the gripper servo's lead: from the far end of the case to the clip and up through it
        s, c = self, self.cs
        z = s.ZC + mH
        ya, yb = sorted((c * (BH + 1.7), c * (BH + 5.1)))
        k = box(s.XN + 3.9, s.XN + 5.9, ya, yb, z - 3.0, s.R1 + CAP + 2.0)
        k = k.union(box(s.XN + 3.9, s.xp + 2.0, ya, yb, z - 3.0, z - 1.0))
        return k.union(box(s.xp - 2.0, s.xp + 2.0, ya, s.yc0 - 0.1, z - 3.0, z - 1.0))

    def gopen(self, sol, deg):       # the finger (or anything on it) opened by deg
        return rotz(sol, self.xp, self.yp, deg)

    def brick_at(self):              # a 2x4 brick lying on the floor between the jaws, long side along X
        return brick().translate((self.xp + 10.5 + 15.9, 0.05, self.ZF))

    def opening(self, deg):          # distance from the fixed jaw's face to the inner corner of the moving jaw's tip
        a = math.radians(deg)
        dx, dy = self.JAW, self.JY - self.yp
        return self.yp + dx * math.sin(a) + dy * math.cos(a) + self.JY

    # ---------------------------------------------------------------- scoop
    def scoop(self):
        s, ZF = self, self.ZF
        x0, x1 = s.XA, s.XA + (40.0 if s.light else 47.0)
        hw = 32.0 if s.light else 36.0
        zt = ZF + 15.0
        k = s.block().union(s.neck(-BH, BH, zt - 0.1))
        k = k.union(ext([(x0, ZF + 1.5), (x1 - 8, ZF + 1.5), (x1, ZF + 0.4), (x1, ZF + 2.0), (x1 - 8, ZF + 3.5), (x0, ZF + 3.5)], -hw, hw))     # floor and lip
        wall = [(x0, ZF + 1.5), (x1 - 8, ZF + 1.5), (x1 - 8, ZF + 5.5), (x0 + 10, zt), (x0, zt)]
        k = k.union(ext(wall, -hw, -hw + 2.0)).union(ext(wall, hw - 2.0, hw))
        return k.union(box(x0, x0 + 2.0, -hw, hw, ZF + 1.5, zt)).union(box(x0, s.XB, -BH, BH, ZF + 1.5, zt))                                   # back wall, thicker under the neck

    # ---------------------------------------------------------------- scoop with a raking finger (2026-12-24, XL330 sets; scoop() above is the plain dustpan)
    # As the owner's mech/scoop/scoop.py: a tray, and a finger on a micro servo (shaft DOWN, vertical axis) on a shelf at the tray's front corner. Open, the
    # finger points straight ahead beside the tray's mouth; closing, it swings across in front of the mouth and on into it, pushing what lies ahead of the lip
    # over the lip, and stays there as the gate. Everything is on the +y (left) side.
    RL, RTH, RA1 = 64.0, 3.0, 100.0  # finger: length from the pivot, blade thickness, closing stroke (deg)

    def _rs(self):
        s, ZF = self, self.ZF
        d = dict(x0=s.XA, x1=s.XA + 47.0, ya=-38.0, yb=21.5, zt=ZF + 15.0)   # tray and servo shelf together span Y -38 to +38: the front feet swing past both sides
        d["xp"], d["yp"] = d["x1"] - 6.0, d["yb"] + 8.0               # pivot = servo shaft
        d["BZ0"], d["BZ1"] = ZF + 4.5, ZF + 12.5                      # blade: 1.0 above the tray floor's top, 2.9 above a brick's top edge
        d["RB"], d["RT"] = ZF + 8.1, ZF + 12.5                        # hub
        d["ZC"] = d["RT"] + 4.3                                       # servo's shaft face (the 4 mm tower + 0.3)
        d["PB"] = d["ZC"] + mED + mET
        d["PT"] = d["PB"] + 3.0
        d["xc0"], d["xc1"] = d["xp"] + mOFF - mL, d["xp"] + mOFF      # servo lies ALONG the body, shaft end forward
        return d

    def rscoop(self):                # tray
        s, ZF, d = self, self.ZF, self._rs()
        x0, x1, ya, hw, zt, xp, yp = d["x0"], d["x1"], d["ya"], d["yb"], d["zt"], d["xp"], d["yp"]
        k = s.block().union(s.neck(-BH, BH, zt - 0.1))
        k = k.union(ext([(x0, ZF + 1.5), (x1 - 8, ZF + 1.5), (x1, ZF + 0.4), (x1, ZF + 2.0), (x1 - 8, ZF + 3.5), (x0, ZF + 3.5)], ya, hw))     # floor and lip
        wall = [(x0, ZF + 1.5), (x1 - 8, ZF + 1.5), (x1 - 8, ZF + 5.5), (x0 + 10, zt), (x0, zt)]
        k = k.union(ext(wall, ya, ya + 2.0))                                                                                                # far side wall, full length
        k = k.union(ext(wall, hw - 2.0, hw).intersect(box(x0, xp - 9.0, hw - 3, hw + 1, ZF, zt + 1)))                                         # near side wall: stops short of the finger's sweep
        k = k.union(box(x0, x0 + 2.0, ya, hw, ZF + 1.5, zt)).union(box(x0, s.XB, -BH, BH, ZF + 1.5, zt))                                       # back wall, thicker under the neck
        xa, xb = d["xc0"] - mEO - 2.75, d["xc1"] + mEO + 2.75
        k = k.union(box(xa, xp - 9.0, hw - 4.0, hw, ZF + 1.5, d["PT"]))                                                                       # pylon: the near wall raised to the shelf, 4 mm thick
        k = k.union(box(xa, xb, hw - 2.0, hw, ZF + 14.0, d["PT"]))                                                                            # beam over the finger's path
        k = k.union(box(xa, xb, hw - 2.0, yp + 8.5, d["PB"], d["PT"]))                                                                        # shelf: its underside lies on the servo's ears
        k = k.cut(box(d["xc0"] - 0.3, d["xc1"] + 0.3, yp - mW / 2 - 0.3, yp + mW / 2 + 0.3, d["PB"] - 1, d["PT"] + 1))                        # the case comes UP through the shelf
        xm = (d["xc0"] + d["xc1"]) / 2
        for x in (xm - mHOLE / 2, xm + mHOLE / 2):                                                                                            # ear screws M2 x 8 from above, loose nut under the ear; U notches
            xa_, xb_ = sorted((x, xm))
            k = k.cut(zc(x, yp, M2, d["PB"] - 1, d["PT"] + 1)).cut(box(xa_, xb_, yp - M2, yp + M2, d["PB"] - 1, d["PT"] + 1).intersect(box(d["xc0"] - mEO, d["xc1"] + mEO, yp - 2, yp + 2, d["PB"] - 2, d["PT"] + 2)))
        za, zb = s.R1 - 7.0, s.R1 - 1.0                                                                                                       # LEAD clip beside the block, on the servo's side
        k = k.union(box(s.XN + 1.5, s.XB, BH - 0.1, BH + 7.5, za, zb))
        k = k.cut(box(s.XN + 3.6, s.XN + 6.2, BH + 1.4, BH + 5.4, za - 1, zb + 1))
        return k.cut(box(s.XN + 4.2, s.XN + 5.6, BH + 5.0, BH + 8.0, za - 1, zb + 1))

    def rfinger(self):               # open (pointing +x). Horn in a 1.8 mm recess on the servo side, centre screw from below, as the gripper_chassis finger
        d = self._rs()
        xp, yp, RB, RT = d["xp"], d["yp"], d["RB"], d["RT"]
        f = zc(xp, yp, 7.0, RB, RT).union(box(xp, xp + 16.0, yp - 4.6, yp + 4.6, RB, RT))
        f = f.union(box(xp + 6.0, xp + self.RL, yp - self.RTH / 2, yp + self.RTH / 2, d["BZ0"], d["BZ1"]))
        f = f.union(box(xp + self.RL - 3.0, xp + self.RL, yp - 6.0, yp, d["BZ0"], d["BZ1"]))                                                  # tooth at the tip: nothing slides off the end
        f = f.cut(zc(xp, yp, 1.45, RB - 1, RT + 1))
        return f.cut(zc(xp, yp, 3.7, RT - 1.8, RT + 0.1)).cut(box(xp, xp + 14.0, yp - 2.6, yp + 2.6, RT - 1.8, RT + 0.1))

    def rmicro(self):
        d = self._rs()
        xp, yp, ZC = d["xp"], d["yp"], d["ZC"]
        m = box(d["xc0"], d["xc1"], yp - mW / 2, yp + mW / 2, ZC, ZC + mH)
        m = m.union(box(d["xc0"] - mEO, d["xc1"] + mEO, yp - mW / 2, yp + mW / 2, ZC + mED, ZC + mED + mET))
        return m.union(zc(xp, yp, 5.9, ZC - 4.0, ZC)).union(zc(xp, yp, 2.4, ZC - 4.3, ZC - 4.0))

    def rlead(self):                 # KEEP-OUT for the finger servo's lead: out of the case's back end, across to the clip, up through it
        s, d = self, self._rs()
        z = d["ZC"] + mH
        k = box(s.XN + 3.9, s.XN + 5.9, BH + 1.7, BH + 5.1, z - 3.0, max(s.R1 + CAP + 2.0, z))
        k = k.union(box(s.XN + 3.9, d["xc0"] - 0.5, BH + 1.7, BH + 5.1, z - 3.0, z - 1.0))
        return k.union(box(d["xc0"] - 2.5, d["xc0"] - 0.5, BH + 1.7, d["yp"] + 1.7, z - 3.0, z - 1.0))

    def rturn(self, sol, deg):       # the finger (or anything on it) closed by deg (clockwise seen from above: towards the tray)
        d = self._rs()
        return rotz(sol, d["xp"], d["yp"], -deg)

    def rbrick(self, r, deg, z):     # a 2x4 brick lying along the finger's inner face, its centre r from the pivot, finger closed by deg, underside z above the floor
        d = self._rs()
        k = brick().translate((d["xp"] + r, d["yp"] - self.RTH / 2 - 7.9 - 0.2, self.ZF + z))
        return rotz(k, d["xp"], d["yp"], -deg)

    # ---------------------------------------------------------------- mop_chassis
    def mop(self):
        s, ZF = self, self.ZF
        x0, x1, hw = s.XA, s.XA + 40.0, (34.0 if s.light else 40.0)
        z0, z1 = ZF + s.PADT, ZF + s.PADT + 2.5
        k = s.block().union(s.neck(-BH, BH, z0)).union(box(x0, x1, -hw, hw, z0, z1))
        rib = [(s.XB - 0.1, z1 - 0.1), (x1 - 8.0, z1 - 0.1), (s.XB - 0.1, z1 + 18.0)]
        k = k.union(ext(rib, -BH, -BH + 2.4)).union(ext(rib, BH - 2.4, BH))
        if s.light:
            for sy in (1.0, -1.0):
                ya, yb = sorted((sy * 14.0, sy * (hw - 4.0)))
                k = k.cut(box(x0 + 8.0, x1 - 4.0, ya, yb, z0 - 1, z1 + 1))
        return k

    def mop_pad(self):               # bought: microfibre pad on hook-and-loop
        hw = 34.0 if self.light else 40.0
        return box(self.XA, self.XA + 40.0, -hw, hw, self.ZF, self.ZF + self.PADT - 0.05)


# ================================================================= labels on a rendered panel
def _font(size):
    try:
        return ImageFont.truetype("DejaVuSans-Bold.ttf", size)
    except OSError:
        return ImageFont.load_default()


def project(p, cam, target, fov, size=(1040, 780)):
    cam, target, p = np.asarray(cam, float), np.asarray(target, float), np.asarray(p, float)[:3]
    d = (target - cam) / np.linalg.norm(target - cam)
    left = np.cross([0, 0, 1.0], d)
    left /= np.linalg.norm(left)
    up = np.cross(d, left)
    v = p - cam
    f = (size[0] / 2) / math.tan(math.radians(fov) / 2)
    return size[0] / 2 - f * (v @ left) / (v @ d), size[1] / 2 - f * (v @ up) / (v @ d)


def annotate(path, cam, target, fov, labels, size=(1040, 780)):
    """labels: [(text, world point, (dx, dy) of the text box's centre from the point, in pixels)]. Draws on the picture in place."""
    im = Image.open(path).convert("RGB")
    sx, sy = im.size[0] / size[0], im.size[1] / size[1]
    d = ImageDraw.Draw(im)
    fnt = _font(int(21 * sx))
    for text, p, (dx, dy) in labels:
        u, v = project(p, cam, target, fov, size)
        u, v = u * sx, v * sy
        tw, th = d.textlength(text, font=fnt), 24 * sx
        cx, cy = min(max(u + dx * sx, tw / 2 + 10), im.size[0] - tw / 2 - 10), min(max(v + dy * sy, th / 2 + 8), im.size[1] - th / 2 - 8)
        d.line((u, v, cx, cy), fill="#111", width=max(2, int(2 * sx)))
        d.ellipse((u - 4 * sx, v - 4 * sx, u + 4 * sx, v + 4 * sx), fill="#d21f1a", outline="#111")
        d.rectangle((cx - tw / 2 - 7, cy - th / 2 - 4, cx + tw / 2 + 7, cy + th / 2 + 4), fill="#fffbe6", outline="#111", width=2)
        d.text((cx - tw / 2, cy - th / 2 - 1), text, fill="#111", font=fnt)
    im.save(path)
    return path
