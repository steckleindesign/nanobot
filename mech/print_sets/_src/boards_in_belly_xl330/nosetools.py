"""Chassis (nose rail) tools of the 2026-12-24 tool set, shared by the three boards_in_belly print sets: `gripper_chassis` (body + finger, one MG92B),
`scoop`, `mop_chassis`. Self-contained (cadquery only); importing builds nothing.

All three are one "carrier" (a slider for the house dovetail rail, 9 mm root / 14 mm face / 4 mm deep, locked by ONE M3 into the nut the rail
already has) with a boom that passes OVER the tool dock, and a part that goes down in front of the docked leg tools.

Frame: the rail frame = chassis frame with x = 0 on the face the rail stands on (y = 0 centre line, z = chassis z). `Nose.place(solid)` moves a
part to the chassis. The same parts fit either rail: the dock's front rail (dock on, leg tools parked) or the nose's own rail (dock off).

Micro servo: MG92B as measured by the owner (22.5 x 12 x 25 case, ears 31 tip to tip, 2 thick, 2.5 below the case top, holes 28 apart, shaft
5 from the nearer end). It hangs SHAFT DOWN through a hole in a shelf, long side fore and aft, shaft at the front, ears under the shelf, 2 x M2 from above in keyhole notches (no web
between screw and case: that web would be 1.25 mm), loose nuts and washers under the ears. One shaft, no far-side pivot: the finger is held
on the horn only (ASSUMED good enough for a 2 g brick)."""
import math
import numpy as np
import cadquery as cq

RAIL_R, RAIL_F, RAIL_D, RAIL_G = 9.0, 14.0, 4.0, 0.25
M2, M3 = 1.2, 1.7
mL, mW, mH, mEO, mET, mED, mOFF, mHOLE = 22.5, 12.0, 25.0, 4.25, 2.0, 2.5, 5.0, 28.0
TOWER, SPL = 4.0, 0.3                # tower height; the finger's hub face is TOWER + SPL below the case top (as the claw finger of the bases)
MICRO_G = 13.4
NYLON = 1.01


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def rbox(x0, x1, y0, y1, z0, z1, r, axis="|Z"):
    return box(x0, x1, y0, y1, z0, z1).edges(axis).fillet(r)

def zc(x, y, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))

def xc(y, z, r, x0, x1):
    return cq.Workplane("XY").circle(r).extrude(x1 - x0).rotate((0, 0, 0), (0, 1, 0), 90).translate((x0, y, z))

def ext_xz(pts, y0, y1):             # an x-z outline from y0 to y1
    return cq.Workplane("XY").polyline(pts).close().extrude(y1 - y0).rotate((0, 0, 0), (1, 0, 0), 90).translate((0, y1, 0))

def ext_yz(pts, x0, x1):             # a y-z outline from x0 to x1
    return cq.Workplane("XY").polyline(pts).close().extrude(x1 - x0).rotate((0, 0, 0), (1, 1, 1), 120).translate((x0, 0, 0))

def ext_xy(pts, z0, z1):
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))

def hexy(x, z, af, y0, y1):          # hexagon pocket, axis y, two flats level
    return cq.Workplane("XY").polygon(6, af / math.cos(math.radians(30))).extrude(y1 - y0).rotate((0, 0, 0), (1, 0, 0), -90).translate((x, y0, z))

def rail(z0, z1):                    # the house dovetail, standing on x = 0
    return ext_xy([(0, -RAIL_R / 2), (RAIL_D, -RAIL_F / 2), (RAIL_D, RAIL_F / 2), (0, RAIL_R / 2)], z0, z1)

def slot(z0, z1, g=RAIL_G):          # the matching slot in a slider
    return ext_xy([(-0.1, -RAIL_R / 2 - g), (RAIL_D + g, -RAIL_F / 2 - g), (RAIL_D + g, RAIL_F / 2 + g), (-0.1, RAIL_R / 2 + g)], z0, z1)

def rotz(sol, x, y, deg):
    return sol.rotate((x, y, 0), (x, y, 1), deg)


class Nose:
    """F: chassis x of the face the rail stands on. Z0, Z1: slider from..to. ZL: lock screw height. ZF: floor (walking stance), chassis z.
    DROP: how far the body comes down in the CROUCH in which gripper and scoop work. R0: from the rail face to where parts may go down
    (in front of the docked tools). HALF: half width allowed between the two docking claws. WIDE: half width of scoop and mop in front."""
    def __init__(s, F, Z0, Z1, ZL, ZF, DROP, R0, HALF=12.0, WIDE=42.0, TS=11.0, PADT=4.0, LIP=54.0, MOPL=50.0, GRIPW=16.0, JAW=34.0, JAWH=9.7, OPEN=60.0, ZB=None, FLARE=(27.0, 43.0), SLOTUP=0.0, RIBY=(-12.0, 9.5), BW=12.0):
        s.__dict__.update(F=F, Z0=Z0, Z1=Z1, ZL=ZL, ZF=ZF, DROP=DROP, R0=R0, HALF=HALF, WIDE=WIDE, TS=TS, PADT=PADT, LIP=LIP, MOPL=MOPL, GRIPW=GRIPW, JAW=JAW, JAWH=JAWH, OPEN=OPEN, FLARE=FLARE, SLOTUP=SLOTUP, RIBY=RIBY, BW=BW)                 # RIBY: where the boom's two 2.5 mm ribs start in y (mg92b: closer in, its docking claws pass 8 mm from the centre line)
        s.ZB = Z0 if ZB is None else ZB                                              # underside of the boom
        s.xb = R0 + 2.5 + 3.0 + (mHOLE - mL) / 2                                     # rear end of the micro servo's case: the rear ear screw is 3 mm from the back wall (head and washer)
        s.xs, s.ys = s.xb + mL - mOFF, 0.0                                           # micro servo shaft = finger pivot
        s.jz0 = ZF + DROP + 1.5                                                      # jaws' underside: 1.5 above the floor in the crouch
        s.jz1 = s.jz0 + JAWH                                                         # = top of the finger's hub
        s.zt = s.jz1 + TOWER + SPL                                                   # servo case top (faces down)
        s.ze = s.zt + mED + mET                                                      # underside of the shelf = upper face of the ears
        s.yj1 = -GRIPW / 2                                                           # fixed jaw's face; the finger's is at +GRIPW / 2 when parallel
        s.tz = ZF + DROP + 0.5                                                       # underside of the scoop: 0.5 above the floor in the crouch
        s.pz = ZF + PADT                                                             # underside of the mop plate (walking stance)

    def at(s, F):                    # the same tools on another rail face
        n = Nose.__new__(Nose)
        n.__dict__.update(s.__dict__)
        n.F = F
        return n

    def place(s, sol):
        return sol.translate((s.F, 0, 0))

    # ---- shared
    def _trim(s, k):                 # BW < 12 (mg92b): boom and the top of the back wall are narrowed to +-BW where the docking claws' shins pass
        if s.BW >= 12.0:
            return k
        for sy in (1.0, -1.0):
            y0, y1 = sorted((sy * s.BW, sy * 13.0))
            k = k.cut(box(s.TS + 0.5, s.R0 + 2.6, y0, y1, s.ZB - 4.0, s.ZB + 3.1))
        return k

    def carrier(s, xend):
        k = rbox(0.2, s.TS, -12, 12, s.Z0, s.Z1, 2.0)
        k = k.union(box(s.TS - 0.1, xend, -12, 12, s.ZB, s.ZB + 3.0))                 # boom, over the dock
        zr = min(s.Z1, s.ZB + 3.0 + 16.0)
        for y in s.RIBY:                                                             # two ribs
            k = k.union(ext_xz([(s.TS - 0.1, s.ZB + 2.9), (s.TS - 0.1, zr), (s.TS + 3.0, zr), (xend, s.ZB + 5.5), (xend, s.ZB + 2.9)], y, y + 2.5))
        k = k.cut(slot(s.Z0 - 1, s.Z1 + 1)).cut(xc(0, s.ZL, M3, -1, s.TS + 1))        # ONE M3 from the front into the rail's own nut
        if s.SLOTUP:                                                                 # the hole is a slot when the tool sits SLOTUP lower on the other rail
            k = k.cut(box(-1, s.TS + 1, -M3, M3, s.ZL, s.ZL + s.SLOTUP)).cut(xc(0, s.ZL + s.SLOTUP, M3, -1, s.TS + 1))
        return k

    def outline(s, xl, t=0.0):       # plan of scoop and mop: narrow between the docking claws, wide in front; moved in by t
        a, e = s.R0 + s.FLARE[0], s.R0 + s.FLARE[1]
        P = [(s.R0, -s.HALF), (a, -s.HALF), (e, -s.WIDE), (xl, -s.WIDE), (xl, s.WIDE), (e, s.WIDE), (a, s.HALF), (s.R0, s.HALF)]
        w = cq.Workplane("XY").polyline(P).close()
        return w.offset2D(-t) if t else w

    # ---- gripper_chassis
    def micro(s):                    # bought: case, ears, tower, spline; shaft down, at the front
        m = box(s.xb, s.xb + mL, -mW / 2, mW / 2, s.zt, s.zt + mH)
        m = m.union(box(s.xb - mEO, s.xb + mL + mEO, -mW / 2, mW / 2, s.zt + mED, s.zt + mED + mET))
        return m.union(zc(s.xs, s.ys, 5.9, s.zt - TOWER, s.zt)).union(zc(s.xs, s.ys, 2.4, s.zt - TOWER - SPL, s.zt - TOWER))

    def gripper_body(s):
        xs, ze, W, xm = s.xs, s.ze, s.HALF, s.xb + mL / 2
        xf = s.xb + mL + mEO + 3.0                                                   # front edge of the shelf
        k = s.carrier(s.R0 + 2.5)
        k = k.union(box(s.R0, s.R0 + 2.5, -W, W, ze, s.ZB + 3.0))                     # back wall, down to the shelf
        k = k.union(box(s.R0, xf, -W, W, ze, ze + 3.0))                               # shelf: the servo hangs in it
        k = k.union(box(xf - 0.1, xs + s.JAW, -W, s.yj1 + 6.0, ze, ze + 3.0))         # roof over the fixed jaw (8 mm above a brick's studs)
        k = k.union(box(xs + 8.0, xs + s.JAW, s.yj1 - 4.0, s.yj1, s.jz0, ze + 0.1))   # fixed jaw
        for x in (max(xs + 8.0, s.xb + mL + mEO + 0.8), xs + s.JAW - 2.5):                                       # its two gussets, above the brick
            k = k.union(ext_yz([(s.yj1 - 0.1, ze + 0.1), (s.yj1 + 6.0, ze + 0.1), (s.yj1 + 6.0, ze - 2.0), (s.yj1 + 2.0, ze - 7.0), (s.yj1 - 0.1, ze - 7.0)], x, x + 2.5))
        k = k.cut(box(s.xb - 0.3, s.xb + mL + 0.3, -mW / 2 - 0.3, mW / 2 + 0.3, ze - 1, ze + 4))                    # the case goes UP through this from below
        for sx in (1.0, -1.0):                                                       # ear screws: keyhole notches open to the case hole
            x0, x1 = sorted((xm + sx * (mL / 2), xm + sx * mHOLE / 2))
            k = k.cut(box(x0, x1, -M2, M2, ze - 1, ze + 4)).cut(zc(xm + sx * mHOLE / 2, 0, M2, ze - 1, ze + 4))
        zs = s.ZB + 9.0                                                              # LEAD: cable-tie slot through the +y rib; lead runs up the back wall, along the rib, over the nose
        return s._trim(k.cut(box(s.TS + 5.0, s.TS + 8.2, s.RIBY[1] - 0.5, s.RIBY[1] + 3.1, zs, zs + 1.8)))

    def ear_screws(s):               # (x, y) of the two ear screws, rail frame
        xm = s.xb + mL / 2
        return [(xm - mHOLE / 2, 0.0), (xm + mHOLE / 2, 0.0)]

    def gripper_finger(s, phi=0.0):  # phi = 0: parallel to the fixed jaw, GRIPW from it (a 2x4 brick across its 15.8 mm)
        xs, ys, z0, z1, yf = s.xs, s.ys, s.jz0, s.jz1, s.GRIPW / 2
        f = zc(xs, ys, 6.5, z1 - 5.0, z1).union(box(xs - 5.0, xs + 5.0, ys, ys + 16.0, z1 - 5.0, z1))    # hub and the root that takes the horn's arm
        f = f.union(box(xs - 5.0, xs + s.JAW, yf, yf + 4.0, z1 - 5.0, z1)).union(box(xs + 8.0, xs + s.JAW, yf, yf + 4.0, z0, z1))   # blade
        f = f.cut(zc(xs, ys, 2.1, z0 - 1, z1 + 1)).cut(zc(xs, ys, 3.7, z1 - 1.8, z1 + 0.1))               # horn screw and driver from below; horn boss
        f = f.cut(box(xs - 2.6, xs + 2.6, ys, ys + 14.0, z1 - 1.8, z1 + 0.1))                              # single-arm horn, ASSUMED 5.2 x 14 x 1.8 as in the claw
        return rotz(f, xs, ys, phi) if phi else f

    def jaw_gap(s, phi, r):          # opening between the jaw faces at r ahead of the pivot (measured at the finger's face)
        a = math.radians(phi)
        return s.GRIPW / 2 + r * math.sin(a) + s.GRIPW / 2 * math.cos(a)

    # ---- scoop
    def scoop(s):
        xl, tz, H = s.R0 + s.LIP, s.tz, 12.0
        k = s.carrier(s.R0 + 2.5).union(box(s.R0, s.R0 + 2.5, -s.HALF, s.HALF, tz, s.ZB + 3.0))            # back wall = stem
        tray = s.outline(xl).extrude(H).cut(s.outline(xl, 2.0).extrude(H + 1).translate((0, 0, 2.0)))
        tray = tray.cut(box(xl - 2.6, xl + 1, -s.WIDE + 2.0, s.WIDE - 2.0, 1.99, H + 1))                   # open front
        tray = tray.cut(ext_xz([(xl - 9.0, 2.01), (xl + 0.1, 1.2), (xl + 0.1, 3.0), (xl - 9.0, 3.0)], -s.WIDE + 2.0, s.WIDE - 2.0))   # lip: 2 mm floor down to 1.2 at the edge
        return s._trim(k.union(tray.translate((0, 0, tz))))

    # ---- mop_chassis
    def mop(s):
        xl, pz = s.R0 + s.MOPL, s.pz
        k = s.carrier(s.R0 + 2.5).union(box(s.R0, s.R0 + 2.5, -s.HALF, s.HALF, pz, s.ZB + 3.0))
        k = k.union(s.outline(xl).extrude(2.5).translate((0, 0, pz)))                                     # pad plate: hook-and-loop glued under it
        h = min(26.0, s.ZB - pz)
        for y in (-s.HALF, s.HALF - 2.5):
            k = k.union(ext_xz([(s.R0 + 2.4, pz + 2.4), (s.R0 + 2.4, pz + h), (s.R0 + 4.4, pz + h), (s.R0 + s.FLARE[0], pz + 4.4), (s.R0 + s.FLARE[0], pz + 2.4)], y, y + 2.5))
        return s._trim(k)

    def mop_pad(s):                  # bought, soft: microfibre pad on hook-and-loop, PADT thick (ASSUMED), on the floor in the walking stance
        return s.outline(s.R0 + s.MOPL, 1.0).extrude(s.PADT - 0.05).translate((0, 0, s.ZF))

    # ---- scoop for a LEG sweep (2026-12-24 evening; XL330 sets): tray only, no finger. A front leg pushes the object forward over a lip that faces BACK
    # towards that leg; the tray lies ahead of the leg's working area, beside and ahead of the nose-tool zone. The plain `scoop` above stays for the other sets.
    TLIP, TDEEP = 40.0, 44.0             # lip from the rail face; tray depth outside (a 2x4 brick lengthwise is 31.8)
    TY = (56.0, 122.0)                   # the mouth is from TY[0] to TY[1] - 2 (LEFT side: a 2x4 brick across, 15 mm off the mouth's middle either way)
    TH = 12.0

    def leg_tray(s):
        xl, x1, tz, H, (y0, y1), W = s.TLIP, s.TLIP + s.TDEEP, s.tz, s.TH, s.TY, s.HALF
        k = s.carrier(s.R0 + 2.5).union(box(s.R0, s.R0 + 2.5, -W, W, tz, s.ZB + 3.0))                      # back wall = stem
        k = k.union(box(s.R0, xl + 0.1, -W, W, tz, tz + 2.0))                                              # neck: a channel between the docking claws
        for y in (-W, W - 2.0):
            k = k.union(box(s.R0, xl + 0.1, y, y + 2.0, tz, tz + H))
            k = k.union(ext_xz([(s.R0 + 2.4, tz + H - 0.1), (s.R0 + 2.4, tz + 26.0), (s.R0 + 4.4, tz + 26.0), (s.R0 + 20.0, tz + H - 0.1)], y, y + 2.0))
        tray = box(xl, x1, -W, y1, 0, 2.0).union(box(x1 - 2.0, x1, -W, y1, 0, H)).union(box(xl, x1, -W, -W + 2.0, 0, H)).union(box(xl, x1, y1 - 2.0, y1, 0, H))   # floor, front, right, left end
        tray = tray.union(box(xl, xl + 2.0, W - 2.0, y0, 0, H))                                            # rear wall between the neck and the mouth
        tray = tray.cut(ext_xz([(xl - 0.1, 1.2), (xl + 9.0, 2.01), (xl + 9.0, 3.0), (xl - 0.1, 3.0)], y0, y1 - 2.0))     # lip: 2 mm floor down to 1.2 at the edge
        tray = tray.cut(ext_xz([(xl - 0.1, 1.3), (xl + 0.6, 1.3), (xl - 0.1, 0.5)], y0, y1 - 2.0))         # 45 deg bevel on the lip's top edge
        return s._trim(k.union(tray.translate((0, 0, tz))))

def project(P, cam, target, fov=24.0, size=(1040, 780)):
    """World point -> pixel of a lc.shot picture (perspective, fov across the width, up = z)."""
    cam, target, P = np.asarray(cam, float), np.asarray(target, float), np.asarray(P, float)
    f = (target - cam) / np.linalg.norm(target - cam)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    v = P - cam
    k = (size[0] / 2) / math.tan(math.radians(fov) / 2)
    return size[0] / 2 + k * (v @ r) / (v @ f), size[1] / 2 - k * (v @ u) / (v @ f)


def label(path, cam, target, labels, fov=24.0, size=(1040, 780), fs=21):
    """Write names into a rendered panel: labels = [(text, world point, (dx, dy) of the text box from the point in pixels)]."""
    from PIL import Image, ImageDraw, ImageFont
    im = Image.open(path).convert("RGB")
    sx, sy = im.size[0] / size[0], im.size[1] / size[1]
    d = ImageDraw.Draw(im)
    try:
        font = ImageFont.truetype("DejaVuSans-Bold.ttf", int(fs * sx))
    except OSError:
        font = ImageFont.load_default()
    for text, P, (dx, dy) in labels:
        px, py = project(P, cam, target, fov, size)
        px, py = px * sx, py * sy
        w, h = d.textlength(text, font=font), fs * sx * 1.25
        bx = min(max(px + dx * sx - w / 2, 6), im.size[0] - w - 14)
        by = min(max(py + dy * sy - h / 2, 6), im.size[1] - h - 10)
        cx, cy = bx + w / 2, by + h / 2
        d.line((px, py, cx, cy), fill="#111111", width=max(2, int(2 * sx)))
        d.ellipse((px - 5, py - 5, px + 5, py + 5), fill="#111111")
        d.rounded_rectangle((bx - 7, by - 4, bx + w + 7, by + h + 4), radius=6, fill="#ffffff", outline="#111111", width=2)
        d.text((bx, by), text, fill="#111111", font=font)
    im.save(path)
    return path
