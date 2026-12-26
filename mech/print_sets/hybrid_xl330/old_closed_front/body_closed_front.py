"""Hybrid body for the stacked-knee legs: pan, lid (camera bracket + tray posts), front cover, tray. Built on low_drawer_xl330.py."""
import sys, pathlib
H = pathlib.Path(__file__).resolve().parent; sys.path.insert(0, str(H.parent / "low_drawer_xl330"))
import low_drawer_xl330 as d, elec, cadquery as cq
from low_drawer_xl330 import box, rbox, zc, xc, four, two, XH, YH, MH, BYI, BYO, XR, XF, WALL, FLT, ZL0, ZL1, GUT, PX0, PYO, BOSSX, BOSSY, ZBOSS, M3X, M3Y
HB = 12.0; ZH0, ZH1 = HB, HB + 23.0
PXE = 66.5
CAM_O, PITCH = (61.0, 0.0, 50.6), 18.0
BC, BH = (-34.0, 0.0), (22.5, 32.5)                    # PLACEHOLDER: main board 52 x 72, holes 3.5 in from its corners
PIC = 12.0; PIH = [(PIC + a, b) for a in (-29.0, 29.0) for b in (-11.5, 11.5)]
TS = [(a, b) for a in (-46.0, 46.0) for b in (-42.0, 42.0)]; ZT = 41.8
CS = [(56.5, s * 34.0) for s in (1, -1)]; XP0, XP1 = 62.8, 64.8
def hexz(x, y, af, z0, z1): return cq.Workplane("XY").polygon(6, af / 0.8660254).extrude(z1 - z0).translate((x, y, z0))
def pan():
    p = box(XR, XF, -BYO, BYO, 0, ZL0).edges("|Z and <X").fillet(4.0).cut(box(XR + WALL, XF + 1, -BYI, BYI, FLT, ZL0 + 1))
    pod = box(PX0, PXE, BYO - 0.1, PYO, 0, ZH0).union(box(PX0 - 2, PX0, BYO - 0.1, PYO + 2, 0, ZH1)).union(box(PX0 - 2, PXE, PYO, PYO + 2, 0, ZH1))
    pod = pod.union(box(BOSSX[0], BOSSX[1] + 0.1, BOSSY[0], BOSSY[1], 0, ZBOSS))
    for sy in (1.0, -1.0):
        pod = pod.cut(zc(XH + MH[2], YH + sy * MH[0], 1.15, -1, ZH0 + 1)).cut(zc(XH + MH[2], YH + sy * MH[0], 2.2, -0.01, ZH0 - 2.5))
    pod = pod.cut(zc(M3X, M3Y, 1.7, 25.6, ZBOSS + 1)).cut(box(M3X - 2.9, M3X + 2.9, M3Y - 3.2, BOSSY[1] + 0.1, 27.6, 30.4))
    p = p.union(four(pod))
    p = p.cut(four(box(XH + MH[2] - 4.1, XH + MH[2] + 4.1, BYI - 0.1, BYO, ZH1 - 0.3, ZL0 + 1)))
    p = p.cut(four(box(60.6, PXE + 1, BYO - 0.1, YH - 5.5, 6.0, ZH0 + 0.01)))              # servo lead: slot in the shelf ...
    p = p.cut(four(box(60.6, 62.6, BYI - 1, BYO + 0.1, 6.0, ZL0 + 1)))                       # ... and an open notch into the bay
    for sx in (1, -1):
        for sy in (1, -1):
            x, y = BC[0] + sx * BH[0], BC[1] + sy * BH[1]
            p = p.union(zc(x, y, 3.5, FLT - 0.1, 6.0)).cut(zc(x, y, 1.45, -1, 7.0)).cut(zc(x, y, 2.7, -0.01, FLT))
    for sy in (1, -1): p = p.cut(box(XP0 - 4.2, XP0 - 1.8, *sorted((sy * 25.8, sy * 38.2)), -1, FLT + 1))
    p = p.union(d.cc.dovetail_x(XR + 0.05, 0, 4.0, 32.0, sgn=-1.0)).cut(xc(0, 18.0, 1.7, XR - 5, XR - 1.0))
    return p.cut(box(XR - 1, XR + WALL + 1, 14.0, 30.0, 9.0, 20.0))                       # PLACEHOLDER power / USB-C window
def cover():
    """Front cover: hooks into two floor slots, held by two M3 screws through the lid into captive nuts."""
    k = box(XP0, XP1, -BYI + 0.3, BYI - 0.3, FLT + 0.2, ZL0 - 0.2)
    for sy in (1, -1):
        y0, y1 = sorted((sy * 26.0, sy * 38.0))
        k = k.union(box(XP0 - 4.0, XP0 + 0.1, y0, y1, FLT + 0.2, FLT + 2.2)).union(box(XP0 - 4.0, XP0 - 2.0, y0, y1, 0.2, FLT + 0.3))
        x, y = CS[0 if sy > 0 else 1]
        k = k.union(box(x - 5.5, XP0 + 0.1, y - 5.5, y + 5.5, ZL0 - 9.2, ZL0 - 0.2)).cut(zc(x, y, 1.7, ZL0 - 12, ZL0)).cut(box(x - 6, x + 2.9, y - 2.9, y + 2.9, ZL0 - 6.2, ZL0 - 3.4))
    for z in (9.0, 14.0, 19.0): 
        for y in (-32.0, 0.0, 32.0): k = k.cut(rbox(XP0 - 1, XP1 + 1, y - 13.0, y + 13.0, z, z + 2.6, 1.2, "|X"))
    return k
def cheeks():
    d.TOOL_O, d.TOOL_PITCH = CAM_O, PITCH; d.M_TOOL = elec.M_cam(CAM_O, PITCH); return d.tool_bars()
def lid():
    f = box(XR, XF, -BYO, BYO, ZL0, ZL1).edges("|Z and <X").fillet(4.0)
    tab = box(BOSSX[0], XH - 14.5, BYO - 0.1, PYO + 2, ZL0, ZL1)
    for sy in (1.0, -1.0): tab = tab.union(zc(XH + MH[2], YH + sy * MH[0], 3.8, ZH1, ZL0 + 0.1))
    tab = tab.union(box(BOSSX[0], BOSSX[1], BOSSY[0], BOSSY[1], ZBOSS, ZL0 + 0.1))
    for sy in (1.0, -1.0): tab = tab.cut(zc(XH + MH[2], YH + sy * MH[0], 1.15, ZH1 - 1, ZL1 + 1)).cut(zc(XH + MH[2], YH + sy * MH[0], 2.2, ZH1 + 1.8, ZL1 + 0.01))
    tab = tab.cut(zc(M3X, M3Y, 1.7, ZBOSS - 1, ZL1 + 1)).cut(zc(M3X, M3Y, 3.0, ZL1 - 2.2, ZL1 + 0.01))
    f = f.union(four(tab))
    for k in range(7): f = f.cut(rbox(-48.0, -28.0, -31.5 + 10 * k, -28.5 + 10 * k, ZL0 - 1, ZL1 + 1, 1.4))
    for x, y in PIH:
        s = 1.0 if y > 0 else -1.0
        f = f.union(zc(x, y, 3.1, ZL0 - 5.0, ZL0 + 0.1).cut(box(x - 4, x + 4, *sorted((y - s * 2.95, y - s * 4)), ZL0 - 6, ZL0)))
    for x, y in PIH: f = f.cut(zc(x, y, 1.35, ZL0 - 6, ZL1 + 1)).cut(hexz(x, y, 5.1, ZL0, ZL1 + 0.02))
    for x, y in TS: f = f.union(zc(x, y, 5.5, ZL0, ZT)).cut(zc(x, y, 1.7, ZL0 - 1, ZT + 1)).cut(hexz(x, y, 5.8, ZL0 - 0.01, ZL0 + 2.6))
    for x, y in CS: f = f.cut(zc(x, y, 1.7, ZL0 - 1, ZL1 + 1))
    f = f.union(cheeks())
    return f.cut(rbox(50.0, 57.0, -7.0, 7.0, ZL0 - 1, ZL1 + 1, 1.2))                          # camera ribbon goes straight down to the Pi
def tray():
    from sreach import plain_tray
    t = plain_tray()
    for x, y in TS: t = t.cut(zc(x, y, 1.7, ZT - 1, ZT + 4))
    return t
def parts(): return dict(pan=pan(), lid=lid(), front_cover=cover(), tray=tray())
