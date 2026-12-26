"""Hybrid body for the stacked-knee legs: pan, lid (camera bracket + tray posts), tray; open drawer in front, electronics behind the cross wall. Built on low_drawer_xl330.py."""
import sys, pathlib
H = pathlib.Path(__file__).resolve().parent; sys.path.insert(0, str(H.parent / "low_drawer_xl330"))
import low_drawer_xl330 as d, elec, cadquery as cq
from low_drawer_xl330 import box, rbox, zc, xc, four, two, XH, YH, MH, BYI, BYO, XR, XF, WALL, FLT, ZL0, ZL1, GUT, PX0, PYO, BOSSX, BOSSY, ZBOSS, M3X, M3Y
HB = 12.0; ZH0, ZH1 = HB, HB + 23.0
PXE = 66.5
XG = 62.0                                               # cross groove under the hip servo: from here to the pod's end
CAM_O, PITCH = (61.0, 0.0, 50.6), 18.0
BC, BH = (-33.5, 0.0), (24.5, 32.5)                    # rev F main board (hardware/rev_f/place.py) 56 x 72, holes 3.5 in from its corners; board point (u, v) -> x = -5.5 - v, y = 36 - u
PIC = -20.1                                            # Pi sits face down on the board; its camera connector is at the robot's left, this x
SLOT = (-21.0, 27.8, 4.6, 13.8)                        # rear opening y0, y1, z0, z1: XT30 (y 20), USB-C power (7.4), legs switch (-2.4), USB-C MCU (-12.2)
TS = [(a, b) for a in (-46.0, 46.0) for b in (-42.0, 42.0)]; ZT = 41.8

def hexz(x, y, af, z0, z1): return cq.Workplane("XY").polygon(6, af / 0.8660254).extrude(z1 - z0).translate((x, y, z0))
GY = 60.0                                               # outer face of the side cable channels
def pan():
    p = box(XR, 1.0, -BYO, BYO, 0, ZL0).edges("|Z and <X").fillet(4.0).cut(box(XR + WALL, -1.0, -BYI, BYI, FLT, ZL0 + 1))      # rear electronics bay, cross wall at x = -1..1
    side = box(0.9, XF, BYI, BYO, 0, ZL0)                                                                                     # open front: the drawer slides in here
    side = side.union(d.prism("YZ", [(BYI + 0.1, d.ZLEDGE - 4.5), (BYI - 2.2, d.ZLEDGE - 2.2), (BYI - 2.2, d.ZLEDGE), (BYI + 0.1, d.ZLEDGE)], 1.0, XF - 2.0))
    side = side.union(box(50.0, 53.0, BYI - 2.2, BYI + 0.1, d.ZLEDGE - 0.1, d.ZLEDGE + 0.6))
    side = side.union(box(-PX0 + 1, PX0 - 1, BYO - 0.1, GY, 0, ZL0).cut(box(-PX0 - 1, PX0 + 1, BYO, GY - 1.8, 2.0, ZL0 + 1)))     # cable channel, closed by the lid
    p = p.union(two(side))
    pod = box(PX0, PXE, BYO - 0.1, PYO, 0, ZH0).union(box(PX0 - 2, PX0, BYO - 0.1, PYO + 2, 0, ZH1)).union(box(PX0 - 2, PXE, PYO, PYO + 2, 0, ZH1))
    pod = pod.union(box(BOSSX[0], BOSSX[1] + 0.1, BOSSY[0], BOSSY[1], 0, ZBOSS))
    pod = pod.cut(zc(XH + MH[2], YH + MH[0], 1.15, -1, ZH0 + 1)).cut(zc(XH + MH[2], YH + MH[0], 2.2, -0.01, ZH0 - 2.5))      # outer tail screw only: the inner one's place is the lead's
    pod = pod.cut(zc(M3X, M3Y, 1.7, 25.6, ZBOSS + 1)).cut(box(M3X - 2.9, M3X + 2.9, M3Y - 3.2, BOSSY[1] + 0.1, 27.6, 30.4))
    p = p.union(four(pod))
    p = p.cut(four(box(PX0 - 0.1, PXE + 1, BYO - 0.12, GY - 1.8, 5.0, ZH0 + 0.01).union(box(PX0 - 2.1, PX0 + 0.1, BYO, GY - 1.8, 5.0, ZL0 + 1))))   # servo lead: under the servo, back through an open notch into the channel
    p = p.cut(four(box(XG, PXE + 1, GY - 1.9, PYO, 5.0, ZH0 + 0.01)))                                                          # 2026-12-25 chained leads: the hip servo's OUTER socket (x 65.1-74.9, y 70-73.6) is open from below; its lead crosses under the servo, behind the hub, into the slot above
    p = p.cut(four(box(XH + MH[2] - 4.1, XH + MH[2] + 4.1, BYI - 0.1, BYO, ZH1 - 0.3, ZL0 + 1)))
    p = p.cut(two(box(-24.0, -8.0, BYI - 1, BYO + 0.1, 12.0, 26.0)))                                                           # channel -> electronics bay
    for sx in (1, -1):
        for sy in (1, -1):
            x, y = BC[0] + sx * BH[0], BC[1] + sy * BH[1]
            p = p.union(zc(x, y, 3.5, FLT - 0.1, 6.0)).cut(zc(x, y, 1.45, -1, 7.0)).cut(zc(x, y, 2.7, -0.01, FLT))
    p = p.union(d.cc.dovetail_x(XR + 0.05, 0, 15.4, 32.0, sgn=-1.0)).cut(xc(0, 23.7, 1.7, XR - 5, XR - 1.0))
    return p.cut(box(XR - 1, XR + WALL + 1, *SLOT).edges("|X").fillet(2.0))
LED_Y, LED_H = (15.5, 39.0), 11.0                      # light pads either side of the camera: 23.5 x 11 mm faces (longer ones meet the front legs' leads), tilted down as the camera is
def led_pad():
    """Wedge on the lid's front strip, in front of the tray's wall: a flat face for a piece of stick-on 5 V LED strip (up to 10 mm wide, 23 long).
    Leads run back on the lid, under the tray, to the cable hole beside the tray (20 mm) and down the side channel to J24 / J25."""
    import math
    s, c = math.sin(math.radians(PITCH)), math.cos(math.radians(PITCH)); zb = ZL1 - 0.1
    P = [(XF - 5.5, zb), (XF - LED_H * s, zb), (XF, zb + LED_H * c), (XF - 5.5, zb + LED_H * c)]
    return cq.Workplane("XZ").polyline(P).close().extrude(-(LED_Y[1] - LED_Y[0])).translate((0, LED_Y[0], 0))
def cheeks():
    d.TOOL_O, d.TOOL_PITCH = CAM_O, PITCH; d.M_TOOL = elec.M_cam(CAM_O, PITCH); return d.tool_bars()
def lid():
    f = box(XR, XF, -BYO, BYO, ZL0, ZL1).edges("|Z and <X").fillet(4.0)
    f = f.union(two(box(-PX0 + 1, PX0 - 1, BYO - 0.1, GY, ZL0, ZL1)))
    tab = box(BOSSX[0], XH - 14.5, BYO - 0.1, PYO + 2, ZL0, ZL1)
    for sy in (1.0, -1.0): tab = tab.union(zc(XH + MH[2], YH + sy * MH[0], 3.8, ZH1, ZL0 + 0.1))
    tab = tab.union(box(BOSSX[0], BOSSX[1], BOSSY[0], BOSSY[1], ZBOSS, ZL0 + 0.1))
    for sy in (1.0, -1.0): tab = tab.cut(zc(XH + MH[2], YH + sy * MH[0], 1.15, ZH1 - 1, ZL1 + 1)).cut(zc(XH + MH[2], YH + sy * MH[0], 2.2, ZH1 + 1.8, ZL1 + 0.01))
    tab = tab.cut(zc(M3X, M3Y, 1.7, ZBOSS - 1, ZL1 + 1)).cut(zc(M3X, M3Y, 3.0, ZL1 - 2.2, ZL1 + 0.01))
    f = f.union(four(tab))
    for x0, k in [(a, k) for a in (-58.0, -21.0) for k in range(1, 6)]: f = f.cut(rbox(x0, x0 + 14.0, -31.5 + 10 * k, -28.5 + 10 * k, ZL0 - 1, ZL1 + 1, 1.4))
    for x, y in TS: f = f.union(zc(x, y, 5.5, ZL0, ZT)).cut(zc(x, y, 1.7, ZL0 - 1, ZT + 1)).cut(hexz(x, y, 5.8, ZL0 - 0.01, ZL0 + 2.6))
    f = f.cut(four(rbox(41.0, 52.4, BYO + 0.4, GY - 1.9, ZL0 - 1, ZL1 + 1, 1.0)))                    # knee lead and claw lead come up here, beside the tray
    f = f.union(cheeks())
    f = f.union(two(led_pad()))                                                                      # 2026-12-25: front lights for the camera
    return f.cut(rbox(PIC - 7.0, PIC + 7.0, 35.5, 43.0, ZL0 - 1, ZL1 + 1, 1.2))                          # camera ribbon: back on the lid under the tray, one fold, down here
def tray():
    from sreach import plain_tray
    t = plain_tray()
    for x, y in TS: t = t.cut(zc(x, y, 1.7, ZT - 1, ZT + 4))
    return t
def parts(): return dict(pan=pan(), lid=lid(), tray=tray())
