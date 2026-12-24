"""Base parts corrected for the print service's rules (2026-12-24): every wall, web and ring of plastic at least 1.6 mm,
every part at least 2 mm thick. `base_xl330.py` itself is not edited; these functions take its parts and add or remove
material where the mesh measurement (kit.thinnest) found thinner sections. What was found in the base and what is done:

  tub     0.4 mm ring between each board post (7 mm) and its screw head's counterbore (6.2 mm)  -> 9.6 mm collar at the post's foot
  coxa    0.3 mm sliver between the lower idler-side knee case screw hole and the lead notch      -> notch starts 1.6 mm from the hole
          0.8 mm round the idler screw holes in the 16 mm boss on the hip idler; 1.3 mm on the horn  -> both bosses 17.8 mm
  link    0.8 mm between the foot servo's case screw holes and the plates' edges; head counterbores broke out  -> 7.8 mm lugs round the four screws
          0.8 mm in the knee idler boss                                                            -> 17.8 mm
  shin, cshin   0.8 mm in the ankle idler boss                                                     -> 17.8 mm
  cshin   0.3 mm between the inner ear screw hole and the tower channel, 1.25 mm between the outer one and the pocket  -> slivers cut away
          (the holes open into the pocket; the ears still bear either side)
          1.3 mm housing wall over the micro servo                                                 -> 1.8 mm (0.5 added outside; the finger's journal is 0.5 shorter so that it still goes in)
          1.15 mm across each corner of the housing, between an ear slot's corner and the 4 mm round outside  -> corners rounded 2 mm instead: 2.0
          0.55 mm web between the thumb's window and the rail lock's nut slot                      -> window 1.1 mm shorter
  finger  1 mm lip under the pad running out to a knife edge                                       -> cut off; pad recess 2.0 deep
  tpu_fpad  1.5 mm thick (refused: minimum 2 mm)                                                   -> 2.0
  tpu_shoe  1.5 mm pad and outer wall                                                              -> 2.1 (0.6 added outside; the finger's pad face moves with it)
Second pass (same day, after the independent probe in ../wall_probe): nothing is left AT 1.6. Housing wall 1.6 -> 1.8, housing corners,
shoe 1.8 -> 2.1 and its sole 2.0 -> 2.2 (the probe asks 2.0 of TPU), thumb window web 1.65 -> 1.85, and 1.8 instead of 1.6 beside the bracket's knee case screw.
"""
import base_xl330 as b
from base_xl330 import box, zc, yc, xc

BOSS = b.PCD_R + b.M2 + 1.7          # 8.9: boss radius that leaves 1.6 mm outside the horn / idler screw holes
LUG = b.M2H + 1.7                    # 3.9: lug round a foot-servo case screw and its head counterbore
POST_R = 3.1 + 1.7                   # collar round a board post's counterbore
SOFT = 0.6                           # TPU added to the shoe's pad and outer wall: 2.1 mm
PAD_T = 2.0                          # finger pad
SOLE = 0.2                           # TPU added under the thumb's tip (the tip is cut shorter by this)


def tub_posts(t):
    for x, y in b.POSTS:
        t = t.union(zc(x, y, POST_R, b.ZF0 + b.FLR - 0.05, b.ZF0 + b.FLR + 2.0))
        t = t.cut(zc(x, y, b.M3, b.ZF0 - 1, b.BZ + 1)).cut(zc(x, y, 3.1, b.ZF0 - 1, b.ZF0 + 2.2))
    return t


def tub():
    return tub_posts(b.tub())


def coxa():
    p = b.coxa().union(zc(0, 0, BOSS, b.ZB1, -b.HT)).union(zc(0, 0, BOSS, b.ZTB, b.ZT0))
    xh = b.XK + b.CASE_H1
    p = p.union(box(b.CRI - 4.1, xh + b.M2 + 1.8, -b.PW, -b.HY - b.c, b.ZT1 - 0.1, b.KZ - b.W / 2 + 4.6))
    p = p.cut(zc(0, 0, b.HORN_BORE, b.ZTB - 1, b.ZT1 + 1)).cut(zc(0, 0, 1.8, b.ZB0 - 1, 0))
    for k in range(4):
        x, y = b.pcd(0, 0)[k]
        p = p.cut(zc(x, y, b.M2, b.ZTB - 1, b.ZT1 + 1)).cut(zc(x, y, b.M2, b.ZB0 - 1, 0))
    for sz in (1.0, -1.0):
        p = p.cut(yc(xh, b.KZ + sz * b.CASE_HX, b.M2, -b.PW - 1, b.PW + 1))
    return p


def _idler_boss(s):
    s = s.union(yc(0, 0, BOSS, -b.PI0, -b.HY - b.HT))
    return b.disc_holes_y(s, 0, 0, -b.PI1 - 1, -b.HY, bore=1.8)


def link():
    k = b.link()
    u = b.FEM + b.CASE_H1
    for sv in (1.0, -1.0):
        v = sv * b.CASE_HX
        k = k.union(yc(u, v, LUG, b.HY + b.c, b.PY1)).union(yc(u, v, LUG, -b.PI1, -b.HY - b.c))
    k = _idler_boss(k)
    for sv in (1.0, -1.0):
        v = sv * b.CASE_HX
        k = k.cut(yc(u, v, b.M2, b.HY, b.PY1 + 1)).cut(yc(u, v, b.M2H, b.HY + b.c + 3.0, b.PY1 + 1))
        k = k.cut(yc(u, v, b.M2, -b.PI1 - 1, -b.HY)).cut(yc(u, v, b.M2H, -b.PI1 - 1, -b.HY - b.c - 3.0))
    return k


def shin():
    return _idler_boss(b.shin())


HY1X = b.HY1 + 0.5                   # outer face of the thickened housing wall
b.JOUR = 2.0                         # finger journal 0.5 shorter (base 2.5), so the finger still goes in sideways past the thicker wall; base functions read this
def cshin():
    s = _idler_boss(b.cshin())
    s = s.union(b.ext(b.poly_housing(), b.HY1 - 0.1, HY1X))                                  # housing wall 1.3 -> 1.8
    r4 = b.ext(b.poly_housing(), b.HY0 - 1, HY1X + 1)
    for xo, sx in ((b.HX0, 1.0), (b.HX1, -1.0)):                                             # housing corners: 2 mm round instead of 4 (1.15 -> 2.0 across the corner at the ear slots)
        for zo, sz in ((b.HZ0, 1.0), (b.HZ1, -1.0)):
            x0, x1 = sorted((xo, xo + sx * 4.0))
            z0, z1 = sorted((zo, zo + sz * 4.0))
            xa, xb = sorted((xo - sx * 0.1, xo + sx * 2.0))
            za, zb = sorted((zo - sz * 0.1, zo + sz * 2.0))
            off = box(xa, xb, b.HY0 - 1, HY1X + 1, za, zb).cut(yc(xo + sx * 2.0, zo + sz * 2.0, 2.0, b.HY0 - 2, HY1X + 2))
            s = s.union(box(x0, x1, b.HY0, HY1X, z0, z1).cut(off).cut(r4))
    s = s.cut(yc(b.PX, b.PZ, 6.2, b.HY1 - 1, HY1X + 1))
    xh = (b.XS0 + b.XS1) / 2
    y_ear = b.YT - b.mED + 0.3
    for x in (xh - b.mHOLE / 2, xh + b.mHOLE / 2):
        s = s.cut(yc(x, b.PZ, b.M2, b.YT - b.mED - b.mET - 1, HY1X + 1))
    s = s.cut(box(xh - b.mHOLE / 2, b.XS0 - 0.2, y_ear - 0.1, HY1X + 1, b.PZ - b.M2, b.PZ + b.M2))        # inner ear hole opens into the tower channel
    s = s.cut(box(b.XS1 + 0.2, xh + b.mHOLE / 2, y_ear - 0.1, b.YT + 0.31, b.PZ - b.M2, b.PZ + b.M2))     # outer ear hole opens into the pocket
    zl = (b.CRZ0 + b.CRZ1) / 2
    s = s.cut(box(-30, 30, -b.JW - 1, b.JW + 1, -b.TIB - 1, -b.TIB + 2.0 + SOLE))                # thumb tip shorter: the shoe's sole is 2.2 instead of 2.0
    s = s.union(box(1.15, 5.35, -b.JW, b.JW, zl - 2.9 - 1.85, -b.TIB + 24.05).cut(box(2.2, 4.9, -2.9, b.JW + 1, zl - 2.9, zl + 2.9)))   # window ends 1.85 below the nut slot
    return s


class _soft:                          # the base's claw outlines with the pad face moved out by SOFT and a 2 mm pad
    def __enter__(self):
        self.old = (b.XM, b.XSH, b.RP)
        b.XM, b.XSH, b.RP = self.old[0] - SOFT, self.old[1] + SOFT, PAD_T
    def __exit__(self, *a):
        b.XM, b.XSH, b.RP = self.old


def shoe():
    with _soft():
        return b.shoe().union(b.ext(b.poly_core(), -b.JW, b.JW).intersect(box(-30, 30, -b.JW, b.JW, -b.TIB, -b.TIB + 2.0 + SOLE)))


def finger():
    with _soft():
        f = b.finger()
        return f.cut(box(b.XM - b.RP, b.XM + 1, -b.JW - 1, b.JW + 1, b.ZTD - 1.0, b.ZTD + 1.01))            # no lip under the pad


def fpad():
    with _soft():
        return b.fpad()


def apply(s, tub_too=True):
    s.update(coxa=coxa(), link=link(), shin=shin(), cshin=cshin(), shoe=shoe(), finger=finger(), fpad=fpad())
    if tub_too:
        s["tub"] = tub()
    return s
