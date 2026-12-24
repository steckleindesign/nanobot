"""SHARED BASE for the `mg92b` print sets (2026-12-23): the stacked-knee chassis and the claw leg, redrawn round the
MG92B / MG90S micro servo and made printable. Design scripts import this module; importing builds nothing.

Layout (the idea of variants_2026-12-22/sprawl_stacked_knee + stack_leg_claw, kept):
  hip    standing in a tub pocket, shaft vertical at the outer end, held by its two ears (M2 down into nut slots).
  knee   lying on its side on the hip bracket's platform, directly above the hip servo, shaft level and square to the leg,
         body pointing inward. Held by its two ears (M2 along y into nut slots in two lugs).
  foot   lying on its side along the thigh, shaft level at the outer end, held by its two ears the same way.
  claw   (front legs) a fourth MG92B lying on its side in the shin's head, one finger on its horn, fixed thumb = the sole.
Both boards sit in a bay between the front and rear hips under a flat lid.

The MG92B has ears and ONE shaft. Every joint here is carried the same way (say "plate + bush"):
  horn side   the moving part has a 4.85 mm plate that passes UNDER the horn arm, with a 5.2 mm slot so it can slide past the
              bare spline. The stock single-arm horn is then pushed onto the spline and drops into an arm-shaped pocket in the
              plate's outer face (the fit of the owner's femur plate rev D: 0.15-0.2 mm round the arm). The horn's own
              screw holds the horn; the plate is trapped between the servo's gear casing and the horn arm.
  far side    a second plate on the moving part, 2.5 mm thick with an 8.4 mm bore, turns on a printed flanged BUSH that is
              clamped by one M3 x 8 screw to the part that holds the servo, in line with the shaft (nut in a hex pocket
              under the servo; no register recess since 2026-12-24, the clamped bush and the screw take the shear). Hip: under the tub's tongue. Knee: on a pad of the
              hip bracket behind the knee servo's bottom. Ankle: on the thigh's plate behind the foot servo's bottom.
  finger      honestly CANTILEVERED on the claw servo's horn (plate under the horn arm, no far-side pivot): it only carries
              the grip force, the robot walks on the thumb.

Frames (as the concept scripts). Leg: x outward, y across the leg, z up, hip axis = z axis, z = 0 = underside of the hip
servo. Thigh: knee axis at the origin, u (= x) along the thigh, v (= z) up. Shin: ankle axis at the origin, stick along -z.
Chassis: X forward, Y left, z as in the leg frame. `std`: a servo's own frame, shaft = +z axis through the origin, case
bottom at z = 0, body towards -x, ears at z 20.5-22.5.
Angles: theta hip (0 = straight ahead for a front leg, 90 = straight out, drawn 45); alpha thigh above level (drawn -10);
psi shin from the thigh's line (90 = square, drawn 80 = plumb); phi finger opening (0 = shut).
Handed parts: the front-left leg is drawn; front-right and rear-left are its mirror image (the servo is symmetric about
its own long mid-plane, so a mirrored assembly is a valid assembly), rear-right is the drawn leg turned half a turn.

Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python base_mg92b.py [check | spp]
  check -> numbers, clash checks, ranges, assembly proof; a number -> the same from cache, STEP files and base_mg92b.png"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
MECH = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(MECH, "chassis_concept"))
import chassis_concept as cc         # helpers and review colours only; importing builds nothing
from chassis_concept import box, rbox, zc, yc, xc, dovetail_x, slot_x, RAIL_D, RAIL_F
lc = cc.lc
TMP = lc.TMP
SLUG, PRE = "base_mg92b", "bmg"

# ---- MG92B, MEASURED by the owner 2026-12-02 (hip_bracket.py, leg_concept.py) unless marked ----
L, W, HC = 22.5, 12.0, 25.0          # case length, width, bottom to the flat case top
mL, mW, mH = L, W, HC                # the names stack_leg_claw.py uses
EO, EZ0, EZ1 = 4.25, 20.5, 22.5      # ear overhang past each end; ear underside and top above the case bottom
EH = 2.75                            # ear hole centre from the case end (holes 28 apart, 2 mm)
OFF = 5.0                            # shaft from the nearer end
CAS_R, CAS_H = 5.9, 4.0              # round gear casing on the case top
SPL_R, SPL_H = 2.4, 9.0              # spline tip above the case top
ARM_Z0, ARM_T = 7.0, 2.0             # ASSUMED (leg_concept.py): horn arm's near face above the case top; arm thickness (measured 2.0)
HUB_R, HORN_L = 3.5, 16.5            # horn hub radius, hub centre to arm tip (measured); arm 6 wide at the hub, 3.5 at the tip
LEAD_AT_SHAFT_END = True             # ASSUMED: the lead leaves the short end face nearest the shaft, at the bottom
SERVO_G, STALL = 13.6, 2.5           # g (13.4-13.8 measured); kg.cm stall used for every number (catalogue: MG90S 1.8-2.2, MG92B 3.1-3.5 at 4.8-6 V)
MICRO_G, MTQ = SERVO_G, STALL
HY, c = HC / 2, 0.3                  # knee, foot servos are centred on y = 0; clearance to a servo case
M2, M3 = 1.2, 1.7                    # clearance hole radii (2.4, 3.4)
M2E = 1.1                            # ear screw holes: 2.2 mm (the fit of the femur plates), to leave more plastic beside the servo
# ---- the joint standard ("plate + bush"), in a servo's std frame ----
PZI, PZF, PZO = HC + CAS_H + 0.3, HC + ARM_Z0 - 0.15, HC + ARM_Z0 + ARM_T + 0.15   # horn plate: inner face, pocket floor, outer face
PADT = 4.2                           # pivot pad thickness (hex pocket 2.6 + 1.6 solid)
PY0, PY1 = PZI - HY, PZO - HY        # +y (horn) plate of thigh and shin, side frames: 16.8 .. 21.65
NY0, NY1 = -HY - 0.3 - PADT - 0.3 - 2.5, -HY - 0.3 - PADT - 0.3      # -y (bush) plate: -19.8 .. -17.3
PADY0, PADY1 = -HY - 0.3 - PADT, -HY - 0.3                           # pivot pad behind a servo's bottom: -17.0 .. -12.8
RR, RB = 8.5, 6.5                    # ring radius of a horn plate, of a bush plate
# ---- leg layout ----
XK = 9.0                             # knee axis outboard of the hip axis
ZT0 = HC + CAS_H + 0.4               # underside of the hip bracket's platform (clears the hip servo's casing)
ZT1 = HC + ARM_Z0 + ARM_T + 0.5 + 1.5 + 0.3          # its top: above the hip horn's screw head
KZ = ZT1 + c + W / 2                 # knee axis height
ZB0, ZB1 = -PADT - 0.3 - 2.5, -PADT - 0.3            # hip bracket's bottom arm, under the tub's tongue
XW0, XW1, WEB = 13.0, 15.6, 7.0      # web (the tub's outer ear column sweeps 12.6); half width
LUGX = 1.5                           # a lug runs this far past the ear tip (1.8 mm of plastic beyond the M2 hole)
LUGT = 5.1                           # lug thickness under an ear: 1.6 + nut slot 1.9 + 1.6
TAILX, PTAIL = XK - (L - OFF) - EO - LUGX, XK - (L - OFF) - EO - LUGX - 0.85    # inner end of the cradle lug, of the platform
XPL, PW = XK + OFF + EO + LUGX, 15.0  # outer end and half width of the platform
ANG_SHIN = 180.0                     # the ankle horn's arm, std frame of the foot servo: along the shin's -x (inboard when plumb)
ANG_HIP = 45.0                       # the hip horn's arm lies this way in the platform (leg frame)
FEM, TIB = 41.0, 68.0                # knee axis -> ankle axis, ankle axis -> floor
U0, U1, BV0, BV1 = 15.8, 18.4, 1.5, 6.0              # thigh cross bar (the knee servo's outer ear and lug sweep 11.9)
NECK, BAR0, BAR1 = 5.0, 12.7, 15.2   # shin: half width of the plates and bar; cross bar below the ankle axis (the thigh's end sweeps 11.9)
COL = 5.0                            # half width of the stock shin's stick
CZ0, CZ1 = -TIB + 12.0, -BAR1 - 14.0
RZ0, RZ1 = CZ0 + 1.0, CZ0 + 21.0     # stock shin rail (standard dovetail, 20 mm)
A0 = -10.0
PSI0 = 90.0 + A0
SPLAY = 45.0
ZA0 = KZ + FEM * math.sin(math.radians(A0))
XA0 = XK + FEM * math.cos(math.radians(A0))
FLOOR = ZA0 - TIB                    # drawn pose, leg frame
# ---- claw (front shins), shin frame ----
YT = 11.0                            # claw servo's case top face (y); shaft along +y
PX, PZ = -10.0, -BAR1 - 0.5 - W / 2  # finger pivot = claw servo shaft, at the servo's INNER end
XS0, XS1 = PX - OFF, PX - OFF + L    # the claw servo case's inner and outer ends
YB0 = YT - HC                        # its bottom face
HX0, HX1 = XS0 - EO - LUGX, XS1 + EO + LUGX            # head
HZ0, HZ1 = PZ - W / 2 - 2.3, -BAR0
HY0, HY1 = YB0 - 0.3 - 2.0, YT - (HC - EZ0)          # head's bottom face; top of its walls = the ears' seat
YR0, YR1 = YT + CAS_H + 0.3, YT + ARM_Z0 + ARM_T + 0.15   # finger's root plate (under the horn arm)
JW = 10.0                            # half width of both jaws
XFJ, XT1, XM, RP = -1.0, 8.0, -3.0, 2.0              # thumb: printed inner face, outer face (rail); pads meet at XM; pad thickness
ZPT, ZPF = -34.0, -38.0              # tops of the thumb pad and the finger pad
XSH, ZSH, RS, RSI = 10.0, -TIB + 14.0, 6.0, 2.0       # shoe
RA, XB = 15.5, -11.5                 # finger: upper edge is an arc round the pivot; its back
ZTD = -TIB + 3.5                     # finger tip, shut: 3.5 mm above the sole
HUB_RF = 7.5
ANG_F = math.degrees(math.atan2(-17.0, -2.5))        # claw horn arm, std frame: points down the finger's root
PHI_OPEN = 90.0
SOLE_X = (XM + RSI + XSH - RS) / 2
CRZ0, CRZ1 = -TIB + 17.5, -TIB + 37.5                # claw rail on the thumb's outer face
# ---- chassis ----
XI, YB = 50.5, 30.5                  # half length and half width of the board bay
XO, YW = XI + 2.5, YB + 1.6
GRV = 2.2                            # hip lead groove between the bay's end wall and the hip servo's flank
XH = XO + GRV + W / 2 + c            # hip axes at +-XH
YH = 34.0                            # and +-YH
XE = XH + W / 2 + c + 2.2            # front and back faces of the hip blocks
NX = XE + 5.5                        # front face of the nose
WY = 9.5                             # half width of the lead well between a left and a right hip servo
TZ = -PADT                           # underside of the hip blocks (the tongue the hip brackets' bottom arms turn under)
ZF0, FLR = -8.0, 2.0                 # belly pan under the bay
BZ, PILLAR = -2.5, 22.0              # underside of the main board; pillars (M2.5 x 22 hex standoffs, HARDWARE.md)
B2Z = BZ + 1.6 + PILLAR
DZ0, DZ1 = 26.0, 28.5                # deck (lid): 0.9 under the hip brackets' platforms
WINX, WINY = 36.0, 21.0
BX = 30.0                            # deck screws at (+-BX, +-(YW + 3.3))
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]
TOPSCREWS = [(sx * BX, sy * (YW + 3.3)) for sx in (1, -1) for sy in (1, -1)]
RSW = math.hypot(PTAIL, PW)          # the cradles sweep this circle round each hip axis, from ZT0 up
LIDFREE = (XH - RSW - 1.0, YW)       # half length x half width of the lid rectangle no leg part sweeps over (below alpha = 90)
NYLON, TPU = 1.01, 1.21
BOARDS_G, FAST_G = 60.0, 28.0        # ASSUMED (r4_common): both boards with parts; all screws, nuts, standoffs
RATED = STALL

# ---------------------------------------------------------------- matrices
def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Ry_up(deg):                      # turn about y so that +x rises towards +z
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, -math.sin(a), 0], [0, 1, 0, 0], [math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

MIRY = np.diag([1.0, -1.0, 1.0, 1.0])

def M_side(x, z):                    # std -> a frame where the servo lies on its side: shaft +y through (x, z), body towards -x
    return np.array([[1, 0, 0, x], [0, 0, 1, -HY], [0, -1, 0, z], [0, 0, 0, 1.0]])

MK = M_side(XK, KZ)                  # knee servo, leg (coxa) frame
MF = M_side(FEM, 0.0)                # foot servo, thigh frame
M0 = M_side(0.0, 0.0)                # a servo whose shaft is the frame's y axis (thigh on the knee, shin on the foot servo)
MC = np.array([[-1, 0, 0, PX], [0, 0, 1, YT - HC], [0, 1, 0, PZ], [0, 0, 0, 1.0]])   # claw servo, shin frame: shaft +y, body towards +x

def M_thigh(alpha):                  # thigh frame -> leg frame
    return Tr(XK, 0, KZ) @ Ry_up(alpha)

def M_shin(alpha, psi):              # shin frame -> leg frame
    return M_thigh(alpha) @ Tr(FEM, 0, 0) @ Ry_up(90.0 - psi)

def Rd(phi):                         # finger frame -> shin frame: turned phi about the pivot (positive opens)
    return Tr(PX, 0, PZ) @ Ry_up(-phi) @ Tr(-PX, 0, -PZ)

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

def tf(sol, M):                      # a solid moved by a 4 x 4 matrix; a mirroring matrix mirrors the solid first
    M = np.asarray(M, float)
    if np.linalg.det(M[:3, :3]) < 0:
        sol, M = sol.mirror("XZ"), M @ MIRY
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in M[:3].ravel()])
    return cq.Workplane(obj=sol.val().moved(cq.Location(t)))

def hull_plate(corners, cx, cz, r, y0, y1):
    """Plate in the x-z plane: the convex outline of some corner points and a circle, from y0 to y1."""
    P = np.array(list(corners) + [(cx + r * math.cos(t), cz + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 48, endpoint=False)])
    pts = [tuple(map(float, P[i])) for i in ConvexHull(P).vertices]
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0)).union(yc(cx, cz, r, y0, y1))

def ext(poly, y0, y1):               # an x-z outline extruded from y0 to y1
    return cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in poly]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def hexz(x, y, af, z0, z1, flats="x"):
    """Hexagonal prism along z; flats='x': two flats face +-x, 'y': two flats face +-y."""
    r, a0 = af / math.sqrt(3.0), (30.0 if flats == "x" else 0.0)
    pts = [(r * math.cos(math.radians(a0 + 60 * k)), r * math.sin(math.radians(a0 + 60 * k))) for k in range(6)]
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((x, y, z0))

def cyl_y(x, z, r, y0, y1):
    return yc(x, z, r, y0, y1)

# ---------------------------------------------------------------- the servo and the joint standard, std frame
EARX = (OFF + EH, -(L - OFF) - EH)   # ear hole centres along the servo: shaft end, far end

def servo(stub=True):
    """MG92B in its std frame. The stub is the first millimetre of the lead (ASSUMED exit: shaft end, bottom)."""
    s = box(-(L - OFF), OFF, -W / 2, W / 2, 0, HC)
    e = box(-(L - OFF) - EO, OFF + EO, -W / 2, W / 2, EZ0, EZ1)
    for x in EARX:
        e = e.cut(zc(x, 0, 1.05, EZ0 - 1, EZ1 + 1))
    s = s.union(e).union(zc(0, 0, CAS_R, HC, HC + CAS_H)).union(zc(0, 0, SPL_R, HC + CAS_H, HC + SPL_H))
    if stub:
        s = s.union(box(OFF, OFF + 1.0, -1.9, 1.9, 0.8, 3.8) if LEAD_AT_SHAFT_END else box(-(L - OFF) - 1.0, -(L - OFF), -1.9, 1.9, 0.8, 3.8))
    return s

def _arm(a0, w0, a1, w1, a2, w2, z0, z1, ang):
    pts = [(a0, -w0), (a1, -w1), (a2, -w2), (a2, w2), (a1, w1), (a0, w0)]
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0)).rotate((0, 0, 0), (0, 0, 1), ang)

def horn(ang=0.0):
    """Stock single-arm horn on the spline, arm pointing `ang` (deg, about the shaft), with its screw head."""
    h = zc(0, 0, HUB_R, HC + ARM_Z0 - 2.5, HC + ARM_Z0 + ARM_T + 0.5).cut(zc(0, 0, SPL_R + 0.05, HC, HC + SPL_H + 0.01))
    h = h.union(_arm(2.0, 3.0, HORN_L - 1.75, 1.75, HORN_L, 0.8, HC + ARM_Z0, HC + ARM_Z0 + ARM_T, ang).cut(zc(0, 0, SPL_R + 0.05, HC, HC + SPL_H + 0.01)))
    return h.union(zc(0, 0, 2.3, HC + ARM_Z0 + ARM_T + 0.5, HC + ARM_Z0 + ARM_T + 2.0))

def horn_cut(ang=0.0, top=PZO + 1.0):
    """What a horn plate loses: the arm pocket (from the pocket floor up) and the hub hole."""
    return _arm(0.0, 3.2, HORN_L - 1.7, 1.95, HORN_L + 0.25, 1.0, PZF, top, ang).union(zc(0, 0, HUB_R + 0.3, HC + 3.0, top))

def slot_cut(ang, z1=PZO + 1.0):
    """The slot that lets a horn plate slide past the bare spline, from the hub hole out towards `ang`."""
    return box(0, 16.0, -SPL_R - 0.2, SPL_R + 0.2, HC + 3.0, z1).rotate((0, 0, 0), (0, 0, 1), ang)

def ear_cut(far_out=OFF + EO + 2.5, far_in=-(L - OFF) - EO - 2.5):
    """Under each ear: an M2 clearance hole and a nut slot (4.3 wide, 1.9 high, 1.3 under the ear) that runs along the
    servo from beyond the ear tip (far_out / far_in) to the case end. The nut's flats face the slot walls."""
    k = None
    for x, far in zip(EARX, (far_out, far_in)):
        x0, x1 = sorted((far, OFF if far > 0 else -(L - OFF)))
        q = zc(x, 0, M2E, EZ0 - 11.0, EZ0 + 0.1).union(box(x0, x1, -2.15, 2.15, EZ0 - 3.5, EZ0 - 1.6))
        k = q if k is None else k.union(q)
    return k

def ear_screws():                    # 2 x M2 x 12 pan head + nut, as the owner's stock (HARDWARE.md)
    k = None
    for x in EARX:
        q = zc(x, 0, 1.9, EZ1, EZ1 + 1.6).union(zc(x, 0, 1.0, EZ1 - 12.0, EZ1)).union(hexz(x, 0, 4.0, EZ0 - 3.4, EZ0 - 1.8, "y"))
        k = q if k is None else k.union(q)
    return k

def ear_drivers():                   # room for a 3.5 mm driver shaft over each ear screw
    return zc(EARX[0], 0, 1.75, EZ1 + 1.7, EZ1 + 45.0).union(zc(EARX[1], 0, 1.75, EZ1 + 1.7, EZ1 + 45.0))

def horn_driver():
    return zc(0, 0, 1.75, HC + ARM_Z0 + ARM_T + 2.1, HC + 55.0)

def pivot_cut(zf=-0.3):
    """In a pivot pad whose servo-side face is at z = zf: M3 nut pocket (from the servo side), M3 hole."""
    return hexz(0, 0, 5.8, zf - 2.6, zf + 0.01).union(zc(0, 0, M3, zf - PADT - 0.1, zf))

def bush(zf=-0.3):                   # printed: 8 mm journal 3.0 long, 11 mm flange 1.6 thick, M3 through
    return zc(0, 0, 4.0, zf - PADT - 3.0, zf - PADT).union(zc(0, 0, 5.5, zf - PADT - 4.6, zf - PADT - 3.0)).cut(zc(0, 0, M3, zf - PADT - 5, zf))

def pin(zf=-0.3, nut=True):          # M3 x 8 pan head + nut
    p = zc(0, 0, 2.8, zf - PADT - 6.6, zf - PADT - 4.6).union(zc(0, 0, 1.5, zf - PADT - 4.6, zf - PADT + 3.4))
    return p.union(hexz(0, 0, 5.5, zf - 2.5, zf - 0.1)) if nut else p

def pin_driver(zf=-0.3):
    return zc(0, 0, 2.0, zf - PADT - 50.0, zf - PADT - 6.7)

# ---------------------------------------------------------------- printed leg parts
def coxa():                          # leg frame. Hip bracket: bottom arm, web, platform, knee cradle
    p = rbox(PTAIL, XPL, -PW, PW, ZT0, ZT1, 2.0)
    p = p.cut(box(XK + 1.0, XPL + 1, -PW - 1, PADY1 + 0.1, ZT0 - 1, ZT1 + 1))          # corner off: the thigh's pad plate swings down here
    p = p.union(box(XW0, XW1, -WEB, WEB, ZB0, ZT0 + 0.1))                              # web round the hip servo's outer end
    p = p.union(zc(0, 0, 6.0, ZB0, ZB1)).union(box(0, XW1, -6.0, 6.0, ZB0, ZB1))       # bottom arm on the hip bush
    p = p.union(box(TAILX, XK, PADY1 - 2.0, PADY1, ZT1 - 0.1, KZ + 4.0))               # wall along the knee servo's bottom
    p = p.union(yc(XK, KZ, RB, PADY0, PADY1))                                          # knee pivot pad
    p = p.union(box(XK + OFF + c, XPL, 8.0 - LUGT, 8.0, ZT1 - 0.1, KZ + W / 2))               # lugs under the knee servo's two ears
    p = p.union(box(TAILX, XK - (L - OFF) - c, 8.0 - LUGT, 8.0, ZT1 - 0.1, KZ + W / 2))
    p = p.union(box(TAILX, TAILX + 4.0, PADY1 - 2.0, PADY1, ZT1, KZ + 9.4)).union(box(TAILX, TAILX + 4.0, PADY1 - 2.0, -7.4, KZ + 7.8, KZ + 9.4))   # lead clip
    p = p.cut(horn_cut(ANG_HIP, ZT1 + 1)).cut(box(PTAIL - 1, 0, -SPL_R - 0.2, SPL_R + 0.2, ZT0 - 1, HC + SPL_H + 0.3))   # hip horn pocket; tunnel for the spline
    p = p.cut(zc(0, 0, 4.2, ZB0 - 1, ZB1 + 1))                                         # bore on the hip bush
    return p.cut(tf(ear_cut(far_out=XPL - XK + 1, far_in=TAILX - XK - 1), MK)).cut(tf(pivot_cut(), MK))

def link():                          # thigh frame
    k = box(U0, U1, NY0, PY1, BV0, BV1)                                                # cross bar (upper part only: the lower corner must pass the hip bracket)
    k = k.union(hull_plate([(U1, -3.6), (U1, BV1)], 0, 0, RR, PY0, PY1))               # horn plate on the knee servo
    k = k.union(hull_plate([(U1, BV0), (U1, BV1)], 0, 0, RB, NY0, NY1))                # bush plate
    k = k.union(box(U0, FEM, PADY0, PADY1, -W / 2, W / 2)).union(yc(FEM, 0, RB, PADY0, PADY1))   # back plate behind the foot servo = ankle pivot pad
    k = k.union(box(U0, FEM + OFF + EO + LUGX, PADY0, PADY1, -W / 2, -2.6))
    k = k.union(box(U0, FEM - (L - OFF) - c, 8.0 - LUGT, 8.0, -3.8, W / 2))             # lug under the foot servo's inner ear
    k = k.union(box(FEM + OFF + c, FEM + OFF + EO + LUGX, 8.0 - LUGT, 8.0, -W / 2, W / 2))     # lug under its outer ear, on a post below the lead
    k = k.union(box(FEM + OFF + c, FEM + OFF + EO + LUGX, PADY0, 8.1 - LUGT, -W / 2, -2.6))
    k = k.union(box(U0, U1, -14.6, -13.0, BV1 - 0.1, 9.4)).union(box(U0, U1, -14.6, -7.4, 7.8, 9.4))   # lead clip on the bar
    k = k.cut(tf(horn_cut(0.0).union(slot_cut(180.0)), M0)).cut(yc(0, 0, 4.2, NY0 - 1, NY1 + 1))
    k = k.cut(box(U1 + 2.0, FEM - 8.0, PADY0 - 1, PADY1 + 1, -3.0, 3.0))               # window (lighter)
    return k.cut(tf(ear_cut(far_in=U0 - FEM - 1), MF)).cut(tf(pivot_cut(), MF))        # the inner nut slot runs out through the bar

def fork():                          # shin frame: plates on the foot servo's horn and on the ankle bush, cross bar under the thigh's end
    s = box(-NECK, NECK, NY0, PY1, -BAR1, -BAR0)
    s = s.union(hull_plate([(-HORN_L - 2.2, -3.8), (-HORN_L - 2.2, 3.8)], 0, 0, RR, PY0, PY1)).union(box(-NECK, NECK, PY0, PY1, -BAR1, 0))
    s = s.union(yc(0, 0, RB, NY0, NY1)).union(box(-NECK, NECK, NY0, NY1, -BAR1, 0))
    return s.cut(tf(horn_cut(ANG_SHIN).union(slot_cut(270.0)), M0)).cut(yc(0, 0, 4.2, NY0 - 1, NY1 + 1))

def shin():                          # stock shin (rear legs): fork, V, 10 mm stick; the rail is rail_shin()
    ym = (PY1 + NY0) / 2
    vee = cq.Workplane("XY").workplane(offset=CZ1).rect(2 * COL, 2 * COL).workplane(offset=-BAR1 - CZ1).center(0, ym).rect(2 * NECK, PY1 - NY0).loft()
    win = cq.Workplane("YZ").polyline([(ym - 13.0, -BAR1 - 1.6), (ym + 13.0, -BAR1 - 1.6), (ym * 0.4, -BAR1 - 9.5)]).close().extrude(2 * COL + 4).translate((-COL - 2, 0, 0))
    s = fork().union(vee.cut(win)).union(box(-COL, COL, -COL, COL, CZ0, CZ1)).union(zc(0, 0, 3.5, -TIB + 5.0, CZ0))
    zl = (RZ0 + RZ1) / 2                                                               # tool lock: M3 through the rail, nut slides in from the side
    return s.cut(xc(0, zl, M3, -1.0, COL + 1)).cut(box(0.6, 3.3, -2.95, COL + 1, zl - 2.95, zl + 2.95))

def rail_shin():
    zl = (RZ0 + RZ1) / 2
    return dovetail_x(COL, 0, RZ0, RZ1).cut(xc(0, zl, M3, COL - 1, COL + RAIL_D + 1))

def boot():                          # TPU push-on tip for the stock shin
    return zc(0, 0, 5.6, -TIB + 5.6, CZ0).union(cq.Workplane("XY").sphere(5.6).translate((0, 0, -TIB + 5.6))).cut(zc(0, 0, 3.5, -TIB + 5.0, CZ0 + 1))

# ---- claw outlines in the shin's x-z plane (as stack_leg_claw.py) ----
def arcpts(cx, cz, r, a0, a1, n=10):
    return [(cx + r * math.cos(t), cz + r * math.sin(t)) for t in np.radians(np.linspace(a0, a1, n))]

def circ(cx, cz, r, n=36):
    return np.array(arcpts(cx, cz, r, 0, 360, n + 1)[:-1])

def rect(x0, x1, z0, z1):
    return np.array([(x0, z0), (x1, z0), (x1, z1), (x0, z1)])

def hull2(*P):
    P = np.vstack(P)
    return P[ConvexHull(P).vertices]

def clean(pts):
    out = []
    for p in pts:
        if not out or math.dist(p, out[-1]) > 1e-3:
            out.append(tuple(map(float, p)))
    if math.dist(out[0], out[-1]) < 1e-3:
        out.pop()
    return np.array(out)

def zarc(x):
    return PZ - math.sqrt(RA ** 2 - (x - PX) ** 2)

def poly_thumb():                    # thumb + shoe + pad, outer outline
    return clean([(XFJ, HZ0), (XFJ, ZPT), (XM, ZPT), (XM, -TIB + RSI)] + arcpts(XM + RSI, -TIB + RSI, RSI, 180, 270, 6) + arcpts(XSH - RS, -TIB + RS, RS, 270, 360)
                 + [(XSH, ZSH), (XT1, ZSH), (XT1, HZ0)])

def poly_core():                     # the printed thumb inside the shoe
    return clean([(XFJ, HZ0), (XFJ, -TIB + 6.0)] + arcpts(XFJ + 4, -TIB + 6.0, 4.0, 180, 270) + arcpts(XT1 - 4, -TIB + 6.0, 4.0, 270, 360) + [(XT1, HZ0)])

def poly_finger():                   # shut
    a0 = math.degrees(math.atan2(zarc(XB) - PZ, XB - PX))
    a1 = math.degrees(math.atan2(zarc(XM) - PZ, XM - PX))
    return clean([(XM, zarc(XM)), (XM, ZTD + 1.0), (XM - RP, ZTD), (-8.5, ZTD + 1.0), (XB, ZTD + 4.0)] + arcpts(PX, PZ, RA, a0, a1, 8))

def poly_root():                     # finger's arm from the hub down to the blade
    return hull2(circ(PX, PZ, HUB_RF), rect(XB, -4.0, ZPF - 4.0, ZPF))

def poly_housing():
    return rect(HX0, HX1, HZ0, HZ1)

FIXED2D = lambda: [poly_housing(), poly_thumb()]
FINGER2D = lambda: [poly_finger(), poly_root()]

def micro():                         # the claw servo, shin frame
    return tf(servo(), MC)

def cshin():                         # claw shin (front legs): fork, open-topped head round the claw servo, thumb, rail
    s = fork()
    s = s.union(box(HX0, HX1, HY0, YB0 - 0.3, HZ0, HZ1))                               # head: bottom wall
    s = s.union(box(HX0, HX1, HY0, HY1, HZ0, PZ - W / 2 - c)).union(box(HX0, HX1, HY0, HY1, PZ + W / 2 + c, HZ1))   # side walls
    s = s.union(box(HX0, XS0 - c, HY1 - LUGT, HY1, HZ0, HZ1)).union(box(XS1 + c, HX1, HY1 - LUGT, HY1, HZ0, HZ1))     # lugs under the two ears
    s = s.union(ext(poly_core(), -JW, JW))                                             # thumb
    s = s.union(dovetail_x(XT1, 0, CRZ0, CRZ1))                                        # tool rail, standard
    s = s.union(box(HX0 - 3.5, HX0 + 0.1, -14.2, -7.6, -BAR1, -BAR0).cut(box(HX0 - 1.9, HX0 - 0.1, -15.0, -9.3, -BAR1 - 1, -BAR0 + 1)))   # lead hook
    s = s.cut(tf(ear_cut(), MC))
    s = s.cut(box(1.2, 5.3, -JW - 1, JW + 1, -TIB + 7.0, -TIB + 21.0))                 # window through the thumb
    zl = (CRZ0 + CRZ1) / 2                                                             # rail lock: M3 through the rail, nut slot open to one side
    return s.cut(xc(0, zl, M3, 1.0, XT1 + RAIL_D + 1)).cut(box(2.2, 4.9, -2.95, JW + 1, zl - 2.95, zl + 2.95))

def shoe():                          # TPU: sole and thumb pad
    return ext(poly_thumb(), -JW, JW).cut(ext(poly_core(), -JW - 1, JW + 1))

def finger():                        # shut; cantilevered on the claw servo's horn
    f = ext(poly_finger(), -JW, JW).cut(box(XM - RP, XM + 1, -JW - 1, JW + 1, ZTD - 1.0, ZPF + 0.01))
    f = f.union(ext(poly_root(), YR0, YR1)).union(box(XB, -4.0, JW - 0.5, YR0 + 0.5, ZPF - 4.0, ZPF))
    return f.cut(tf(horn_cut(ANG_F), MC))

def fpad():                          # TPU
    return box(XM - RP, XM, -JW + 0.5, JW - 0.5, ZTD + 1.0, ZPF)

# ---------------------------------------------------------------- leads (drawn stance; ribbon 3.8 x 1.4), each in its own part's frame
def lead_hip():                      # std frame of the hip servo (= the leg-fixed frame): notch, groove along the flank, well, bay window
    y0, y1 = W / 2 + c + 0.4, W / 2 + c + 1.8
    return (box(6.1, 7.5, -1.9, y1, 0.4, 4.2).union(box(4.0 - YH, 7.5, y0, y1, 0.4, 4.2)).union(box(4.0 - YH, 5.4 - YH, y0, XH - XI + 6.0, 0.4, 4.2)))

def lead_knee():                     # leg frame: up the servo's outer end, back over its top, under the clip at the tail
    return (box(XK + 5.2, XK + 6.6, -12.1, -8.3, KZ - 1.9, KZ + 7.6).union(box(TAILX - 1.5, XK + 6.6, -12.1, -8.3, KZ + 6.2, KZ + 7.6))
            .union(box(TAILX - 1.5, TAILX - 0.1, -12.1, -8.3, KZ - 2.0, KZ + 7.6)))

def lead_foot():                     # thigh frame: up the servo's outer end, back over its top, under the clip on the bar
    return box(FEM + 5.2, FEM + 6.6, -12.1, -8.3, -1.9, 7.6).union(box(U0 - 1.5, FEM + 6.6, -12.1, -8.3, 6.2, 7.6))

def lead_claw():                     # shin frame: out of the head's open inner end, up through the hook
    return box(HX0 - 1.7, XS0 - 0.2, -13.6, -9.8, PZ - 0.7, PZ + 0.7).union(box(HX0 - 1.7, HX0 - 0.3, -13.6, -9.8, PZ - 0.7, -10.0))

# ---------------------------------------------------------------- chassis
F_HIP = Tr(XH, YH, 0) @ Rz(90.0)     # hip servo std frame -> chassis, front left

def _hip_quarter():                  # front left hip block: what is added and what is cut
    add = box(XO - 0.01, XE, 0, YH + OFF + c, TZ, EZ0)
    add = add.union(box(XO - 0.01, XH - W / 2, YH + OFF + 0.2, YH + 9.3, TZ, EZ0))            # corner round the lead notch
    add = add.union(box(XH - W / 2, XH + W / 2, YH + OFF + 0.2, YH + OFF + EO + LUGX, TZ, EZ0))   # column under the outer ear
    cut = box(XH - W / 2 - c, XH + W / 2 + c, YH - (L - OFF) - c, YH + OFF + c, 0, 40)       # servo pocket
    cut = cut.union(box(XO - 0.02, XH - W / 2 - c + 0.01, YW, YH + 7.7, 0, 6.5)).union(box(XO, XH - W / 2 - c + 0.01, 0, YW + 0.01, 0, 6.5))                     # lead groove along the flank, into the well
    cut = cut.union(box(XO - 0.02, XH + 2.5, YH + OFF + c - 0.01, YH + 7.7, 0, 6.5))                # notch: the lead turns here
    cut = cut.union(box(XO, XE - 2.2, 0, WY, 0, 40))                                         # lead well
    cut = cut.union(tf(ear_cut(far_in=-(YH - WY) - 1), F_HIP)).union(tf(pivot_cut(0.0), F_HIP))
    return add, cut

def _four(q):
    q = q.union(q.mirror("XZ"))
    return q.union(q.mirror("YZ"))

def tub():
    add, cut = _hip_quarter()
    t = rbox(-XO, XO, -YW, YW, ZF0, DZ0, 1.5).union(_four(add))
    t = t.union(box(XE - 0.5, NX, -10, 10, TZ, EZ0))                                         # nose
    for x, y in TOPSCREWS:                                                                   # bosses for the deck screws
        sy = 1.0 if y > 0 else -1.0
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 6.8)))
        t = t.union(box(x - 4.5, x + 4.5, y0, y1, 12.0, DZ0))
    t = t.cut(box(-XI, XI, -YB, YB, ZF0 + FLR, DZ0 + 1))                                     # board bay
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.5, ZF0 + FLR - 0.1, BZ))
    t = t.cut(_four(cut))
    t = t.cut(box(XI - 1, XO + 1, -WY + 0.5, WY - 0.5, 0.2, 18.0)).cut(box(-XO - 1, -XI + 1, -WY + 0.5, WY - 0.5, 0.2, 18.0))   # leads into the bay, between the boards
    for x, y in POSTS:                                                                       # M2.5 from under the belly into the pillar; head sunk
        t = t.cut(zc(x, y, 1.45, ZF0 - 1, BZ + 1)).cut(zc(x, y, 2.7, ZF0 - 0.01, ZF0 + 1.7))
    for x, y in TOPSCREWS:                                                                   # M3 clearance + nut slot open to the outside
        sy = 1.0 if y > 0 else -1.0
        y0, y1 = sorted((y - sy * 3.3, y + sy * 6.0))
        t = t.cut(zc(x, y, M3, 11.0, DZ0 + 1)).cut(box(x - 2.9, x + 2.9, y0, y1, 19.0, 21.7))
    for sx in (1.0, -1.0):
        t = t.cut(rbox(sx * 24 - 19, sx * 24 + 19, -22, 22, ZF0 - 1, ZF0 + FLR + 1, 4.0))    # belly openings: lighter, air
    for sy in (1.0, -1.0):                                                                   # PLACEHOLDER: connector windows at the main board's long edges
        y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
        t = t.cut(rbox(-42, 42, y0, y1, BZ + 2.1, BZ + 12.6, 2.0, "|Y")).cut(rbox(-22, 22, y0, y1, BZ + 15.0, DZ0 - 4.0, 2.0, "|Y"))
    zl = 10.0                                                                                # nose rail lock: M3 from the front, nut slot from above
    return t.cut(xc(0, zl, M3, XE - 3, NX + 1)).cut(box(XE + 1.2, XE + 3.9, -2.95, 2.95, zl - 2.95, EZ0 + 1))

def rail_nose():                     # standard dovetail on the nose, with a stop under it; printed in one piece with the tub
    return dovetail_x(NX, 0, -2.0, EZ0).union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, TZ, -2.0)).cut(xc(0, 10.0, M3, NX - 1, NX + RAIL_D + 1))

def deck():
    d = rbox(-XO, XO, -YW, YW, DZ0, DZ1, 4.0)
    for x, y in TOPSCREWS:
        sy = 1.0 if y > 0 else -1.0
        y0, y1 = sorted((sy * (YW - 1.0), sy * (YW + 7.0)))
        d = d.union(rbox(x - 4.7, x + 4.7, y0, y1, DZ0, DZ1, 1.5))
    d = d.cut(rbox(-WINX, WINX, -WINY, WINY, DZ0 - 1, DZ1 + 1, 5.0))                         # window over the second board
    for x, y in TOPSCREWS:                                                                   # countersunk M3: nothing may stand above the deck (the design sets rest baskets and flanges here)
        d = d.cut(zc(x, y, M3, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.0).workplane(offset=-1.5).circle(M3).loft().translate((x, y, DZ1 + 0.01)))
    return d

def board(z):
    b = box(-50, 50, -30, 30, z, z + 1.6)
    for x, y in POSTS:
        b = b.cut(zc(x, y, 1.5, z - 1, z + 3))
    return b

def pillars():
    p = None
    for x, y in POSTS:
        k = hexz(x, y, 5.0, BZ + 1.6, B2Z).cut(zc(x, y, 1.3, BZ, B2Z + 1))
        p = k if p is None else p.union(k)
    return p

def hw_body():                       # deck screws + nuts, board screws
    p = None
    for x, y in TOPSCREWS:
        k = cq.Workplane("XY").circle(3.0).workplane(offset=-1.5).circle(1.5).loft().translate((x, y, DZ1)).union(zc(x, y, 1.5, DZ1 - 10.0, DZ1 - 1.4)).union(hexz(x, y, 5.5, 19.15, 21.55, "x"))
        p = k if p is None else p.union(k)
    for x, y in POSTS:
        p = p.union(zc(x, y, 2.4, ZF0, ZF0 + 1.6)).union(zc(x, y, 1.2, ZF0 + 1.6, ZF0 + 9.6)).union(zc(x, y, 1.2, B2Z - 4.0, B2Z + 1.6)).union(zc(x, y, 2.4, B2Z + 1.6, B2Z + 3.4))
    return p

# ---------------------------------------------------------------- assembly
GROUPS_S = dict(fixed=("hip", "scr_hip", "bush_hip", "pin_hip", "lead_hip"), coxa=("coxa", "horn_hip", "knee", "scr_knee", "bush_knee", "pin_knee", "lead_knee"),
                thigh=("link", "horn_knee", "foot", "scr_foot", "bush_foot", "pin_foot", "lead_foot"), shin=("shin", "rail_shin", "horn_foot", "boot"))
GROUPS_C = dict(GROUPS_S, shin=("cshin", "horn_foot", "shoe", "micro", "scr_claw", "lead_claw"), finger=("finger", "horn_claw", "fpad"))
GROUPS = GROUPS_C                    # the leg the range helpers work on; switch with use()
BODY = ("tub", "rail_nose", "deck", "board", "board2", "pillars", "hw_body")
SKIP = tuple(frozenset(p) for p in (("hip", "lead_hip"), ("knee", "lead_knee"), ("foot", "lead_foot"), ("micro", "lead_claw"), ("shin", "rail_shin"), ("shin", "boot"),
                                    ("cshin", "shoe"), ("finger", "fpad"), ("tub", "rail_nose"), ("hw_body", "pillars")))
#          (name, pieces, material, STEP name(s), where)
PRINTED = (("tub", 1, "nylon", ("tub",), "with the nose rail"), ("deck", 1, "nylon", ("deck",), "lid"),
           ("coxa", 4, "nylon", ("coxa_A", "coxa_B"), "A: front left + rear right; B (mirror): front right + rear left"),
           ("link", 4, "nylon", ("link_A", "link_B"), "thigh; hands as coxa"),
           ("cshin", 2, "nylon", ("cshin_L", "cshin_R"), "claw shin, front legs"), ("finger", 2, "nylon", ("finger_L", "finger_R"), "front legs"),
           ("shin", 2, "nylon", ("shin_R", "shin_L"), "stock shin with rail, rear legs (rear right is the drawn hand)"),
           ("bush", 12, "nylon", ("bush",), "one per joint"), ("shoe", 2, "tpu", ("tpu_shoe",), "thumb sole and pad"), ("fpad", 2, "tpu", ("tpu_fpad",), "finger pad"),
           ("boot", 2, "tpu", ("tpu_boot",), "rear foot tip"))
LEGS = (("front left", 1.0, 1.0), ("front right", 1.0, -1.0), ("rear left", -1.0, 1.0), ("rear right", -1.0, -1.0))
STEEL = "#8d9095"
COLOURS = dict(cc.COLOURS, board2="#3f7d58", pillars=STEEL, hw_body=STEEL, cshin=cc.COLOURS["shin"], shoe="#141416", fpad="#141416", micro="#2f5fc0", finger="#e9e4d8",
               horn_claw="#f2f2f0", bush="#f2c230")
for _n in ("hip", "knee", "foot"):
    COLOURS.update({f"scr_{_n}": STEEL, f"pin_{_n}": STEEL, f"bush_{_n}": "#f2c230", f"lead_{_n}": "#c8372d", f"horn_{_n}": "#f2f2f0", _n: "#2f5fc0"})
COLOURS.update(scr_claw=STEEL, lead_claw="#c8372d")
lc.ROUGH.update(pillars=0.15, board2=0.3, shoe=0.5, fpad=0.5, hw_body=0.15)

def use(groups):
    global GROUPS
    GROUPS = groups

def leg_mats(theta, alpha, psi, phi=0.0):
    """Front left leg, group -> chassis-coordinate matrix."""
    H = Tr(XH, YH, 0)
    Mc = H @ Rz(theta)
    m = dict(fixed=H @ Rz(90.0), coxa=Mc, thigh=Mc @ M_thigh(alpha), shin=Mc @ M_shin(alpha, psi))
    m["finger"] = m["shin"] @ Rd(phi)
    return m

WALK = (SPLAY, A0, PSI0, 0.0)
def leg_items(S, pose=WALK, groups=None):
    """One leg's (name, matrix) list; S places it (chassis offset and mirror), pose = (theta, alpha, psi[, phi])."""
    m = leg_mats(*pose)
    return [(n, S @ m[g]) for g, names in (groups or GROUPS).items() for n in names]

def robot_items(fl=WALK, fr=WALK, rear=(SPLAY, A0, PSI0), dx=0.0, dz=-FLOOR, body=BODY, extra=()):
    P = Tr(dx, 0, dz)
    items = [(n, P) for n in body] + [(n, P) for n in extra]
    items += leg_items(P, fl, GROUPS_C) + leg_items(P @ MIRY, fr, GROUPS_C)
    items += leg_items(P @ np.diag([-1.0, 1.0, 1.0, 1.0]), rear, GROUPS_S) + leg_items(P @ np.diag([-1.0, -1.0, 1.0, 1.0]), rear, GROUPS_S)
    return items

def solids():
    """Every solid of the base robot, each in its own frame (std servo parts are already placed in their part's frame)."""
    sv = servo()
    return dict(hip=sv, scr_hip=ear_screws(), bush_hip=bush(0.0), pin_hip=pin(0.0), lead_hip=lead_hip(), horn_hip=horn(ANG_HIP),
                coxa=coxa(), knee=tf(sv, MK), scr_knee=tf(ear_screws(), MK), bush_knee=tf(bush(), MK), pin_knee=tf(pin(), MK), lead_knee=lead_knee(), horn_knee=tf(horn(0.0), M0),
                link=link(), foot=tf(sv, MF), scr_foot=tf(ear_screws(), MF), bush_foot=tf(bush(), MF), pin_foot=tf(pin(), MF), lead_foot=lead_foot(), horn_foot=tf(horn(ANG_SHIN), M0),
                shin=shin(), rail_shin=rail_shin(), boot=boot(), cshin=cshin(), shoe=shoe(), micro=micro(), scr_claw=tf(ear_screws(), MC), lead_claw=lead_claw(),
                finger=finger(), horn_claw=tf(horn(ANG_F), MC), fpad=fpad(), bush=bush(),
                tub=tub(), rail_nose=rail_nose(), deck=deck(), board=board(BZ), board2=board(B2Z), pillars=pillars(), hw_body=hw_body())

def meshes(s, pre=PRE):
    """Write a mesh per solid for the renderer -> files, info (volume, min, max, centre), hull points."""
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"{pre}_{name}.ply")
        lc.write_flat(files[name], V, F)
        cen = sol.val().Center()
        info[name] = (sol.val().Volume(), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z]))
        pts[name] = V[ConvexHull(V).vertices]
    return files, info, pts

def build():
    s = solids()
    return (s,) + meshes(s)

def extent(pts, items):
    P = np.vstack([mv(M, pts[n]) for n, M in items])
    return P.min(0), P.max(0)

def at(target, d, dist):
    d = np.asarray(d, float)
    return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))

# ---------------------------------------------------------------- clash and range helpers
def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def bb(sol):
    b = sol.val().BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])

def boxed(d):
    return {n: (sol,) + bb(sol) for n, sol in d.items()}

def hits(A, B, skip=SKIP, tol=0.5):
    out = []
    for a, (sa, alo, ahi) in A.items():
        for b, (sb, blo, bhi) in B.items():
            if a == b or frozenset((a, b)) in skip or not (np.all(alo < bhi) and np.all(blo < ahi)):
                continue
            if vol(sa, sb) > tol:
                out.append(f"{a}/{b}")
    return out

def leg_placed(s, theta, alpha, psi, phi=0.0, S=None):
    m = leg_mats(theta, alpha, psi, phi)
    S = np.eye(4) if S is None else S
    return {g: boxed({n: tf(s[n], S @ m[g]) for n in names}) for g, names in GROUPS.items()}

def pose_hits(s, body, theta, alpha, psi, phi=0.0, others=None, only=None):
    """What the front left leg (GROUPS) touches at this pose: its own other groups, the chassis, and `others` (placed, boxed)."""
    g = leg_placed(s, theta, alpha, psi, phi)
    names = list(g)
    pairs = only or [(a, b) for i, a in enumerate(names) for b in names[i + 1:]]
    out = []
    for a, b in pairs:
        out += hits(g[a], g[b])
    if only is None:
        for a in names[1:]:
            out += hits(g[a], body)
            if others:
                out += hits(g[a], others)
    return out

def sweep(test, start, span=175):
    """Clear range of one angle about `start`: 5 degree steps, refined to 1 degree. -> [low, high, stop low, stop high]"""
    assert not test(start), test(start)
    ends = []
    for step in (-1, 1):
        x, stop = start, []
        while abs(x - start) < span:
            stop = test(x + 5 * step)
            if stop:
                break
            x += 5 * step
        if stop:
            for _ in range(4):
                h = test(x + step)
                if h:
                    stop = h
                    break
                x += step
        ends.append((x, stop))
    return [float(ends[0][0]), float(ends[1][0]), ends[0][1], ends[1][1]]

def foot_xz(alpha, psi, sole=0.0):
    p = M_shin(alpha, psi) @ np.array([sole, 0, -TIB, 1.0])
    return p[0], p[2]

def torque(alpha=A0, psi=PSI0, kg=None, sole=SOLE_X):
    """Knee torque, kg.cm, standing in a trot (two feet share the robot)."""
    return (ROBOT_KG if kg is None else kg) / 2 * abs(foot_xz(alpha, psi, sole)[0] - XK) / 10.0

def ankle_torque(alpha=A0, psi=PSI0, kg=None, sole=SOLE_X):
    p = M_shin(alpha, psi) @ np.array([sole, 0, -TIB, 1.0]) - M_shin(alpha, psi) @ np.array([0, 0, 0, 1.0])
    return (ROBOT_KG if kg is None else kg) / 2 * abs(p[0]) / 10.0

def carry_kg(alpha=A0, psi=PSI0, sole=SOLE_X):
    """Total mass at which the knee is at half of stall, standing in a trot."""
    return STALL / 2 * 2 / (abs(foot_xz(alpha, psi, sole)[0] - XK) / 10.0)

def mass(info, extra_g=0.0):
    """Estimated robot mass in g from the solids' volumes: prints, 14 servos, boards, fasteners."""
    g = {}
    for n, k, mat, _, _ in PRINTED:
        v = info[n][0] + (info["rail_nose"][0] if n == "tub" else info["rail_shin"][0] if n == "shin" else 0.0)
        g[n] = k * v / 1000 * (NYLON if mat == "nylon" else TPU)
    tot = sum(g.values()) + 14 * SERVO_G + BOARDS_G + FAST_G + extra_g
    return tot, g

ROBOT_KG = 0.45                      # replaced by the computed estimate in check (kept as a module value for torque())

# ---------------------------------------------------------------- assembly proof
def path(mov, fixed, d, dist, step=1.0, tol=0.3):
    """Move the solids `mov` back along direction d from their seat (0) to `dist`; -> list of clashes with `fixed`."""
    d = np.asarray(d, float)
    F = boxed(fixed)
    bad = []
    for t in np.arange(0.0, dist + 1e-6, step):
        Mv = boxed({n: sol.translate(tuple(float(v) for v in d * t)) for n, sol in mov.items()})
        for h in hits(Mv, F, tol=tol):
            bad.append(f"{h} at {t:.0f} mm")
    return bad

def assembly_proof(s, pose=(SPLAY, 20.0, 90.0), say=print):
    """Front left leg, chassis frame: every servo into its seat, every moving part onto its joint, every horn and bush,
    and a driver over every screw, in the stated order. -> number of failed steps."""
    m = leg_mats(*pose)
    sv = servo(stub=False)
    P = lambda name, g: tf(s[name], m[g])
    ax = lambda g, i: m[g][:3, i]
    up = np.array([0, 0, 1.0])
    tubd = dict(tub=s["tub"].union(s["rail_nose"]))
    fails = 0
    def step(text, bad):
        nonlocal fails
        fails += bool(bad)
        say(f"    {'ok  ' if not bad else 'FAIL'} {text}" + (f": {', '.join(bad[:4])}" if bad else ""))
    hipS, kneeS, footS, clawS = m["fixed"], m["coxa"] @ MK, m["thigh"] @ MF, m["shin"] @ MC
    step("1 hip servo drops into the tub pocket (M3 pivot nut first, lead laid in the groove)", path(dict(hip=tf(sv, hipS)), tubd, up, 30))
    step("  driver reaches both hip ear screws from above", hits(boxed(dict(driver=tf(ear_drivers(), hipS))), boxed(tubd), tol=0.3))
    fixed = dict(tubd, hip=P("hip", "fixed"), scr_hip=P("scr_hip", "fixed"))
    step("2 hip bracket slides on from outside (spline through the tunnel, bottom arm under the tongue)", path(dict(coxa=P("coxa", "coxa")), fixed, ax("coxa", 0), 30))
    step("3 hip horn drops onto the spline into its pocket", path(dict(horn_hip=P("horn_hip", "coxa")), dict(coxa=P("coxa", "coxa"), hip=P("hip", "fixed")), up, 15))
    step("  driver reaches the hip horn screw", hits(boxed(dict(driver=tf(horn_driver(), m["coxa"]))), boxed(dict(coxa=P("coxa", "coxa"))), tol=0.3))
    step("4 hip bush and M3 screw go in from below", path(dict(bush_hip=P("bush_hip", "fixed"), pin_hip=tf(pin(0.0, False), hipS)), dict(fixed, coxa=P("coxa", "coxa")), -up, 15, tol=0.3)
         + hits(boxed(dict(driver=tf(pin_driver(0.0), hipS))), boxed(dict(fixed, coxa=P("coxa", "coxa"))), tol=0.3))
    cox = dict(coxa=P("coxa", "coxa"), horn_hip=P("horn_hip", "coxa"))
    step("5 knee servo drops into the cradle (M3 pivot nut first)", path(dict(knee=tf(sv, kneeS)), cox, up, 25))
    step("  driver reaches both knee ear screws from the shaft side", hits(boxed(dict(driver=tf(ear_drivers(), kneeS))), boxed(cox), tol=0.3))
    lk = dict(link=P("link", "thigh"))
    step("6 foot servo goes into the thigh from the shaft side (on the bench, before the thigh is fitted)", path(dict(foot=tf(sv, footS)), lk, ax("thigh", 1), 30))
    step("  driver reaches both foot-servo ear screws", hits(boxed(dict(driver=tf(ear_drivers(), footS))), boxed(lk), tol=0.3))
    cox.update(knee=P("knee", "coxa"), scr_knee=P("scr_knee", "coxa"), tub=tubd["tub"], deck=s["deck"])
    thigh = dict(lk, foot=P("foot", "thigh"), scr_foot=P("scr_foot", "thigh"))
    step(f"7 thigh slides onto the knee along its own line at alpha {pose[1]:+.0f} (spline through the slot)", path(thigh, cox, ax("thigh", 0), 25))
    step("8 knee horn drops into the thigh's pocket", path(dict(horn_knee=P("horn_knee", "thigh")), dict(thigh, knee=cox["knee"]), ax("coxa", 1), 15))
    step("  driver reaches the knee horn screw", hits(boxed(dict(driver=tf(horn_driver(), kneeS))), boxed(thigh), tol=0.3))
    step("9 knee bush and M3 screw go in from the far side", path(dict(bush_knee=P("bush_knee", "coxa"), pin_knee=tf(pin(nut=False), kneeS)), dict(thigh, coxa=cox["coxa"], knee=cox["knee"]), -ax("coxa", 1), 15, tol=0.3)
         + hits(boxed(dict(driver=tf(pin_driver(), kneeS))), boxed(dict(thigh, coxa=cox["coxa"])), tol=0.3))
    cs = dict(cshin=P("cshin", "shin"))
    step("10 claw servo goes into the shin's head from the shaft side (on the bench)", path(dict(micro=tf(sv, clawS)), cs, ax("shin", 1), 30))
    step("  driver reaches both claw-servo ear screws", hits(boxed(dict(driver=tf(ear_drivers(), clawS))), boxed(cs), tol=0.3))
    cs.update(micro=P("micro", "shin"), scr_claw=P("scr_claw", "shin"))
    step("11 finger goes over the claw servo's spline, then its horn", path(dict(finger=P("finger", "finger")), cs, ax("shin", 1), 15)
         + path(dict(horn_claw=P("horn_claw", "finger")), dict(cs, finger=P("finger", "finger")), ax("shin", 1), 15))
    step("12 claw shin slides up onto the ankle (spline through the slot)", path(cs, dict(thigh, coxa=cox["coxa"]), -ax("shin", 2), 25))
    step("13 ankle horn drops into the shin's pocket; bush and M3 screw from the far side", path(dict(horn_foot=P("horn_foot", "shin")), dict(cs, foot=thigh["foot"]), ax("shin", 1), 15)
         + path(dict(bush_foot=P("bush_foot", "thigh"), pin_foot=tf(pin(nut=False), footS)), dict(cs, **thigh), -ax("shin", 1), 15, tol=0.3)
         + hits(boxed(dict(driver=tf(horn_driver(), footS))), boxed(cs), tol=0.3) + hits(boxed(dict(driver=tf(pin_driver(), footS))), boxed(dict(cs, **thigh)), tol=0.3))
    st = dict(shin=tf(s["shin"].union(s["rail_shin"]), m["shin"]))
    step("12b stock shin slides up onto the ankle the same way", path(st, dict(thigh, coxa=cox["coxa"]), -ax("shin", 2), 25))
    return fails

def export_step(s, folder):
    """One STEP per printed part (both hands), each re-imported and checked: valid, one solid, volume > 0."""
    os.makedirs(folder, exist_ok=True)
    out = []
    for n, k, mat, names, _ in PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        for i, fn in enumerate(names):
            part = sol if i == 0 else sol.mirror("XZ")
            p = os.path.join(folder, f"{fn}.step")
            cq.exporters.export(part, p)
            back = cq.importers.importStep(p)
            ok = back.val().isValid() and len(back.solids().vals()) == 1 and back.val().Volume() > 0
            out.append((fn, ok, len(back.solids().vals()), back.val().Volume()))
    return out

def analysis(s, body, flat, cache=True, say=print):
    """Clash-checked joint ranges for the claw leg (slow, cached on the source text)."""
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("def analysis")[0].encode()).hexdigest()
    cp = os.path.join(TMP, f"{PRE}_analysis.json")
    R = json.load(open(cp)) if cache and os.path.exists(cp) else {}
    if R.get("key") == key:
        return R
    use(GROUPS_C)
    fr = {f"front right {n}": v[0].mirror("XZ") for n, v in flat.items()}
    rl = {f"rear left {n}": v[0].mirror("YZ") for n, v in flat.items()}
    others = boxed(dict(fr, **rl))
    R = dict(key=key)
    R["hip"] = sweep(lambda t: pose_hits(s, body, t, A0, PSI0, others=others), SPLAY)
    say("  hip done")
    R["knee"] = sweep(lambda x: pose_hits(s, body, SPLAY, x, 90.0), A0)
    say("  knee done")
    R["ankle"] = sweep(lambda x: pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"), ("thigh", "finger"), ("coxa", "shin"), ("coxa", "finger"))), 90.0, span=235)
    R["ankle_drawn"] = sweep(lambda x: pose_hits(s, body, SPLAY, A0, x), PSI0, span=235)
    say("  ankle done")
    R["finger"] = sweep(lambda x: pose_hits(s, body, SPLAY, A0, PSI0, phi=x, only=(("shin", "finger"), ("thigh", "finger"))), 0.0, span=150)
    use(GROUPS_S)
    R["ankle_stock"] = sweep(lambda x: pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"), ("coxa", "shin"))), 90.0, span=235)
    use(GROUPS_C)
    json.dump(R, open(cp, "w"), default=float)
    return R

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    s, files, info, PTS = build()
    body = boxed({n: s[n] for n in BODY})
    tot, grams = mass(info)
    ROBOT_KG = tot / 1000.0
    a = math.radians(SPLAY)
    fx, fy = XH + (XA0 + SOLE_X) * math.cos(a), YH + (XA0 + SOLE_X) * math.sin(a)
    lo, hi = extent(PTS, robot_items())
    blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY])
    lowest = min(info["pin_hip"][1][2], ZF0)
    print(f"servo: MG92B {L} x {W} x {HC}, ears {EZ0}-{EZ1} up, shaft {OFF} from the end, {SERVO_G} g, stall {STALL} kg.cm used. 14 servos (12 leg + 2 claw), all PWM")
    print(f"leg: knee axis {XK:.0f} mm outboard of the hip axis and {KZ:.1f} above the hip servo's underside; thigh FEM {FEM:.0f}, ankle to floor TIB {TIB:.0f}; drawn theta {SPLAY:.0f}, alpha {A0:.0f}, psi {PSI0:.0f}")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm")
    print(f"chassis: {bhi[0] - blo[0]:.0f} x {2 * (YH + OFF + EO + LUGX):.0f} x {DZ1 - ZF0:.1f} mm (with nose and rail; over the hip blocks; belly pan to lid). Hip axes at +-{XH:.1f}, +-{YH:.0f}")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm; belly: {lowest - FLOOR:.1f} mm under the hip pivot screw heads, {ZF0 - FLOOR:.1f} under the pan; body top: {DZ1 - FLOOR:.1f}; leg top: {KZ + W / 2 - FLOOR:.1f} (knee servos), {KZ + 9.4 - FLOOR:.1f} (lead clips)")
    print(f"lid space: {2 * LIDFREE[0]:.0f} x {2 * LIDFREE[1]:.0f} mm rectangle that no cradle sweeps over (cradles sweep {RSW:.1f} mm round each hip axis from {ZT0 - FLOOR:.1f} up; lid top {DZ1 - FLOOR:.1f})")
    for n, k, mat, names, note in PRINTED:
        v, plo, phi = info[n][:3]
        print(f"    {n:7s} x{k:<2d} {mat:5s} {grams[n] / k:5.1f} g each   {phi[0] - plo[0]:.0f} x {phi[1] - plo[1]:.0f} x {phi[2] - plo[2]:.0f} mm   {', '.join(names)}: {note}")
    pr = sum(grams.values())
    print(f"mass: {tot:.0f} g estimated = prints {pr:.0f} (solid) + 14 servos {14 * SERVO_G:.0f} + boards {BOARDS_G:.0f} (ASSUMED) + fasteners {FAST_G:.0f} (ASSUMED); no battery, no basket, no tools")
    d = abs(foot_xz(A0, PSI0, SOLE_X)[0] - XK)
    cap = carry_kg()
    print(f"knee torque: {torque():.2f} kg.cm standing in a trot at {tot:.0f} g (sole {d:.1f} mm out from the knee axis) = {100 * torque() / STALL:.0f} % of the {STALL} kg.cm stall")
    print(f"ankle torque: {ankle_torque():.2f} kg.cm (claw sole {SOLE_X:.2f} mm off the ankle axis, shin plumb); hip: no standing load (vertical axis)")
    print(f"carry: half of stall at the knee is reached at {1000 * cap:.0f} g total, so the base can honestly carry {1000 * cap - tot:.0f} g more (basket + load + battery + tools) in the drawn stance")
    print(f"finger: {MTQ * 10 / abs(ZTD + 4 - PZ) :.2f} kgf at the pad centre at stall ({abs(ZTD + 4 - PZ):.0f} mm from the pivot)")
    # --- clashes in the drawn pose: both kinds of leg, pair by pair, against chassis, boards, screws and leads
    bad = hits(body, body)[::2]
    flat = None
    for kind, G, S in (("claw leg", GROUPS_C, np.eye(4)), ("stock leg", GROUPS_S, np.diag([-1.0, -1.0, 1.0, 1.0]))):
        use(G)
        g0 = leg_placed(s, SPLAY, A0, PSI0, S=S)
        fl = {n: v for g in g0.values() for n, v in g.items()}
        b = sorted(set("/".join(sorted(h.split("/"))) for h in hits(fl, fl))) + hits(fl, body)
        bad += [f"{kind}: {h}" for h in b]
        flat = flat or fl
    use(GROUPS_C)
    print("clashes in the drawn pose (every pair in a claw leg and a stock leg incl. servos, horns, screws, nuts, bushes, leads; against tub, lid, boards; chassis parts):", bad if bad else "none")
    print("assembly, front left leg, proved by moving the solids along their paths in 1 mm steps:")
    nf = assembly_proof(s)
    print(f"assembly: {'all steps clear' if not nf else f'{nf} step(s) FAILED'}")
    R = analysis(s, body, flat, cache="check" not in sys.argv)
    h0, h1, hs0, hs1 = R["hip"]
    k0, k1, ks0, ks1 = R["knee"]
    j0, j1, js0, js1 = R["ankle"]
    d0, d1, ds0, ds1 = R["ankle_drawn"]
    f0, f1, fs0, fs1 = R["finger"]
    q0, q1, qs0, qs1 = R["ankle_stock"]
    print(f"hip swing: theta {h0:+.0f} to {h1:+.0f} ({SPLAY - h0:.0f} forward, {h1 - SPLAY:.0f} back of the drawn pose; neighbours standing). Stops: {', '.join(hs0) or 'nothing'} | {', '.join(hs1) or 'nothing'}")
    print(f"knee range: alpha {k0:+.0f} to {k1:+.0f} (shin square to the thigh). Stops: {', '.join(ks0) or 'nothing'} | {', '.join(ks1) or 'nothing'}")
    print(f"ankle range: psi {j0:+.0f} to {j1:+.0f} against thigh and hip bracket (claw shin, thigh at +20); stock shin {q0:+.0f} to {q1:+.0f}. Stops: {', '.join(js0) or 'nothing'} | {', '.join(js1) or 'nothing'}")
    print(f"    with the thigh at the drawn angle: {d0:+.0f} to {d1:+.0f}. Stops: {', '.join(ds0) or 'nothing'} | {', '.join(ds1) or 'nothing'}")
    print(f"finger: phi {f0:+.0f} to {f1:+.0f}. Stops: {', '.join(fs0) or 'nothing'} | {', '.join(fs1) or 'nothing'}")
    if "check" in sys.argv:
        raise SystemExit
    res = export_step(s, os.path.join(HERE, "step"))
    print("STEP:", ", ".join(f"{n}{'' if ok else ' BAD(' + str(ns) + ' solids)'}" for n, ok, ns, v in res), "| all valid single solids" if all(r[1] for r in res) else "| SOME BAD")
    if not spp:
        raise SystemExit
    t = (0, 0, 40)
    r1 = lc.shot(f"{PRE}_r1.png", files, robot_items(fl=(SPLAY, A0, PSI0, 60.0)), cam=at(t, (0.74, 0.50, 0.50), 900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    m = leg_mats(SPLAY, A0, PSI0)
    P = Tr(0, 0, -FLOOR) @ MIRY
    out = lambda g, dx, dy, dz: P @ m["coxa"] @ Tr(dx, dy, dz) @ np.linalg.inv(m["coxa"]) @ m[g]
    ap = [("tub", P), ("rail_nose", P)]
    ap += [(n, out("fixed", 0, 0, 34 if n in ("hip", "scr_hip") else -22 if n in ("bush_hip", "pin_hip") else 0)) for n in GROUPS_C["fixed"]]
    ap += [(n, out("coxa", 46, 0, {"coxa": 0, "horn_hip": 0}.get(n, 30) + (0 if n not in ("bush_knee", "pin_knee") else 0))) for n in GROUPS_C["coxa"]]
    ap += [(n, out("thigh", 100, 0, 30 + (26 if n in ("foot", "scr_foot", "lead_foot") else 0))) for n in GROUPS_C["thigh"]]
    ap += [(n, out("shin", 150, 0, 34 + (0 if n in ("cshin", "shoe") else 0))) for n in GROUPS_C["shin"]]
    ap += [(n, out("finger", 150, 34, 34)) for n in GROUPS_C["finger"]]
    t = (95, -95, 50)
    r2 = lc.shot(f"{PRE}_r2.png", files, ap, cam=at(t, (0.62, -0.60, 0.50), 760), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Base for the MG92B print sets: stacked-knee chassis and claw leg round the micro servo",
             [f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, {tot:.0f} g estimated (no battery). Knee {torque():.2f} kg.cm in a trot = {100 * torque() / STALL:.0f} % of {STALL} stall; carries {1000 * cap - tot:.0f} g more at half of stall.",
              "Every joint: plate under the stock horn + printed bush on an M3 screw in line with the shaft. Servos held by their ears, M2 x 12 into nut slots. Leads in red."],
             [(r1, "Whole base robot\nFront legs are claws (left one open), rear legs carry the stock shin and rail."),
              (r2, "Front right corner pulled apart\nHip servo, bracket, knee servo, thigh with foot servo, claw shin and finger; bushes yellow.")],
             [("tub", COLOURS["tub"]), ("lid", COLOURS["deck"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin", COLOURS["shin"]), ("finger", COLOURS["finger"]),
              ("bush, rails", "#f2c230"), ("servos", "#2f5fc0"), ("leads", "#c8372d"), ("TPU", "#141416")], cols=2)
    print("sheet written")
