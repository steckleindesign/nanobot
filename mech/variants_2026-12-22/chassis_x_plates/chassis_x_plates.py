"""Chassis VARIANT "X-shaped plate sandwich" (2026-12-22). FOR REVIEW ONLY: nothing here is fitted or ordered.

One of ten variants of mech/chassis_concept. The idea: no printed tub. Each hip servo (shaft vertical, as in the
baseline) is turned 45 degrees so it points out of its corner along the leg's splay direction, and the four are
clamped between two FLAT 3 mm plates of the same outline. The leg is the baseline leg, unchanged: the plates lie
inside the C of the hip-to-knee bracket, between the servo case and the bracket's arms.

Chassis parts:
  plate_bot  flat plate under the four hip servos. Outline: a diamond in the middle, four arms, a round lobe with a
             hole for the servo's disc at each hip axis. All screws countersunk from below.
  plate_top  same outline, plus a hole for the leads up to the board.
  sleeve     plain tube, 32 mm (the servo case height), on a through-bolt. Four of them sit on the board's own four
             M3 holes, one beside each hip servo, and one at the tail. The same four bolts carry the board.
  post       plain tube, 7 mm, on the same four bolts between the top plate and the board.
  nose       printed block bolted between the plates at the front; its front bar carries the standard tool rail.
The 100 x 60 mm board is NOT the top plate: it rides on the four posts above the sweep of the hip brackets, as in the
baseline. See the numbers printed by `check` for why (its outline does not reach the hip axes).

Everything about the servo is the baseline's ASSUMPTION (case height, shaft position, discs, screw holes), see
chassis_concept.py. Extra assumptions here: the servo can be held by screws through its two large faces; the plates
are 3 mm nylon (weights are also printed for 1.6 mm circuit-board material); the battery block is a placeholder.

Axes: whole robot X forward, Y left, z = 0 at the underside of the hip servos (as in the baseline leg frame).
Hip swing: degrees from the drawn 45 degree splay direction, + = towards the nose for a front leg.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python chassis_x_plates.py [spp] [check]
  -> chassis_x_plates.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
import chassis_concept as cc
from chassis_concept import box, rbox, zc, xc, lc, L, W, HC, OFF, HR, ARM0, FLOOR, XA, RAIL_D, RAIL_F, BZ
TMP = lc.TMP

# ---- layout ----
XH, YH, SPLAY = 41.0, 43.0, 45.0     # hip axes (baseline 42, 42). 1 mm off square so a 6 mm sleeve on the board's hole fits beside the servo
PT = 3.0                             # plate thickness. The servo's disc starts 1.5 mm above the case, the bracket arm 4.5 mm above it
AM = 2.0                             # plate margin round the servo case
WA = W / 2 + AM                      # half width of a plate arm
LOBE = 17.0                          # plate radius round a hip axis (the bracket's back wall turns at 18)
DISC = HR + 0.8                      # hole for the servo's disc
DM = 38.0                            # half diagonal of the diamond in the middle
BOARD = cc.BOARD
BOLTS = [(sx * BOARD[2] / 2, sy * BOARD[3] / 2) for sx in (1, -1) for sy in (1, -1)]   # the board's own holes
SR = 3.0                             # sleeve and post radius
EAR = 4.5                            # plate radius round a bolt
NX = 52.0                            # front face of the nose block (baseline 65.7): just ahead of the board's front edge
NW, NBAR, NLEN = 13.0, 5.0, 17.0     # nose block: half width, front bar thickness, total length
NBOLT = [(NX - 11.0, 8.5), (NX - 11.0, -8.5)]
TAIL = (-36.0, 0.0)
ZL = HC / 2 + 1                      # nose rail lock screw height, as in the baseline
BAT = (46.0, 34.0, 22.0)             # PLACEHOLDER battery in the middle bay, turned 45 degrees
NYLON, FR4 = 1.01, 1.85              # g/cm3
BASE_G = 98.0                        # baseline tub + deck, solid nylon

def corner(sol, sx=1, sy=1):
    """A solid drawn in the leg frame (x = outward along the hip servo) placed at one corner of the robot."""
    p = sol.rotate((0, 0, 0), (0, 0, 1), SPLAY).translate((XH, YH, 0))
    if sy < 0:
        p = p.mirror("XZ")
    if sx < 0:
        p = p.mirror("YZ")
    return p

def four(leg_solid):
    out = None
    for sx in (1, -1):
        for sy in (1, -1):
            p = corner(leg_solid, sx, sy)
            out = p if out is None else out.union(p)
    return out

def leg_frame(x, y):                 # robot point -> front left leg frame (along the servo, across it)
    a = math.radians(SPLAY)
    dx, dy = x - XH, y - YH
    return dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)

# ---------------------------------------------------------------- chassis parts
def plate(z0, top):
    """Drawn with its underside at z = 0, then moved to z0."""
    p = cq.Workplane("XY").polyline([(DM, 0), (0, DM), (-DM, 0), (0, -DM)]).close().extrude(PT)
    p = p.intersect(box(-DM + 5, DM, -DM + 7, DM - 7, 0, PT))                     # blunt the three free tips of the diamond
    p = p.union(four(box(-(L - OFF) - AM, 0, -WA, WA, 0, PT).union(zc(0, 0, LOBE, 0, PT))))
    p = p.union(box(18.0, NX - NBAR - 0.2, -NW, NW, 0, PT))                       # tongue over the nose block
    for x, y in BOLTS + [TAIL]:
        p = p.union(zc(x, y, EAR, 0, PT))
    try:                                                                           # round the outline: inside corners 2 mm, outside corners 1.5 mm
        outer = p.faces("<Z").val().outerWire()
        p = cq.Workplane("XY").add(outer).toPending().offset2D(2.0).offset2D(-3.5).offset2D(1.5).extrude(PT)
    except Exception:
        print("  (plate outline left sharp: the 2D offset failed)")
    holes = zc(0, 0, DISC, -1, PT + 1)
    for u in (-15.0, -29.0):                                                       # ASSUMED: M2 screws into the servo's large faces
        for v in (-8.0, 8.0):
            holes = holes.union(zc(u, v, 1.15, -1, PT + 1))
    p = p.cut(four(holes))
    for x, y in BOLTS + NBOLT + [TAIL]:
        p = p.cut(zc(x, y, 1.7, -1, PT + 1))
        if not top:                                                                # countersunk from below: nothing under the belly
            p = p.cut(cq.Workplane("XY").add(cq.Solid.makeCone(3.2, 1.6, 1.7, pnt=cq.Vector(x, y, 0))))
    if top:
        p = p.cut(rbox(-13, 13, -8, 8, -1, PT + 1, 3.0))                           # leads up to the board
    return p.translate((0, 0, z0))

def sleeves():
    s = None
    for x, y in BOLTS + [TAIL]:
        t = zc(x, y, SR, 0, HC).cut(zc(x, y, 1.7, -1, HC + 1))
        s = t if s is None else s.union(t)
    return s

def posts():
    s = None
    for x, y in BOLTS:
        t = zc(x, y, SR, HC + PT, BZ).cut(zc(x, y, 1.7, HC, BZ + 1))
        s = t if s is None else s.union(t)
    return s

def bolts():                         # not printed: M3 x 55 countersunk through everything, M3 x 40 at the nose and tail
    s = None
    for (x, y), ztop in [(b, BZ + 1.6) for b in BOLTS] + [(b, HC + PT) for b in NBOLT + [TAIL]]:
        t = zc(x, y, 1.5, -PT, ztop + 3.2).union(cq.Workplane("XY").polygon(6, 6.3).extrude(2.4).translate((x, y, ztop)))
        t = t.union(cq.Workplane("XY").add(cq.Solid.makeCone(3.1, 1.5, 1.65, pnt=cq.Vector(x, y, -PT))))
        s = t if s is None else s.union(t)
    return s

def nose():
    x0 = NX - NLEN
    n = rbox(x0, NX - NBAR + 1, -NW, NW, 0, HC, 2.0)                              # body between the plates
    n = n.union(rbox(NX - NBAR, NX, -NW, NW, -PT, HC + PT, 1.2))                  # front bar, in front of the plate edges
    n = n.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -PT, 0.5))          # stop under the rail
    for x, y in NBOLT:
        n = n.cut(zc(x, y, 1.7, -1, HC + 1))
    n = n.cut(rbox(x0 - 1, NX - NBAR - 2.5, -5.0, 5.0, 3.0, HC - 3.0, 1.5, "|X"))  # window: saves weight, lets a tool lead into the bay
    n = n.cut(xc(0, ZL, 1.7, NX - NBAR - 3, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, ZL - 2.9, HC + PT + 1))   # rail lock: M3 + nut from above
    return n

def rail_nose():
    return cc.dovetail_x(NX, 0, 0.5, HC + PT).cut(xc(0, ZL, 1.7, NX - 1, NX + RAIL_D + 1))

def battery():                       # PLACEHOLDER
    return box(-BAT[0] / 2, BAT[0] / 2, -BAT[1] / 2, BAT[1] / 2, 2.0, 2.0 + BAT[2]).rotate((0, 0, 0), (0, 0, 1), 45)

def gripper():                       # the baseline's example nose tool, moved back to this nose
    return cc.gripper().translate((NX - cc.NX, 0, 0)), cc.gripper_servo().translate((NX - cc.NX, 0, 0))

# ---------------------------------------------------------------- assembly
LEG = ("hip", "horn_hip", "coxa", "knee", "horn_knee", "link", "foot", "horn_foot", "shin", "rail_shin", "boot")
MOVING = LEG[2:]
CHASSIS = ("plate_bot", "plate_top", "sleeves", "posts", "nose", "rail_nose", "board", "bolts")
COLOURS = dict(cc.COLOURS, plate_bot=cc.COLOURS["tub"], plate_top=cc.COLOURS["deck"], sleeves="#5f7896", posts="#5f7896", nose="#c8553d",
               bolts="#c4c7cb", battery="#b0478c")
lc.ROUGH.update(bolts=0.15, battery=0.4)

def leg_matrices():
    """(name, leg -> robot matrix). The hip servo is turned with the leg, so one matrix serves the whole leg."""
    a = math.radians(SPLAY)
    B = np.array([[math.cos(a), -math.sin(a), 0, XH], [math.sin(a), math.cos(a), 0, YH], [0, 0, 1, -FLOOR], [0, 0, 0, 1.0]])
    return [(f"{fr} {side}", np.diag([sx, sy, 1.0, 1.0]) @ B) for sx, fr in ((1.0, "front"), (-1.0, "rear")) for sy, side in ((1.0, "left"), (-1.0, "right"))]

def leg_items(parts=LEG, extra_on=None):
    items = []
    for name, M in leg_matrices():
        items += [(n, M) for n in parts]
        if extra_on and name == extra_on[0]:
            items.append((extra_on[1], M))
    return items

def build():
    hh, hk, hf = cc.horns()
    g, gs = gripper()
    s = dict(hip=cc.servo_hip(), knee=cc.servo_side(cc.COXA, cc.KZ), foot=cc.servo_side(XA, cc.ZA), horn_hip=hh, horn_knee=hk, horn_foot=hf,
             coxa=cc.coxa(), link=cc.link(), shin=cc.shin(), rail_shin=cc.rail_shin(), boot=cc.boot(), hook=cc.hook(),
             plate_bot=plate(-PT, False), plate_top=plate(HC, True), sleeves=sleeves(), posts=posts(), bolts=bolts(), nose=nose(), rail_nose=rail_nose(),
             board=cc.board(), battery=battery(), gripper=g, gripper_servo=gs)
    files, verts = {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"xp_{name}.ply")
        lc.write_flat(files[name], V, F)
        verts[name] = V
    return s, files, verts

def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def bb(sol):
    b = sol.val().BoundingBox()
    return (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)

def apart(a, b):
    return a[1] < b[0] or b[1] < a[0] or a[3] < b[2] or b[3] < a[2] or a[5] < b[4] or b[5] < a[4]

def place(sol, swing=0.0, sx=1, sy=1):
    """A leg-frame solid on one corner, turned `swing` degrees towards the nose (front) or the tail (rear)."""
    return corner(sol.rotate((0, 0, 0), (0, 0, 1), -swing), sx, sy)

def clashes(s):
    bad = []
    for i, a in enumerate(LEG):                                            # inside one leg (baseline parts, baseline exceptions)
        for b in LEG[i + 1:]:
            if {a, b} in ({"shin", "rail_shin"}, {"shin", "boot"}):
                continue
            v = vol(s[a], s[b])
            if v > 0.5:
                bad.append((a, b, round(v, 1)))
    body = CHASSIS + ("battery", "gripper", "gripper_servo")
    for i, a in enumerate(body):                                           # chassis parts against each other
        for b in body[i + 1:]:
            if {a, b} in ({"nose", "rail_nose"},) or "bolts" in (a, b) and {a, b} != {"bolts", "battery"}:
                continue
            v = vol(s[a], s[b])
            if v > 0.5:
                bad.append((a, b, round(v, 1)))
    legs = {(sx, sy): {n: place(s[n], 0, sx, sy) for n in LEG} for sx in (1, -1) for sy in (1, -1)}
    for k, leg in legs.items():                                            # every leg against the chassis, drawn pose
        for n, m in leg.items():
            for b in body:
                if n == "horn_hip" and b == "bolts":
                    continue
                v = vol(m, s[b])
                if v > 0.5:
                    bad.append((f"{n}{k}", b, round(v, 1)))
    keys = list(legs)
    for i, ka in enumerate(keys):                                          # legs against each other, drawn pose
        for kb in keys[i + 1:]:
            for na, ma in legs[ka].items():
                for nb, mb in legs[kb].items():
                    if not apart(bb(ma), bb(mb)) and vol(ma, mb) > 0.5:
                        bad.append((f"{na}{ka}", f"{nb}{kb}", round(vol(ma, mb), 1)))
    return bad

def swing_check(s, step=5, lim=120):
    """Front left leg turned about its hip in `step` degree steps. Returns, per group of obstacles and per direction,
    the last clear angle and what is touched one step later."""
    groups = {"chassis": {n: s[n] for n in CHASSIS}}
    groups["chassis"]["own hip servo"] = place(s["hip"])
    for k, (sx, sy) in (("front right", (1, -1)), ("rear left", (-1, 1)), ("rear right", (-1, -1))):
        groups["chassis"][f"{k} hip servo"] = place(s["hip"], 0, sx, sy)
    groups["neighbour leg at rest"] = {f"{k} {n}": place(s[n], 0, sx, sy) for k, (sx, sy) in (("front right", (1, -1)), ("rear left", (-1, 1))) for n in MOVING}
    groups["nose gripper"] = {n: s[n] for n in ("gripper", "gripper_servo")}
    boxes = {g: {n: bb(o) for n, o in d.items()} for g, d in groups.items()}
    out = {}
    for sgn, word in ((1, "towards the nose"), (-1, "towards the tail")):
        for a in range(step, lim + 1, step):
            movers = {n: place(s[n], sgn * a) for n in MOVING}
            mb = {n: bb(m) for n, m in movers.items()}
            for g, d in groups.items():
                if (g, word) in out:
                    continue
                hits = [f"{n}/{o}" for n, m in movers.items() for o, osol in d.items() if not apart(mb[n], boxes[g][o]) and vol(m, osol) > 0.5]
                if hits:
                    out[(g, word)] = (a - step, hits)
            if all((g, word) in out for g in groups):
                break
        for g in groups:
            out.setdefault((g, word), (lim, []))
    return out

def baseline_swing(step=5, lim=120):
    """The same test on the BASELINE chassis, measured from its drawn 45 degree pose, for a like-for-like comparison."""
    b = dict(tub=cc.tub(), deck=cc.deck(), board=cc.board(), rail_nose=cc.rail_nose())
    g = dict(gripper=cc.gripper(), gripper_servo=cc.gripper_servo())
    legs = {n: f() for n, f in (("coxa", cc.coxa), ("link", cc.link), ("shin", cc.shin), ("boot", cc.boot))}
    legs["knee"], legs["foot"] = cc.servo_side(cc.COXA, cc.KZ), cc.servo_side(XA, cc.ZA)
    out = {}
    for sgn, word in ((1, "towards the nose"), (-1, "towards the tail")):
        for a in range(step, lim + 1, step):
            movers = [cc.front_left(m, cc.SPLAY + sgn * a) for m in legs.values()]
            for name, d in (("chassis", b), ("nose gripper", g)):
                if (name, word) not in out and any(vol(m, o) > 0.5 for m in movers for o in d.values()):
                    out[(name, word)] = a - step
        for name in ("chassis", "nose gripper"):
            out.setdefault((name, word), lim)
    return out

def area_in_board(n=60):
    """Share of one hip servo's top face that lies under the 100 x 60 board outline, and under the plate."""
    a = math.radians(SPLAY)
    us, vs = np.meshgrid(np.linspace(-(L - OFF), OFF, 4 * n), np.linspace(-W / 2, W / 2, 2 * n))
    x, y = XH + us * math.cos(a) - vs * math.sin(a), YH + us * math.sin(a) + vs * math.cos(a)
    in_board = (np.abs(x) <= BOARD[0] / 2) & (np.abs(y) <= BOARD[1] / 2)
    return in_board.mean(), 1.0 - (np.hypot(us, vs) < DISC).mean()

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, verts = build()
    V = lambda n: s[n].val().Volume() / 1000
    # ---- sizes
    pts = []
    for _, M in leg_matrices():
        for n in LEG:
            pts.append(verts[n] @ M[:3, :3].T + M[:3, 3])
    for n in CHASSIS:
        pts.append(verts[n] + [0, 0, -FLOOR])
    P = np.vstack(pts)
    size = P.max(0) - P.min(0)
    pb = bb(s["plate_bot"])
    a = math.radians(SPLAY)
    fx, fy = XH + XA * math.cos(a), YH + XA * math.sin(a)
    belly, top = -PT - FLOOR, BZ + 1.6 - FLOOR
    print(f"hip axes at X +-{XH:.0f}, Y +-{YH:.0f} (baseline 42, 42), hip servos turned {SPLAY:.0f} deg")
    print(f"whole robot in the drawn pose, no tools: {size[0]:.0f} long x {size[1]:.0f} wide x {size[2]:.0f} high (highest point is a leg; top of the board {top:.0f})")
    print(f"plates: outline {pb[1] - pb[0]:.0f} x {pb[3] - pb[2]:.0f} mm, {PT:.0f} mm thick, bottom and top the same outline; nose rail face at X {NX + RAIL_D:.0f}")
    print(f"feet at X +-{fx:.0f}, Y +-{fy:.0f}: stance {2 * fx:.0f} x {2 * fy:.0f} mm (baseline 209 x 209); belly {belly:.0f} above the floor; top of the board {top:.0f} above the floor")
    # ---- weights
    n_sl, n_po = len(BOLTS) + 1, len(BOLTS)
    rows = [("plate_bot", V("plate_bot"), 1), ("plate_top", V("plate_top"), 1), ("nose", V("nose") + V("rail_nose"), 1), ("sleeve", V("sleeves") / n_sl, n_sl),
            ("post", V("posts") / n_po, n_po)]
    chassis_g = 0.0
    for n, v, k in rows:
        chassis_g += k * v * NYLON
        print(f"  {n:9s} {v:6.2f} cm3 = {v * NYLON:5.1f} g nylon (x{k})")
    leg_g = 4 * (V("coxa") + V("link") + V("shin") + V("rail_shin")) * NYLON
    area = V("plate_bot") * 1000 / PT / 100
    fr4 = area * 0.16 * FR4
    base = (cc.tub().val().Volume() + cc.rail_nose().val().Volume() + cc.deck().val().Volume()) / 1000 * NYLON
    print(f"  chassis {chassis_g:.0f} g solid nylon in {sum(k for _, _, k in rows)} pieces (2 plates, 1 nose block, {n_sl + n_po} plain tubes); baseline tub + deck {BASE_G:.0f} g "
          f"(recomputed here with its rail: {base:.0f} g) in 2 pieces: saves {BASE_G - chassis_g:.0f} g")
    print(f"  legs unchanged: {leg_g:.0f} g in 12 pieces; all printed parts {chassis_g + leg_g:.0f} g in {sum(k for _, _, k in rows) + 12} pieces (baseline 342 g in 14); 12 servos {12 * cc.SERVO_G:.0f} g")
    print(f"  with 2 mm plates the chassis would be {chassis_g - (V('plate_bot') + V('plate_top')) * NYLON / 3:.0f} g (not drawn)")
    print(f"  one plate is {area:.0f} cm2: {V('plate_bot') * NYLON:.1f} g in {PT:.0f} mm nylon, {fr4:.1f} g in 1.6 mm circuit-board material")
    # ---- the board as top plate?
    in_board, in_plate = area_in_board()
    d_edge = YH - BOARD[1] / 2
    bu, bv = leg_frame(*BOLTS[0])
    print(f"board as top plate: the 100 x 60 outline covers {100 * in_board:.0f} % of a hip servo's top face and the hip axes are {d_edge:.0f} mm outside its long edge, "
          f"so the existing board cannot clamp the servos; drawn riding on four {BZ - HC - PT:.0f} mm posts")
    print(f"hip servo support: both large faces lie on a plate over the full {L:.1f} mm of the case ({100 * in_plate:.0f} % of each face; the rest is the disc hole). "
          f"Baseline pocket: inner {cc.YG - cc.YIN:.0f} mm.")
    print(f"board bolt / sleeve: {-bu:.1f} mm inboard of the hip axis, {abs(bv) - W / 2 - SR:.2f} mm clear of the servo's flank, {math.hypot(bu, bv):.1f} mm from the hip axis")
    bay = (XH + YH) / math.sqrt(2) - (L - OFF)
    print(f"middle bay between the four servo ends: a square {2 * bay:.0f} mm across, turned 45 deg, {HC:.0f} mm high; placeholder battery {BAT[0]:.0f} x {BAT[1]:.0f} x {BAT[2]:.0f} mm")
    bad = clashes(s)
    print("clashes in the drawn pose (legs, chassis, placeholder battery, nose gripper):", bad if bad else "none")
    if "check" in sys.argv:
        for (g, word), (ang, hits) in swing_check(s).items():
            print(f"  front left hip swing {word}, against {g}: clear to {ang} deg" + (f", then {', '.join(hits[:4])}" if hits else " (limit of the check)"))
        for (g, word), ang in baseline_swing().items():
            print(f"  BASELINE chassis, same test from its 45 deg pose, {word}, against {g}: clear to {ang} deg" + (" (limit of the check)" if ang == 120 else ""))
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    one = lambda x, y, z0, z1: zc(x, y, SR, z0, z1).cut(zc(x, y, 1.7, z0 - 1, z1 + 1))
    for n, sol in (("plate_bottom", s["plate_bot"]), ("plate_top", s["plate_top"]), ("nose_block", s["nose"].union(s["rail_nose"])), ("sleeve", one(0, 0, 0, HC)),
                   ("board_post", one(0, 0, 0, BZ - HC - PT)), ("leg_coxa_baseline", s["coxa"]), ("leg_link_baseline", s["link"]),
                   ("leg_shin_baseline", s["shin"].union(s["rail_shin"]))):
        cq.exporters.export(sol, os.path.join(HERE, "step", f"x_plates_{n}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    Z = (0.0, 0.0, -FLOOR)
    BODY = [(n, Z) for n in CHASSIS]
    TOOLS = [(n, Z) for n in ("gripper", "gripper_servo")]
    t = (10, 0, 48)
    r1 = lc.shot("xp_r1.png", files, BODY + TOOLS + leg_items(extra_on=("front left", "hook")), cam=at(t, (0.74, 0.50, 0.44), 900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    t = (0, 0, 40)
    r2 = lc.shot("xp_r2.png", files, BODY + leg_items(), cam=at(t, (-0.03, 0.0, 1.0), 1080), target=t, fov=24, colours=COLOURS, ghost=("board",), floor=0.0, spp=spp)
    t = (0, 0, 78)
    lift = lambda n, dz: (n, (0.0, 0.0, -FLOOR + dz))
    hips = [(n, np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 2.0], [0, 0, 0, 1.0]]) @ M) for _, M in leg_matrices() for n in ("hip", "horn_hip")]
    r3 = lc.shot("xp_r3.png", files, [lift("plate_bot", -40), lift("sleeves", 2), lift("nose", 2), lift("rail_nose", 2), lift("battery", 2), lift("plate_top", 52),
                                      lift("posts", 70), lift("board", 90)] + hips,
                 cam=at(t, (0.84, 0.24, 0.44), 840), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    t = (-12, 0, 36)
    r4 = lc.shot("xp_r4.png", files, BODY + leg_items(), cam=at(t, (0.60, 0.42, -0.62), 1100), target=t, fov=24, colours=COLOURS, floor=-3000.0, spp=spp)
    lc.sheet(os.path.join(HERE, "chassis_x_plates.png"), "Variant: X-shaped plate sandwich. Four hip servos clamped between two flat plates, no printed tub",
             [f"Hip servos turned 45 degrees, one pointing out of each corner. Plates {pb[1] - pb[0]:.0f} x {pb[3] - pb[2]:.0f} x {PT:.0f} mm; chassis {chassis_g:.0f} g against {BASE_G:.0f} g for the baseline tub and deck. "
              f"Feet {2 * fx:.0f} x {2 * fy:.0f} mm apart,",
              f"belly {belly:.0f} mm and board {top:.0f} mm above the floor. The leg is the baseline leg, unchanged. The board rides on four posts; it is not the top plate. Servo sizes and screw holes are assumed."],
             [(r1, "Whole robot, review colours\nBaseline example tools: gripper on the nose rail, hook on the front left foot rail."),
              (r2, "From above, board shown see-through\nThe X: each arm of the plate lies on one hip servo, and the leg leaves along the arm."),
              (r3, "Chassis pulled apart\nBottom plate, servos with sleeves, nose block and a placeholder battery, top plate, posts, board."),
              (r4, "From below\nFlat belly, screws countersunk. The bracket's lower arm turns under the plate, round the servo's lower disc.")],
             [("bottom plate", COLOURS["plate_bot"]), ("top plate", COLOURS["plate_top"]), ("sleeves and posts", COLOURS["sleeves"]), ("nose block", COLOURS["nose"]),
              ("tool rails", COLOURS["rail_nose"]), ("example tools", COLOURS["gripper"]), ("battery (placeholder)", COLOURS["battery"]),
              ("hip-to-knee bracket", COLOURS["coxa"]), ("knee-to-foot bracket", COLOURS["link"]), ("foot piece", COLOURS["shin"]), ("servos", COLOURS["hip"]),
              ("board", COLOURS["board"])], cols=2)
    print("sheet written")
