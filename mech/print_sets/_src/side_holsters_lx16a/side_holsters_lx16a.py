"""Print set "side_holsters_lx16a": checks, STEP export, PARTS.md and assembly.png. Geometry is in parts.py.

Run (from this folder):
  SHELL_TMP=<temp dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python side_holsters_lx16a.py check
  ... python side_holsters_lx16a.py 24        (checks from the cache, then export, PARTS.md and the picture at 24 samples)
Results of the slow checks are cached in SHELL_TMP by the hash of parts.py and of the check code."""
import sys, os, math, json, hashlib, time
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import parts as P
from parts import *
tool6 = P.tool6
OUT = os.path.abspath(os.path.join(HERE, "..", "..", "side_holsters_lx16a"))
TMP, PRE = lc.TMP, "shl"
rsh.PRE = PRE                         # rsh.mesh writes its files under this prefix
STALL = 17.0                          # LX-16A, kg.cm at 6 V (catalogue); the brief's limit is half of this standing in a trot
STOW = lg.STOW

# ---------------------------------------------------------------- what is on the robot
GROUP = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee", "scr_coxa"), thigh=("link", "foot", "horn_foot", "scr_link"))
ALLG = sum(GROUP.values(), ())
SHINP = ("shin", "rail_shin", "pogo", "pin", "band", "scr_shin")
GRIPB = ("t_grip", "g_servo", "g_palm", "pads", "ring", "ear_scr", "g_lead")
TOOLSET = dict(walk=("t_walk", "boot", "ring"), grip=GRIPB + ("g_finger", "g_fpad"), grip_hold=GRIPB + ("f_hold", "p_hold"), grip_open=GRIPB + ("f_open", "p_open"),
               mop=("t_mop", "mpad", "ring"), duster=("t_duster", "cloth", "ring"), bare=())
TOOLSET.update(pad=TOOLSET["mop"], hook=TOOLSET["duster"])       # the concept's path functions still say "pad" (left low loop) and "hook" (right high loop)
CHASSIS = ("tub", "rail_nose", "deck", "board", "board2", "pillars", "holster", "holster_R", "basket", "scr_tub")
# WHAT THE HOLSTERS HOLD (tool set of 2026-12-24). Each front leg owns two things and its side's two loops; one is on the leg, the other parked, one loop is free:
#   LEFT  front leg: gripper_leg (parks in the high loop B)  <->  mop_leg (parks in the low loop A)
#   RIGHT front leg: walking tip (parks in the low loop A)   <->  duster  (parks in the high loop B; it is too long for the low loop)
PARK = {("front left", "A"): "mop", ("front right", "B"): "duster"}
LOOP_OK = dict(A=("walk", "mop"), B=("walk", "duster", "grip"))     # the mop_leg's plate is wider than the high loop's back plate allows; the duster is too long for the low loop
NOSE = P.NOSE
NOSE_SETS = (("gripper_chassis", ("grip", "gfinger", "gmicro", "glead", "nlock")), ("scoop", ("scoop", "nlock")), ("mop_chassis", ("mopc", "mpadc", "nlock")))
SOFT = ("mpad", "cloth", "mpadc")
AL_DUST = math.degrees(math.asin((P.DREACH + 1.0) / FEM))       # duster at work: cloth pressed 1 mm on the floor, shin plumb
DUST = lambda th: (th, AL_DUST, 90.0 + AL_DUST)
SGN = rsh.SGN
STAND = {n: (SPLAY, A0, PSI0) for n in SGN}
FIT = dict(dict.fromkeys(SGN, "walk"), **{"front left": "grip"})
OPENF = 35.0
rsh.DROP = (34.0, 104.0, -76.0)       # drop pose: hip 4 deg further out than the concept's, whose opening finger cut the basket rim (8 mm3 with this finger)
STEEL = ("pin", "scr_coxa", "scr_link", "scr_shin", "scr_tub", "ear_scr", "pillars", "nlock")
RUBBER = ("boot", "g_palm", "g_fpad", "p_hold", "p_open", "ring", "band")
EXTRA_G = 75.0                        # ESTIMATE: screws and nuts not drawn (about 150 x 0.25 g) and leads (12 x 3 g)

def fing(a):                          # finger, clamp plate and horn turn together
    return P.finger(a).union(P.clip(a)).union(P.horn(a))

def finger_on(obj, a=75):
    while a > -60 and vol(P.fpad(a - 1), obj) < 0.05 and vol(P.finger(a - 1), obj) < 0.05:
        a -= 1
    return a

def build():
    held = rsh.held_brick()
    hold = finger_on(held)
    hol = P.holster(False)                                                 # for the moving checks: the detent bump is sprung out of the way
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=P.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=P.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), scr_coxa=P.scr_coxa(), scr_link=P.scr_link(), scr_shin=P.scr_shin(), scr_tub=P.scr_tub(),
             shin=P.shin(), rail_shin=P.rail_shin(), rocker=P.rocker(), pin=P.pin(), band=P.band(), pogo=P.pogo(),
             t_walk=P.t_walk(), boot=tf3.boot(), ring=tf3.ring(), t_mop=P.t_mop(), mpad=P.mpad(), t_duster=P.t_duster(), cloth=P.cloth(),
             grip=NOSE.gripper(), gfinger=NOSE.gfinger(), gmicro=NOSE.gmicro(), glead=NOSE.glead(), scoop=NOSE.scoop(), mopc=NOSE.mop(), mpadc=NOSE.mop_pad(), nlock=NOSE.lock_screw(),
             gfinger_o=NOSE.gopen(NOSE.gfinger(), P.PHI_G), brick_n=tool6.brick(),
             t_grip=P.t_grip(), pads=rsh.pads(), g_servo=P.g_servo(), ear_scr=P.ear_screws(), g_lead=P.g_lead(), g_palm=P.g_palm(),
             g_finger=fing(STOW), g_fpad=P.fpad(STOW), f_hold=fing(hold), p_hold=P.fpad(hold), f_open=fing(hold + OPENF), p_open=P.fpad(hold + OPENF),
             brick_held=held, tub=P.tub(), rail_nose=P.rail_nose(), deck=P.deck(), board=sk.board(BZ), board2=sk.board(B2Z), pillars=sk.pillars(), basket=basket(),
             holster=hol, holster_R=hol.mirror("XZ"), brick_r=r4.brick(), brick_y=r4.brick(), brick_b=r4.brick(),
             finger=P.finger(), clip=P.clip(), holster_bump=P.holster(True))
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        rsh.mesh(n, sol, files, info, pts)
    return s, files, info, pts, hold

def leg_parts(pose, tool, extra=()):
    m = sk.leg_mats(*pose)
    return [(n, m[g]) for g in ("fixed", "coxa", "thigh") for n in GROUP[g]] + [(n, m["shin"]) for n in SHINP + TOOLSET[tool] + tuple(extra)]

def seat_M(k):                        # a tool parked in loop k of the left holster: shin frame -> chassis
    return sk.leg_mats(TH_D, LOOPS[k], 90.0)["shin"]

def scene(poses, tools, park=PARK, body=CHASSIS, extra=(), rock=("rocker",)):
    it = [(n, np.eye(4)) for n in body]
    for n in SGN:
        it += [(p, SGN[n] @ M) for p, M in leg_parts(poses[n], tools[n], rock + (tuple(extra) if n == "front left" else ()))]
    for (leg, k), t in park.items():
        it += [(p, SGN[leg] @ seat_M(k)) for p in TOOLSET[t]]
    return it

solids = rsh.solids

def grams(n, info):
    n = n.split("#")[0]
    if n in ("hip", "knee", "foot"):
        return r4.SERVO_G
    if n in ("g_servo", "gmicro"):
        return r4.MICRO_G
    if n in SOFT:
        return info[n][0] / 1000 * 0.3                                     # ASSUMED: microfibre pad or cloth
    if n in ("board", "board2"):
        return r4.BOARDS_G / 2
    if n.startswith("brick"):
        return r4.MASS["brick"]
    if n.startswith("horn"):
        return 0.0                                                         # the discs are part of the servo's 53 g
    d = 7.85 if n in STEEL else 1.15 if n in RUBBER else 1.5 if n in ("pads", "pogo", "g_lead", "glead") else NYLON
    return info[n][0] / 1000 * d

NYLON = sk.NYLON

def mass_com(items, info):
    return r4.com([(grams(n, info), (M @ info[n][3])[:3]) for n, M in items])

def moving_hits(s, pose, tool, others, extra=(), only=None):
    """Front left leg in `pose` with `tool`: its groups against each other, against `others`."""
    it = leg_parts(pose, tool, extra)
    g = {k: solids([x for x in it if x[0] in v], s) for k, v in GROUP.items()}
    g["shin"] = solids([x for x in it if x[0] not in ALLG], s)
    out = []
    for a, b in only or (("fixed", "coxa"), ("fixed", "thigh"), ("fixed", "shin"), ("coxa", "thigh"), ("coxa", "shin"), ("thigh", "shin")):
        out += hits(g[a], g[b])
    if only is None and others is not None:
        for k in ("coxa", "thigh", "shin"):
            out += hits(g[k], others)
    return out

def others_for(poses, park, s, body=CHASSIS):
    it = [(n, np.eye(4)) for n in body]
    for n in SGN:
        if n != "front left":
            it += [(p, SGN[n] @ M) for p, M in leg_parts(poses[n], "walk", ("rocker",))]
    for (leg, k), t in park.items():
        it += [(p, SGN[leg] @ seat_M(k)) for p in TOOLSET[t]]
    return solids(it, s)

# ---------------------------------------------------------------- the latch: its moving part, resolved against solids
ANG = [float(a) for a in np.arange(0.0, TH_MAX + 0.01, 1.0)]
_ROCK = {}
def rock(a):
    if a not in _ROCK:
        _ROCK[a] = P.rocker(a)
    return _ROCK[a]

def latch_angle(M, obst, dx=0.0):
    """Smallest opening (deg) at which the rocker, carried by a shin at M (shin frame -> chassis), touches none of the
    obstacles (chassis-frame solids): where the band leaves it. None = no clear angle up to TH_MAX = jammed."""
    for a in ANG:
        r = tf(rock(a), M @ Tr(dx, 0, 0))
        b = r.val().BoundingBox()
        lo, hi = np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])
        if sum(vol(r, o) for o, olo, ohi in obst if np.all(lo < ohi) and np.all(olo < hi)) < 0.02:
            return a
    return None

def held(s, tool, a):                 # does the hook hold the tool? pull it 1 mm out of the socket and see if it meets the hook
    return vol(rock(a), s[tool].translate((0, 0, -1.0))) > 0.05

def latch_tables(s):
    """Docking, every loop and both swap directions: slide in with a tool (it must unlock), lift off (the tool stays),
    push on (bare socket onto a parked tool), slide out (it must lock before the neck leaves the rails)."""
    hol = boxed(dict(h=s["holster"]))["h"]
    out = {}
    slide = [float(v) for v in np.arange(-14.0, 0.01, 0.5)]
    for k, tool in (("B", "t_grip"), ("A", "t_mop"), ("A", "t_walk"), ("B", "t_duster")):
        al = LOOPS[k]
        Mp = seat_M(k)
        parked = boxed(dict(t=tf(s[tool], Mp)))["t"]
        r0 = (seat(al) @ np.array([0, 0, G0, 1.0]))[0]
        rows = []
        for dth in slide:                                                  # tool on the shin: only the holster can move the hook
            M = sk.leg_mats(TH_D + dth, al, 90.0)["shin"]
            a = latch_angle(M, [hol])
            car = tf(s[tool], M)
            rows.append(dict(ph="slide", y=float(math.radians(dth) * r0), a=a, held=bool(a is not None and held(s, tool, a)),
                             rub=float(vol(car, s["holster"]) + vol(tf(s["shin"], M), s["holster"])),
                             own=float(vol(rock(a), s[tool]) if a is not None else -1)))
        for d in range(0, 16):                                             # tool parked: holster, the parked plug and the hook
            M = sk.leg_mats(TH_D, *dock_pose(al, d))["shin"]
            a = latch_angle(M, [hol, parked])
            rows.append(dict(ph="lift", y=float(d), a=a, held=False, rub=float(vol(tf(s["shin"], M), parked[0]) + vol(tf(s["shin"], M), s["holster"])), own=0.0))
        off = {}                                                           # socket 0.4 mm further from the cam than drawn (leg error): still unlocked?
        for dx in (-0.15, 0.0, 0.4, 0.8, 1.0):
            a = latch_angle(seat_M(k), [hol], dx=dx)
            off[str(dx)] = [a, float(P.tip_clear(a)) if a is not None else None]
        out[f"{k} {tool}"] = dict(rows=rows, off=off)
    return out

# ---------------------------------------------------------------- driver paths and assembly moves
def cyl(p, d, M=None, r=1.5, ln=50.0):
    c_ = cq.Workplane(obj=cq.Solid.makeCylinder(r, ln, cq.Vector(*map(float, p)), cq.Vector(*map(float, d))))
    return c_ if M is None else tf(c_, M)

def blocked(tools, obst):
    bad = set()
    for t in tools:
        b = boxed(dict(t=t))
        bad |= {h.split("/")[1].split("#")[0] for h in hits(b, obst)}
    return sorted(bad)

def driver_checks(s):
    """A 4 mm driver, 50 mm long, on every screw's axis, against what is in place when that screw goes in."""
    st = scene(STAND, FIT, rock=("rocker",))
    ST = solids(st, s)
    nob = {k: v for k, v in ST.items() if k.split("#")[0] != "basket"}
    pose = (90.0, A0, PSI0)
    m = sk.leg_mats(*pose)
    own = solids(leg_parts(pose, "grip", ("rocker",)), s)
    ch = solids([(n, np.eye(4)) for n in CHASSIS], s)
    legch = dict(own, **{"c:" + k: v for k, v in ch.items()})
    sub = lambda d, names: {k: v for k, v in d.items() if k.split("#")[0].replace("c:", "") in names}
    R = {}
    R["lid: 4 x M3 from above (basket lifted off)"] = blocked([cyl((x, y, DZ1 + 0.6), (0, 0, 1), r=2.0) for x, y in TOPSCREWS], nob)
    R["holsters: 4 x M3 from above (basket lifted off)"] = blocked([cyl((x, sy * (YW + 3.5), HC + 3.6), (0, 0, 1), r=2.0) for x in WSCREW for sy in (1, -1)], nob)
    R["hip servo case, end walls: 8 x M2 from front and back"] = blocked([cyl((sx * (XE + 2.2), sy * (YIN + 12.0), z), (sx, 0, 0)) for sx in (1, -1) for sy in (1, -1) for z in P.CASE_HIP_WALL], ST)
    R["hip servo case, pocket floors: 8 x M2 from below"] = blocked([cyl((sx * XH, sy * y, -3.0 - 2.2), (0, 0, -1)) for sx in (1, -1) for sy in (1, -1) for y in P.CASE_HIP_FLOOR], ST)
    R["main board: 4 x M3 from below"] = blocked([cyl((x, y, ZF0 - 0.6), (0, 0, -1)) for x, y in POSTS], ST)
    R["second board: 4 x M3 from above (before the lid)"] = blocked([cyl((x, y, B2Z + 1.6 + 2.2), (0, 0, 1)) for x, y in POSTS], sub(ch, ("tub", "board", "board2")))
    R["hip bracket on the hip servo's top disc: 4 x M2 from above (before the knee servo)"] = blocked(
        [cyl((x, y, ZT1 + 0.6), (0, 0, 1), m["coxa"]) for x, y in P.disc_xy()], sub(legch, ("coxa", "hip", "horn_hip", "tub", "deck")))
    R["hip bracket on the lower disc: 4 x M2 from below"] = blocked([cyl((x, y, ZB0 - 2.2), (0, 0, -1), m["coxa"]) for x, y in P.disc_xy()], legch)
    R["knee servo case in the cradle: 4 x M2 from the sides (leg straight out, basket lifted off)"] = blocked([cyl((x, sy * (PW + 2.2), KZ), (0, sy, 0), m["coxa"]) for x in P.CASE_KNEE for sy in (1, -1)], {k: v for k, v in legch.items() if k != "c:basket"})
    R["thigh on the knee servo's discs and the foot servo's case: 12 x M2 from the sides"] = blocked(
        [cyl((x, sy * (PY1 + 2.2), z), (0, sy, 0), m["thigh"]) for sy in (1, -1) for x, z in P.disc_xy() + [(u, 0.0) for u in P.CASE_FOOT]], legch)
    R["shin on the foot servo's discs: 8 x M2 from the sides"] = blocked([cyl((x, sy * (PY1 + 2.2), z), (0, sy, 0), m["shin"]) for sy in (1, -1) for x, z in P.disc_xy()], legch)
    R["latch pivot: M2 x 12 from one side, nut from the other"] = blocked([cyl((PX, sy * (SQ + 0.6), PZ), (0, sy, 0), m["shin"]) for sy in (1, -1)], legch)
    grip0 = solids([(n, np.eye(4)) for n in ("t_grip", "g_servo", "shin", "rail_shin")], s)
    zm = GZ - lg.mOFF + lg.mL / 2
    R["gripper servo ears: 2 x M2 (before the finger goes on)"] = blocked([cyl((GX, lg.mH / 2 - lg.mED + 2.2, zh), (0, 1, 0)) for zh in (zm - 14.0, zm + 14.0)], grip0)
    for tool, names in NOSE_SETS:
        R[f"nose rail lock of the {tool}: 1 x M3 from the front"] = blocked([cyl((NOSE.XB + 2.2, 0, NOSE.ZLOCK), (1, 0, 0), r=2.0)], solids([(n, np.eye(4)) for n in names if n != "nlock"], s))
    ym = (NOSE.yc0 + NOSE.yc1) / 2
    R["gripper_chassis servo ears: 2 x M2 from above"] = blocked([cyl((NOSE.xp, y, NOSE.PT + 2.2), (0, 0, 1)) for y in (ym - 14.0, ym + 14.0)], solids([(n, np.eye(4)) for n in ("grip", "gmicro")], s))
    R["finger on the servo: the horn's own screw through the finger"] = blocked([cyl((GX, FING_Y[1] + 0.6, GZ), (0, 1, 0), r=1.5)], solids([(n, np.eye(4)) for n in ("t_grip", "g_servo", "shin", "finger", "clip")], s))
    return R

def assembly_checks(s):
    """Each part moved along the way it goes on, against what is already there. Volumes in mm3; all must be 0."""
    A = {}
    H = Tr(XH, YH, 0) @ Rz(90.0)
    V = lambda a, b: round(vol(a, b), 3)
    A["hip servo down into its pocket (0, 8, 16, 24, 33 mm up): against the tub"] = [V(tf(s["hip"], H @ Tr(0, 0, d)), s["tub"]) for d in (0, 8, 16, 24, 33)]
    fixed = [tf(s[n], H) for n in ("hip", "horn_hip")] + [s["tub"], s["deck"]]
    A["hip bracket slid onto the two discs from outside (0..30 mm out): against servo, discs, tub, lid"] = [
        round(sum(vol(tf(s["coxa"], H @ Tr(d, 0, 0)), o) for o in fixed), 3) for d in (0, 5, 10, 15, 20, 30)]
    A["knee servo laid into the cradle from above (0..30 mm up): against the bracket"] = [V(s["knee"].union(s["horn_knee"]).translate((0, 0, d)), s["coxa"]) for d in (0, 5, 10, 20, 30)]
    kn = [s["knee"], s["horn_knee"], s["coxa"], s["scr_coxa"]]
    A["thigh pushed onto the knee discs along its own length (0..25 mm out): against knee servo, discs, bracket"] = [
        round(sum(vol(tf(s["link"], M_thigh(0.0) @ Tr(d, 0, 0)), o) for o in kn), 3) for d in (0, 5, 10, 15, 25)]
    A["foot servo lowered between the thigh's pads (0..30 mm up): against the thigh"] = [V(s["foot"].union(s["horn_foot"]).translate((0, 0, d)), s["link"]) for d in (0, 5, 10, 20, 30)]
    ft = [tf(s[n], M_thigh(0.0)) for n in ("foot", "horn_foot", "link", "scr_link")]
    A["shin pushed onto the foot servo's discs, straight in line with the thigh (0..25 mm out): against foot servo, discs, thigh"] = [
        round(sum(vol(tf(s["shin"], M_shin(0.0, 0.0) @ Tr(0, 0, -d)), o) for o in ft), 3) for d in (0, 5, 10, 15, 25)]
    A["latch hook into its window from the hip side (0..8 mm out), then the pivot screw from the side (0..12 mm): against the shin"] = (
        [V(s["rocker"].translate((-d, 0, 0)), s["shin"]) for d in (0, 1, 2, 4, 8)] + [V(yc(PX, PZ, 1.0, -5.6, 6.4).union(yc(PX, PZ, P.M2_HEAD_R, -5.6 - P.M2_HEAD_H, -5.6)).translate((0, -d, 0)), s["shin"].union(s["rocker"])) for d in (0, 4, 8, 12)])
    A["micro servo into the gripper from the shaft side (0..12 mm): against the gripper body"] = [V(s["g_servo"].translate((0, d, 0)), s["t_grip"]) for d in (0, 3, 6, 12)]
    A["finger with clamp plate and horn pushed onto the shaft (0..6 mm): against servo and body"] = [
        round(vol(fing(STOW).translate((0, d, 0)), s["g_servo"]) + vol(fing(STOW).translate((0, d, 0)), s["t_grip"]), 3) for d in (0, 2, 4, 6)]
    cb = [s["tub"], s["deck"], s["basket"]]
    A["holster hooked in: 4 mm out and 2 up, 2 up, 1 up, home: against tub, lid, basket"] = [
        round(sum(vol(s["holster_bump"].translate((0, dy, dz)), o) for o in cb), 3) for dy, dz in ((4, 2), (0, 2), (0, 1), (0, 0))]
    A["basket lowered into the lid window (0..20 mm up): against lid, tub, holsters"] = [
        round(sum(vol(s["basket"].translate((0, 0, d)), o) for o in (s["deck"], s["tub"], s["holster"], s["holster_R"])), 3) for d in (0, 5, 20)]
    for tool, names in NOSE_SETS:
        A[f"{tool} slid down over the nose rail (0..30 mm up): against tub, rail, lid"] = [
            round(sum(vol(s[n].translate((0, 0, d)), o) for n in names for o in (s["tub"], s["rail_nose"], s["deck"])), 3) for d in (0, 2, 5, 10, 20, 30)]
    A["gripper_chassis: micro servo up into the ear plate from below (0..35 mm down): against the body"] = [V(s["gmicro"].translate((0, 0, -d)), s["grip"]) for d in (0, 2, 5, 10, 20, 35)]
    A["gripper_chassis: finger with the horn up onto the shaft (0..9 mm down): against body and servo"] = [
        round(vol(s["gfinger"].translate((0, 0, -d)), s["grip"]) + vol(s["gfinger"].translate((0, 0, -d)), s["gmicro"]), 3) for d in (0, 2, 5, 9)]
    A["tool plug straight into the socket (0..15 mm out), hook held open: against the shin"] = [V(s["t_walk"].translate((0, 0, -d)), s["shin"]) for d in (0, 2, 5, 10, 15)]
    return A

# ---------------------------------------------------------------- the slow analysis, cached per section
def cached(name, fn, key):
    path = os.path.join(TMP, f"{PRE}_{name}.json")
    if os.path.exists(path):
        R = json.load(open(path))
        if R.get("key") == key:
            return R["v"]
    t = time.time()
    v = fn()
    json.dump(dict(key=key, v=v), open(path, "w"), default=float)
    print(f"  [{name}: {time.time() - t:.0f} s]", file=sys.stderr)
    return v

def static_check(s):
    """Whole robot as drawn (gripper on, mop_leg and duster parked), and in the other state: every solid against every other."""
    out = {}
    for label, sc in (("stance, gripper_leg on the front left leg, mop_leg in the left low loop, duster in the right high loop", scene(STAND, FIT)),
                      ("front left leg standing on the mop_leg, gripper_leg in the left high loop; front right leg dusting, its walking tip in the right low loop",
                       scene(dict(STAND, **{"front right": DUST(SPLAY)}), dict(dict.fromkeys(SGN, "walk"), **{"front left": "mop", "front right": "duster"}),
                             park={("front left", "B"): "grip", ("front right", "A"): "walk"}))):
        S = solids(sc, s)
        S = {k: (tf(s["holster_bump"], np.eye(4)), ) + v[1:] if k == "holster" else v for k, v in S.items()}     # the real holster, with its detent bumps
        skip = ({"shin", "rail_shin"}, {"tub", "rail_nose"}, {"ear_scr", "g_servo"}, {"t_mop", "mpad"}, {"t_duster", "cloth"})
        names = list(S)
        bad = []
        for i, a in enumerate(names):
            sa, alo, ahi = S[a]
            for b in names[i + 1:]:
                sb, blo, bhi = S[b]
                if {a.split("#")[0], b.split("#")[0]} in skip or not (np.all(alo < bhi) and np.all(blo < ahi)):
                    continue
                v = vol(sa, sb)
                if v > 0.2:
                    bad.append(f"{a}/{b} {v:.1f}")
        out[label] = [len(names), bad]
    return out

def ranges(s):
    empty = solids([(k, np.eye(4)) for k in CHASSIS], s)
    full = solids([(k, np.eye(4)) for k in CHASSIS] + [(p, seat_M(k)) for k, t in (("A", "mop"), ("B", "grip")) for p in TOOLSET[t]], s)
    g0 = solids(leg_parts((SPLAY, A0, PSI0), "walk", ("rocker",)), s)
    ot = boxed(dict({f"front right {n}": v[0].mirror("XZ") for n, v in g0.items()}, **{f"rear left {n}": v[0].mirror("YZ") for n, v in g0.items()}))
    R = {}
    R["hip"] = sk.sweep(lambda t: moving_hits(s, (t, A0, PSI0), "walk", dict(full, **ot), ("rocker",)), SPLAY)
    R["knee"] = sk.sweep(lambda x: moving_hits(s, (SPLAY, x, 90.0), "walk", empty, ("rocker",)), A0)
    R["ankle"] = sk.sweep(lambda x: moving_hits(s, (SPLAY, 20.0, x), "walk", None, ("rocker",), only=(("thigh", "shin"),)), PSI0, span=235)
    R["ankle_grip"] = sk.sweep(lambda x: moving_hits(s, (SPLAY, 20.0, x), "grip", None, ("rocker",), only=(("thigh", "shin"),)), PSI0, span=235)
    return R

def paths(s, info):
    """The concept's two moves with this set's solids: pick to basket and the tool swap (hang the gripper in the high loop,
    fetch the mop_leg from the low loop), then the other front leg's swap (walking tip into the low loop, duster out of the high
    loop; run on the LEFT side, the chassis and holsters being mirror images). Free moves carry the shut hook; docked steps are covered by latch_tables."""
    sh = rsh.shifted(*rsh.SHIFT)
    feet = [rsh.FEET[n][:2] - np.array(rsh.SHIFT) for n in SGN if n != "front left"]
    def margin(pose, tool, park, extra=()):
        t = dict.fromkeys(SGN, "walk"); t["front left"] = tool
        return r4.balance_margin(mass_com(scene(dict(sh, **{"front left": pose}), t, park, extra=extra), info)[1], feet)
    R = {}
    bad = []
    for n in ("front right", "rear left", "rear right"):
        me = solids([(p, SGN[n] @ M) for p, M in leg_parts(sh[n], "walk", ("rocker",)) if p not in ("hip", "horn_hip")], s)
        rest = [(k, np.eye(4)) for k in CHASSIS] + [(p, SGN["front right"] @ seat_M("B")) for p in TOOLSET["duster"]]
        rest += [(p, seat_M(k)) for k, t in (("A", "mop"), ("B", "grip")) for p in TOOLSET[t]]
        bad += hits(me, solids(rest, s))
    R["shift_bad"] = bad
    O = others_for(sh, PARK, s)
    R["pick"] = []
    for lab, p in rsh.pick_path()[1]:
        R["pick"].append([lab, list(map(float, p)), moving_hits(s, p, "grip_hold", O, ("brick_held", "rocker")), float(margin(p, "grip_hold", PARK, ("brick_held",)))])
    R["open_bad"] = moving_hits(s, rsh.DROP, "grip_open", O, ("rocker",))
    Md = sk.leg_mats(*rsh.DROP)["shin"]
    ins = slab(WALL, 0, 1).val()
    cs = mv(Md, np.array([(x, y, z) for x in (10.2, 26.0) for y in (-15.9, 15.9) for z in (-TIB, -TIB + 11.4)]))
    R["over"] = [bool(all(ins.isInside(cq.Vector(float(a), float(b), 0.5), 0.01) for a, b, _ in cs)), float(cs[:, 2].min() - BZR)]
    R["swap"], last = [], None
    for lab, p, t, pk in rsh.swap_path():
        if pk is not last:
            O, last = others_for(sh, pk, s), pk
        docked = lab in ("slide in", "lift off", "push on", "slide out")
        R["swap"].append([lab, [float(v) for v in p], t, moving_hits(s, p, t, O, () if docked else ("rocker",)), float(margin(p, t, pk))])
    R["swap2"], last = [], None
    for lab, p, t, pk in swap_path2():
        if pk is not last:
            O, last = others_for(sh, pk, s), pk
        docked = lab in ("slide in", "lift off", "push on", "slide out")
        R["swap2"].append([lab, [float(v) for v in p], t, moving_hits(s, p, t, O, () if docked else ("rocker",)), float(margin(p, t, pk))])
    R["work"] = {}
    O = others_for(STAND, {("front left", "B"): "grip", ("front right", "B"): "duster"}, s)
    R["work"]["mop_leg"] = [f"{h} at hip {th:.0f}" for th in (25.0, 35.0, 45.0, 55.0, 65.0) for h in moving_hits(s, (th, A0, PSI0), "mop", O, ("rocker",))]
    O = others_for(STAND, {("front left", "A"): "walk", ("front right", "B"): "duster"}, s)
    R["work"]["duster"] = [f"{h} at hip {th:.0f}" for th in (25.0, 35.0, 45.0, 55.0, 65.0) for h in moving_hits(s, DUST(th), "duster", O, ("rocker",))]
    R["loops"] = {}
    base = solids([(k, np.eye(4)) for k in CHASSIS] + [(p, SGN["rear left"] @ M_) for p, M_ in leg_parts(STAND["rear left"], "walk", ("rocker",))], s)
    base["holster"] = (s["holster_bump"],) + base["holster"][1:]
    for k in "AB":
        for t in LOOP_OK[k]:                                               # the low loop is for short tools only, as in the concept
            T = solids([(p, seat_M(k)) for p in TOOLSET[t]], s)
            R["loops"][k + " " + t] = [hits(T, base), float(min(v[1][2] for v in T.values()) - FLOOR)]
    return R

def swap_path2():
    """The RIGHT front leg's swap, written for the left side: walking tip into the low loop A, lift off, cross over, onto the duster in the high loop B."""
    aA, aB = LOOPS["A"], LOOPS["B"]
    P0 = {("front left", "B"): "duster"}
    P1 = dict(P0); P1[("front left", "A")] = "walk"
    P2 = {("front left", "A"): "walk"}
    st = rsh.shifted(*rsh.SHIFT)["front left"]
    out = TH_D - 14.0
    w = [("lift the foot", (st[0], 30.0, 90.0), "walk", P0)]
    w += [("swing back", p, "walk", P0) for p in rsh.between((st[0], 30.0, 90.0), (out, aA, 90.0), 3)]
    w += [("slide in", (t, aA, 90.0), "walk", P0) for t in np.arange(out, TH_D + 0.1, 2.0)]
    w += [("lift off", (TH_D,) + dock_pose(aA, d), "bare", P1) for d in range(0, 16)]
    w += [("cross over", p, "bare", P1) for p in ((TH_D,) + dock_pose(aA, 22), (TH_D, 54.0, 118.0), (TH_D, 66.0, 118.0))]
    w += [("push on", (TH_D,) + dock_pose(aB, d), "bare", P1) for d in (24, 20) + tuple(range(15, -1, -1))]
    w += [("slide out", (t, aB, 90.0), "duster", P2) for t in np.arange(TH_D, out - 0.1, -2.0)]
    w += [("swing forward", p, "duster", P2) for p in rsh.between((out, aB, 90.0), (st[0], 25.0, 90.0), 3)] + [("ready", (st[0], 25.0, 90.0), "duster", P2)]
    return w

def nose_checks(s):
    """Each nose tool fitted: against the chassis and both kinds of front leg in the drawn stance; how far forward the front hip stays free; the gripper on a brick."""
    ch = solids([(n, np.eye(4)) for n in CHASSIS], s)
    R = {}
    for tool, names in NOSE_SETS:
        T = solids([(n, np.eye(4)) for n in names], s)
        skip = ({"grip", "glead"}, {"mopc", "mpadc"})
        bad = [f"{a}/{b}" for i, a in enumerate(T) for b in list(T)[i + 1:] if {a, b} not in skip and vol(T[a][0], T[b][0]) > 0.2] + hits(T, ch)
        fwd = {}
        for lt in ("grip", "walk"):
            bad += [f"{h} ({lt} leg)" for h in moving_hits(s, (SPLAY, A0, PSI0), lt, T, ("rocker",))]
            f = SPLAY
            while f > -6.0 and not moving_hits(s, (f - 3.0, A0, PSI0), lt, T, ("rocker",)):
                f -= 3.0
            fwd[lt] = f
        lo_ = np.min([v[1] for v in T.values()], 0)
        hi_ = np.max([v[2] for v in T.values()], 0)
        R[tool] = dict(bad=bad, fwd=fwd, ahead=float(hi_[0] - NX), wide=float(hi_[1] - lo_[1]), low=float(lo_[2] - FLOOR), g=float(sum(grams(n, info_) for n in names)))
    G = solids([(n, np.eye(4)) for n in ("grip", "gmicro", "glead")], s)
    B = boxed(dict(brick=NOSE.brick_at()))
    R["brick"] = hits(B, G) + hits(B, boxed(dict(gfinger=s["gfinger"])))
    fo = boxed(dict(gfinger=s["gfinger_o"]))
    R["open"] = hits(fo, G) + [f"{h} (grip leg)" for h in moving_hits(s, (SPLAY, A0, PSI0), "grip", fo, ("rocker",))]
    return R

def fit(s):
    sock = s["shin"].intersect(box(-20, 20, -20, 20, MZ - 1, MZ + 30))
    return rsh.fit_table(dict(shin_rigid=sock, t_walk=s["t_walk"]))

# ---------------------------------------------------------------- export
EXPORT = [  # file, solid(s), quantity, material, what, print orientation
    ("tub", ("tub", "rail_nose"), 1, "PA12 or PETG", "chassis lower half: four hip pockets, bay for both boards, nose with tool rail, bosses and nuts for lid and holsters", "as fitted, bay opening up"),
    ("deck", ("deck",), 1, "PA12 or PETG", "lid: clamps the hip servos, window for the basket, two lead slots", "flat, countersinks up"),
    ("basket", ("basket",), 1, "PA12 or PETG", "slatted basket, drops into the lid window, lifts out to empty", "floor down"),
    ("holster_L", ("holster_bump",), 1, "PA12 (rails are springs)", "left tool belt: two loops with rails, latch cams, detent bumps; hook and flange to the tub", "back plate of the loops on the bed (MJF: any)"),
    ("holster_R", ("holster_bump_R",), 1, "PA12 (rails are springs)", "right tool belt, mirror image", "as the left one"),
    ("hip_bracket", ("coxa",), 4, "PA12 or PETG", "on the hip servo's two discs, cradle for the knee servo, lead slot", "on its side (a cradle wall down)"),
    ("thigh", ("link",), 4, "PA12 or PETG", "on the knee servo's two discs, clamps the foot servo's case, lead saddle", "upside down, cross bar on the bed"),
    ("shin", ("shin", "rail_shin"), 4, "PA12 (PETG for a fit check)", "fork on the foot servo's discs, tool socket with latch window, pogo pocket, lead groove, tool rail", "socket mouth on the bed, fork up"),
    ("latch_hook", ("rocker",), 4, "PA12", "the latch's moving part: pivoted hook with tooth, release pad, stop ears, band boss", "flat on its side"),
    ("tool_walk", ("t_walk",), 4, "PA12 or PETG", "plain walking foot: plug, head, peg for the rubber tip (3 in use, 1 spare for the left front leg)", "plug up"),
    ("tpu_boot", ("boot",), 4, "TPU 95A", "push-on rubber tip for the walking foot", "bore up"),
    ("gripper_leg_body", ("t_grip",), 1, "PA12 or PETG", "TOOL gripper_leg (left front leg): plug with lead channel, arm, micro servo bracket with nut pockets, lead hook", "plug up, supports under the arm"),
    ("gripper_leg_finger", ("finger",), 1, "PA12 or PETG", "TOOL gripper_leg: finger, plate with the horn pocket and two nut pockets, blade", "outer face of the plate down, blade standing"),
    ("gripper_leg_clip", ("clip",), 1, "PA12 or PETG", "TOOL gripper_leg: clamp plate behind the horn arm", "flat"),
    ("tpu_palm", ("g_palm",), 1, "TPU 95A", "TOOL gripper_leg: rubber tip with a flat palm face", "bore up"),
    ("mop_leg", ("t_mop",), 1, "PA12 or PETG", "TOOL mop_leg: plug, head, peg, pad plate for a hook-and-loop microfibre pad", "plug up"),
    ("duster", ("t_duster",), 1, "PA12 or PETG", "TOOL duster: plug, head, slotted paddle for a strip of microfibre cloth", "plug up"),
    ("gripper_chassis_body", ("grip",), 1, "PA12 or PETG", "TOOL gripper_chassis: rail block, neck, ear plate for the micro servo, fixed jaw, lead clip", "front face of the block down"),
    ("gripper_chassis_finger", ("gfinger",), 1, "PA12 or PETG", "TOOL gripper_chassis: moving jaw on the micro servo's horn", "flat, horn recess up"),
    ("scoop", ("scoop",), 1, "PA12 or PETG", "TOOL scoop: rail block, neck, dustpan with a blunt lip", "floor plate on the bed"),
    ("mop_chassis", ("mopc",), 1, "PA12 or PETG", "TOOL mop_chassis: rail block, neck, two ribs, pad plate", "pad plate on the bed"),
]

def export(s):
    os.makedirs(OUT, exist_ok=True)
    s = dict(s, holster_bump_R=s["holster_bump"].mirror("XZ"))
    rows, ok = [], True
    for f in os.listdir(OUT):
        if f.endswith(".step"):
            os.remove(os.path.join(OUT, f))
    for name, parts_, qty, mat, what, orient in EXPORT:
        sol = s[parts_[0]]
        for p in parts_[1:]:
            sol = sol.union(s[p])
        path = os.path.join(OUT, f"side_holsters_lx16a_{name}.step")
        cq.exporters.export(sol, path)
        back = cq.importers.importStep(path).val()
        ns, v0, v1 = len(back.Solids()), sol.val().Volume(), back.Volume()
        good = bool(back.isValid() and ns == 1 and v1 > 0 and abs(v1 - v0) < 1e-3 * v0)
        ok &= good
        b = back.BoundingBox()
        rows.append(dict(file=os.path.basename(path), qty=qty, mat=mat, what=what, orient=orient, valid=good, solids=ns, cm3=v1 / 1000,
                         g=v1 / 1000 * (1.15 if name.startswith("tpu") else NYLON), size=(b.xlen, b.ylen, b.zlen)))
    return rows, ok

def symmetry(s):                      # parts used on both hands unchanged: volume that differs from the mirror image
    out = {}
    for n in ("coxa", "link", "shin", "rail_shin", "rocker", "t_walk", "t_mop", "t_duster", "tub", "deck", "basket", "boot", "g_palm"):
        out[n] = round(s[n].cut(s[n].mirror("XZ")).val().Volume() if s[n].cut(s[n].mirror("XZ")).val().Solids() else 0.0, 3)
    k = s["clip"]
    out["clip (about its own centre line)"] = round(vol(k, k) - vol(k, k.mirror("YZ", (GX, 0, 0))), 3)
    return out

# ---------------------------------------------------------------- main
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    t00 = time.time()
    s, files, info, PTS, HOLD = build()
    info_ = info
    src = open(os.path.join(HERE, "parts.py")).read() + open(os.path.abspath(__file__)).read().split("# ---------------------------------------------------------------- export")[0]
    key = hashlib.md5(src.encode()).hexdigest()
    L = []                                                                 # the report: printed, and written into PARTS.md
    def say(t=""):
        print(t)
        L.append(t)
    U = Tr(0, 0, -FLOOR)
    stand = scene(STAND, dict.fromkeys(SGN, "walk"), park={})
    lo, hi = rsh.extent(PTS, [(n, U @ M) for n, M in stand])
    full_scene = scene(STAND, FIT)
    nose_g = {tool: sum(grams(n, info) for n in names) + (2.0 if tool == "gripper_chassis" else 0.0) for tool, names in NOSE_SETS}
    heavy = max(nose_g, key=nose_g.get)
    m_empty, m_full = mass_com(stand, info)[0] + EXTRA_G, mass_com(full_scene, info)[0] + EXTRA_G + nose_g[heavy]
    lo, hi = rsh.extent(PTS, [(n, U @ M) for n, M in scene(STAND, FIT, body=CHASSIS + dict(NOSE_SETS)["gripper_chassis"])])
    bk = r4.basket_numbers(0, 0, 0, basket_ml())
    bi = slab(WALL, 0, 1).val().BoundingBox()
    a45 = math.radians(SPLAY)
    fx, fy = XH + (XK + FEM) * math.cos(a45), YH + (XK + FEM) * math.sin(a45)
    say(f"standing size: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm (gripper_leg, gripper_chassis, parked tools, holsters and basket on); feet {2*fx:.0f} x {2*fy:.0f} apart; belly {ZF0-FLOOR:.0f} mm; lid {DZ1-FLOOR:.0f}; basket rim {BZR-FLOOR:.0f}")
    say(f"mass: {m_empty:.0f} g bare on four walking feet; {m_full:.0f} g with the HEAVIEST tool load: gripper_leg on the front left leg, mop_leg and duster in the holsters, {heavy} on the nose. In it: 12 servos {12*r4.SERVO_G:.0f}, "
        f"boards {r4.BOARDS_G:.0f} (ASSUMED), screws, nuts and leads {EXTRA_G:.0f} (ESTIMATE), microfibre at 0.3 g/cm3 (ASSUMED). No battery")
    say("tools ready to fit: " + ", ".join(f"{k} {v:.0f} g" for k, v in nose_g.items()) + f"; gripper_leg {sum(grams(n, info) for n in TOOLSET['grip']):.0f} g, mop_leg {sum(grams(n, info) for n in TOOLSET['mop']):.0f} g, duster {sum(grams(n, info) for n in TOOLSET['duster']):.0f} g")
    say(f"basket: inside {bi.xlen:.0f} x {bi.ylen:.0f} x {BZR-BZ0-1.6:.0f} mm at its widest, {bk['ml']} ml, {bk['bricks']} LEGO 2x4 loose (volume x 0.45 / 5.73 ml); lifts out by hand (unchanged from the concept)")
    kt = m_full / 1000 / 2 * FEM / 10
    over = nose_g[heavy] / 1000 * (NOSE.xp + 15.0) / (2 * fx) / 2          # extra load on one front foot from the nose tool's overhang, kg
    ktf = kt + over * FEM / 10
    lean = 20.0
    at_ = m_full / 1000 / 2 * TIB * math.sin(math.radians(lean)) / 10
    say(f"knee torque: {kt:.1f} kg.cm standing in a trot (two feet carry {m_full:.0f} g, foot {FEM:.0f} mm out from the knee axis) = {100*kt/STALL:.0f} % of the {STALL:.0f} kg.cm stall (limit 50 %); a FRONT knee with the {heavy}'s overhang counted: {ktf:.1f} kg.cm = {100*ktf/STALL:.0f} %")
    say(f"ankle torque: 0.0 kg.cm in the drawn stance (shin plumb, foot under the ankle); {at_:.1f} kg.cm with the shin leaning {lean:.0f} deg = {100*at_/STALL:.0f} % of stall")
    # ---- latch
    say()
    say("LATCH (the moving part, as solids)")
    say(f"  hook against its own shin, opened 0..{TH_MAX:.0f} deg in 1 deg steps: overlap {max(vol(rock(a), s['shin']) for a in ANG):.3f} mm3 at worst; against pivot screw {vol(s['rocker'], s['pin']):.3f}, band {vol(s['rocker'], s['band']):.3f}")
    for t in ("t_walk", "t_grip", "t_mop", "t_duster"):
        say(f"  {t} seated, hook shut: overlap {vol(rock(0.0), s[t]):.3f} mm3, shin/tool {vol(s['shin'], s[t]):.3f}; pulled 0.3 mm: {vol(rock(0.0), s[t].translate((0, 0, -0.3))):.2f}, 1 mm: {vol(rock(0.0), s[t].translate((0, 0, -1.0))):.2f} mm3 (> 0 = the hook holds it)")
    neutral = math.degrees(math.atan2(P.TIPX - PX, P.TIPZ - PZ))
    say(f"  catch face {LOCK:.0f} deg from square; a face at {neutral:.0f} deg would be neutral (load line through the pivot), so a pull on the tool turns the hook SHUT; opening lifts the tool "
        f"{(P.TIPX - XIN) * (math.tan(math.radians(neutral)) - math.tan(math.radians(LOCK))):.2f} mm against its O-ring ({GAPZ} mm free)")
    LT = cached("latch", lambda: latch_tables(s), key)
    jam = 0
    for name, d in LT.items():
        rows = d["rows"]
        sl, lf = [r for r in rows if r["ph"] == "slide"], [r for r in rows if r["ph"] == "lift"]
        jam += sum(r["a"] is None for r in rows)
        opens = next((r["y"] for r in sl if r["a"] and r["a"] > 0), None)
        free = next((r["y"] for r in sl if not r["held"]), None)
        a_d = sl[-1]["a"]
        shut = next((r["y"] for r in lf if r["a"] == 0), None)
        say(f"  loop {name}: slide in {len(sl)} steps: hook starts to open {abs(opens):.1f} mm before home, lets go of the tool {abs(free):.1f} mm before home, open {a_d:.0f} deg at home "
            f"(tooth {P.tip_clear(a_d):.2f} mm clear of the plug); sliding out is the same run backwards: locked again {abs(free):.1f} mm out, the neck leaves the rails at {TIP + NK:.1f} mm")
        say(f"      lift off 0..15 mm along the arc: hook {'/'.join(str(int(r['a'])) if r['a'] is not None else 'JAM' for r in lf)} deg, shut again {shut:.0f} mm up; pushing on is the same run backwards. "
            f"Rigid overlaps on the way (shin, tool, holster): {max(r['rub'] for r in rows):.3f} mm3; hook into its own tool: {max(r['own'] for r in sl):.3f}")
        say(f"      socket further from the cam than drawn: " + "; ".join(f"{k} mm -> hook {v[0]:.0f} deg, tooth {v[1]:+.2f} mm" for k, v in d["off"].items()))
    say(f"  jammed steps (no clear hook angle): {jam}")
    I_out = (G1 - G0 + 2.7) * (P.XO1 - 10.8) ** 3 / 12
    Fn = 3 * 1700 * I_out * (BUMP - 2 * GAP) / (BP0 + 6.75) ** 3
    say(f"  detent: bump {BUMP} mm on the outer rail, rails {2*NK + 2*GAP:.1f} apart for an {2*NK:.0f} mm neck: the outer rail springs {BUMP - 2*GAP:.1f} mm; ESTIMATE {Fn:.0f} N on the bump, "
        f"about {Fn * math.tan(math.atan(BUMP / 2.0) + math.atan(0.3)):.0f} N of push from the hip (stall {STALL / (0.1 * 8.0) * 9.81 / 9.81:.0f} N at 80 mm = {STALL/8.0:.1f} kgf). "
        f"Parked tool against the bumped holster: {vol(tf(s['t_walk'], seat_M('A')), s['holster_bump']):.3f} mm3")
    FT = cached("fit", lambda: fit(s), key)
    say(f"  socket on the plug along the arc (concept's table, this socket): sideways bow {FT[15][1]:.2f} mm at 15 mm, tilt {max(r[2] for r in FT):.2f} deg, rigid overlap {max(r[4] for r in FT):.3f} mm3; "
        f"free play 14 mm out: {FT[14][6]:.2f} towards the hip, {FT[14][7]:.2f} along the slide, {FT[14][5]:.2f} outwards")
    # ---- clashes and ranges
    say()
    say("CLASHES AND RANGES")
    SC = cached("static", lambda: static_check(s), key)
    for k, (n, bad) in SC.items():
        say(f"  {k}: {n} solids pair by pair, overlaps over 0.2 mm3: {bad or 'none'}")
    RG = cached("ranges", lambda: ranges(s), key)
    say(f"  hip swing (front leg, walking height, mop_leg and gripper parked, neighbours standing): {RG['hip'][0]:.0f} to {RG['hip'][1]:.0f} deg = {SPLAY-RG['hip'][0]:.0f} forward, {RG['hip'][1]-SPLAY:.0f} back; stops {RG['hip'][2]} / {RG['hip'][3]}")
    say(f"  knee range: {RG['knee'][0]:+.0f} to {RG['knee'][1]:+.0f} deg from level (shin square); stops {RG['knee'][2]} / {RG['knee'][3]}")
    say(f"  ankle range: {RG['ankle'][0]:+.0f} to {RG['ankle'][1]:+.0f} deg from straight with the walking tip, {RG['ankle_grip'][0]:+.0f} to {RG['ankle_grip'][1]:+.0f} with the gripper; stops {RG['ankle'][2]} / {RG['ankle'][3]}")
    PA = cached("paths", lambda: paths(s, info), key)
    ph = [r for r in PA["pick"] if r[2]]
    say(f"  pick to basket (concept's path, {len(PA['pick'])} poses + finger open): clashes {ph or PA['open_bad'] or 'none'}; balance margin {min(r[3] for r in PA['pick']):.1f} to {max(r[3] for r in PA['pick']):.1f} mm; shifted standing legs: {PA['shift_bad'] or 'none'}; held brick wholly over the basket opening at the drop pose: {PA['over'][0]}, its lowest corner {PA['over'][1]:.0f} mm above the rim")
    sb = [[r[0], r[1], r[3]] for r in PA["swap"] if r[3]]
    say(f"  PARKING CHECK, left front leg (concept's path, {len(PA['swap'])} poses: gripper_leg into the left high loop, mop_leg out of the low loop): clashes {sb or 'none'}; balance margin {min(r[4] for r in PA['swap']):.1f} to {max(r[4] for r in PA['swap']):.1f} mm")
    sb2 = [[r[0], r[1], r[3]] for r in PA["swap2"] if r[3]]
    say(f"  PARKING CHECK, right front leg (run on the left side, {len(PA['swap2'])} poses: walking foot into the low loop, duster out of the high loop): clashes {sb2 or 'none'}; balance margin {min(r[4] for r in PA['swap2']):.1f} to {max(r[4] for r in PA['swap2']):.1f} mm")
    say(f"  working stance, mop_leg on the front left leg (drawn stance: the pad's underside is where the walking tip's is; hip 25 to 65): {PA['work']['mop_leg'] or 'clear'}")
    say(f"  working stance, duster (cloth pressed 1 mm on the floor, shin plumb, thigh {AL_DUST:.1f} deg up; hip 25 to 65): {PA['work']['duster'] or 'clear'}; the duster reaches {P.DREACH:.0f} mm beyond the walking tip")
    NC = cached("nose", lambda: nose_checks(s), key)
    nbad = []
    for tool, _ in NOSE_SETS:
        r = NC[tool]
        nbad += r["bad"]
        say(f"  NOSE TOOL {tool} fitted, drawn stance: against its own parts, chassis, and a front leg with the gripper_leg or the walking foot: {r['bad'] or 'clear'}; front hip free forward to {r['fwd']['grip']:.0f} deg (gripper_leg) / {r['fwd']['walk']:.0f} (walking foot) "
            f"(3 deg steps; 45 is the stance, -6 the leg's own stop); reaches {r['ahead']:.0f} mm ahead of the nose, {r['wide']:.0f} wide, lowest point {r['low']:.1f} above the floor")
    nbad += NC["brick"] + NC["open"]
    say(f"  gripper_chassis on a 2x4 brick lying on the floor between the jaws (drawn stance, jaws {NOSE.JZ0 - FLOOR:.0f} to {NOSE.JZ1 - FLOOR:.0f} mm above the floor): {NC['brick'] or 'no overlap'}; closed, the jaw faces are {NOSE.opening(0.0):.1f} apart (brick 15.8); "
        f"opened {P.PHI_G:.0f} deg = {NOSE.opening(P.PHI_G):.0f} mm between the tips: {NC['open'] or 'clear'}")
    say(f"  scoop lip {bb(s['scoop'])[0][2] - FLOOR:.1f} mm above the floor in the drawn stance; mop_chassis pad {bb(s['mpadc'])[1][0] - bb(s['mpadc'])[0][0]:.0f} x {bb(s['mpadc'])[1][1] - bb(s['mpadc'])[0][1]:.0f} mm with its underside on the floor line (pad {NOSE.PADT:.0f} mm ASSUMED)")
    lp_bad = {k: v[0] for k, v in PA["loops"].items() if v[0]}
    say(f"  every tool parked in each loop (with the detent bumps): clashes {lp_bad or 'none'}; lowest parked tool {min(v[1] for v in PA['loops'].values()):.0f} mm above the floor")
    say(f"  finger closes on a 2x4 brick at {HOLD:.0f} deg, stowed at {STOW:.0f}")
    # ---- assembly and drivers
    say()
    say("ASSEMBLY MOVES (overlap in mm3 at each step; the last step of a list is 'away', the first is 'home')")
    AS = cached("assembly", lambda: assembly_checks(s), key)
    for k, v in AS.items():
        say(f"  {k}: {v}")
    say()
    say("DRIVER PATHS (straight driver 50 mm long, 3 mm for M2 and 4 mm for M3, on each screw's axis; listed = what is in the way)")
    DR = cached("drivers", lambda: driver_checks(s), key)
    for k, v in DR.items():
        say(f"  {k}: {v or 'clear'}")
    SY = symmetry(s)
    say()
    say(f"MIRROR CHECK (parts used unchanged on both hands; mm3 that differ from their mirror image; the shin differs only by its pivot screw's round head recess on one side and hex nut pocket on the other): " + ", ".join(f"{k} {v}" for k, v in SY.items()))
    checks_ok = (jam == 0 and not any(b for _, b in SC.values()) and not ph and not PA["open_bad"] and not sb and not sb2 and not nbad and not PA["work"]["mop_leg"] and not PA["work"]["duster"] and not lp_bad and not PA["shift_bad"] and PA["over"][0]
                 and all(max(v) < 0.05 for v in AS.values()) and not any(DR.values()) and ktf <= STALL / 2)
    say()
    say(f"ALL CHECKS PASSED: {checks_ok}")
    print(f"[{time.time() - t00:.0f} s]", file=sys.stderr)
    if "check" in sys.argv:
        raise SystemExit
    rows, ok = export(s)
    say(f"STEP export: {len(rows)} files, {sum(r['qty'] for r in rows)} pieces, re-imported: {'all one valid solid with the volume written' if ok else 'FAILED: ' + str([r['file'] for r in rows if not r['valid']])}")
    json.dump(dict(rows=rows, report=L, ok=ok, checks_ok=checks_ok, m_full=m_full, m_empty=m_empty), open(os.path.join(TMP, f"{PRE}_report.json"), "w"), default=float)
    import render_and_doc
    render_and_doc.run(s, files, info, PTS, rows, L, spp or 24, dict(lo=lo, hi=hi, m_full=m_full, m_empty=m_empty, kt=kt, ktf=ktf, heavy=heavy, nose_g=nose_g, at=at_, bk=bk, ok=ok, checks_ok=checks_ok, hold=HOLD, LT=LT, PA=PA, NC=NC))
