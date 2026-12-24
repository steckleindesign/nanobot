# Third part of mini_xl330.py (run by mini_xl330_run.py with exec): PARTS.md and assembly.png.
FAST = [
    ("M2 x 6 tapping screw, pan head (ROBOTIS 'PHS M2x6 TAP')", 96, "horn and idler screws through the 3 mm plates: 8 per hip bracket, 8 per thigh, 8 per shin. Not longer: M2x8 reaches the case"),
    ("M2 x 8 tapping screw, pan head", 48, "servo frame holes: per leg 2 seat + 2 lid (hip), 4 cheeks (knee), 4 pads (ankle). ASSUMED to be the ten that come with each servo"),
    ("XL330 idler horn set (idler horn, cap, M2.6 x 6 tapping screw)", 12, "one per leg servo, on the rear face. ASSUMED not in the servo's box"),
    ("M2 x 8 machine screw, pan head", 8, "MG92B ears: two claws (4), nose gripper (2), scoop (2)"),
    ("M2 x 6 machine screw, pan head", 4, "nose gripper and scoop: finger and cap clamped round the servo horn (2 each)"),
    ("M2 nut, 4 mm across flats", 12, "claw ear screws (4, in slots in the claw's head), nose gripper and scoop: ears (2 each, in slots) and finger clamp (2 each, hex pockets under the finger)"),
    ("M3 x 10 countersunk screw", 4, "lid to tub"),
    ("M3 x 12 screw, pan head", 1, "nose rail lock: holds whichever nose tool is fitted (gripper_chassis, scoop or mop_chassis)"),
    ("M3 x 8 screw", 2, "rear shin rails (spare mounts, no tool in this set uses them)"),
    ("M3 nut", 7, "lid (4, in slots), rail locks (3, in slots)"),
    ("M2.5 x 10 machine screw", 4, "from under the belly through the tub's posts and the lower board into the pillars"),
    ("M2.5 x 6 machine screw", 4, "upper board onto the pillars"),
    ("M2.5 standoff 22 mm, female-female, metal", 4, "between the two boards"),
    ("MG92B single-arm horn and its screw", 4, "come with the servo; the arm lies in the finger's pocket (two claws, nose gripper, scoop)"),
    ("XL330 3-pin lead (JST EH), 100 to 150 mm", 12, "board to hip, hip to knee, knee to ankle on each leg"),
    ("servo extension lead, 150 mm", 3, "MG92B to the board (two claws, nose gripper)"),
    ("microfibre cloth strip, about 12 x 150 mm (or a chenille duster sleeve about 25 mm wide)", 1, "duster: woven through the paddle's three slots, tail left free"),
    ("self-adhesive hook tape (hook side), 25 mm wide", "about 150 mm", "under the chassis mop plate (64 x 35) and the leg mop plate (22 x 30)"),
    ("microfibre pad, cut to 64 x 35 and 22 x 30 mm", "1 + 1", "the mop pads; they grip the hook tape"),
]
ASSUMED = [
    "the four strong servos are XL330-M288 (5.3 kg.cm stall at 5 V, same case); an XC330 fits the same holes only if its case is the same, not checked",
    "idler horn sets are bought separately; without them every joint hangs on the horn side only and the brackets' second plates carry nothing",
    "mop pads (hook tape plus microfibre) are 3 mm thick when pressed; the duster strip weighs 1.5 g, the pads 1.5 and 4 g",
    "the nose gripper's MG92B lead leaves the case at the end away from the shaft; its horn sits as on the claws (arm underside 7 mm above the case top)",
    "the plug's top is about level with the servo's rear face and its three wires can bend away within 2.8 mm (the brackets pass 3.1 mm behind that face, as ROBOTIS' own hinge frame does)",
    "horn zero puts the four horn holes on the servo's axes; if not, the horn is turned on its spline or the offset is set in the servo",
    "ten M2x8 tapping screws come with each servo; M2x6 for the horns are bought",
    "MG92B horn height on the spline (arm underside 7 mm above the case top); the lead leaves the case at the end away from the shaft",
    "both boards together 60 g; screws, nuts and pillars 30 g; leads 25 g; printed parts weighed SOLID (real prints with infill are lighter)",
    "no battery is drawn or carried: the robot is tethered at 5 V",
    "TPU 95A stretches over the thumb core (1.25 mm inner bead), the jaw blade (two 0.7 mm beads) and the rear pin's 0.35 mm collar as drawn (line-to-line fits); none of these snaps has been tried",
]
NOT_CHECKED = [
    "wall thickness was set by the dimensions, not measured on the solids; thinnest drawn sections of the NEW tool parts: 2.0 mm (gripper body's frame walls and scoop walls), 1.8 mm beyond the gripper's nut slots, 1.6 mm under the horn hub in the gripper finger, 2.2 mm cap, 2.4 mm mop plates, 2.8 mm duster paddle, 1.0 mm at the scoop lip's bevelled edge; the wedge handle of the two leg tools keeps its 2.0 mm cheeks and 3.0 mm tongue",
    "walls were measured afterwards with `_src/wall_probe/wall_probe.py` (rule: nylon 1.6, tools 1.2, TPU 2.0 mm) and the parts under the rule redrawn; converging edges (countersink lands, the scoop lip's 1 mm bevel, dovetail corners) are thinner by nature",
    "grip friction of the nose gripper's bare nylon jaws on a brick; whether the scoop's 1 mm lip lets a brick slide in and whether the finger's blade drags it or rides over it (the sweep check is kinematic); mop pad pressure; how well a woven strip dusts",
    "the nose gripper's lead is not drawn, only its way: over the body beside the stop cap, the notch in the lid's nose edge, the window into the board bay",
    "strength and stiffness of any part; the hip servo hangs from four frame screws at its tail",
    "lead lengths and bend radii; leads are not drawn, only their openings (tub windows, bulkhead window, notches) and the room behind each plug",
    "walking, the gait, or picking and docking in motion; pick and dock were checked as static poses on solids only",
    "the right-hand claw's pick and dock (mirror image of the left)",
    "printing: overhangs and supports are stated per part, not sliced",
]

def write_parts():
    L = ["# mini_xl330: printed part set", "",
         "The r4_mini concept redrawn round the Dynamixel XL330 (20 x 34 x 23 mm case, 26 with the horn). Generated by `_src/mini_xl330/mini_xl330.py`; every number below was printed by that script.", "",
         "## Printed parts", "", "| File | Qty | Material | What it is | Print orientation | g each (solid) | Size mm |", "|---|---|---|---|---|---|---|"]
    for f, q, mat, what, ori, g, sz, good in ROWS:
        L.append(f"| `{f}.step` | {q} | {mat} | {what} | {ori} | {g:.1f} | {sz[0]:.0f} x {sz[1]:.0f} x {sz[2]:.0f} |")
    L += ["", f"{len(ROWS)} files, {NP} pieces; {nyl:.0f} g nylon and {tpu:.0f} g TPU if printed solid. Left and right parts are true mirror images; the other parts are the same on all four legs.", "",
          "## Servos", "", "| Servo | Qty | Where |", "|---|---|---|", "| strong XL330 (M288 assumed) | 4 | knees |", "| XL330-M077 | 8 | 4 hips, 4 ankles |", "| MG92B | 3 | fingers of the two front claws; nose gripper (only when it is fitted); PWM |", "",
          "## Fasteners and bought parts", "", "| Item | Qty | Where |", "|---|---|---|"]
    L += [f"| {a} | {b} | {c_} |" for a, b, c_ in FAST]
    L += ["", "Nothing is threaded into printed plastic: printed parts have 2.4 / 2.9 / 3.4 mm clearance holes. The tapping screws go into the servo's own case and horns, as ROBOTIS intends; "
          "machine screws go into nuts in slots or hex pockets, or into the metal pillars.", "",
          "## Ordering from a print service", "",
          "- The four `tpu_` files are rubber parts: order them in TPU (or print them at home), NOT in PA12 nylon. They are small sleeves with 2.05 mm walls.",
          "- Everything else is meant for nylon (PA12 / MJF or SLS). Thinnest nylon walls 1.6 mm (measured on the STEP solids by the wall probe); the scoop lip is bevelled to a 1.0 mm edge. Every new tool part is at least 2 x 2 x 10 mm overall.",
          f"- Quantities are the Qty column above: {NP} pieces in all.", "",
          "## Tools (set of 2026-12-24: exactly these six)", "",
          "| Tool | Files | Where it mounts | How fitted | Self-swapped | Checked on solids |", "|---|---|---|---|---|---|",
          "| gripper_leg | `cshin_L/R`, `finger_L/R`, `tpu_shoe_L/R`, `tpu_fpad` | both front legs ARE grippers (thumb inboard = the foot, finger outboard on an MG92B) | part of the leg | always on | grip, pick to basket, finger range |",
          f"| gripper_chassis | `tool_gripper_chassis`, `_finger`, `_cap` | nose rail | slides down the dovetail onto its stop, one M3x{NTP.lock_len:.0f} into the rail's nut; MG92B up into the frame from below, 2 M2x8 into nuts; horn clamped between finger and cap by 2 M2x6, horn screw from below | no, by hand | fitted in walking and squat stance, lock driver, opening {GC['gap_open']:.0f} mm, closes on a 2x4 brick on the floor in the SQUAT stance |",
          f"| scoop | `tool_scoop` (tray), `tool_scoop_finger`, `tool_scoop_cap` + one MG92B | nose rail | tray as above, one M3; MG92B up into the frame beside the tray's left front corner, 2 M2x8 into nuts; horn clamped between finger and cap by 2 M2x6 | no, by hand | fitted in both stances, flat tray {lipz-SQ:.1f} mm above the floor squatting; raking finger sweeps a 2x4 brick lying 20, 30, 40 mm ahead of the lip (either way round) into the tray: {'yes, all' if RK_OK else 'NO, see the checks'}; finger clear of tray, floor, nose and legs through the stroke |",
          "| basket | `basket` | lid window | drops in, lifts off | no, by hand | drop from the claw, clashes |",
          "| duster | `tool_duster_L` + bought strip | left claw closes on its wedge handle; parks in the left holster | held by the claw | YES, by the left front leg | held in the stance, parking, letting go, leaving |",
          f"| mop_chassis | `tool_mop_chassis` + hook tape + pad | nose rail | as above, one M3 | no, by hand | fitted, plate {NTP.PAD:.0f} mm above the floor in the WALKING stance; must come off before squatting |",
          "| mop_leg | `tool_mop_leg_R` + hook tape + pad | right claw closes on its wedge handle; parks in the right holster | held by the claw | YES, by the right front leg (checked as the left-hand mirror image) | held in the stance, parking, leaving |", "",
          "Only one nose tool at a time: the three share the one nose rail and its one M3. The squat stance lowers the body 10 mm with the feet where they stand; gripper_chassis and scoop work there, and are carried 10 mm clear of the floor when the robot stands up to walk.",
          "Lead of the scoop's servo: from the servo's upper end back along the beam to the back plate, then the same way as the nose gripper's (the two are never fitted together, so they share the plug on the board). The scoop is carried with its finger shut on what it holds (or across the mouth when empty): finger, back wall and side walls enclose the bricks while walking.", "Lead of the nose gripper: from the servo's upper end back over the body beside the stop cap, through the notch in the lid's nose edge down into the spine box, then through the window (y 1.5 to 9.5, z 12 to 19.5) into the board bay.", "",
          "## Joints", "",
          "- Hip, knee, ankle: held on BOTH sides, a 3 mm printed plate on the output horn and one on the idler horn, four screws each.",
          "- Finger: on the MG92B's horn side ONLY (no far-side pivot). The horn arm lies in a pocket in the finger's arm plate and the horn's own screw holds it on the spline.",
          "- Hip servo: seat under its tail (2 screws from below) and the lid on its top (2 screws). Knee servo: 4 screws through the bracket's cheeks. Ankle servo: 4 screws through the thigh's pads.", "",
          "## Leads", "",
          "- Hip servo: the connector facing the board bay plugs through a window in the tub's end wall; the other faces the open nose side and feeds the knee.",
          "- Hip to knee: free loop, tied at the slot in the bracket's web and the notch in the cradle's tail wall.",
          "- Knee to ankle: along the thigh and through the window in its bulkhead.",
          "- MG92B: its plug is fed up through the hole in the top of the claw's head and the cross bar BEFORE the servo is seated, then runs with the ankle lead through the bulkhead window and into the same tub window.",
          "- Plugs go in before the neighbouring plate is screwed on: a fork plate passes 3.1 mm behind each connector.", "",
          "## Assembly order (each step checked on solids for the front left leg)", ""]
    for a, b, c_, d in A:
        L.append(f"- {a}. Then: {c_}. Path {'clear' if not b else 'BLOCKED by ' + str(b)}, screws {'reachable' if not d else 'BLOCKED by ' + str(d)}.")
    L += ["- Boards: lower board on the tub's posts with the four pillars screwed down from under the belly BEFORE the lid goes on; upper board through the lid's window.",
          "- Nuts for the lid go into their slots before the lid; the MG92B ear nuts go into their slots before the servo (its ends then keep them in).",
          "- To take a hip bracket off, the knee servo comes out first (it covers the four horn screws).",
          "- Basket: drops into the lid's window, no fastener. Duster and leg mop: pushed into their holsters by hand the first time, or handed to the claw.",
          "- Nose gripper: M2 nuts into the two slots of the frame, MG92B up into the frame from below (lead first), 2 M2x8 from below through the ears; lay the horn in the finger's pocket, cap on, 2 M2x6 from the cap side into the nuts under the finger; press the horn on the spline, horn screw from below through the finger's hole. Slide the tool down the nose rail, M3 from the front.", "",
          "## Headline numbers (script output)", "", "```"] + LOG + ["```", "", "## Assumed", ""] + [f"- {a}" for a in ASSUMED]
    L += ["", "## Checked (with solids, limit 0.2 mm3)", "",
          "- every STEP file re-imported: one valid solid, same volume",
          "- drawn stance and squat stance: all four legs, chassis, boards, pillars, servos, horns, plugs with lead room, every screw, both parked tools",
          "- each nose tool fitted: against chassis, parked tools and all four legs in the walking and the squat stance, the lock screw's driver, lowest point against the floor, front hip swing left with it on",
          "- nose gripper: angle closed on a brick, shut angle, widest opening, brick and open jaw against the robot",
          "- hip, knee, ankle and finger ranges, by sweeping in 1 degree steps until something touches",
          "- assembly paths and driver access for hip, knee, ankle, finger servo, shoe and both kinds of shin on the front left leg",
          "- pick to basket: 15 poses from floor to basket with a brick in the claw, the drop, balance on three feet, joint torques",
          "- tool swap: duster and leg mop held in the claw, approach, the last 15 mm in 1 mm steps, letting go and leaving, parked against the standing robot", "",
          "## Not checked", ""] + [f"- {a}" for a in NOT_CHECKED]
    open(os.path.join(OUT, "PARTS.md"), "w").write("\n".join(L) + "\n")

if "pic" not in sys.argv:
    write_parts()
    print("PARTS.md written")
if chk:
    raise SystemExit

# ---------------------------------------------------------------- assembly.png
from PIL import Image, ImageDraw
def at(t, d, dist):
    d = np.asarray(d, float)
    return tuple(np.asarray(t, float) + dist * d / np.linalg.norm(d))

def project(p, cam, tgt, fov, size):
    cam, tgt, p = np.asarray(cam, float), np.asarray(tgt, float), np.asarray(p, float)
    f = (tgt - cam) / np.linalg.norm(tgt - cam)
    r = np.cross(f, [0, 0, 1.0]); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    v = p - cam
    k = size[0] / 2 / math.tan(math.radians(fov) / 2)
    return size[0] / 2 + k * (v @ r) / (v @ f), size[1] / 2 - k * (v @ u) / (v @ f)

W1, PW, PH, H2 = 1800, 890, 640, 1000
I4 = np.eye(4)
SQ_ = NTP.SQ
sqp = squat_poses(SQ_)
S_sq, S_wk = Tr(0, 0, -FLOOR - SQ_), Tr(0, 0, -FLOOR)
wpt = lambda M, p: (np.asarray(M) @ np.array([p[0], p[1], p[2], 1.0]))[:3]
def shin_M(side, pose, S):
    sx, sy = SIDES[side]
    return S @ np.diag([sx, sy, 1.0, 1.0]) @ leg_mats(*pose)["shin"]
F1, F2 = lc.font(22, True), lc.font(17)
def panel(name, items, cdir, dist, tgt, labels, fov=30):
    cam = at(tgt, cdir, dist)
    im_ = Image.open(lc.shot(name, files, items, cam=cam, target=tgt, fov=fov, colours=COL, floor=0.0, spp=spp, size=(PW, PH))).convert("RGB")
    for txt, p, off in labels:
        a_ = project(p, cam, tgt, fov, (PW, PH))
        v_ = np.array([a_[0] - PW / 2, a_[1] - PH * 0.52])
        v_ = v_ / np.linalg.norm(v_) if np.linalg.norm(v_) > 30 else np.array([0.0, -1.0])
        r_ = off if isinstance(off, (int, float)) else 130
        nt.label(im_, F1, txt, a_, (a_[0] + v_[0] * r_ * 1.25, a_[1] + v_[1] * r_))
    return im_
gbrick = ("brick_r", S_sq @ M_NOSE @ Tr(NTP.PX + 15.0, 0, NTP.zf))
# A: squat, nose gripper closed on a brick; right claw open; duster and leg mop parked
itA = robot(nose="gripper", ang=0.0, squat=SQ_, bricks=True, phi=dict(FR=70.0)) + [("cloth", S_sq @ MDK("FL")), ("mlpad", S_sq @ MDK("FR")), gbrick, ("brick_y", Tr(150, -60, 0) @ Rz(-50))]
tA = (14, 0, 30)
pA = panel("mx_A.png", itA, (0.80, 0.52, 0.50), 600, tA, [
    ("gripper_chassis", wpt(S_sq @ M_NOSE, (NTP.PX, nt.PY, NTP.cf + 12)), (150, -150)),
    ("gripper_leg (both front legs)", wpt(shin_M("FL", sqp["FL"], S_sq), (0, 0, -45)), (-120, 110)),
    ("gripper_leg", wpt(shin_M("FR", sqp["FR"], S_sq), (4, 0, -45)), (60, 120)),
    ("basket", wpt(S_sq, (-10, 0, DZ1 + BT + BD)), (-60, -90)),
    ("duster (parked)", wpt(S_sq @ MDK("FL"), (6, -40, -61)), (-170, -60))])
# B: squat, scoop on the nose with its finger mid-stroke on a brick, duster in the left claw
rB = min(RK[(30.0, False)]["rows"], key=lambda r_: abs(r_[0] + 60.0))
rkp_ = NTP.rk_pivot()
aB = rB[0]
itB = robot(nose="scoop", ang=aB, squat=SQ_, phi=dict(FL=PHI_T), held=dict(FL=[("duster", I4), ("cloth", I4)]), skip=("FL",)) + [("mlpad", S_sq @ MDK("FR")),
       ("brick_y", S_sq @ M_NOSE @ Tr(16, 4, NTP.zf + 0.5 + nt.RKFT + 0.1) @ Rz(90)), ("brick_r", S_sq @ M_NOSE @ Tr(nt.SCD + rB[1], rB[2], NTP.zf + rB[3]))]
tB = tuple(wpt(S_sq @ M_NOSE, (30, 12, NTP.zf + 18)))
ua = (math.cos(math.radians(aB)), math.sin(math.radians(aB)))
pB = panel("mx_B.png", itB, (0.80, 0.30, 0.56), 470, tB, [
    ("scoop: tray", wpt(S_sq @ M_NOSE, (30, -24, NTP.zf + 3)), (170, 60)),
    ("scoop: finger", wpt(S_sq @ M_NOSE, (rkp_[0] + 50 * ua[0], rkp_[1] + 50 * ua[1], NTP.zf + 10)), (150, 60)),
    ("its micro servo", wpt(S_sq @ M_NOSE, (rkp_[0] - 8, rkp_[1], NTP.cf + 26)), (140, -150)),
    ("duster (in the left claw)", wpt(shin_M("FL", sqp["FL"], S_sq), (6, -50, -61)), (-60, 130))])
# C: walking stance, chassis mop on the nose, leg mop in the right claw, duster parked
itC = robot(nose="mop", phi=dict(FR=PHI_T), held=dict(FR=[("mop_leg", I4), ("mlpad", I4)]), skip=("FR",)) + [("mop_pad", S_wk @ M_NOSE), ("cloth", S_wk @ MDK("FL"))]
pC = panel("mx_C.png", itC, (0.76, -0.58, 0.50), 600, tA, [
    ("mop_chassis", wpt(S_wk @ M_NOSE, (36, 10, NTP.zw + NTP.PAD + 3)), (-170, 80)),
    ("mop_leg (in the right claw)", wpt(shin_M("FR", DRAWN, S_wk), (3, -38, -63)), (40, 120)),
    ("gripper_leg", wpt(shin_M("FL", DRAWN, S_wk), (0, 0, -45)), (-150, 10)),
    ("basket", wpt(S_wk, (-10, 0, DZ1 + BT + BD)), (60, -90))])
# D: close view of the nose gripper on a brick, squat
tD = tuple(wpt(S_sq @ M_NOSE, (26, 0, NTP.zf + 16)))
pD = panel("mx_D.png", [q for q in itA], (0.55, -0.72, 0.42), 330, tD, [
    ("gripper_chassis: MG92B, shaft down", wpt(S_sq @ M_NOSE, (NTP.XS0 + 8, nt.YS0, NTP.cf + 14)), (-150, -110)),
    ("moving jaw", wpt(S_sq @ M_NOSE, (NTP.PX + 28, nt.PY - 2, NTP.zf + 13)), (130, -70)),
    ("fixed jaw", wpt(S_sq @ M_NOSE, (NTP.PX + 20, nt.FY0, NTP.zf + 7)), (60, 110))])
# parts laid flat, one of each file, in the order of the table
LAYCOL = dict(tub="tub", deck="deck", basket="basket", coxa="coxa", thigh="thigh", shin_rear="shin", tpu_boot="boot", cshin_L="cshin", cshin_R="cshin", finger_L="finger", finger_R="finger", tpu_shoe_L="shoe", tpu_shoe_R="shoe",
              tpu_fpad="fpad", tool_duster_L="duster", tool_mop_leg_R="mop_leg", tool_gripper_chassis="gripper_body", tool_gripper_chassis_finger="gripper_finger", tool_gripper_chassis_cap="gripper_cap", tool_scoop="scoop", tool_scoop_finger="scoop_finger", tool_scoop_cap="scoop_cap", tool_mop_chassis="mop_chassis")
TOOLOF = dict(basket="BASKET", cshin_L="GRIPPER_LEG", cshin_R="GRIPPER_LEG", finger_L="GRIPPER_LEG", finger_R="GRIPPER_LEG", tool_duster_L="DUSTER", tool_mop_leg_R="MOP_LEG", tool_gripper_chassis="GRIPPER_CHASSIS",
              tool_gripper_chassis_finger="GRIPPER_CHASSIS", tool_gripper_chassis_cap="GRIPPER_CHASSIS", tool_scoop="SCOOP", tool_scoop_finger="SCOOP", tool_scoop_cap="SCOOP", tool_mop_chassis="MOP_CHASSIS")
lay, lfiles, lcol, labels = [], {}, {}, []
x, y, rowd, GAP, WMAX = 0.0, 0.0, 0.0, 14.0, 760.0
order = sorted(range(len(EXPORT)), key=lambda i: (EXPORT[i][0] not in TOOLOF, -ROWS[i][6][0] * ROWS[i][6][1]))
for i in order:
    f, sol, q, mat, what, ori, M = EXPORT[i]
    o = tf(sol, M)
    lo_, hi_ = bb(o)
    o = o.translate(tuple(float(v) for v in -lo_))
    d = hi_ - lo_
    if x + max(d[0], 62.0) > WMAX and x > 0:
        x, y, rowd = 0.0, y - rowd - 34.0, 0.0
    vs, ts = o.val().tessellate(0.04, 0.2)
    V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
    lfiles[f] = os.path.join(TMP, f"mx_lay_{f}.ply")
    lc.write_flat(lfiles[f], V, F)
    slot_ = max(d[0], 88.0 if f in TOOLOF and len(f) > 14 else 62.0)
    lay.append((f, Tr(x + (slot_ - d[0]) / 2, y - d[1], 0)))
    lcol[f] = COL[LAYCOL[f]]
    labels.append((f, q, (x + slot_ / 2, y - d[1] - 5, 0)))
    x, rowd = x + slot_ + GAP, max(rowd, d[1])
ymin = y - rowd
xmax = max(p_[0] for _, _, p_ in labels) + 50.0
tgt = (xmax / 2 - 5, (ymin - 24.0) / 2 + 4, 0)
k36 = 2 * math.tan(math.radians(18))
dist = 1.04 * max(xmax / k36, (24.0 - ymin) * W1 / H2 / k36 / 0.94)
cam = at(tgt, (0.0, -0.34, 0.94), dist)
hi_light = {"key": {"type": "rectangle", "to_world": lc.T().look_at(origin=[tgt[0] + 300, tgt[1] - 500, 2600], target=[float(v) for v in tgt], up=[0, 1, 0]) @ lc.T().scale([900, 900, 1]),
                    "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4.6, 4.5, 4.3]}}},
            "fill": {"type": "rectangle", "to_world": lc.T().look_at(origin=[tgt[0] - 500, tgt[1] + 300, 2600], target=[float(v) for v in tgt], up=[0, 1, 0]) @ lc.T().scale([500, 500, 1]),
                         "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [1.2, 1.2, 1.2]}}}}
r2 = lc.shot("mx_lay.png", lfiles, lay, cam=cam, target=tgt, fov=36, colours=lcol, floor=0.0, spp=spp, size=(W1, H2), extra=hi_light)
CAPH = 34
im = Image.new("RGB", (W1 + 40, 150 + 2 * (PH + CAPH) + 40 + H2 + 40), "#f6f4f0")
d = ImageDraw.Draw(im)
d.text((20, 14), "mini_xl330: the mini robot on 12 Dynamixel XL330, printed set with the six tools of 2026-12-24", fill="#161616", font=lc.font(32, True))
d.text((20, 60), f"{hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm standing with the basket, {empty_g:.0f} g without a battery and without a nose tool. {len(ROWS)} STEP files, {NP} printed pieces. Basket {bn['ml']} ml.", fill="#444", font=lc.font(20))
d.text((20, 88), f"Heaviest set-up ({HVT if HVT != 'gripper' else 'nose gripper'} + duster + leg mop + full basket) {heavy_g:.0f} g: knee {100*tq_heavy/STALL_KNEE:.0f} % of stall in a trot (assumed M288). Nose tools: by hand, one M3. Duster, leg mop: self-parked.", fill="#444", font=lc.font(20))
d.text((20, 116), "Tools: gripper_leg, gripper_chassis, scoop, basket, duster, mop_chassis, mop_leg. Yellow = bought duster strip, light blue = bought mop pads.", fill="#444", font=lc.font(20))
caps = ["A  squat stance: gripper_chassis shut on a 2x4 brick on the floor; both front legs are grippers (right one open)", "B  squat stance: scoop on the floor, its finger mid-stroke raking a 2x4 brick in; duster in the left claw",
        "C  walking stance: mop_chassis on the nose rail, mop_leg held by the right claw; duster parked on the far side", "D  gripper_chassis close up: one MG92B, fixed and moving jaw, brick between them"]
for k_, (pim, cp) in enumerate(zip((pA, pB, pC, pD), caps)):
    px_, py_ = 20 + (k_ % 2) * (PW + 20), 150 + (k_ // 2) * (PH + CAPH)
    im.paste(pim, (px_, py_))
    d.text((px_ + 4, py_ + PH + 5), cp, fill="#222", font=lc.font(16))
P2 = Image.open(r2).convert("RGB")
d2 = ImageDraw.Draw(P2)
for f, q, p in labels:
    px, py = project(p, cam, tgt, 36, (W1, H2))
    tool_ = TOOLOF.get(f)
    txt = f"{f}  x{q}"
    F2 = lc.font(15)
    w = d2.textlength(txt, font=F2)
    if tool_:
        wt_ = d2.textlength(tool_, font=lc.font(17, True))
        d2.rectangle((px - max(w, wt_) / 2 - 5, py - 3, px + max(w, wt_) / 2 + 5, py + 44), fill="#fffdf6", outline="#c01060", width=2)
        d2.text((px - wt_ / 2, py), tool_, fill="#c01060", font=lc.font(17, True))
        d2.text((px - w / 2, py + 21), txt, fill="#161616", font=F2)
    else:
        d2.rectangle((px - w / 2 - 4, py - 2, px + w / 2 + 4, py + 22), fill="#f6f4f0")
        d2.text((px - w / 2, py), txt, fill="#161616", font=F2)
d.text((24, 150 + 2 * (PH + CAPH) + 8), "Every STEP file once, lying as it is printed (x = pieces to print). Tool parts first, boxed and named in red.", fill="#222", font=lc.font(18))
im.paste(P2, (20, 150 + 2 * (PH + CAPH) + 40))
im.save(os.path.join(OUT, "assembly.png"))
im.resize((1100, int(im.size[1] * 1100 / im.size[0]))).save(os.path.join(TMP, "assembly_small.png"))
print("assembly.png written")
