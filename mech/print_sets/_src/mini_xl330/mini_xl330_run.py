# Second half of mini_xl330.py (run by it with exec, sharing its names): numbers, checks, STEP export, picture, PARTS.md.
OKPAIRS = {"chorn/s_finger", "gs_fix/gservo", "ss_fix/sservo"}         # the horn screw's shank is drawn inside the horn's hub; the nose gripper's ear screws pass through its servo's (undrilled) ears
clean = lambda hs: [h for h in short(hs) if h not in OKPAIRS]
LOG, R = [], {}
def say(t=""):
    print(t)
    LOG.append(t)

for n in PRINTED:
    k = len(s[n].solids().vals())
    if k != 1 or not s[n].val().isValid():
        say(f"WARNING: {n}: {k} solids, valid {s[n].val().isValid()}")

# ---------------------------------------------------------------- export, re-import
EXPORT = [  # file, solid, quantity, material, what, print orientation, matrix that lays it on the bed
    ("tub", s["tub"], 1, "nylon", "chassis tub: board bay, four hip servo seats, both tool holsters (duster left, leg mop right), nose rail", "as modelled, floor down; supports in the holster slots and under the holsters", np.eye(4)),
    ("deck", s["deck"], 1, "nylon", "lid: screws to the four hip servos' tops and to the tub, window for the basket's plug", "flat", np.eye(4)),
    ("basket", s["basket"], 1, "nylon or PLA", "lift-off basket, plug drops into the lid's window", "floor down; support under the floor round the plug (2 mm)", np.eye(4)),
    ("coxa", s["coxa"], 4, "nylon", "hip bracket: C over the hip servo's horn and idler, cradle for the knee servo", "on its side (one cheek down)", Rx(90)),
    ("thigh", s["thigh"], 4, "nylon", "thigh: fork on the knee horns, pads on the ankle servo's tail", "on its long edge, as modelled", np.eye(4)),
    ("shin_rear", s["shin"], 2, "nylon", "rear shin: fork on the ankle horns, stick, tool rail, pin for the boot", "inboard face down, rail up; support under the stick (1 mm)", Ry_up(90)),
    ("tpu_boot", s["boot"], 2, "TPU 95A", "rear foot, snaps over the shin's collar", "opening down", Rx(180)),
    ("cshin_L", s["cshin"], 1, "nylon", "front left claw shin: fork, head for the MG92B, thumb core", "inboard face down; support in the servo pocket", Ry_up(90)),
    ("cshin_R", s["cshin"].mirror("XZ"), 1, "nylon", "front right claw shin (mirror image)", "inboard face down; support in the servo pocket", Ry_up(90)),
    ("finger_L", s["finger"], 1, "nylon", "front left finger: arm plate with the horn pocket, root bar, jaw", "arm plate down; support under the jaw", Rx(90)),
    ("finger_R", s["finger"].mirror("XZ"), 1, "nylon", "front right finger (mirror image)", "arm plate down; support under the jaw", Rx(-90)),
    ("tpu_shoe_L", s["shoe"], 1, "TPU 95A", "front left sole and thumb pad, sleeve over the thumb core, snaps on (inner bead, no pin)", "sole down, opening up", np.eye(4)),
    ("tpu_shoe_R", s["shoe"].mirror("XZ"), 1, "TPU 95A", "front right sole and thumb pad (mirror image)", "sole down, opening up", np.eye(4)),
    ("tpu_fpad", s["fpad"], 2, "TPU 95A", "finger pad, sleeve over the jaw's blade; two inner beads snap into the blade's edge notches", "tip down, opening up", Ry_up(TOE)),
    ("tool_duster_L", s["duster"], 1, "nylon", "DUSTER (leg): wedge handle and tongue, flat slotted paddle for a microfibre strip; left claw, parks in the left holster", "paddle flat on the bed", np.eye(4)),
    ("tool_mop_leg_R", s["mop_leg"].mirror("XZ"), 1, "nylon", "MOP_LEG: wedge handle and tongue, pad plate beside the sole; right claw, parks in the right holster", "plate down", np.eye(4)),
    ("tool_gripper_chassis", s["gripper_body"], 1, "nylon", "GRIPPER_CHASSIS body: rail shoe, frame for one MG92B (shaft down), fixed jaw", "as modelled, rail slot upright; support under the servo frame", np.eye(4)),
    ("tool_gripper_chassis_finger", s["gripper_finger"], 1, "nylon", "GRIPPER_CHASSIS moving jaw: plate with the horn pocket, jaw", "plate down (turned over), jaw up", Rx(180)),
    ("tool_gripper_chassis_cap", s["gripper_cap"], 1, "nylon", "GRIPPER_CHASSIS cap: clamps the servo horn into the finger's pocket", "flat", np.eye(4)),
    ("tool_scoop", s["scoop"], 1, "nylon", "SCOOP tray: flat dustpan on the nose rail, guide fence ahead of the lip on the right, frame for the finger's MG92B (shaft down) beside its left front corner", "as modelled, rail slot upright; support under the floor, the beam and the servo frame", np.eye(4)),
    ("tool_scoop_finger", s["scoop_finger"], 1, "nylon", "SCOOP raking finger: plate with the horn pocket, 67 mm blade with a hook at the tip", "plate down (turned over), blade up", Rx(180)),
    ("tool_scoop_cap", s["scoop_cap"], 1, "nylon", "SCOOP cap: clamps the servo horn into the finger's pocket (same shape as the nose gripper's cap)", "flat", np.eye(4)),
    ("tool_mop_chassis", s["mop_chassis"], 1, "nylon", "MOP_CHASSIS: pad plate on the nose rail, ski tip; hook tape and microfibre pad underneath", "as modelled, plate down", np.eye(4)),
]
os.makedirs(OUT, exist_ok=True)
for f_ in os.listdir(OUT):            # the folder holds only what this script writes (old tool files go)
    if f_.endswith(".step") and f_[:-5] not in [e[0] for e in EXPORT]:
        os.remove(os.path.join(OUT, f_))
STEPOK, ROWS = True, []
for f, sol, q, mat, what, ori, M in EXPORT:
    p = os.path.join(OUT, f + ".step")
    cq.exporters.export(sol, p)
    w = cq.importers.importStep(p)
    k, ok = len(w.solids().vals()), all(v.isValid() for v in w.vals())
    v1, v0 = sum(v.Volume() for v in w.solids().vals()), sol.val().Volume()
    b = w.val().BoundingBox()
    good = k == 1 and ok and v1 > 0 and abs(v1 - v0) < 1e-3 * v0
    STEPOK &= good
    rho = TPU if f.startswith("tpu_") else NYLON
    ROWS.append((f, q, mat, what, ori, v1 / 1000 * rho, (b.xlen, b.ylen, b.zlen), good))
    if not good:
        say(f"WARNING: {f}.step re-imported as {k} solids, valid {ok}, volume {v1:.1f} against {v0:.1f}")
NP = sum(r[1] for r in ROWS)
say(f"STEP: {len(ROWS)} files, {NP} printed pieces, each re-imported: one valid solid with the same volume: {'yes, all' if STEPOK else 'NO'}")
for r in ROWS:
    say(f"    {r[0]:15s} x{r[1]}  {r[5]:5.1f} g  {r[6][0]:.0f} x {r[6][1]:.0f} x {r[6][2]:.0f} mm")
nyl = sum(r[1] * r[5] for r in ROWS if not r[0].startswith("tpu_"))
tpu = sum(r[1] * r[5] for r in ROWS if r[0].startswith("tpu_"))

# ---------------------------------------------------------------- numbers
base = robot()
empty_g, _ = mass(base, info)
lo, hi = extent(PTS, robot(docked=False))
lo2, hi2 = extent(PTS, robot())
lo3, hi3 = extent(PTS, robot(docked=False, basket_on=False))
blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY if n != "basket"])
ft = {k: sole(k, DRAWN) for k in SIDES}
bn = r4.basket_numbers(BL, BWI, BD, BL * BWI * BD / 1000 - (4 - math.pi) * BR ** 2 * BD / 1000)
full_g = empty_g + bn["bricks"] * r4.MASS["brick"]
say(f"servos: 12 XL330 (4 strong at the knees, 8 XL330-M077 at hips and ankles) + 2 MG92B for the claw fingers, + 1 MG92B in the nose gripper when it is fitted (PWM, own leads)")
lo4, hi4 = extent(PTS, robot(nose="gripper"))
say(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm with the basket ({hi3[2]:.0f} without); with duster and leg mop in their holsters {hi2[0]-lo2[0]:.0f} x {hi2[1]-lo2[1]:.0f}; with the nose gripper as well {hi4[0]-lo4[0]:.0f} long")
say(f"chassis: {bhi[0]-blo[0]:.0f} x {2*(YH+OFF):.0f} mm over the hip servos ({bhi[1]-blo[1]:.0f} over the holsters), {DZ1-ZF0:.1f} high; belly {ZF0-FLOOR:.1f} above the floor, holsters {blo[2]:.1f}")
say(f"stance: {ft['FL'][0]-ft['RL'][0]:.0f} x {ft['FL'][1]-ft['FR'][1]:.0f} mm; thigh {FEM:.0f}, shin {TIB:.0f}; knee axis {KZ-FLOOR:.0f} above the floor")
say(f"mass: {empty_g:.0f} g empty with duster and leg mop parked, nothing on the nose: 12 XL330 with idlers {12*(SERVO_G+IDLER_G):.0f}, 2 MG92B {2*MICRO_G:.0f}, boards {r4.BOARDS_G:.0f} (assumed), prints {nyl:.0f} nylon solid + {tpu:.0f} TPU, "
    f"screws/nuts/pillars {FAST_G:.0f} and leads {WIRE_G:.0f} (assumed); NO battery. With {bn['bricks']} bricks {full_g:.0f} g")
say(f"basket: {BL:.0f} x {BWI:.0f} x {BD:.0f} mm inside, {bn['ml']} ml, {bn['bricks']} bricks loose (volume x 0.45 / 5.73 ml), lifts off by hand, rim {DZ1+BT+BD-FLOOR:.0f} above the floor")
# torque, trot: two diagonal feet carry the robot
arm_k = FEM * math.cos(math.radians(A0)) + SX
tq_k = lambda g: g / 2000 * arm_k / 10
arm_a = abs(SX)
tq_a = lambda g, a=arm_a: g / 2000 * a / 10
allow = STALL_M077 / 2 / (full_g / 2000) * 10
lean_max = math.degrees(math.asin(min(1.0, allow / TIB)))
say(f"knee torque: trot, full basket {tq_k(full_g):.2f} kg.cm (arm {arm_k:.0f} mm) against {STALL_KNEE} stall (strong servo, ASSUMED M288): {100*tq_k(full_g)/STALL_KNEE:.0f} % of stall; an M077 there would be at {100*tq_k(full_g)/STALL_M077:.0f} %")
say(f"ankle torque (M077, {STALL_M077} kg.cm stall at 5 V): shin plumb in the drawn stance, foot {arm_a:.1f} mm off the ankle axis: {tq_a(full_g):.2f} kg.cm = {100*tq_a(full_g)/STALL_M077:.0f} % of stall, trot, full basket")
say(f"    half of stall is reached with the foot {allow:.0f} mm to the side of the ankle axis = shin leaning {lean_max:.0f} deg; a {TIB:.0f} mm shin leaning 20 deg puts it {TIB*math.sin(math.radians(20)):.0f} mm off: {100*tq_a(full_g, TIB*math.sin(math.radians(20)))/STALL_M077:.0f} % of stall")
say(f"    with the same robot on ONE foot pair and a 100 g battery added: ankle at 20 deg lean {100*tq_a(full_g+100, TIB*math.sin(math.radians(20)))/STALL_M077:.0f} %, knee {100*tq_k(full_g+100)/STALL_KNEE:.0f} % of stall")
say("hip torque (M077): the hip axis is vertical, so standing puts no weight on it; not computed further")
# heaviest tool combination: nose gripper (with its servo) + duster and leg mop with their soft parts + full basket
S_ = Tr(0, 0, -FLOOR)
soft = [("cloth", S_ @ MDK("FL")), ("mlpad", S_ @ MDK("FR"))]
NOSE_G = {}
for tl_ in NOSE:
    NOSE_G[tl_] = sum(GRAMS[n] for n, _ in nose_items(tl_)) + (PADC_G if tl_ == "mop" else 0.0)
LEGT_G = dict(duster=GRAMS["duster"] + CLOTH_G, mop_leg=GRAMS["mop_leg"] + PADL_G)
HVT = max(NOSE_G, key=NOSE_G.get)                 # the heaviest nose tool
HVN = dict(gripper="nose gripper", scoop="scoop with its finger and servo", mop="chassis mop")[HVT]
heavy_g, heavy_c = mass(robot(nose=HVT) + soft, info, [(bn["bricks"] * r4.MASS["brick"], (0, 0, DZ1 + BT + BD / 2 - FLOOR))])
Lx = ft["FL"][0] - ft["RL"][0]
fshare = 0.5 + heavy_c[0] / Lx
tq_heavy = heavy_g * fshare / 1000 * arm_k / 10
say(f"tools: nose gripper {NOSE_G['gripper']:.1f} g with its MG92B, scoop {NOSE_G['scoop']:.1f} g with its finger and MG92B, chassis mop {NOSE_G['mop']:.1f} g with its pad; duster {LEGT_G['duster']:.1f} g, leg mop {LEGT_G['mop_leg']:.1f} g with their soft parts (prints solid; soft parts ASSUMED {CLOTH_G}, {PADL_G}, {PADC_G} g)")
say(f"heaviest combination ({HVN} + duster + leg mop + full basket): {heavy_g:.0f} g, centre of mass {heavy_c[0]:+.1f} mm ahead of the middle; in a trot the front foot of the pair carries {100*fshare:.0f} %: "
    f"knee {tq_heavy:.2f} kg.cm = {100*tq_heavy/STALL_KNEE:.0f} % of stall (strong servo, ASSUMED M288); the same squatting 10 mm (feet do not move)")

if "pic" in sys.argv:                 # pictures only, no checks
    exec(open(os.path.join(HERE, "mini_xl330_doc.py")).read())
    raise SystemExit
# ---------------------------------------------------------------- drawn stance
body = boxed({n: s[n] for n in BODY})
dock = boxed({f"{n}_docked#{i}": tf(s[n], M) for i, (n, M) in enumerate(tools_docked())})
bodyt = dict(body, **dock)
legs = {k: leg_groups(s, k, DRAWN) for k in SIDES}
bad = leg_self(legs["FL"]) + leg_self(legs["RL"])
for k in SIDES:
    bad += hits(flat(legs[k]), bodyt)
bad += [h for h in hits(bodyt, bodyt) if h.split("/")[0] < h.split("/")[1]]
bad += hits(flat(legs["FL"]), flat(legs["FR"])) + hits(flat(legs["FL"]), flat(legs["RL"])) + hits(flat(legs["RL"]), flat(legs["RR"]))
R["drawn"] = clean(bad)
say(f"clashes, drawn stance (all printed parts, servos, horns, plugs with lead room, screws, boards, pillars, parked duster and leg mop; limit {LIMIT} mm3): {R['drawn'] or 'none'}")
if "stage1" in sys.argv:
    raise SystemExit

# ---------------------------------------------------------------- joint ranges
oth = dict(flat(legs["FR"]), **flat(legs["RL"]))
MOV = ("coxa", "thigh", "shin", "fing")
def pose_hits(side, pose, bodyset, others=None, phi=PHI_REST, held=(), groups=MOV):
    g = leg_groups(s, side, pose, phi, held)
    m = flat(g, groups)
    out = leg_self(g, inside=False) + hits(m, bodyset)
    return out + (hits(m, others) if others else [])
R["hip"] = sweep(lambda t: pose_hits("FL", (t, A0, PSI0), body, oth), SPLAY)
R["hipt"] = sweep(lambda t: pose_hits("FL", (t, A0, PSI0), bodyt, oth), SPLAY)
R["hipr"] = sweep(lambda t: pose_hits("RL", (t, A0, PSI0), bodyt, dict(flat(legs["FL"]), **flat(legs["RR"]))), SPLAY)
R["knee"] = sweep(lambda x: pose_hits("FL", (SPLAY, x, 90.0), bodyt), A0)
R["ankle"] = sweep(lambda x: pose_hits("FL", (SPLAY, 20.0, x), bodyt), PSI0, span=235)
R["anklr"] = sweep(lambda x: pose_hits("RL", (SPLAY, 20.0, x), bodyt), PSI0, span=235)
R["phi"] = sweep(lambda q: pose_hits("FL", DRAWN, bodyt, phi=q) if q > 2.5 else [], 5.0, span=170)
say(f"hip swing (front, solids, 1 deg): {SPLAY-R['hip'][0]:.0f} forward / {R['hip'][1]-SPLAY:.0f} backward of the drawn 45 (stops {R['hip'][2]} / {R['hip'][3]}); with the duster in its holster {R['hipt'][1]-SPLAY:.0f} backward ({R['hipt'][3]}); "
    f"rear leg {SPLAY-R['hipr'][0]:.0f} / {R['hipr'][1]-SPLAY:.0f} ({R['hipr'][2]} / {R['hipr'][3]})")
say(f"knee range: {R['knee'][0]:+.0f} to {R['knee'][1]:+.0f} (stops {R['knee'][2]} / {R['knee'][3]})")
say(f"ankle range: front {R['ankle'][0]:+.0f} to {R['ankle'][1]:+.0f} (stops {R['ankle'][2]} / {R['ankle'][3]}); rear {R['anklr'][0]:+.0f} to {R['anklr'][1]:+.0f} ({R['anklr'][2]} / {R['anklr'][3]})")
say(f"finger: opens to {R['phi'][1]:.0f} deg in the drawn stance (stop {R['phi'][3]}), gap at the tip {(PZ-TIPZ)*math.sin(math.radians(min(90, R['phi'][1]))):.0f} mm; pinch at the tip {MTQ/((PZ-TIPZ)/10)*9.81/3:.1f} N at a third of the MG92B's {MTQ} kg.cm")

# ---------------------------------------------------------------- nose tools, each fitted, in its working stance and in the walking stance
SQ = NTP.SQ
sq = squat_poses(SQ)
legs_sq = {k: leg_groups(s, k, sq[k]) for k in SIDES}
R["squat"] = clean(leg_self(legs_sq["FL"]) + leg_self(legs_sq["RL"]) + sum((hits(flat(legs_sq[k]), bodyt) for k in SIDES), []))
allsq = {n: v for k in SIDES for n, v in flat(legs_sq[k]).items()}
allwk = {n: v for k in SIDES for n, v in flat(legs[k]).items()}
say(f"squat stance (body {SQ:.0f} mm lower, feet where they stand: thigh {sq['FL'][1]:+.0f} deg, shin {sq['FL'][2]-90-sq['FL'][1]:+.0f} deg from plumb): clashes {R['squat'] or 'none'}; belly {ZF0-FLOOR-SQ:.1f} above the floor")
def nose_set(tool, ang=None, extra=()):
    return boxed({f"nose:{n}#{i}": tf(s[n], M) for i, (n, M) in enumerate(nose_items(tool, ang) + list(extra))})
TOOLR = {}
for tool, work in (("gripper", "squat"), ("scoop", "squat"), ("mop", "walk")):
    N = nose_set(tool)
    Nn = {k: v for k, v in N.items() if "lockscrew" not in k}
    rodd = boxed({"lock_driver": tf(NTP.lock_rod(), M_NOSE)})
    r = dict(work=work)
    r["self"] = clean([h for h in hits(N, N) if h.split("/")[0] < h.split("/")[1]])
    r["body"] = clean(hits(N, bodyt))
    r["squat"] = clean(hits(N, allsq))
    r["walk"] = clean(hits(N, allwk))
    r["lock"] = clean(hits(rodd, Nn) + hits(rodd, bodyt) + hits(rodd, allwk))
    zmin = min(v[1][2] for k, v in N.items())
    r["floor_walk"], r["floor_squat"] = zmin - FLOOR, zmin - FLOOR - SQ
    pw = (lambda t_: pose_hits("FL", (t_, A0, PSI0), dict(bodyt, **N), oth))
    ps_ = (lambda t_: pose_hits("FL", (t_, sq["FL"][1], sq["FL"][2]), dict(bodyt, **N), dict(flat(legs_sq["FR"]), **flat(legs_sq["RL"]))))
    r["hip_walk"], r["hip_squat"] = sweep(pw, SPLAY), sweep(ps_, sq["FL"][0])
    r["ok"] = not (r["self"] or r["body"] or r["walk"] or r["lock"] or (work == "squat" and r["squat"])) and r["floor_" + work] > -0.01
    TOOLR[tool] = r
    say(f"nose tool {tool}: fitted on the rail, against tub, lid, boards, basket, parked tools and all four legs: {'no clash' if not (r['self'] or r['body'] or r['squat'] or r['walk']) else [r['self'], r['body'], r['squat'], r['walk']]} (walking and squat); works in the {work} stance; "
        f"lock screw M3x{NTP.lock_len:.0f} and its driver from the front: {r['lock'] or 'reachable'}; lowest point {r['floor_walk']:.1f} above the floor walking, {(str(round(r['floor_squat'], 1)) + ' squatting') if work == 'squat' else 'do NOT squat with it on'}; "
        f"front hip swing left with it on: {SPLAY-r['hip_walk'][0]:.0f} deg forward of the drawn 45 walking (stop {r['hip_walk'][2]}), {sq['FL'][0]-r['hip_squat'][0]:.0f} squatting")
# gripper_chassis: grip, opening, the brick against the robot
GC = NTP.grip_check(r4.brick())
Bk = boxed({"brick_on_floor": tf(NTP.brick_at(r4.brick()), M_NOSE)})
Nop = nose_set("gripper", GC["open"])
GC["brick_robot"] = clean(hits(Bk, allsq) + hits(Bk, bodyt))
GC["open_robot"] = clean(hits(Nop, allsq) + hits(Nop, bodyt) + hits(Nop, allwk))
GC["brick_floor"] = Bk["brick_on_floor"][1][2] - FLOOR - SQ
GC["ok"] = GC["gap_open"] >= 35.0 and not GC["brick_robot"] and not GC["open_robot"] and GC["brick_in_body"] < 0.05 and abs(GC["brick_floor"]) < 0.01
say(f"gripper_chassis: closes on a 2x4 brick lying on the floor {NTP.PX+15+XE-XE:.0f} mm ahead of the rail face, long side fore and aft, in the SQUAT stance: finger at {GC['closed']:+.1f} deg (0 = jaws parallel, 16 mm apart), "
    f"brick clear of the gripper's body and servo ({GC['brick_in_body']:.2f} mm3) and of the robot ({GC['brick_robot'] or 'no clash'}); jaws 2 to 10 mm above the floor")
say(f"    opens to {GC['open']:+.0f} deg = {GC['gap_open']:.1f} mm between the jaw tips (needs 35), shuts to {GC['shut']:+.0f} deg; open jaw against the robot, walking and squat: {GC['open_robot'] or 'no clash'}; "
    f"pinch at the tip {GC['pinch']/3:.1f} N at a third of the MG92B's {MTQ} kg.cm; finger held on the horn side only (no far-side pivot)")
# scoop: lip, and the raking finger sweeping a brick in (squat stance)
sw, swb, sd, sh = NTP.scoop_inside()
lipz = NTP.zbot(nt.SCD) + 0.5 - FLOOR
Ns = nose_set("scoop")
rkp = NTP.rk_pivot()
inv = Tr(-XE, 0, -0.5)                              # chassis -> rail frame
near = lambda lo_, hi_: hi_[0] > XE + rkp[0] - 22 and lo_[0] < XE + rkp[0] + nt.RKL + 3 and hi_[1] > rkp[1] - nt.RKL - 3 and lo_[1] < rkp[1] + 22 and lo_[2] < 0.5 + NTP.zf + 24
fixd = {k: v for k, v in dict(bodyt, **allsq).items() if near(v[1], v[2])}
fix_rail = {k: tf(v[0], inv) for k, v in fixd.items()}
fix_rail.update(tray=NTP.rk_tray(), servo=NTP.rk_servo(), ear_screws=NTP.rk_screws()[0], lock_screw=NTP.lock_screw())
bb_ = r4.brick().val().BoundingBox()
BSZ = (bb_.xlen, bb_.ylen, bb_.zlen)
RK = {(d_, cw_): NTP.rk_sweep(BSZ, d_, crosswise=cw_) for cw_ in (False, True) for d_ in (20.0, 30.0, 40.0)}
RK_END = min(v["a_end"] for v in RK.values())
rk_worst, rk_low = NTP.rk_stroke(fix_rail, RK_END)
Nopen = nose_set("scoop", 0.0)
rk_open = clean(hits(Nopen, bodyt) + hits(Nopen, allsq) + hits(Nopen, allwk))
RK_OK = all(v["inside"] for v in RK.values()) and rk_worst[1] < LIMIT and rk_low > 0.5 and not rk_open
SCOOP_OK = TOOLR["scoop"]["ok"] and RK_OK
say(f"scoop: flat tray {sw:.0f} wide inside at the lip, {nt.SCD-nt.BPX:.0f} deep, floor {nt.RKFT} thick, walls to {nt.RKWH:.0f} mm above the floor (higher at the back), right wall running on {nt.RKF:.0f} mm ahead of the lip as a guide fence; "
    f"underside {lipz-SQ:.1f} mm above the floor in the SQUAT stance, {lipz:.1f} walking; the lip is a 22 deg ramp down to a 0.6 mm edge")
say(f"    raking finger: MG92B shaft down beside the tray's left front corner, pivot {nt.RKA:.1f} mm ahead of the lip and {rkp[1]:.1f} left of the middle; blade {nt.RKL:.0f} mm long, {nt.RKT} thick, {nt.RKZ0} to 13 mm above the floor, hook {nt.RKH:.0f} mm at the tip; "
    f"0 deg = straight ahead (open, reaches {rkp[0]+nt.RKL-nt.SCD:.0f} mm past the lip), -90 deg = across the mouth (the pose it is carried in when empty), on to about {RK_END:.0f} deg in over the tray floor until the object sits against the walls")
for (d_, cw_), v in RK.items():
    say(f"    sweep, squat stance, 2x4 brick (as a {BSZ[0]:.1f} x {BSZ[1]:.1f} x {BSZ[2]:.1f} block) with its middle {d_:.0f} mm ahead of the lip, long side {'across' if cw_ else 'fore and aft'}; block middle (mm ahead of the lip, mm left, lift) at "
        + "; ".join(f"{a_:.0f} deg: ({x_:.0f}, {y_:.0f}, {z_:.1f})" for a_, x_, y_, z_ in v["rows"])
        + f"; held against the walls at {v['a_end']:.0f} deg, far face {-v['end'][0]:.1f} mm behind the lip, y {v['end'][1]:.0f} to {v['end'][2]:.0f} (tray inside +-{nt.SCW-2:.0f}): {'SWEPT IN' if v['inside'] else 'NOT IN'}")
say(f"    whole finger (blade, plate, cap, horn, clamp screws) from 0 to {RK_END:.0f} deg in 5 deg steps against the tray, its servo and screws, the lock screw and every part of tub, lid and legs near it (squat stance): "
    f"{'clear' if rk_worst[1] < LIMIT else 'CLASH with %s, %.1f mm3' % rk_worst}; lowest point {rk_low:.1f} mm above the floor; finger open (0 deg) against the robot, walking and squat: {rk_open or 'no clash'}")
say("    the sweep is kinematic: the block is moved the shortest way out of the blade's path, slides along the fence and walls and rides up the 1.6 mm floor; friction, tipping, turning and thin or round objects are not modelled")
mopz = min(v[1][2] for k, v in nose_set('mop').items() if 'mop_chassis' in k) - FLOOR
MOP_OK = TOOLR["mop"]["ok"] and abs(mopz - NTP.PAD) < 0.01
say(f"mop_chassis: plate {2*nt.MPW:.0f} x {nt.MP1-nt.MP0:.0f} mm, underside {mopz:.1f} mm above the floor in the WALKING stance = the pad's thickness (ASSUMED {NTP.PAD:.0f} mm pressed); pad pressure is set by body height, not computed")

# ---------------------------------------------------------------- can it be assembled: slide every part in along its path, then reach every screw with a driver
def shifted(d, vec, dist):
    v = cq.Vector(*[float(x) for x in np.asarray(vec, float) * dist])
    return boxed({n: cq.Workplane(obj=sol.val().moved(cq.Location(v))) for n, (sol, _, _) in d.items()})

def slide(moving, vec, present, steps=(1.0, 2.5, 5.0, 8.0, 12.0, 18.0, 26.0, 36.0, 50.0)):
    bad = []
    for dist in steps:
        bad += hits(shifted(moving, vec, dist), present)
    return clean(bad)

def rod(a, d, L=45.0, r=1.6):        # driver shaft: from point a along unit d
    k = cq.Workplane("XY").circle(r).extrude(L)
    z, d = np.array([0, 0, 1.0]), np.asarray(d, float)
    ax = np.cross(z, d)
    if np.linalg.norm(ax) > 1e-9:
        k = k.rotate((0, 0, 0), tuple(ax), math.degrees(math.acos(float(np.clip(z @ d, -1, 1)))))
    elif d[2] < 0:
        k = k.rotate((0, 0, 0), (1, 0, 0), 180)
    return k.translate(tuple(float(v) for v in a))

def drive(lst, M, present):          # every screw of lst (part frame, M to chassis): is the space behind its head free for a driver?
    bad = []
    for i, (p, d, g) in enumerate(lst):
        a = mv(M, np.array(p, float)[None])[0]
        dv = M[:3, :3] @ np.array(d, float)
        bad += hits(boxed({f"driver{i}": rod(a - dv * 1.6, -dv)}), present)
    return clean(bad)

m0 = leg_mats(*DRAWN)
G = legs["FL"]
P = lambda *names: {k: v for d in (body, flat(G)) for k, v in d.items() if k.split(":")[-1].split("#")[0] in names}
part = lambda lst, M, name: boxed({name: tf(screws(lst), M)})
ax = lambda M, v: M[:3, :3] @ np.array(v, float)
up = (0, 0, 1.0)
A = []
A.append(("1 hip servo (horn and idler on) drops into its seat from above", slide(P("hip", "d_hip", "p_hip"), up, P("tub", "board", "board2", "pillars")),
          "2 M2 tapping screws from below through the seat", drive(S_FIX[:2], m0["fixed"], P("tub", "hip", "d_hip", "p_hip"))))
A.append(("2 lid goes on from above", slide(P("deck"), up, P("tub", "hip", "d_hip", "p_hip", "board", "board2", "pillars")),
          "2 M2 tapping screws from above into the servo's top", drive(S_FIX[2:], m0["fixed"], P("tub", "deck", "hip", "d_hip", "p_hip"))))
pre3 = dict(P("tub", "deck", "hip", "d_hip", "p_hip", "s_fix"))
A.append(("3 hip bracket slides onto horn and idler from outside, along the leg", slide(P("coxa"), ax(m0["coxa"], (1, 0, 0)), pre3),
          "4 + 4 M2x6 tapping screws into horn (from above) and idler (from below), knee servo not yet in", drive(S_COXA[:8], m0["coxa"], dict(pre3, **P("coxa")))))
pre4 = dict(pre3, **P("coxa"), **part(S_COXA[:8], m0["coxa"], "s_coxa_horn"))
A.append(("4 knee servo (horn and idler on) drops between the cheeks", slide(P("knee", "d_knee", "p_knee"), up, pre4),
          "4 M2 tapping screws through the cheeks, from both sides", drive(S_COXA[8:], m0["coxa"], dict(pre4, **P("knee", "d_knee", "p_knee")))))
A.append(("5 ankle servo (horn and idler on) goes between the thigh's pads, across the thigh", slide(P("ank", "d_ank", "p_ank"), ax(m0["thigh"], up), P("thigh")),
          "4 M2 tapping screws through the pads", drive(S_THIGH[8:], m0["thigh"], P("thigh", "ank", "d_ank", "p_ank"))))
pre6 = dict(pre4, **P("knee", "d_knee", "p_knee", "s_coxa"))
A.append(("6 thigh with its servo slides onto the knee's horn and idler, along the thigh", slide(P("thigh", "ank", "d_ank", "p_ank", "s_thigh"), ax(m0["thigh"], (1, 0, 0)), pre6),
          "4 + 4 M2x6 tapping screws from the two sides", drive(S_THIGH[:8], m0["thigh"], dict(pre6, **P("thigh", "ank", "d_ank", "p_ank")))))
A.append(("7a MG92B goes into the claw shin's head from the shaft side", slide(P("cservo"), ax(m0["shin"], (0, -1, 0)), P("cshin")),
          "2 M2x8 through the ears into nuts", drive(S_CSHIN[8:10], m0["shin"], P("cshin", "cservo"))))
A.append(("7b shoe stretched up over the thumb core until its bead snaps into the core's band (TPU, not a rigid path: checked against the servo only)", slide(P("shoe"), ax(m0["shin"], (0, 0, -1)), P("cservo")),
          "no screw", []))
A.append(("7c finger with the horn in its pocket goes onto the spline along the shaft", slide(P("finger", "fpad", "chorn"), ax(m0["shin"], (0, -1, 0)), P("cshin", "cservo", "shoe")),
          "the horn's own screw", drive(S_FINGER, m0["shin"] @ Rd(PHI_REST), P("cshin", "cservo", "shoe", "finger", "fpad", "chorn"))))
pre8 = dict(pre6, **P("thigh", "ank", "d_ank", "p_ank", "s_thigh"))
A.append(("8 claw shin slides up onto the ankle's horn and idler", slide(P("cshin", "shoe", "cservo", "finger", "fpad", "chorn", "s_finger"), ax(m0["shin"], (0, 0, -1)), pre8),
          "4 + 4 M2x6 tapping screws from the two sides", drive(S_CSHIN[:8], m0["shin"], dict(pre8, **P("cshin", "shoe", "cservo", "finger", "fpad", "chorn")))))
rear = boxed({n: tf(s[n], m0["shin"]) for n in ("shin", "boot")})
A.append(("8r rear shin slides up onto the ankle's horn and idler (checked on the same leg)", slide(rear, ax(m0["shin"], (0, 0, -1)), pre8),
          "4 + 4 M2x6 tapping screws from the two sides", drive(S_SHIN, m0["shin"], dict(pre8, **rear))))
R["asm"] = [(a, b, c_, d) for a, b, c_, d in A]
ctl1 = drive(S_COXA[:4], m0["coxa"], dict(pre4, **P("knee", "d_knee", "p_knee")))
ctl2 = slide(P("hip", "d_hip", "p_hip"), up, P("tub", "deck"))
ASM_OK = not any(b or d for _, b, _, d in A)
say(f"assembly, front left leg, solids moved along each path (1 to 50 mm) and a 3.2 mm driver shaft 45 mm long behind every screw head: {'all clear' if ASM_OK else 'PROBLEMS'}")
for a, b, c_, d in A:
    say(f"    {a}: {b or 'clear'}; {c_}: {d or 'reachable'}")
say(f"    controls (the test must find these): hip horn screws with the knee servo already in: blocked by {ctl1}; hip servo lifted out with the lid on: blocked by {ctl2}")

# ---------------------------------------------------------------- claw: grip, tool in the jaws
GRIP = {}
def held_at(name, z=-TIB + 0.3):     # object against the thumb, long side across the leg; finger closed on it (bisected on solids)
    o, hw = {"brick": (s["brick_r"], 8.0), "small brick": (r4.small_brick(), 8.0), "cap": (r4.cap(), 15.1), "wrapper": (r4.wrapper(), 17.6)}[name]
    M = Tr(hw, 0, z) @ Rz(90.0)
    Pn = tf(o, M)
    f = lambda q: vol(tf(s["fpad"], Rd(q)), Pn) + vol(tf(s["finger"], Rd(q)), Pn) > 0.05
    lo_, hi_ = 0.0, min(120.0, R["phi"][1])
    if f(hi_):
        return None
    for _ in range(12):
        mid = (lo_ + hi_) / 2
        lo_, hi_ = (mid, hi_) if f(mid) else (lo_, mid)
    return M, hi_, vol(s["cshin"], Pn) + vol(s["shoe"], Pn) + vol(s["cservo"], Pn)
for o in ("brick", "small brick", "cap", "wrapper"):
    GRIP[o] = g = held_at(o)
    say(f"    grip {o}: " + ("does not fit between the open jaws" if not g else f"does not fit under the claw's head ({g[2]:.0f} mm3 overlap)" if g[2] > 0.5 else f"finger at {g[1]:.1f} deg, its pad {abs(TOE-g[1]):.0f} deg from parallel to the thumb"))
Mb, phb = GRIP["brick"][:2]
fixc = boxed({n: s[n] for n in ("cshin", "shoe", "cservo", "s_cshin")})
movc = boxed({n: tf(s[n], Rd(PHI_T)) for n in GF["fing"]})
tic = clean(hits(fixc, boxed({"duster": s["duster"]})) + hits(movc, boxed({"duster": s["duster"]})))
tih = clean(hits(fixc, boxed({"mop_leg": s["mop_leg"]})) + hits(movc, boxed({"mop_leg": s["mop_leg"]})))
nol = {k: v for k, v in bodyt.items() if "duster_docked" not in k}
HELD = {}
for tname in ("duster", "mop_leg"):
    HELD[tname] = clean(pose_hits("FL", DRAWN, nol, oth, phi=PHI_T, held=[(tname, np.eye(4))]))
    for tool in NOSE:
        HELD[tname] += clean(hits(flat(leg_groups(s, "FL", DRAWN, PHI_T, [(tname, np.eye(4))]), ("fing",)), nose_set(tool)))
du_lo, du_hi = bb(s["duster"])
ml_lo, ml_hi = bb(s["mop_leg"])
say(f"tool held in the claw (finger at {PHI_T:.0f} deg; the leg mop is checked as its left-hand mirror image): duster against the claw {tic or 'no clash'}; leg mop against the claw {tih or 'no clash'}; "
    f"held in the drawn stance against the robot and each nose tool: duster {HELD['duster'] or 'no clash'}, leg mop {HELD['mop_leg'] or 'no clash'}")
say(f"    duster: paddle {DU1-DU0:.0f} x 15.5 x 2.8 mm with three 2.6 x 10.5 slots, reaches {-du_lo[1]-JW:.0f} mm beyond the claw's side ({-du_lo[1]-JW+24:.0f} with the strip's tail), underside {du_lo[2]+TIB:.1f} above the floor when the foot stands")
say(f"    leg mop: plate {22:.0f} x {MPY1-MPY0:.0f} mm, underside {ml_lo[2]+TIB:.1f} above the sole plane = the pad's thickness (ASSUMED {PAD_T:.0f} mm pressed), so pad and sole touch the floor together")

# ---------------------------------------------------------------- pick to basket
PICK = [(45.0, A0, PSI0), (45.0, 25.0, 80.0), (42.0, 60.0, 60.0), (38.0, 85.0, 30.0), (35.0, 92.0, 0.0), (33.0, 91.0, -35.0), (33.0, 90.0, -65.0), (33.0, 90.0, -85.0)]
DROP = PICK[-1]
SHIFT = (-15.0, -21.0)
st = stand(SHIFT)
S1 = Tr(SHIFT[0], SHIFT[1], 0)
stay = ("FR", "RL", "RR")
feet = [(sole(k, st[k])[0], sole(k, st[k])[1]) for k in stay]
others = {}
for k in stay:
    others.update(flat(leg_groups(s, k, st[k])))
seq = []
for p, q in zip(PICK, PICK[1:]):
    seq += [tuple(np.array(p) + (np.array(q) - np.array(p)) * t) for t in (0.0, 0.5)]
seq.append(PICK[-1])
def reactions(cxy, f3):
    A_ = np.vstack([np.array(f3)[:, 0], np.array(f3)[:, 1], np.ones(3)])
    return np.linalg.solve(A_, np.array([cxy[0], cxy[1], 1.0]))
res = []
for p in seq:
    h = pose_hits("FL", p, bodyt, others, phi=phb, held=[("brick_r", Mb)])
    items = [(n, np.eye(4)) for n in BODY] + leg_items("FL", p, phi=phb, held=[("brick_r", Mb)]) + [q for k in stay for q in leg_items(k, st[k])] + tools_docked()
    row = dict(pose=[round(float(v), 1) for v in p], bad=clean(h))
    for tag, ld in (("empty", []), ("full", [(bn["bricks"] * 2.3, (0, 0, DZ1 + BT + BD / 2))])):
        g_, cm = mass(items, info, ld)
        rr = reactions(cm, feet)
        kt, at_ = [], []
        for w, k in zip(rr, stay):
            mk = leg_mats(*st[k])
            fo, an = (mk["shin"] @ np.array([SX if k[0] == "F" else 0.0, 0, -TIB, 1.0]))[:3], (mk["shin"] @ np.array([0, 0, 0, 1.0]))[:3]
            kt.append(g_ / 1000 * w * abs(math.hypot(fo[0] - XH, fo[1] - YH) - XK) / 10)
            at_.append(g_ / 1000 * w * math.hypot(fo[0] - an[0], fo[1] - an[1]) / 10)
        row[tag] = dict(margin=r4.balance_margin(cm, feet), knee=max(kt), ankle=max(at_))
    res.append(row)
msh = leg_mats(*DROP)["shin"]
op = 0
for q in range(int(phb) + 2, 100, 2):
    f = boxed({n: tf(s[n], msh @ Rd(q)) for n in GF["fing"]})
    if hits(f, bodyt) or pose_hits("FL", DROP, bodyt, others, phi=q, groups=("fing",)):
        break
    op = q
B0 = tf(s["brick_r"], msh @ Mb)
lob, hib = bb(B0)
cen = (lob + hib) / 2
inside = abs(cen[0]) + (hib[0] - lob[0]) / 2 < BL / 2 and abs(cen[1]) + (hib[1] - lob[1]) / 2 < BWI / 2
gd = leg_groups(s, "FL", DROP, phi=op)
fb = []
for dz in range(2, 80, 3):
    b_ = boxed({"brick": B0.translate((0, 0, -dz))})
    if b_["brick"][1][2] < DZ1 + BT:
        break
    fb += hits(b_, flat(gd)) + hits(b_, body)
nb = [(r_["pose"], r_["bad"]) for r_ in res if r_["bad"]]
PICK_OK = not nb and inside and not fb
say(f"pick to basket: front left claw, brick; body shifted {abs(SHIFT[0]):.0f} back and {abs(SHIFT[1]):.0f} sideways; {len(res)} poses floor to basket, clashes: {nb or 'none'}")
for tag in ("empty", "full"):
    say(f"    {tag} basket: balance margin {min(r_[tag]['margin'] for r_ in res):.1f} to {max(r_[tag]['margin'] for r_ in res):.1f} mm; worst of the three standing legs: knee {max(r_[tag]['knee'] for r_ in res):.2f} kg.cm ({100*max(r_[tag]['knee'] for r_ in res)/STALL_KNEE:.0f} % of stall), "
        f"ankle {max(r_[tag]['ankle'] for r_ in res):.2f} kg.cm ({100*max(r_[tag]['ankle'] for r_ in res)/STALL_M077:.0f} % of the M077's stall)")
say(f"    drop: finger opens to {op} deg above the basket; brick centre at ({cen[0]:.0f}, {cen[1]:.0f}), {lob[2]-DZ1-BT:.0f} mm above the basket floor, whole brick inside the rim: {inside}; the falling brick touches: {clean(fb) or 'nothing'}")
# the lifted leg's own joints, holding the leg out level with a brick (worst case of the path, by statics on the drawn masses)
leg_g = lambda names: sum(GRAMS[n] for n in names)
m_sh = leg_g(GF["shin"]) + leg_g(GF["fing"]) + 2.3
tq_lift_a = m_sh / 1000 * (TIB * 0.45) / 10
tq_lift_k = (m_sh * (FEM + TIB * 0.45) + leg_g(GF["thigh"]) * FEM * 0.7) / 1000 / 10
say(f"    lifted leg held out level (worst case, shin's centre taken at 45 % of its length): ankle {tq_lift_a:.2f} kg.cm = {100*tq_lift_a/STALL_M077:.0f} % of the M077's stall; knee {tq_lift_k:.2f} = {100*tq_lift_k/STALL_KNEE:.0f} % of stall")

# ---------------------------------------------------------------- tool swap
stp = math.degrees(1.0 / RT)
pose_d = lambda t: (t, AD, 90.0 + AD)
a0 = np.array([XK + FEM * math.cos(math.radians(AD)), KZ + FEM * math.sin(math.radians(AD))])
LIFT = dict(duster=0.0, mop_leg=0.0)              # both tools lie low beside the claw: the open claw swings away over them without lifting
def swap_check(tname):               # the left claw parks `tname` in the left holster (the leg mop is the mirror image of this on the right)
    tl = [(tname, np.eye(4))]
    nb_ = {k: v for k, v in bodyt.items() if "duster_docked" not in k}
    dk = dict(nb_, **boxed({f"{tname}_docked#L": tf(s[tname], M_dock())}))
    rows = [(mm, clean(pose_hits("FL", pose_d(THD - mm * stp), nb_, others, phi=PHI_T, held=tl))) for mm in range(15, -1, -1)]
    appr = []
    for t in np.linspace(0, 1, 7)[:-1]:
        p = tuple(np.array((60.0, AD, 90.0 + AD)) * (1 - t) + np.array(pose_d(THD - 15 * stp)) * t)
        appr.append(([round(float(v)) for v in p], clean(pose_hits("FL", p, nb_, others, phi=PHI_T, held=tl))))
    leave = []
    lf = LIFT[tname]
    seq_ = [(30, 0, 0, 0), (55, 0, 0, 0), (75, -1.5, 0, 0), (75, -3.0, 0, 0), (75, -4.5, 0, 0)] + [(75, -4.5, 0, lf * f_) for f_ in ((0.25, 0.5, 0.75, 1.0) if lf else ())] + [(75, -4.5, d_, lf) for d_ in (8, 16, 26, 40, 60)]
    for phi, dr, dth, dz in seq_:
        tg = a0 + [dr, -TIB + dz]
        r_, z_ = tg[0] - XK, tg[1] - KZ
        d_ = math.hypot(r_, z_)
        al = math.atan2(z_, r_) + math.acos((FEM ** 2 + d_ ** 2 - TIB ** 2) / (2 * FEM * d_))
        v = math.atan2(z_ - FEM * math.sin(al), r_ - FEM * math.cos(al))
        al = math.degrees(al)
        p = (THD - dth, al, al + 90.0 - (math.degrees(v) + 90.0))
        leave.append(([round(float(q), 1) for q in p], [phi, dr, dth, dz], clean(pose_hits("FL", p, dk, others, phi=phi))))
    parked = clean(hits(boxed({f"{tname}_docked#L": tf(s[tname], M_dock())}), dict(nb_, **allwk)))
    return rows, appr, leave, parked
SW = {n: swap_check(n) for n in ("duster", "mop_leg")}
errs = []
for ea in (-1, 0, 1):
    for ep in (-1, 0, 1):
        D = np.linalg.inv(M_shin(AD, 90.0 + AD)) @ M_shin(AD + ea, 90.0 + AD + ep)
        for z in (HT0 + 0.6, HT1 - 0.6):
            q = D @ np.array([TX, TON1, z, 1.0]) - np.array([TX, TON1, z, 1.0])
            errs.append((abs(q[0]), abs(q[2])))
ex, ez = max(e[0] for e in errs), max(e[1] for e in errs)
SWAP_OK = not (tic or tih or any(x_[-1] for v in SW.values() for part_ in v[:3] for x_ in part_) or any(v[3] for v in SW.values()))
say(f"tool swap (duster and leg mop park themselves): {'works on solids' if SWAP_OK else 'PARTLY'}: the hip turns the held tool into an arc slot (radius {RT:.0f} mm round the hip axis) at hip {THD:.0f}, thigh {AD:.0f}, shin plumb; the claw opens to 75 deg, the thumb backs off 4.5 mm, the hip swings forward")
for n_, (rows, appr, leave, parked) in SW.items():
    say(f"    {n_}{' (as its left-hand mirror image)' if n_ == 'mop_leg' else ''}: last 15 mm in 1 mm steps: {[r_ for r_ in rows if r_[1]] or 'no clash'}; approach: {[r_ for r_ in appr if r_[1]] or 'clear'}; leaving: {[r_ for r_ in leave if r_[2]] or 'clear'}; parked against the robot standing: {parked or 'no clash'}")
say("    NOT self-swapped: the three nose tools (gripper_chassis, scoop, mop_chassis) are changed by hand, one M3 each; the basket lifts off by hand; the leg grippers are the legs themselves")
say(f"    alignment: exact with perfect joints (arc slot); with knee and ankle each 1 deg off: up to {ex:.1f} mm in and out, {ez:.1f} mm up and down, against a mouth of {LEAD+FIT:.1f} mm and a slot of +-{FIT}: {'inside the lead-in' if max(ex, ez) < LEAD + FIT else 'OUTSIDE the lead-in'}")

CHECKS = dict(step=STEPOK, stance=not R["drawn"], squat=not R["squat"], assembly=ASM_OK, pick=PICK_OK, swap=SWAP_OK, gripper_chassis=TOOLR["gripper"]["ok"] and GC["ok"], scoop=SCOOP_OK, mop_chassis=MOP_OK,
              leg_tools_held=not (HELD["duster"] or HELD["mop_leg"]))
say("SUMMARY: " + ", ".join(f"{k} {'ok' if v else 'FAILED'}" for k, v in CHECKS.items()))
json.dump(dict(R=R, log=LOG, checks=CHECKS), open(os.path.join(TMP, "mini_xl330_check.json"), "w"), default=str, indent=1)
exec(open(os.path.join(HERE, "mini_xl330_doc.py")).read())
