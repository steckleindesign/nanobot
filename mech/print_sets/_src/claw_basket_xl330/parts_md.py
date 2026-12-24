"""PARTS.md for claw_basket_xl330. Called by claw_basket_xl330.py with its module and its numbers."""
import os
import kit


def write(m, N):
    b = m.b
    R = N["R"]
    rows = []
    for fname, n, hand, k, mat, g, d, t, where in N["rows"]:
        what, how = m.WHAT[n]
        if hand:
            where_ = {"L": "front left and rear right legs", "R": "front right and rear left legs"} if n in ("coxa", "link") else \
                {"L": "rear right leg", "R": "rear left leg"} if n == "shin" else {"L": "front left leg", "R": "front right leg"}
            what += f" ({'as drawn in the base' if hand == 'L' else 'mirror image'}: {where_[hand]})"
        rows.append((f"{fname}.step", k, "TPU 95A" if mat == "TPU" else "PA12 nylon", what, how, f"{d[0]:.0f} x {d[1]:.0f} x {d[2]:.0f}", f"{g:.1f}", f"{t:.1f}" if where else "over 2.6"))
    cl, hk, mg = R["claw leg"], R["rear leg with the duster"], R["rear leg with the leg mop"]
    T6, C, G6 = m.T6, m.CFG, m.G6
    fit, tq = N["fit"], N["tq"]
    hipr = lambda t: f"{R['hip ' + t][0]:+.0f} to {R['hip ' + t][1]:+.0f}"
    rng = lambda r: f"hip {r[0][0]:+.0f} to {r[0][1]:+.0f} deg (drawn {b.SPLAY:.0f}), knee {r[1][0]:+.0f} to {r[1][1]:+.0f}, ankle {r[2][0]:+.0f} to {r[2][1]:+.0f}"
    ok = not N["fails"]
    L = []
    A = L.append
    A(f"# {m.NAME}: printed parts for the claw + lift-off basket robot, XL330-size servos\n")
    A(f"Written by `_src/{m.NAME}/{m.NAME}.py` on the shared base `_src/base_xl330/`; every number below was computed by that script on 2026-12-24. Nothing here has been printed or fitted.")
    A(f"Checks: **{'all passed' if ok else 'FAILED: ' + '; '.join(N['fails'])}**.\n")
    A("## Printed parts\n")
    A(kit.md_table(("file", "qty", "material", "what it is", "print orientation", "size mm", "g each", "thinnest section mm"), rows))
    A(f"\n{len(rows)} STEP files, {N['pieces']} printed pieces. Nylon {N['g_nylon']:.0f} g, TPU {N['g_tpu']:.0f} g, solid (the six tool files are {N['g_tools']:.0f} g of that).")
    A("`_L` is the hand drawn in the base, `_R` its mirror image; the table says which legs each goes on. Every part is at least 2 mm in each direction and 10 mm long.")
    A("\"Thinnest section\" is measured on the mesh between opposite faces (walls, webs, rings round holes and nut pockets; sampling error about 0.1 mm); limit 1.6 mm, 1.2 mm for tools.")
    A("The base's own parts had thinner places (0.2 to 1.3 mm round screw holes, bosses and one web); `fixes.py` lists each one and what was added. The files here are the corrected parts.\n")
    A("## Screws, nuts and bought parts\n")
    A(kit.md_table(("item", "qty", "where"), [
        ("M2 x 6 tapping (PHS, ROBOTIS)", 48, "horn side of every joint: 4 per joint, 12 joints, through a 3 mm plate"),
        ("M2 x 8 tapping", 48, "idler side of every joint: 4 per joint, through plate and boss"),
        ("M2 x 10 tapping", 32, "servo cases: 2 per hip (from below), 4 per knee (through the cradle walls), 2 per ankle (horn side)"),
        ("M2 x 12 tapping", 8, "ankle servo cases, idler side: 2 per leg"),
        ("M2 x 10 machine + M2 nut", 4, "micro servo ears, 2 per claw (loose nut under the ear, reached through the open pocket)"),
        ("M2 x 8 machine + M2 nut", 2, "claw caps (nut in a slot beside the thumb)"),
        ("M3 x 10 countersunk + M3 nut", 4, "deck (nuts in the tub's side slots)"),
        ("M3 x 8", 4, "from under the belly through the posts and the main board into the standoffs"),
        ("M3 x 6", 4, "second board onto the standoffs"),
        ("M3 hex standoff 22 mm, female-female", 4, "between the boards"),
        ("M3 x 10 button head + M3 nyloc nut", 2, "handle pivots (nut in the hex pocket of the handle's eye, left a little loose)"),
        ("M3 x 14 + M3 nut", 1, "nose tool lock (nut in the nose's slot); the three nose tools share it"),
        ("M3 x 12 + M3 nut", 2, "duster and leg mop locks (nut in each rear shin's slot)"),
        ("M2 x 8 machine + M2 nut", 2, "chassis gripper: micro servo's ears, screw from below, loose nut on top of the plate"),
        ("micro servo's own single-arm horn and horn screw", 1, "chassis gripper jaw"),
        ("M2 x 8 machine + M2 nut", 2, "scoop: finger servo's ears, screw from below, loose nut on top of the plate"),
        ("micro servo's own single-arm horn and horn screw", 1, "scoop finger"),
        ("microfibre cloth strip about 22 x 150 mm", 1, "duster: woven through the three slots, folded back over the tip"),
        (f"hook-and-loop tape + microfibre pad, {2 * C.MW:.0f} x {C.MD:.0f} mm", 1, f"chassis mop; pad and tape together taken as {C.PAD:.0f} mm thick"),
        (f"hook-and-loop tape + microfibre pad, {2 * C.MLW:.0f} x {C.MLX1 - max(C.SXR + 0.5, C.BOOT_R + 1.5):.0f} mm", 1, "leg mop"),
        ("ROBOTIS X330 idler set (idler horn, cap, M2.6 x 6)", 12, "ASSUMED fitted to every servo"),
        ("glue for TPU", "-", "finger pads; shoes if loose")]))
    A("\n## Servos\n")
    A("- 12 x Dynamixel XL330 size: 8 x XL330-M077 (hips, ankles), 4 strong ones at the knees (taken as XL330-M288, 5.3 kg.cm stall; an XC330-M288 fits the same cradle). One 5 V TTL bus.")
    A("- 4 x MG92B / MG90S micro servo: one per front claw, one in the chassis gripper, one for the scoop's finger (gripper and scoop are never on the nose together, so three are plugged in at a time). PWM, one 3-wire lead each to the board (a third PWM output is ASSUMED free).\n")
    A("## Lead ways (the base's, unchanged)\n")
    A("- Hip: bay-side header, plug in from below through the notch in the pocket floor, through the window in the bay end wall.")
    A(f"- Knee: from the board out of the bay between the two hips, up through the deck hole at X = +-{b.LEADX:.0f} (the basket ends {b.LEADX - 4.0 - m.HX:.0f} mm short of it), free loop to the notch in the cradle's tail.")
    A("- Ankle: knee servo's upper header, over the thigh's cross bar (slot), to the foot servo's upper header.")
    A("- Claw servo: notch at the outer end of housing and cap, then along the ankle lead's path to the board.")
    A("- Chassis gripper servo (drawn as a solid and clash-checked, cradles swept over it): out of the case end, back to the clip on the right side of the rail block, up, over the nose to the centre line, back along the deck to the front lead hole and down to the board. Unplug it at the board to change the nose tool.\n")
    A("## Assembly order\n")
    for i, t in enumerate((
            "Hip servos (idler sets on) down into the tub pockets, 2 x M2 x 10 each from below; plug each lead from below and pass it into the bay.",
            "Hip bracket (coxa) slid on from outside over horn and idler: 4 x M2 x 6 from above (heads sink under the knee servo), 4 x M2 x 8 from below. Do this before the knee servo goes in.",
            "Knee servo (horn, idler, both leads plugged) down into the cradle; 4 x M2 x 10 through the cradle walls.",
            "Thigh (link) slid on along its own line; 4 x M2 x 6 + 4 x M2 x 8. Foot servo down between the pads; 2 x M2 x 10 + 2 x M2 x 12.",
            "Rear legs: shin pushed up over the ankle discs, 4 + 4 screws, boot on.",
            "Front legs, on the bench first: horn into the finger, finger sideways into the cheek, THEN the micro servo in from the open side, horn screw through the journal, ear screws and nuts, cap. Pads glued, shoe on. Then the claw shin onto the ankle discs.",
            "Main board on its posts (M3 x 8 from below into the standoffs), second board (M3 x 6), leads, deck (4 x M3 x 10 countersunk).",
            "Basket: lower the handle into the rim, M3 x 10 button heads from outside into the nyloc nuts in the eyes. Lower the basket onto the deck; its spigot drops into the deck's window.",
            "Scoop, on the bench: micro servo pushed up into the plate at the front of the tray's left wall, 2 x M2 x 8 from below, nuts on top; horn on the spline pointing straight ahead with the servo at its open end; finger up onto the horn, horn screw from below; lead back to the clip.",
            "Chassis gripper, on the bench: micro servo pushed up into the plate from below (shaft down), 2 x M2 x 8 from below through the ears, nuts on top; horn on the spline, arm forward; moving jaw up onto the horn, horn screw from below.",
            "Tools, by hand: ONE nose tool (chassis gripper, scoop or chassis mop) down the nose rail onto its stop, M3 x 14 from the front; duster and leg mop onto the two rear shin rails, M3 x 12 each. Cloth through the duster's slots; hook-and-loop on both pad plates.")):
        A(f"{i + 1}. {t}")
    rk = R["rake"]
    okk = [t for t, v in rk.items() if v["inside"] and not v["bad"] and v["jam"] is None]
    nok = [t for t in rk if t not in okk]
    rake_txt = ("Brick sweep (plan-view push, no friction or turning, then solids at seven angles): swept wholly behind the lip for a 2x4 brick " + "; ".join(okk) + "."
                + (" NOT swept in: " + "; ".join(nok) + " (the blade cannot get behind it: it is pushed aside)." if nok else ""))
    A("\n## Tools\n")
    A("Exactly the six starting tools of 2026-12-24. All are fitted BY HAND with one M3 each; the robot cannot change a tool by itself (none of the five clip-on tools can be self-swapped; the claws are part of the legs). Nose tools share the one nose rail, one at a time.\n")
    A(kit.md_table(("tool", "files", "where it mounts", "how fitted", "what was checked"), [
        ("gripper_leg (x 2)", "cshin, cap, finger, tpu_shoe, tpu_fpad (L and R)", "both front legs: the claw shin is the leg's shin", "part of the leg; its own micro servo in the shin's head",
         f"finger opens {R['finger'][0]:.0f} deg against its own claw, {R['finger'][1]:.0f} deg in the drawn stance; shut on the pad; assembly and drivers (base proofs)"),
        ("gripper_chassis", "tool_gripper_body, tool_gripper_jaw", "nose rail", "slides down the rail, M3 x 14 from the front; micro servo hangs shaft down under the plate, lead in the clip",
         f"jaws {R['jaw_z'][0]:.1f} to {R['jaw_z'][1]:.1f} mm above the floor with the robot STANDING as drawn (no crouch needed); open {R['open']:.0f} mm at the tips at {T6.PHI_OPEN:.0f} deg; a 2x4 brick lying on the floor lengthwise ahead of the nose fits between the shut jaws ({T6.GAP} mm gap on its 15.8 mm width, {R['grip_len']:.0f} mm of its length held) with no clash; jaw swept 0 to {T6.PHI_OPEN:.0f} deg; servo and jaw assembly; ear, horn and lock drivers"),
        ("scoop", "tool_scoop_tray, tool_scoop_finger", "nose rail", "tray slides down the rail, M3 x 14 from the front; micro servo pushed up into the plate at the end of the tray's left wall (shaft down, 2 x M2 x 8 from below, nuts on top); finger on the servo's own horn (2 mm recess, horn screw from below); lead in the clip on the block's left side",
         f"tray lip underside {T6.LIP_Z:.0f} mm above the floor standing, blunt {T6.LIP_F} mm edge, ramp behind it, walls {C.SCH:.0f} mm, mouth {2 * C.SCW - T6.WALL_T - T6.RAIL_W:.0f} mm, about {R['scoop_ml']:.0f} ml. Finger: axis {C.SPX:.0f} mm ahead of the lip, blade {C.SFL:.0f} mm, {T6.FZ} to {T6.FZ + T6.FH} mm above the floor; stroke 0 (open, straight ahead) over 90 (across the mouth, behind the object) to {T6.S_CLOSE:.0f} deg (shut over the lip). Swept in 5 deg steps with solids: clear of tray, servo, lead, floor, nose, basket and the four standing legs. " + rake_txt + f" Front hip with the scoop on: {hipr('scoop')} deg"),
        ("basket", "basket, handle", "on the deck, spigot in the deck's window", "lowered on, lifted off by its handle; no screw", "cradle sweep, handle swing, lift-off (below)"),
        ("duster", "tool_duster", "a rear shin rail (drawn: rear left)", "slides onto the rail, M3 x 12 from outside; bought cloth strip through three slots",
         f"reaches {R['duster_reach']:.0f} mm beyond the foot, {R['duster_z']:.0f} mm above the floor standing; no clash standing; full rear leg ranges kept; slide-on and driver"),
        ("mop_chassis", "tool_mop_chassis", "nose rail", "slides down the rail, M3 x 14 from the front; bought pad on hook-and-loop",
         f"{2 * C.MW:.0f} x {C.MD:.0f} mm plate {C.PAD:.0f} mm above the floor standing, so a {C.PAD:.0f} mm pad lies on the floor; no clash standing; front hip then swings {hipr('mop')} deg"),
        ("mop_leg", "tool_mop_leg", "a rear shin rail (drawn: rear right)", "slides onto the rail, M3 x 12 from outside; bought pad on hook-and-loop",
         f"{2 * C.MLW:.0f} x {C.MLX1 - max(C.SXR + 0.5, C.BOOT_R + 1.5):.0f} mm plate beside the foot, pad face level with the sole when the shin is plumb; no clash standing; full rear leg ranges kept; slide-on and driver")]))
    A(f"\nFitted weight (printed + bought): " + ", ".join(f"{n} {v:.0f} g" for n, v in fit.items()) + ".")
    A("\n## Headline numbers\n")
    s, s2 = N["size"], N["size2"]
    A(f"- Standing size: {s2[0]:.0f} x {s2[1]:.0f} x {N['top']:.0f} mm without clip-on tools; {s[0]:.0f} x {s[1]:.0f} mm in plan with chassis gripper, duster and leg mop. Belly {b.ZF0 - b.FLOOR:.0f} mm above the floor.")
    A(f"- Mass without battery: {N['bare']:.0f} g bare (prints {N['g_nylon'] + N['g_tpu'] - N['g_tools']:.0f} solid, 12 servos {12 * b.SERVO_G:.0f}, 2 micro servos {2 * b.MICRO_G:.0f}, boards {m.BOARDS_G:.0f} ASSUMED, screws, standoffs, idlers and leads {m.FIX_G:.0f} ASSUMED); "
      f"{N['mass']:.0f} g with the heaviest tools on ({N['nose_heavy']}, duster, leg mop); {N['full']:.0f} g with the basket full as well.")
    A(f"- Basket: {N['cav']:.0f} ml, {N['nbr']} LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml); inside {2 * (m.HX - m.WT):.0f} x {2 * (m.HW - m.WT):.0f} mm less the four scallops, {m.RIM - m.Z_SEAT - m.WT:.1f} deep; rim {m.RIM - b.FLOOR:.0f} mm above the floor, level with the top of the legs; lifts straight off by its handle.")
    A(f"- Knee torque standing in a trot (two feet down), front knee: {tq['bare'][0]:.2f} kg.cm bare, {tq['tools'][0]:.2f} with the heaviest tools, {tq['full'][0]:.2f} with the basket full as well, against {b.RATED_KNEE} kg.cm stall (XL330-M288): {100 * tq['full'][0] / b.RATED_KNEE:.0f} %, under half. "
      f"The nose tool hangs {R['xt']:.0f} mm ahead of the centre, the front feet are at {R['fxw']:.0f}: {100 * R['share']:.0f} % of its weight is put on one front foot (lever rule about the diagonal foot), the rest of the robot is halved. The tools cost {tq['tools'][0] - tq['bare'][0]:.2f} kg.cm.")
    A(f"- Ankle torque in the same stance: {tq['full'][1]:.2f} kg.cm on the claw's sole against {b.RATED_M077} (XL330-M077): {100 * tq['full'][1] / b.RATED_M077:.0f} %. The shin is plumb.")
    A(f"- Clear joint ranges with basket and tools on (solids, servos, lead keep-outs and screw heads included, 1 deg): front claw leg with the chassis gripper on the nose {rng(cl)}; rear leg with the duster {rng(hk)}; with the leg mop {rng(mg)}.")
    A(f"  Front hip with the scoop on the nose: {hipr('scoop')} deg (the finger meets the scoop); with the chassis mop: {hipr('mop')} deg. Backward it stops at: {', '.join(cl[0][3]) or 'nothing'}.")
    A(f"  With the scoop on, the claw's sole at its forward stop is at X {R['foot scoop'][0]:.0f}, Y {R['foot scoop'][1]:.0f}; the scoop's mouth is at X {b.NX + 7.0 + C.SCD:.0f}, half width {C.SCW:.0f}: in the drawn knee and ankle pose a claw does NOT reach across the mouth; the walk pushes things in.")
    A(f"- Finger opens {R['finger'][0]:.0f} deg against its own claw, {R['finger'][1]:.0f} deg in the drawn stance.\n")
    A("## Changes from the concept (r4_claw_basket)\n")
    A(f"- Everything is resized for the XL330 base: hips at X +-{b.XH:.1f}, Y +-{b.YH:.0f}; basket {2 * m.HX:.0f} x {2 * m.HW:.0f} mm (concept 112 x 88), scallops {m.RSW} mm round the hip axes (cradle sweep 24.8).")
    A(f"- Basket wall and floor 2.0 mm (concept 1.6), ribs between slots 3 mm, rim raised 3 mm above the knee servos' tops to the level of the lead loops, so the robot is no taller.")
    A("- Handle: eyes 10 mm with a hex pocket for an M3 nyloc nut (concept: loose nut); bar 4.5 x 6 mm.")
    A("- Tools (2026-12-24): the concept's blade, pod, hook and magnet foot are replaced by the six starting tools (`tools6.py`); the nose and rear shin rails and their locks are unchanged. The claw rails stay on the claw shins, unused.")
    A("- Base parts corrected for thin sections (see `fixes.py`): post collars in the tub, larger horn / idler bosses, lugs round the foot servo's case screws, thicker housing wall on the claw shin, 2 mm finger pad, 2.05 mm shoe; lid tabs enlarged round the two side countersinks (wall probe findings of 2026-12-24).\n")
    A("## Assumed, checked, not checked\n")
    A("ASSUMED: everything the base README lists (idler sets on all 12 servos, usable thread depth in the case, knee servo = XL330-M288, MG92B horn fit in the finger, board connector positions, EH plug turning in the 5 mm gap); boards 60 g; fixings and leads 35 g; TPU pads glued; chassis gripper: horn arm's near face 4.3 mm above the servo's case top and a single-arm horn 5 x 13.5 x 2 mm (as the base's claw assumes), horn, screws and lead 4 g; pad with hook-and-loop 4 mm thick; cloth 3 g, pads 4 and 2 g; the soft duster is drawn as a placeholder block.\n")
    A("CHECKED by the script:")
    A(f"- every STEP re-imported: one valid solid, volume as built ({len(rows)} files): {'all good' if N['okall'] else 'FAILED'}")
    A("- size rule (2 x 2 x 10 mm) and thinnest section of every part (table above)")
    A("- whole robot in the drawn stance, every solid against every other (printed parts, servos, horns, lead keep-outs, screw heads, boards, standoffs, basket, handle, pivot screws, chassis gripper with servo, lead and a gripped brick, duster with cloth, leg mop with pad); scoop (tray, finger, servo, lead) and chassis mop each against that robot; the scoop finger's stroke and brick sweep (Tools table)")
    A("- basket clear of the deck's lead holes; knee cradles swept -10..160 deg against the basket; handle swung 0..90 deg; basket lifted off 0.5..60 mm with the handle up")
    A("- joint ranges above; finger shut on the pad")
    A("- assembly, by moving solids along their paths: hip servo into its pocket, bracket onto horn and idler, knee servo into the cradle, thigh onto the knee, foot servo into the thigh, both shins onto the ankle, finger into the cheek, micro servo into its pocket (the base's eight proofs, re-run with the corrected parts); handle into the rim, basket onto the deck, each nose tool down the nose rail with the robot standing, micro servo and jaw into the chassis gripper, duster / leg mop onto their rails")
    for n in ("duster", "mop_leg"):
        lo, hi = R[f"slide {n} from below"], R[f"slide {n} from above"]
        say = lambda r: ("blocked by the printed shin" if r[0] else "free") + ("" if not r[1] else ", TPU in the way")
        A(f"  - {n}: from below {say(lo)}; from above {say(hi)}")
    A("- driver path (3.2 mm shaft, 45 mm long) on every screw of one leg and the chassis (the base's nine sets), the handle pivots, the three nose tool locks and the two shin tool locks with the robot standing, the chassis gripper's ear and horn screws on the bench\n")
    A("NOT checked: strength and stiffness (the nose tools hang 37 mm below the rail on a 4.5 x 18 mm strut); whether the mop pads stay on the floor while the body bobs in a walk (the plates are rigid; only the pad gives); grip force and friction of the bare nylon jaws on a brick; the scoop finger on a real brick (the sweep is a plan-view push without friction, turning or tipping; a brick lying lengthwise further out than the blade reaches behind is pushed aside; the blade passes 1.5 mm over the tray floor and 3.5 mm over the ground, so flat things slip under it); the 35 mm bridge and the wall that carry the finger's servo 60 mm ahead of the lip (no strength check; it is the first thing to hit an obstacle); the scoop servo's lead hangs free from the servo back to the rail block; the duster in use; print tolerances (fits are drawn with 0.25 to 0.4 mm clearance); the lead loops themselves (only keep-outs at the plugs and over the deck holes); legs against each other in the hip sweep beyond the neighbours' drawn stance; picking, balance and brick packing (the concept's searches were not re-run for this size); whether a loaded basket stays put on a tilted robot (gravity and a 2.3 mm spigot hold it).")
    open(os.path.join(m.OUT, "PARTS.md"), "w").write("\n".join(L) + "\n")
    print("PARTS.md written", flush=True)
