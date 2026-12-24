"""assembly.png and PARTS.md for the print set side_holsters_lx16a. Called by side_holsters_lx16a.py after the export."""
import os, math
import numpy as np
from PIL import Image, ImageDraw
import parts as P
from parts import lc, rsh, sk, Tr, Rz, FLOOR, SPLAY, mv
import side_holsters_lx16a as main
tool6 = P.tool6

COL = dict(rsh.COLOURS, holster="#74b356", holster_R="#74b356", holster_bump="#74b356", basket="#f3efe4", tub="#cfcbc2", rocker="#e0457b", pin="#c4c7cb", band="#141416",
           scr_coxa="#c4c7cb", scr_link="#c4c7cb", scr_shin="#c4c7cb", scr_tub="#c4c7cb", ear_scr="#c4c7cb", g_lead="#c8372d", finger="#e9e4d8", clip="#e9e4d8",
           f_hold="#e9e4d8", f_open="#e9e4d8", p_hold="#141416", p_open="#141416", brick_r="#cc1a12", brick_y="#f2b70f", brick_b="#1240bf", brick_held="#cc1a12", brick_n="#cc1a12",
           t_mop="#7fb2e5", t_duster="#7fb2e5", mpad="#f2a23a", cloth="#f2a23a", mpadc="#f2a23a", grip="#e8795a", scoop="#e8795a", mopc="#e8795a", gfinger="#e9e4d8", gfinger_o="#e9e4d8",
           gmicro="#2f5fc0", glead="#c8372d", nlock="#c4c7cb")

def Rx(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0, 0], [0, math.cos(a), -math.sin(a), 0], [0, math.sin(a), math.cos(a), 0], [0, 0, 0, 1.0]])

MIR = np.diag([1.0, -1.0, 1.0, 1.0])
# file name -> (mesh names, matrix that turns the part into the pose it is shown in on the table)
LAY = [("tub", ("tub", "rail_nose"), np.eye(4)), ("deck", ("deck",), np.eye(4)), ("basket", ("basket",), np.eye(4)),
       ("holster_L", ("holster_bump",), Rz(-90)), ("holster_R", ("holster_bump",), Rz(90) @ MIR),
       ("hip_bracket", ("coxa",), Rx(90)), ("thigh", ("link",), Rx(180)), ("shin", ("shin", "rail_shin"), np.eye(4)), ("latch_hook", ("rocker",), Rx(90)),
       ("tool_walk", ("t_walk",), np.eye(4)), ("tpu_boot", ("boot",), np.eye(4)),
       ("gripper_leg_body", ("t_grip",), np.eye(4)), ("gripper_leg_finger", ("finger",), Rx(-90)), ("gripper_leg_clip", ("clip",), Rx(-90)), ("tpu_palm", ("g_palm",), np.eye(4)),
       ("mop_leg", ("t_mop",), np.eye(4)), ("duster", ("t_duster",), Rx(-90)),
       ("gripper_chassis_body", ("grip",), np.eye(4)), ("gripper_chassis_finger", ("gfinger",), np.eye(4)), ("scoop", ("scoop",), np.eye(4)), ("mop_chassis", ("mopc",), np.eye(4))]
LABEL = dict(gripper_leg_body="gripper_leg (body, finger, clip, palm)", mop_leg="mop_leg", duster="duster", gripper_chassis_body="gripper_chassis (body, finger)", scoop="scoop", mop_chassis="mop_chassis",
             basket="basket", holster_L="holsters", tool_walk="walking feet")

def layout(PTS, qty):
    """Every piece of the set on the table, in rows; returns the items and the rows of names."""
    items, rows, x, y, depth, row, where = [], [], 0.0, 0.0, 0.0, [], {}
    WMAX, GAPX = 560.0, 14.0
    for name, meshes, R in LAY:
        Q = np.vstack([mv(R, PTS[m]) for m in meshes])
        lo, hi = Q.min(0), Q.max(0)
        for _ in range(qty[name]):
            w, d = hi[0] - lo[0], hi[1] - lo[1]
            if x + w > WMAX and row:
                rows.append(row); row = []
                x, y, depth = 0.0, y - depth - 16.0, 0.0
            M = Tr(x - lo[0], y - hi[1], -lo[2]) @ R
            items += [(m, M) for m in meshes]
            where.setdefault(name, (x + w / 2, y - d / 2, hi[2] - lo[2]))
            row.append(name)
            x += w + GAPX
            depth = max(depth, d)
    rows.append(row)
    return items, rows, (WMAX, y - depth), where

def at(target, d, dist):
    d = np.asarray(d, float)
    return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))

def run(s, files, info, PTS, rows, L, spp, N):
    OUT = main.OUT
    U = Tr(0, 0, -FLOOR)
    NS = main.NOSE
    for k in ("rocker",):
        lc.ROUGH[k] = 0.3
    for k in main.SOFT:
        lc.ROUGH[k] = 0.6
    SETS = dict(main.NOSE_SETS)
    def view(sc):                    # the real holsters (with their detent bumps), on the floor
        return [("holster_bump" if n == "holster" else n, U @ M) for n, M in sc if n != "holster_R"] + [("holster_bump", U @ MIR)]
    def anchor(items, name, k=0, d=(0, 0, 0)):
        Ms = [M for n, M in items if n == name]
        c = np.asarray(info[name][3], float)
        return (Ms[k] @ (c if len(c) == 4 else np.append(c, 1.0)))[:3] + np.array(d, float)
    def shot(name, items, cam, t, lab):
        f = lc.shot(f"{main.PRE}_{name}.png", files, items, cam=cam, target=t, fov=24, colours=COL, floor=0.0, spp=spp)
        return tool6.annotate(f, cam, t, 24, lab)
    bx = NS.xp + 26.4
    # 1 whole robot: gripper_leg on the front left leg, gripper_chassis on the nose, mop_leg and duster parked
    it = view(main.scene(main.STAND, main.FIT, body=main.CHASSIS + tuple(n for n in SETS["gripper_chassis"] if n != "gfinger") + ("gfinger_o",))) + [("brick_n", Tr(bx, 0.05, 0))]
    t = (15, 5, 44)
    c = at(t, (0.80, 0.42, 0.52), 1040)
    r1 = shot("r1", it, c, t, [("gripper_chassis", anchor(it, "grip", d=(25, 0, -22)), (-40, 150)), ("gripper_leg", anchor(it, "g_servo"), (190, 60)), ("basket", anchor(it, "basket", d=(0, 0, 20)), (-40, -150)),
                               ("mop_leg (parked, low loop)", anchor(it, "t_mop"), (170, -120)), ("walking foot", anchor(it, "boot", 1), (-150, 90))])
    # 2 the set on the table
    qty = {r["file"].replace("side_holsters_lx16a_", "").replace(".step", ""): r["qty"] for r in rows}
    items, lrows, (wmax, ymin), where = layout(PTS, qty)
    C = Tr(-wmax / 2, -ymin / 2, 0)                      # centred on the floor patch
    items = [(n, C @ M) for n, M in items]
    t = (0, 0, 10)
    c = at(t, (0.0, 0.40, 0.92), 1.25 * max(wmax, -ymin * 1.4) / (2 * math.tan(math.radians(12))))     # from the +y side: lc.shot hangs its key light over -y, in the way of a camera there
    OFFS = dict(gripper_leg_body=(50, -90), mop_leg=(-20, -70), duster=(-10, 85), gripper_chassis_body=(-60, -80), scoop=(0, 85), mop_chassis=(0, -75), basket=(0, 85), holster_L=(40, -75), tool_walk=(-30, -70))
    r2 = shot("r2", items, c, t, [(LABEL[k], (where[k][0] - wmax / 2, where[k][1] - ymin / 2, where[k][2]), OFFS[k]) for k in LABEL if k in where])
    # 3 scoop on the nose, the right front leg dusting
    sc = main.scene(dict(main.STAND, **{"front right": main.DUST(40.0)}), dict(main.FIT, **{"front right": "duster"}), park={("front left", "A"): "mop", ("front right", "A"): "walk"}, body=main.CHASSIS + SETS["scoop"])
    it = view(sc) + [("brick_y", Tr(NS.XA + 24, 8, 3.6) @ Rz(25)), ("brick_b", Tr(NS.XA + 78, 14, 0) @ Rz(30))]
    t = (80, -25, 30)
    c = at(t, (0.72, -0.55, 0.42), 640)
    r3 = shot("r3", it, c, t, [("scoop", anchor(it, "scoop", d=(25, 20, -20)), (150, 120)), ("duster (cloth strip on its paddle)", anchor(it, "cloth"), (-170, 90)), ("basket", anchor(it, "basket", d=(0, 0, 20)), (80, -90)),
                               ("its walking foot, parked", anchor(it, "t_walk", 1), (-150, -130))])
    # 4 mop_chassis on the nose, the left front leg standing on the mop_leg
    sc = main.scene(main.STAND, dict(main.FIT, **{"front left": "mop"}), park={("front left", "B"): "grip", ("front right", "B"): "duster"}, body=main.CHASSIS + SETS["mop_chassis"])
    it = view(sc)
    t = (80, 25, 30)
    c = at(t, (0.72, 0.55, 0.42), 640)
    r4 = shot("r4", it, c, t, [("mop_chassis (pad under its plate)", anchor(it, "mopc", d=(22, -20, -24)), (-150, 120)), ("mop_leg (pad under its plate)", anchor(it, "mpad"), (170, 90)), ("gripper_leg, parked in the high loop", anchor(it, "g_servo"), (120, -140)),
                               ("basket", anchor(it, "basket", d=(0, 0, 20)), (-80, -90))])
    # 5 the socket with its latch, a walking tool below it
    Ms = Tr(0, 0, 120)
    close = [(n, Ms) for n in ("shin", "rail_shin", "pin", "band", "pogo", "scr_shin")] + [("rocker", Ms @ Tr(-14, 0, 0))] + [(n, Ms @ Tr(0, 0, -26)) for n in ("t_walk", "boot", "ring")]
    close += [(n, Ms @ Tr(0, 45, -26)) for n in ("t_mop", "mpad")] + [(n, Ms @ Tr(0, -45, -26)) for n in ("t_duster", "cloth")]
    t = (-2, 0, 120 - 60)
    c = at(t, (-0.80, -0.50, 0.25), 520)
    r5 = shot("r5", close, c, t, [("latch hook (pulled out)", anchor(close, "rocker"), (-150, -60)), ("walking foot", anchor(close, "t_walk", d=(0, 0, -12)), (0, 150)), ("mop_leg", anchor(close, "mpad"), (-130, 100)), ("duster", anchor(close, "t_duster", d=(0, 0, -20)), (130, 90))])
    # 6 gripper_chassis closed on a brick
    it = view(main.scene(main.STAND, main.FIT, body=main.CHASSIS + SETS["gripper_chassis"])) + [("brick_n", Tr(bx, 0.05, 0))]
    t = (NS.xp + 10, 0, 22)
    c = at(t, (0.80, 0.42, 0.42), 340)
    r6 = shot("r6", it, c, t, [("gripper_chassis: fixed jaw", (NS.xp + 40, -10, 10), (-130, 110)), ("moving finger", (NS.xp + 40, 9.5, 9), (190, 70)), ("its micro servo", anchor(it, "gmicro", d=(0, 8, 6)), (200, -60)),
                               ("lead clip", (NS.XN + 5, -15, NS.R1 - 4 - FLOOR), (-150, -60)), ("M3 rail lock", anchor(it, "nlock"), (-60, -130))])
    lc.OUT = OUT
    lc.sheet(os.path.join(OUT, "assembly.png"), "Side holsters, LX-16A: gripper (leg + chassis), scoop, basket, duster, mop (leg + chassis)",
             [f"{len(rows)} STEP files, {sum(r['qty'] for r in rows)} printed pieces, {sum(r['g'] * r['qty'] for r in rows):.0f} g. Standing {N['hi'][0]-N['lo'][0]:.0f} x {N['hi'][1]-N['lo'][1]:.0f} x {N['hi'][2]:.0f} mm, "
              f"about {N['m_full']:.0f} g with the heaviest tools, no battery. Front knee {N['ktf']:.1f} of {main.STALL:.0f} kg.cm in a trot. Servo holes ASSUMED. Nothing printed yet.",
              "Left front leg: gripper_leg <-> mop_leg. Right front leg: walking foot <-> duster. Each leg parks one in its side's holster and fetches the other by itself. Nose rail: gripper_chassis, scoop or mop_chassis, one M3."],
             [(r1, "1 Whole robot: gripper_leg on the left front leg, gripper_chassis on the nose\nMop_leg parked in the left low loop; the duster is in the right high loop (far side, see panel 3 for it at work)."),
              (r2, "2 Every printed piece, laid flat\nTools labelled. Soft bought parts (cloth strip, two pads) are not printed and not shown here."),
              (r3, "3 Scoop fitted; the right front leg holds the duster\nSeen from the right. Its walking foot waits in the right low loop."),
              (r4, "4 Mop_chassis fitted; the left front leg stands on the mop_leg\nThe gripper_leg waits in the left high loop. Orange = bought microfibre."),
              (r5, "5 Socket, latch hook (pink), and the three plug-in feet\nEvery leg tool has the same curved plug, collar and neck."),
              (r6, "6 Gripper_chassis closed on a LEGO 2x4 on the floor\nDrawn standing stance: no crouch needed.")],
             [("tub", COL["tub"]), ("basket", COL["basket"]), ("holsters", COL["holster"]), ("leg tools", COL["t_mop"]), ("nose tools", COL["grip"]), ("microfibre (bought)", COL["mpad"]), ("latch hook", COL["rocker"]),
              ("micro servo", COL["gmicro"]), ("lead keep-out", COL["glead"])], cols=2)
    write_parts_md(rows, L, N)
    print("written:", os.path.join(OUT, "assembly.png"))

def write_parts_md(rows, L, N):
    OUT = main.OUT
    T = []
    T.append("# side_holsters_lx16a: printable part set\n")
    T.append("Tool belt on the chassis sides (concept `r4_side_holsters`), drawn for the Hiwonder LX-16A / HX-20L bus servo. "
             "Generated by `mech/print_sets/_src/side_holsters_lx16a/side_holsters_lx16a.py`; every number below is that script's output. "
             "Nothing here has been printed or fitted, and no LX-16A has been measured. "
             "Tool set as the owner fixed it on 2026-12-24: gripper (leg and chassis), scoop, basket, duster, mop (leg and chassis). Brush, hook and the second (right-hand) leg gripper are removed.\n")
    T.append(f"Set complete: {len(rows)} STEP files, {sum(r['qty'] for r in rows)} printed pieces. STEP re-import: {'all pass' if N['ok'] else 'FAILED'}. Checks: {'all pass' if N['checks_ok'] else 'NOT all pass, see the check output'}.\n")
    T.append("## Printed parts\n")
    T.append("| File | Qty | Material | What it is | Print orientation | Size mm | g each |")
    T.append("|---|---|---|---|---|---|---|")
    for r in rows:
        T.append(f"| `{r['file']}` | {r['qty']} | {r['mat']} | {r['what']} | {r['orient']} | {r['size'][0]:.0f} x {r['size'][1]:.0f} x {r['size'][2]:.0f} | {r['g']:.1f} |")
    T.append(f"\nPrinted total {sum(r['g'] * r['qty'] for r in rows):.0f} g solid. The tool rails are part of `tub` and `shin`. All four shins are the same print and all carry a socket; "
             "hip bracket, thigh, latch hook and the plain tools are their own mirror images (checked); the shin differs from its mirror image only in which side has the pivot screw's head and which the nut, so one file serves both hands. "
             "The three nose tools and the two new leg tools are their own mirror images too.\n")
    PA, NC, LT, NS = N["PA"], N["NC"], N["LT"], main.NOSE
    ok = lambda x: "clear" if not x else f"**NOT CLEAR: {x}**"
    sw = lambda k: ok([[r[0], r[1], r[3]] for r in PA[k] if r[3]])
    off = lambda k: "; ".join(f"{a} mm -> {v[0]:.0f} deg, tooth {v[1]:+.2f}" if v[0] is not None else f"{a} mm -> JAM" for a, v in LT[k]["off"].items())
    T.append("## Tools\n")
    T.append("WHAT THE HOLSTERS HOLD. Every leg has one socket, so a leg that fetches a tool must first park what it wears. Each front leg therefore owns two things and its own side's two loops: "
             "one is on the leg, the other is parked, and one loop is always free to take what comes off. "
             "LEFT front leg: `gripper_leg` (parks in the high loop) and `mop_leg` (low loop). RIGHT front leg: its walking foot (low loop) and the `duster` (high loop; it is too long for the low one). "
             "So the holsters hold the mop_leg (left) and the duster (right) while the robot walks with the gripper on.\n")
    T.append("| Tool | Files | Where it mounts | How it is fitted | Self-swapped | Checked with solids |")
    T.append("|---|---|---|---|---|---|")
    T.append(f"| gripper_leg | `gripper_leg_body`, `gripper_leg_finger`, `gripper_leg_clip`, `tpu_palm` + 1 micro servo | plug in the LEFT front leg's socket; power over the pogo pads | pushed in until the latch hook clicks | YES (left leg): into the left high loop and back: {sw('swap')} | docking, loop B: jammed steps 0 of the table below; pick to basket path |")
    T.append(f"| gripper_chassis | `gripper_chassis_body`, `gripper_chassis_finger` + 1 micro servo | nose rail | slid down over the rail, 1 x M3 x 14 from the front into the nose's nut. Servo up into the ear plate from below, 2 x M2 x 8 from above + nuts under the ears; finger on the servo's horn, centre screw from below. Horn side ONLY, no second pivot | no (by hand, one screw) | fitted: {ok(NC['gripper_chassis']['bad'])}; brick on the floor between the jaws: {ok(NC['brick'])}; opened {P.PHI_G:.0f} deg = {NS.opening(P.PHI_G):.0f} mm between the tips: {ok(NC['open'])} |")
    T.append(f"| scoop | `scoop` | nose rail | as above, 1 x M3 x 14 | no (by hand) | fitted: {ok(NC['scoop']['bad'])}; lip {NC['scoop']['low']:.1f} mm above the floor in the drawn stance |")
    T.append("| basket | `basket` | lid window | drops in, lifts out | - | lowered into the window (assembly moves) |")
    T.append(f"| duster | `duster` + a strip of microfibre cloth about 10 x 110 mm (bought) | plug in the RIGHT front leg's socket | cloth threaded through the paddle's two slots and wrapped round its end; reaches {P.DREACH:.0f} mm beyond the walking tip | YES (right leg): walking foot into the low loop, duster out of the high loop: {sw('swap2')} (run on the mirror-image left side) | working stance: {ok(PA['work']['duster'])} |")
    T.append(f"| mop_leg | `mop_leg` + a hook-and-loop microfibre pad {2 * P.MPX:.0f} x {2 * P.MPY:.0f} mm (bought) | plug in the LEFT front leg's socket | pad stuck under the plate; its underside is where the walking tip's is, so the leg stands and wipes in the normal stance | YES (left leg): {sw('swap')} | working stance: {ok(PA['work']['mop_leg'])} |")
    T.append(f"| mop_chassis | `mop_chassis` + a hook-and-loop microfibre pad 40 x 80 mm (bought) | nose rail | as the gripper_chassis, 1 x M3 x 14 | no (by hand) | fitted: {ok(NC['mop_chassis']['bad'])}; pad underside on the floor line in the drawn stance |")
    T.append(f"\nNose tools alternate on the one rail: {', '.join(f'{k} {v:.0f} g ready to fit' for k, v in N['nose_g'].items())}. With one fitted, the front hips stay free forward to "
             + ", ".join(f"{NC[k]['fwd']['grip']:.0f} / {NC[k]['fwd']['walk']:.0f} deg ({k}; gripper_leg / walking foot)" for k in N['nose_g']) + " instead of -6.")
    T.append(f"The gripper_chassis works in the DRAWN standing stance: its jaws are {NS.JZ0 - FLOOR:.0f} to {NS.JZ1 - FLOOR:.0f} mm above the floor, a 2x4 brick is 9.6 mm high. "
             "Its lead: out of the servo's far end, through the clip beside the rail block, over the nose and down the lid's front lead slot to the board (clip and keep-out drawn; the run over the lid is not).")
    T.append(f"\nLATCH MARGIN. The release pad now stands {P.PROUD} mm proud of the socket wall (was 1.5). Socket further from its cam than drawn -> hook opening and tooth clearance (positive = released): "
             f"loop A, mop_leg: {off('A t_mop')}. Loop B, gripper_leg: {off('B t_grip')}. Before the change the tooth was -0.18 mm (not released) at 0.8 mm. "
             "-0.15 mm is the cam touching the socket wall, the nearest it can come.\n")
    T.append("Ordering note: every file is drawn for MJF PA12 except the two `tpu_` files, which are soft push-on tips (TPU). Printed in PA12 they fit but are hard and slippery. "
             "The finger pad is cut from rubber sheet and is not a print. Smallest printed piece: `latch_hook`.\n")
    T.append("## Fasteners and bought parts\n")
    T.append("| Item | Qty | Where |")
    T.append("|---|---|---|")
    for a, b, c_ in [
        ("Hiwonder LX-16A bus servo with both discs and its lead", "12", "hip, knee, foot of each leg"),
        ("MG92B micro servo with its single-arm horn and horn screw", "2", "gripper_leg finger, gripper_chassis finger; PWM, 3-wire each"),
        ("Servo case and disc screws (ASSUMED M2; use what the servo's holes take)", "144, 16 of them flat head", "per leg: 8 hip discs (4 flat head on top), 4 knee case, 8 thigh on knee discs, 4 foot case, 8 shin on foot discs; 16 hip cases to the tub"),
        ("M2 x 12 pan head + M2 nut", "6 + 6", "latch pivots (4), gripper_leg servo ears (2)"),
        ("M2 x 6 pan head + M2 nut", "2 + 2", "gripper_leg finger clamp plate"),
        ("M2 x 8 pan head + M2 nut", "2 + 2", "gripper_chassis servo ears (loose nut under each ear, open from below)"),
        ("M2.5 x 8 machine screw", "1", "gripper_chassis finger onto the micro servo's shaft, through the horn (ASSUMED thread; the servo's own screw is too short by the 2.6 mm web)"),
        ("M3 x 14 pan head + M3 nut", "1 + 1", "nose rail lock, shared by the three nose tools"),
        ("M3 x 12 countersunk + M3 nut", "4 + 4", "lid"),
        ("M3 x 10 countersunk + M3 nut", "4 + 4", "holster flanges into the tub's bosses"),
        ("M3 x 12 pan head", "4", "main board, from under the belly into the standoffs"),
        ("M3 x 22 mm standoff, female-female (the owner's M2.5 x 22 also pass the 3.4 mm holes)", "4", "between the boards"),
        ("M3 x 6 pan head", "4", "second board"),
        ("M3 x 10 + M3 nut", "4 + 4", "tool rail locks on the shins, only if a rail tool is ever fitted (none in this set)"),
        ("O-ring 18 x 2 mm NBR", "4", "closing band of each latch hook"),
        ("O-ring 14.5 x 1 mm", "7", "one in every plug-in tool's collar (preload): 4 walking feet, gripper_leg, mop_leg, duster"),
        ("3-pin pogo connector, 2.54 mm pitch, spring side (PLACEHOLDER size 3.5 x 9 x 5.1 mm)", "1", "top of the left front leg's socket; glued in"),
        ("3-pad contact board 6.4 x 3.2 x 1.0 mm (PLACEHOLDER, cut from copper-clad)", "1", "top of the gripper_leg's plug"),
        ("Rubber sheet 1 mm, 10 x 13 mm", "1", "gripper_leg finger pad, glued"),
        ("Microfibre cloth strip, about 10 x 110 mm", "1", "duster"),
        ("Microfibre pad with self-adhesive hook-and-loop, cut from a mop refill", "2", f"mop_leg ({2 * P.MPX:.0f} x {2 * P.MPY:.0f} mm, about {P.MPADT:.0f} mm thick), mop_chassis (40 x 80 mm, about {main.NOSE.PADT:.0f} mm thick)"),
        ("Cable ties 2.5 mm", "about 12", "leads on the thigh saddles and through the shins' V windows"),
    ]:
        T.append(f"| {a} | {b} | {c_} |")
    T.append("\nServos: 12 LX-16A (4 hips, 4 knees, 4 feet) + 2 MG92B-size micro servos (gripper_leg, gripper_chassis). The leg joints are held on both discs of the LX-16A; "
             "the gripper_leg finger is clamped to its servo's horn and the gripper_chassis finger sits on its servo's horn only (no second pivot at either).\n")
    T.append("## Assembly order\n")
    for i, t in enumerate([
        "Tub: press the 8 M3 nuts into their slots (4 for the lid, open to the lead space and the sides; 4 for the holsters, open outwards). Lower each hip servo into its pocket; 2 case screws through the end wall, 2 from under the floor.",
        "Boards: main board on the four posts, M3 x 12 from below into the 22 mm standoffs; second board on the standoffs, M3 x 6 from above. Hip leads go through the wall slots into the bay.",
        "Lid on (4 x M3 countersunk). Holsters: tilt the hook into the rear connector window, drop 2 mm, 2 x M3 countersunk from above each. Basket drops into the lid window.",
        "Each leg: slide the hip bracket onto the hip servo's two discs from outside; 4 flat-head screws from above (before the knee servo), 4 from below.",
        "Lay the knee servo in the cradle, 4 case screws through the cradle walls. Push the thigh onto the knee servo's discs (8 screws), lower the foot servo between the thigh's pads (4 case screws).",
        "Shin: put the latch hook in its window from the hip side, M2 x 12 through, nut in the hex pocket, snug only (the hook must swing freely); stretch the 18 x 2 O-ring into the groove and over the hook's boss. "
        "Glue the pogo connector into the pocket (front legs), lead up the groove. Push the shin onto the foot servo's discs with the leg straight, 8 screws.",
        "Leads: foot servo -> saddle on the thigh's cross bar (tie) -> knee servo; knee servo -> slot in the cradle's end wall -> slot in the lid beside the hip -> hip servo; hip servo -> wall slot -> board. "
        "The gripper lead runs with them from the shin's groove.",
        "Tools: O-ring in each collar, rubber tip on each walking tool. Gripper: micro servo into the bracket from the shaft side, 2 x M2 x 12 through the ears into the nuts behind the tabs; "
        "on the bench, horn arm into the finger's pocket, clamp plate behind it, 2 x M2 x 6; push horn and finger onto the shaft, horn screw through the finger; lead into the hook on the spine, along the arm's channel and up the plug to the pad board.",
        "Push a tool into each socket until the hook clicks; pull to test. By hand a tool comes off by pressing the pad at the socket's mouth, on the hip side. "
        "Start state: gripper_leg on the left front leg, walking feet on the other three, mop_leg slid into the left low loop, duster into the right high loop (cloth threaded, pad stuck on).",
        "Gripper_chassis, on the bench: micro servo up into the ear plate from below (lead first), 2 x M2 x 8 from above with a nut under each ear; horn into the finger's recess, finger up onto the shaft, M2.5 x 8 from below; press the lead into the clip.",
        "A nose tool: nut into the nose's slot (once), tool down over the rail until its cap sits on the rail's top, 1 x M3 x 14 from the front. For the gripper, lead over the nose into the lid's front lead slot.",
    ], 1):
        T.append(f"{i}. {t}")
    T.append("\n## Changes from the concept\n")
    for t in [
        "LATCH replaced. The spring tongue (pressing its pad drove the tooth deeper) is gone. New: a separate pivoted hook in the socket's inner wall, on an M2 x 12 screw. Tooth above the pivot, release pad below it, "
        "so pressing the pad swings the tooth OUT. An 18 x 2 O-ring round the socket closes it. The catch face is cut 28 deg from square so a pull on the tool turns the hook shut. Stop ears set the shut position.",
        "Socket: inner wall thickened from 3.35 to 6.85 mm over the lowest 16 mm to carry the pivot; window, pad recess, head recess, nut pocket and band groove added.",
        "Plug: notch moved up to the tooth (8.3 to 12.7 mm above the mouth) with a sloped ceiling; the lead-in chamfer on the latch side is left off over the notch.",
        "Holster: the cam now presses that pad (it used to press the tongue the wrong way); inner rail lowered by 6 mm so the pad passes over it. The placeholder magnets are replaced by a printed detent bump on the outer rail (rail thinned to 2.8 mm to spring). "
        "Back plate moved 0.7 mm back for the band. Fastening redrawn: hook in the window plus two M3 from above into nuts in new tub bosses (the concept's screws had their heads inside the board bay).",
        "Tub: holster bosses with gussets and nut slots; rear connector windows cut from 36 to 12 mm so the bosses stand on full wall; hip case screws moved from the bay-side wall (no driver path) to the pocket floor; all M2 holes 2.4 mm.",
        "Lid: two lead slots beside the hip pairs.",
        "Hip bracket: top disc screws countersunk (pan heads would sit under the knee servo); 2.4 mm holes. Thigh: lead saddle and tie slots in the cross bar; 2.4 mm holes.",
        "Gripper: lead channel from the plug's pads through collar and arm to the servo (the concept's channel ended blind in the peg); nut pockets behind the ear tabs; lead hook on the spine; "
        "finger redrawn with a pocket for the servo's own horn arm and a clamp plate with two M2 (the concept's finger was a plain ring on the shaft); right-hand body and finger added.",
        "Proud screw heads (case, disc, pivot, ear screws) are drawn and are in every clash check.",
        "Pick-to-basket drop pose: hip at 34 deg instead of 30. At 30 the opening finger cut the basket rim (8 mm3 with this finger); the concept's check let 0.5 mm3 pass.",
        "TOOL SET of 2026-12-24: brush and hook are replaced by `mop_leg` and `duster` (real working ends, same plug and head); one leg gripper instead of two; `gripper_chassis`, `scoop` and `mop_chassis` are new on the nose rail. "
        f"Release pad {P.PROUD} mm proud instead of 1.5, so the latch still lets go with the socket 0.8 mm off its cam.",
        "Not changed: kinematics, leg lengths, curved plug, tool head (collar, neck, flange), loop positions and angles, holsters, basket, boards, walking tip.",
    ]:
        T.append(f"- {t}")
    T.append("\n## Assumed\n")
    for t in [
        "LX-16A: case height 32 mm, shaft 11 mm from the end, discs 20 x 3 mm standing 1.5 mm off the case, idler disc the same size as the output disc, and EVERY screw hole in case and discs (position, count, thread). Parameters at the top of `parts.py` and in `chassis_concept.py`.",
        "LX-16A lead sockets at the end of the case away from the shaft.",
        "MG92B: body and ears as measured by the owner; horn as measured for the femur plate (0.2 mm fit as rev D); horn arm 7.0 mm above the case top (not measured); where the lead leaves the case.",
        "Board mass 60 g for both, screws and leads 75 g, PA12 at 1.01 g/cm3 solid, microfibre at 0.3 g/cm3. Pogo connector and pad board sizes.",
        f"Pad thickness when pressed: {P.MPADT:.0f} mm (mop_leg) and {main.NOSE.PADT:.0f} mm (mop_chassis; its plate is rigid, so a different pad changes how hard it presses).",
        "Gripper_chassis: its servo's lead leaves the end of the case far from the shaft; its horn fits a 1.8 mm deep, 5.2 mm wide recess; shaft thread M2.5.",
        "Latch band: an 18 x 2 O-ring stretched about 16 % gives roughly 1 N closing force at the tooth; not calculated further. Detent force from beam theory with E = 1700 MPa.",
    ]:
        T.append(f"- {t}")
    T.append("\n## Checked (see the output below)\n")
    for t in [
        "Every STEP re-imported: one valid solid, volume as written.",
        "Latch hook as a solid at every degree from shut to fully open against its shin, pivot screw and band; shut on every tool with a pull test; and through docking in both loops with four tools: "
        "slide in (hook resolved against the holster), lift off and push on along the arc (against holster and parked plug). The angle taken is the smallest clear one, which is where the band leaves it.",
        "Whole robot in the drawn stance, every solid against every other, in two tool arrangements; every tool parked in each loop it may use.",
        "Hip, knee and ankle ranges by sweeping with solids; the concept's pick-to-basket and tool-swap paths re-run with these parts, plus the right leg's swap (walking foot for duster).",
        "Each of the six tools fitted, against the robot in its working stance; the nose gripper on a brick; the nose tools slid onto the rail; their screws' driver paths.",
        "Assembly moves for hip, knee and ankle of one leg, the latch, the gripper servo, the holster and the basket. A straight 4 mm driver on every screw axis.",
    ]:
        T.append(f"- {t}")
    T.append("\n## Not checked\n")
    for t in [
        "Strength, stiffness, wear and fatigue of anything; grip force; whether the hip servo can push through the detent and the cam (estimate only). In particular the 3.5 mm necks of the nose tools and the nose gripper's finger on the horn alone.",
        "How the scoop's lip and the rigid mop_chassis plate follow the floor while walking. The rear legs' swing against the parked duster and gripper (only the front leg's hip range is swept). Balance while dusting on three feet.",
        "Thinnest sections of the new parts, by construction: nose tools 2.0 (scoop walls, clip walls; 1.6 at the scoop's blunt lip; 1.2 lips at the clip's slit), 2.5 pad plates, 3.0 jaws and paddle, 2.6 web under the horn recess. No wall probe is run in this set.",
        "Wall thickness part by part: only the places noted were looked at. Thin spots drawn on purpose: 0.8 mm floor under the gripper's lead channel (3.4 mm wide), 1.6 mm outside the pivot screw's head recess, 1.95 mm socket side walls at the band groove, 2.15 mm behind the pad recess, 2.0 mm clamp plate.",
        "The hook's angle is resolved in 1 deg steps and the slide in 0.5 deg steps; friction, servo play and leg position error are not modelled beyond the offset rows (-0.15 to 1.0 mm).",
        "Leads are not drawn as solids (except the gripper's), so nothing checks their slack through the joint ranges. Slots, saddle, hook and groove are in the parts.",
        "Screws are drawn as heads only; thread lengths into the servo are not checked. Shin rail locks are not in the checks.",
        "Print supports and tolerances. The 0.15 mm fits (plug in socket, cam to socket wall) come from the concept and are tight for FDM.",
    ]:
        T.append(f"- {t}")
    T.append("\n## Check output\n\n```")
    T += L
    T.append("```")
    open(os.path.join(OUT, "PARTS.md"), "w").write("\n".join(T) + "\n")
