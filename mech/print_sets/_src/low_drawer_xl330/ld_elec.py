"""Checks, PARTS.md text and picture panels for the electronics change and the leg-sweep proof of low_drawer_xl330 (2026-12-24).
m = the main module (low_drawer_xl330), s = its solids, N = its numbers, H = its Host, T = the tools6 solids."""
import math
from collections import Counter
import numpy as np
import elec

BEFORE = dict(sit=38.2, stand=66.7, mass=596.0, knee=1.89)      # the set as it was before this change (run of 2026-12-24, wall-probe fix)


def _B(parts, skip=()):
    return {n: (sol,) + tuple(m_bb(sol)) for n, sol in parts if n not in skip}
def m_bb(p):
    b = p.val().BoundingBox(); return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])
def _hullpts(sol, M=None):
    V = np.array([[v.x, v.y, v.z] for v in sol.val().tessellate(0.5, 0.5)[0]])
    if M is not None: V = (np.asarray(M) @ np.c_[V, np.ones(len(V))].T).T[:, :3]
    return V
def _seen(M, pts, B):
    """Share of pts in the camera's field of view with a free line from the lens; and what hides the rest."""
    eye = elec.eye_of(M); ok = 0; why = Counter(); inv = elec.in_view(M, pts)
    for q, v in zip(pts, inv):
        if not v: why["outside the field of view"] += 1; continue
        d = q - eye; L = np.linalg.norm(d); blk = elec.blocker(eye, eye + d * (1 - 0.8 / L), B)
        if blk is None: ok += 1
        else: why[blk.split(":")[-1]] += 1
    return ok / len(pts), why
def _why(w): return ", ".join(f"{k} {v}" for k, v in w.most_common(3)) or "nothing"


def check(m, s, N, H, T):
    L = []; R = {}
    def P(*a):
        t = " ".join(str(x) for x in a); L.append(t); print(t, flush=True)
    tfm = m.tf; body = [(n, s[n]) for n in m.BODY] + H.hipset
    door = [(n, s[n]) for n in m.TOOL]
    P("ELECTRONICS (2026-12-24): one main board 100 x 60 x 1.6 on its four posts (12 mm of parts above: to z %.1f; 3 mm under: %.1f over the floor plate), the second board and its standoffs are gone" % (m.ZBD1 + 1.6 + 12, m.ZBD1 - m.FLT))
    P(f"Pi stack under the lid: upper Pi (tooling) top face z {m.PI1_Z:.1f}, parts to {m.PI1_Z + elec.PI_UP:.1f} (lid underside {m.ZL0:.1f}); lower Pi (navigation) top face {m.PI2_Z:.1f}, underside {m.PI2_Z - elec.PI_T:.1f} "
      f"({m.PI2_Z - elec.PI_T - (m.ZBD1 + 13.6):.1f} above the main board's 12 mm part allowance); no 40-pin header fitted; micro USB, mini HDMI and SD card are reached with the lid in the hand, not in place")
    # ---- all pairs among the electronics and against the chassis parts
    allp = [(n, s[n]) for n in m.BODY]; bad = []
    for i, (na, a) in enumerate(allp):
        lo, hi = m_bb(a)
        for nb_, b_ in allp[i + 1:]:
            blo, bhi = m_bb(b_)
            if np.all(lo < bhi) and np.all(blo < hi) and m.vol(a, b_) > 0.2: bad.append(f"{na}/{nb_}")
    P("clashes among pan, lid, drawer, main board, both Pis, spacer, both cameras, both ribbons, both leads (all pairs):", bad or "none"); nb = len(bad)
    P(f"ribbons: 22-way, {elec.RIB_W} mm wide, bend radius {elec.RIB_R:.0f} mm, flat 45 deg folds; navigation camera -> lower Pi {m.RIB_LEN[0]:.0f} mm of path, tooling camera -> upper Pi {m.RIB_LEN[1]:.0f} mm; "
      f"the standard cable is 200 mm: {200 - m.RIB_LEN[0]:.0f} and {200 - m.RIB_LEN[1]:.0f} mm of slack are NOT drawn (to be folded flat in the bay beside the Pi stack); neither ribbon crosses a joint or a part that comes off separately")
    # ---- screwdriver paths of the four camera screws (M2 x 8 from behind the board; 3 mm shaft, 60 long)
    drv = []
    for nm, M in (("navigation", m.M_NAV), ("tooling", m.M_TOOL)):
        for sy in (1, -1): drv.append((f"{nm} camera screw", tfm(m.xc(sy * 10.5, -0.1, 1.5, -elec.C_T - 60.2, -elec.C_T - 0.2), M)))
    bad = sorted(set(m.hits(drv, m.boxed(body), 0.05)))
    P("driver paths, 4 camera screws (3 mm shaft, 60 mm, from behind each board), lid on the robot:", bad or "all clear"); nb += len(bad)
    P("Pi screws: 4 x M2.5 x 16 from below with the lid upside down in the hand (free); nuts dropped into the lid's top")
    # ---- heights
    P(f"heights: sitting {BEFORE['sit']:.1f} -> {N['work']:.1f} mm, standing {BEFORE['stand']:.1f} -> {N['st']['h']:.1f} mm; the deck (lid top) is still at {m.ZL1:.1f}; "
      f"navigation camera top {m.NAV_O[2] + elec.C_UP:.1f}, tooling camera top {m_bb(s['cam_tool'])[1][2]:.1f}, lid bars {m_bb(s['lid'])[1][2]:.1f}")
    R["sit"], R["stand"] = N["work"], N["st"]["h"]
    # ---- tooling camera: what it sees
    Mt = m.M_TOOL; ys = np.linspace(-m.DYI + 2, m.DYI - 2, 25)
    mouth = np.array([(m.XF - 0.3, y, m.LIP_T + 0.3) for y in ys] + [(m.XF - 8.0, y, m.ZDF + 0.3) for y in ys])
    ahead = np.array([(m.XF + d, y, 0.3) for d in (20, 30, 40) for y in ys])
    th = -22.0; al = m.al_sweep(th); Td = m.tool_M(th, al)
    BA = _B(body + H.legs(H.work(th, al)) + [(n, tfm(sol, Td)) for n, sol in door], skip=("cam_tool",))
    a1, w1 = _seen(Mt, mouth, BA); a2, w2 = _seen(Mt, ahead, BA)
    P(f"tooling camera (lens {elec.eye_of(Mt)[2]:.1f} above the floor sitting, {m.TOOL_PITCH:.0f} deg below level): no nose tool, front left leg mid-sweep (hip {th:.0f}): scoop mouth (lip edge and the floor 8 mm inside, 50 points) "
      f"{100*a1:.0f} % in view and not hidden (rest: {_why(w1)}); floor 20 to 40 mm ahead of the lip across the mouth {100*a2:.0f} % (rest: {_why(w2)})")
    R["tool_mouth"], R["tool_ahead"] = a1, a2
    th2 = 12.0; Mg = H.tool_M(th2, m.AL_P)
    gc = [(q, T[q]) for q in ("gripper_chassis", "gc_servo", "gc_finger")]; gl = [(q, tfm(T[q], Mg)) for q in ("gripper_leg", "gl_servo", "gl_finger_open", "keeper")]
    BB = _B(body + H.legs(H.work(th2, m.AL_P)) + gc + gl, skip=("cam_tool",))
    def top(V): return V[V[:, 2] > V[:, 2].max() - 0.5]
    b1, x1 = _seen(Mt, mouth, BB); b2, x2 = _seen(Mt, top(_hullpts(T["gc_brick"])), BB); b3, x3 = _seen(Mt, top(_hullpts(T["gl_brick"], Mg)), BB)
    jaw = _hullpts(T["gc_finger"]); jaw = jaw[jaw[:, 0] > m.XF + 20]; b4, x4 = _seen(Mt, top(jaw), BB)
    P(f"tooling camera, gripper_chassis on the header and gripper_leg on the front left leg (hip {th2:.0f}), sitting: scoop mouth {100*b1:.0f} % (rest: {_why(x1)}); chassis gripper: top of the brick in its jaws {100*b2:.0f} % "
      f"(rest: {_why(x2)}), top of the finger blade {100*b4:.0f} % (rest: {_why(x4)}); front left leg's pick spot (top of the brick in the leg gripper) {100*b3:.0f} % (rest: {_why(x3)})")
    R.update(tool_mouth_g=b1, tool_jaw=b2, tool_leg=b3)
    BC = _B(body + H.legs(H.MOP) + [(q, T[q]) for q in ("mop_chassis", "pad_chassis")], skip=("cam_tool",))
    c1, y1 = _seen(Mt, mouth, BC); edge = np.array([(m_bb(T["mop_chassis"])[1][0] + 3.0, y, -m.MOPB + 0.3) for y in ys]); c2, y2 = _seen(Mt, edge, BC)
    P(f"tooling camera, mop_chassis on, mop stance: scoop mouth {100*c1:.0f} % (rest: {_why(y1)}); the floor just ahead of the mop's front edge {100*c2:.0f} % (rest: {_why(y2)})")
    R.update(tool_mouth_m=c1, tool_mopedge=c2)
    P("tooling camera: there is no dock on this robot (the door stands in the drawer mouth) and the front right leg carries no tool, so it has no pick spot")
    # ---- navigation camera
    Mn = m.M_NAV; eye = elec.eye_of(Mn); rays = elec.ray_grid(Mn); out = {}
    for lab, parts in (("no nose tool, door closed, standing", body + H.legs(H.STAND) + door), ("gripper_chassis on, standing", body + H.legs(H.STAND) + gc), ("mop_chassis on, mop stance", body + H.legs(H.MOP) + [(q, T[q]) for q in ("mop_chassis", "pad_chassis")])):
        Bn = _B(parts, skip=("cam_nav",)); w = Counter()
        for d in rays:
            blk = elec.blocker(eye, eye + 400.0 * d, Bn)
            if blk: w[blk.split(":")[-1]] += 1
        out[lab] = sum(w.values()) / len(rays)
        P(f"navigation camera, {lab}: {100*out[lab]:.0f} % of its view ({len(rays)} rays over {elec.FOV_H} x {elec.FOV_V} deg, 400 mm) is blocked by the robot: {_why(w)}")
    R["nav_block"] = out
    P(f"navigation camera: level, lens axis {m.NAV_O[2]:.1f} mm above the floor sitting on the belly and {m.NAV_O[2] + N['st']['belly']:.1f} mm standing; it is NOT on the nose but {m.XF - (m.NAV_O[0] + elec.C_LENS):.0f} mm behind it, looking over the drawer and the lid's front strip")
    # ---- front hip swing with the cameras on, every nose configuration
    own = m.boxed(body); res = {}
    for lab, extra, (al_, be_) in (("no nose tool, door closed", door, (0.0, 25.0)), ("gripper_chassis on", gc, (0.0, 25.0)), ("mop_chassis on, mop stance", [(q, T[q]) for q in ("mop_chassis", "pad_chassis")], (N["mo"]["al"], N["mo"]["be"]))):
        st_ = own + m.boxed(extra)
        for leg in ("front left", "front right"):
            f = lambda t_: m.hits(m.placed(s, leg, (t_, al_, be_), ("coxa", "link", "foot")), st_)
            a, wa = m.scan(f, 45.0, -3, -111); b, wb = m.scan(f, 45.0, 3, 141); res[(lab, leg)] = (a, b)
            okk = 45 - a >= 15 and b - 45 >= 15; nb += 0 if okk else 1
            P(f"hip swing with cameras, {lab}, {leg} (thigh {al_:+.0f}, shin {be_:+.0f}): clear {a:.0f} to {b:.0f} about the drawn 45 ({'at least +-15: yes' if okk else 'LESS THAN +-15'}); stops {wa} / {wb}")
    R["swing"] = res
    P("hip angle convention: 0 = straight ahead, 90 = straight out to the side, 45 = the drawn stance")
    R["nb"] = nb
    return L, R


def sweep_in(m, s, N, P):
    """A 2x4 brick on the floor 20, 30, 40 mm ahead of the lip, lengthwise and across, on the centre line and 15 mm to either side. The blade is put down behind it
    and the hip turns to the door-closed angle in 1 deg steps; where the pushing face reaches the brick, the brick is moved square to the face (and inwards by the
    far-end wing). The brick keeps its direction (in fact it would turn flat against the blade). Solids are tested at six steps."""
    face = m.BX0 - m.LIPS - 0.3; y_lo, y_hi = m.BY0 + 3.0, m.BY1 - 3.0; work = N["work_f"]; okn = 0; tot = 0; fails = []; nb = 0; th0s = []
    for ang, (hx, hy), lab in ((0.0, (15.9, 7.9), "lengthwise"), (90.0, (7.9, 15.9), "across")):
        for d in (20, 30, 40):
            for y0 in (-15.0, 0.0, 15.0):
                tot += 1; c = np.array([m.XF + d + hx, y0]); cor = lambda c_: np.array([(c_[0] + a * hx, c_[1] + b * hy, 0.0, 1.0) for a in (1, -1) for b in (1, -1)])
                TH0 = None
                for t0 in (25.0, 40.0, 55.0, 70.0, 85.0):
                    Ti = np.linalg.inv(m.tool_M(t0, m.al_sweep(t0)))
                    if ((Ti @ cor(c).T).T[:, 0] < face - 0.5).all(): TH0 = t0; break
                if TH0 is None: fails.append(f"{lab} {d} mm ahead, y {y0:+.0f}: the blade cannot be put down behind it"); continue
                th0s.append(TH0); note = []; bad = []; pushed = False; th = TH0
                samples = sorted({TH0, 10.0, -20.0, -50.0, -66.0, float(m.TH_P)}, reverse=True)
                while th >= m.TH_P - 1e-6:
                    al = m.al_sweep(th); T = m.tool_M(th, al); Ti = np.linalg.inv(T); cp = (Ti @ cor(c).T).T
                    if cp[:, 0].max() > face and cp[:, 0].min() < m.BX1 and cp[:, 1].max() > y_lo and cp[:, 1].min() < y_hi:
                        pushed = True; q = Ti @ np.array([c[0], c[1], 0.0, 1.0])
                        if not (y_lo <= q[1] <= y_hi) and "end" not in note: note.append("end")
                        q[0] -= cp[:, 0].max() - face
                        if cp[:, 1].min() < m.BY0 + 7.0: q[1] += m.BY0 + 7.0 - cp[:, 1].min()
                        c = (T @ q)[:2]
                    if any(abs(th - t_) < 1e-6 for t_ in samples):
                        z = (m.ZDF if cor(c)[:, 0].min() < m.XF else 0.0) + 0.02
                        bad += [f"hip {th:+.0f}: {h}" for h in m.pose_check(s, work(th, al), T, objs=[("brick", m.tf(s["brick_r"], m.Tr(c[0], c[1], z) @ m.Rz(ang)))])]
                    th -= 1.0
                k = cor(c); inside = k[:, 0].max() < m.BX0 - m.LIPS and k[:, 0].min() > m.DXI and np.abs(k[:, 1]).max() < m.DYI
                ok = inside and pushed and not bad and "end" not in note; okn += ok; nb += len(bad)
                P(f"  sweep-in, brick {lab}, near edge {d} mm ahead of the lip, y {y0:+.0f}: blade put down at hip {TH0:+.0f}, ends at X {c[0]:.0f} Y {c[1]:.0f}: {'INSIDE the drawer, door shut behind it' if inside else 'NOT inside'}"
                  f"{'; it left the end of the blade' if 'end' in note else ''}; clashes at {len(samples)} steps: {bad[:3] or 'none'}")
                if not ok: fails.append(f"{lab} {d} mm, y {y0:+.0f}")
    return dict(ok=okn, tot=tot, fails=fails, nb=nb, th0=(min(th0s), max(th0s)) if th0s else (0, 0))


def md(m, N, R, SW):
    o = []; A = o.append; nv = R["nav_block"]
    A("## Electronics (2026-12-24: one main board, two Pi Zero 2 W, two AI Cameras)\n")
    A("| Item | Where | Held by |")
    A("|---|---|---|")
    A(f"| main board, 100 x 60 x 1.6 (12 mm of parts above, 3 mm under) | board bay behind the drawer, on the pan's four posts, underside {m.ZBD1:.0f} mm above the floor | 4 x M2.5 x 8 from under the belly, M2.5 nuts on the board |")
    A(f"| Pi Zero 2 W (tooling) | hanging under the lid above the main board, parts up, camera connector towards the right | the lid's four posts |")
    A(f"| Pi Zero 2 W (navigation) | {m.PI_SPC:.0f} mm under the first one, turned half a turn (camera connector towards the left) | `pi_spacer` + 4 x M2.5 x 16 from below through both Pis into nuts dropped into the lid's top |")
    A(f"| navigation camera | on the lid behind the drawer, {abs(m.NAV_O[1]):.0f} mm left of the centre line, level; its board hangs through the lid into the bay | 2 x M2 x 8 from behind into nuts in the lid's two bars |")
    A(f"| tooling camera | on the lid's front strip {abs(m.TOOL_O[1]):.0f} mm right of the centre line (so that it looks past the chassis gripper's servo), looking {m.TOOL_PITCH:.0f} deg below level over the nose edge | 2 x M2 x 8 from behind into nuts in the lid's two cheeks |")
    A(f"| ribbon, navigation ({m.RIB_LEN[0]:.0f} mm of path) | camera -> down into the bay -> one flat fold -> lower Pi | the connectors |")
    A(f"| ribbon, tooling ({m.RIB_LEN[1]:.0f} mm of path) | camera -> front strip -> fold -> back along the lid's right land -> fold -> down through the lid -> upper Pi | the connectors; tape on the lid (ASSUMED) |")
    A("| Pi leads (ASSUMED 4 wires each: 5 V, ground, serial both ways) | from each Pi's header pads straight down to the main board | soldered to the Pi, plug on the board |\n")
    A(f"- **Heights. The cameras raise the robot.** Sitting on its belly {BEFORE['sit']:.1f} -> **{R['sit']:.1f} mm**; standing as drawn {BEFORE['stand']:.1f} -> **{R['stand']:.1f} mm**. The deck is still at {m.ZL1:.1f} mm; "
      "the Pis add nothing (they are in the room the second board left). No arrangement keeps a camera under the deck: below 38 mm the whole nose is the drawer mouth, the drawer's way out and the path of the sweeping leg, "
      f"the corners are the front hips, and an AI Camera's board is 23.9 mm tall and has to stand upright to look level. What was done to keep it small: the navigation camera's board hangs {m.ZL1 - (m.NAV_O[2] - elec.C_DN):.1f} mm through the lid, the tooling camera lies "
      f"{m.TOOL_PITCH:.0f} deg forward. Both come off with the lid (4 x M3 + 8 x M2) if the robot has to go under something lower blind.")
    A(f"- **Body size.** Not made smaller: the deck height is set by the hip stack ({m.ZT1:.1f} mm) and the drawer rim ({m.RIM:.1f}), the length of the board bay by the 60 mm board. The room the second board left (z {m.ZBD1 + 13.6:.1f} to {m.ZL0:.1f}) now holds the two Pis.")
    A(f"- **Lid** changed: four posts under it, two bars and two cheeks on top, slots for the navigation camera and the tooling ribbon, vents shorter; the opening over the drawer is smaller "
      f"(it ends {m.XF - m.OPEN_X1:.0f} mm from the nose and {m.DYI - 1 + m.OPEN_Y1:.0f} mm from its old right edge) so that the tooling ribbon lies on plastic all the way. Lid, Pis, spacer, cameras and ribbons come off as one piece; only the two Pi leads are unplugged. The Pis come out without touching a leg.")
    A("- **Sources.** Pi Zero 2 W: Raspberry Pi mechanical drawing (65 x 30, holes 58 x 23, connector positions). AI Camera: Raspberry Pi product brief (25 x 23.862 x 11.9, holes, lens position, 66.3 x 52.3 deg, 200 mm cable). "
      "Both taken over from `../boards_on_edge_xl330/elec.py`, where every number's source and the ASSUMED ones (Pi board 1.0 thick with 4.0 of parts, connector sizes, lens barrel, ribbon 11.5 x 0.6 with 3 mm bend radius, masses) are listed.")
    A(f"- **Tooling camera, what it sees** (lens rays against the solids): no nose tool, leg mid-sweep: scoop mouth {100*R['tool_mouth']:.0f} %, floor 20 to 40 mm ahead of the lip {100*R['tool_ahead']:.0f} %. "
      f"With gripper_chassis and gripper_leg: scoop mouth {100*R['tool_mouth_g']:.0f} %, brick in the chassis gripper's jaws {100*R['tool_jaw']:.0f} %, brick in the leg gripper (front left pick spot) {100*R['tool_leg']:.0f} %. "
      f"With mop_chassis in the mop stance: scoop mouth {100*R['tool_mouth_m']:.0f} %, floor just ahead of the mop {100*R['tool_mopedge']:.0f} %. No dock on this robot; the front right leg has no tool.")
    A(f"- **Navigation camera**: level, lens {m.NAV_O[2]:.1f} mm above the floor sitting, {m.NAV_O[2] + N['st']['belly']:.1f} standing; behind the drawer, not on the nose. Share of its view blocked by the robot itself: "
      + "; ".join(f"{k}: {100*v:.0f} %" for k, v in nv.items()) + ".")
    sw = R["swing"]
    A("- **Front hip swing with the cameras on** (0 = straight ahead, 90 = straight out, drawn stance 45): " + "; ".join(f"{k[0]}, {k[1]}: {v[0]:.0f} to {v[1]:.0f}" for k, v in sw.items()) + ". At least +-15 about 45 in every case: "
      + ("yes." if all(45 - v[0] >= 15 and v[1] - 45 >= 15 for v in sw.values()) else "NO.") )
    A("- **Not verified**: the slack of the two 200 mm ribbons is not drawn; flat 45 deg folds in a camera ribbon (commonly done, not in the product brief); two screws per camera (the upper hole pair is not used, to save 2 mm of height); "
      "a 6.2 mm post on the Pi's 6 mm hole pads; what the Pi leads really are (no board layout yet); heat of two Pis under a closed lid; whether a level view half filled by the robot's own deck is good enough to navigate.\n")
    A("## Scoop = the drawer's lip + the front left leg (no finger, 2026-12-24 evening)\n")
    A(f"- The tray is the drawer: lip on the floor when the robot sits on its belly, {m.LIP_T:.1f} mm edge, {2*m.DYI:.0f} mm wide mouth open to the front over its whole width, side walls and back wall {m.RIM - m.ZDF:.0f} mm high, "
      f"{m.BX0 - m.LIPS - m.DXI:.0f} mm deep behind the shut door (a lengthwise 2x4 brick is 31.8). The front left leg carries the door as its blade and wipes across the nose; at the end of the stroke the door is shut behind the load.")
    A(f"- **Proof with solids**: a 2x4 brick with its near edge 20, 30 and 40 mm ahead of the lip, lengthwise and across, on the centre line and 15 mm to either side: **{SW['ok']} of {SW['tot']} end inside the drawer** with no clash at six steps of the stroke"
      + (" (failed: " + "; ".join(SW["fails"]) + ")." if SW["fails"] else "."))
    A(f"- Leg path: the blade is put down behind the brick at hip {SW['th0'][0]:+.0f} to {SW['th0'][1]:+.0f} (as far out as the brick needs), then the hip turns to {m.TH_P:+.0f} in one stroke; thigh {m.al_sweep(25):+.1f} while the blade rides on the floor, "
      f"rising to {m.AL_P:+.1f} over the lip; shin level (ankle at {m.BE_W:.0f}). Free hip range of this leg, door on: see the printout (hip swing, front left, door closed); the XL330 itself turns 360 deg. "
      "The model moves the brick square to the blade's face and keeps its direction; a real brick turns flat against the blade. Friction, a pile of bricks and the hip torque while pushing are not modelled.")
    A("- **Support**: the robot sits on its belly while it sweeps, so no foot carries anything and there is no support triangle to leave; the other three legs are folded in the seat pose with their feet off the floor.")
    A("- **Which leg**: the front left only (it has the socket). The front right leg has no blade and its foot alone was not tried. A leg holding the duster, the mop or the leg gripper cannot sweep: the door is then off the leg and stands shut in the mouth.\n")
    return o


def panels(m, H, T, N, R):
    """Two more panels for tools6.render: the electronics with the lid taken away, and the tooling camera's view."""
    def make(Pt, spp):
        out = []; s = H.s
        its = [q for q in H.scene(H.SIT) if q[0] != "lid"]
        lab = [("main board", (m.XBD + 12, -45.0, m.ZBD1 + 2), (230, 150)), ("Pi (tooling)", (m.PI_XC, m.PI_YC + 12, m.PI1_Z + 3), (-300, -150)), ("Pi (navigation), under it", (m.PI_XC + 14, m.PI_YC - 30, m.PI2_Z), (-300, 60)),
               ("navigation camera", (m.NAV_O[0], m.NAV_O[1], m.NAV_O[2] + 8), (-160, -170)), ("tooling camera", (m.TOOL_O[0], m.TOOL_O[1], m.TOOL_O[2] + 4), (60, -190)),
               ("ribbon (tooling)", (5.0, m.LANE_Y, m.RIB_Z), (60, 170)), ("ribbon (navigation)", (-22.0, m.NAV_O[1], m.PI2_Z + 1), (330, -60)), ("Pi leads", (m.PI_XC + 18, m.PI_YC + 12, 20.0), (-330, 150))]
        out.append((Pt.shot(its, (5.0, 0.0, 22.0), (-0.42, -0.50, 0.76), 0.62 * H.DIST, 24, 0.0, spp, lab),
                    "Electronics, lid not drawn (Pis, cameras, ribbons come off with it)\nOne main board, two Pis stacked over it. Ribbons lime, Pi leads amber."))
        wire, ends = elec.frustum_wire(m.M_TOOL, 0.0)
        th = 12.0
        its = H.scene(H.work(th, m.AL_P)) + [(q, T[q], None, m.t6.COL[q.replace("_open", "")]) for q in ("gripper_chassis", "gc_servo", "gc_finger")] + [("gc_brick", T["gc_brick"], None, "#cc140f"), ("frustum", wire, None, "#00e5ff")]
        c = np.mean(ends, axis=0)
        lab = [("tooling camera", (m.TOOL_O[0], m.TOOL_O[1], m.TOOL_O[2] + 4), (-330, -40)), ("its view on the floor", (c[0], c[1], 0.5), (220, 60)), ("navigation camera", (m.NAV_O[0], m.NAV_O[1], m.NAV_O[2] + 8), (190, 40)),
               ("ribbon (tooling)", (20.0, m.LANE_Y, m.RIB_Z), (-150, -150))]
        out.append((Pt.shot(its, (m.XF + 30, 0.0, 10.0), (0.62, -0.52, 0.60), 0.80 * H.DIST, 24, 0.0, spp, lab),
                    f"Tooling camera's view cone (cyan), chassis gripper on\nBrick in the jaws {100*R['tool_jaw']:.0f} % seen, floor 20-40 mm ahead of the lip {100*R['tool_ahead']:.0f} %, lip itself {100*R['tool_mouth']:.0f} %."))
        return out
    return make
