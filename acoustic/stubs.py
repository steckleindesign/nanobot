# Run by gen_pcb.py (shares its namespace). Gives every GND / +3V3 / +1V0 surface pad a short
# track to a via that lands in that net's plane, so the autorouter never has to route those nets.
#
# It runs twice. STUB_PHASE = "fpga": only the FPGA is on the board in that corner; every ball that
# needs a via gets one. The capacitors under the FPGA are placed AFTER that, around those vias
# (gen_pcb.py), so no capacitor pad can sit on a ball's only via site. STUB_PHASE = "rest": all
# other pads. No via is ever put inside a pad.
import json
PHASE = STUB_PHASE

PLANE_NETS = ("+1V0", "+3V3", "GND", "+3V3_MIC")
VIA_D, VIA_H, STUB_W = 0.45, 0.2, 0.2
VR = VIA_D / 2
CLR = 0.14                     # copper to copper of another net
REACH = 2.5

def _rect(p):
    bb = p.GetBoundingBox()
    return ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())

PADS = []                       # (x0, y0, x1, y1, net, onF, onB, hole_radius)
for fp in board.GetFootprints():
    for p in fp.Pads():
        hole = ToMM(p.GetDrillSize().x) / 2 if p.GetDrillSize().x else 0.0
        thru = hole > 0
        rr = _rect(p)
        rnd = p.GetShape() == pcbnew.PAD_SHAPE_CIRCLE
        if rnd:                 # store a round pad as its centre point plus a radius
            cx_, cy_, rad = (rr[0] + rr[2]) / 2, (rr[1] + rr[3]) / 2, (rr[2] - rr[0]) / 2
            PADS.append((cx_, cy_, cx_, cy_, p.GetNetname(), thru or p.IsOnLayer(F), thru or p.IsOnLayer(B), hole, rad))
        else:
            PADS.append(rr + (p.GetNetname(), thru or p.IsOnLayer(F), thru or p.IsOnLayer(B), hole, 0.0))
CELL = 2.0
GRID = {}
for i, r in enumerate(PADS):
    for gx in range(int((r[0]-r[8]) // CELL) - 1, int((r[2]+r[8]) // CELL) + 2):
        for gy in range(int(r[1] // CELL) - 1, int(r[3] // CELL) + 2):
            GRID.setdefault((gx, gy), []).append(i)
def near_pads(x, y):
    return GRID.get((int(x // CELL), int(y // CELL)), ())
def d_rect(x, y, r):
    return math.hypot(max(r[0] - x, 0, x - r[2]), max(r[1] - y, 0, y - r[3])) - r[8]
def d_seg(px, py, a, b):
    (ax, ay), (bx, by) = a, b
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0 if L == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)

if PHASE == "fpga":
    VIAS, STUBS = [], []        # VIAS: (x, y, net)   STUBS: ((x, y), (x, y), layer, net)

def in_plane(net, x, y):
    in_core = IX0 - 0.45 < x < IX1 + 0.45 and IY0 - 0.45 < y < IY1 + 0.45
    if net == "+3V3":
        return not in_core
    if net == "+3V3_MIC":       # front copper, everywhere the 1.0 V copper is not
        m = 0.6
        return not ((FPGA_BOX[0] - 8 - m < x < FPGA_BOX[2] + m and FPGA_BOX[1] - m < y < FPGA_BOX[3] + m)
                    or (IX0 - m < x < IX1 + m and IY0 < y < SY0 + m) or (SX0 - m < x < SX1 + m and SY0 - m < y < SY1 + m))
    if net == "+1V0":
        m = 0.45
        return ((IX0 + m < x < IX1 - m and IY0 + m < y < SY0) or (SX0 + m < x < SX1 - m and SY0 + m < y < SY1 - m)
                or (FPGA_BOX[0] - 8.0 + m < x < FPGA_BOX[2] - m and FPGA_BOX[1] + m < y < FPGA_BOX[3] - m ))
    return True

def via_ok(x, y, net, inpad=False):
    if not (CX - HALF + 0.8 < x < CX + HALF - 0.8 and CY - HALF + 0.8 < y < CY + HALF - 0.8):
        return False
    if math.hypot(x - CX, y - CY) < CAMERA_R + 0.8:
        return False
    for i in near_pads(x, y):
        r = PADS[i]
        if inpad and r[4] == net and not r[7]:
            continue
        need = VR + (0.35 if r[7] else 0.1 if r[4] == net else CLR + 0.03)
        if d_rect(x, y, r) < need:
            return False
    for vx, vy, vn in VIAS:
        if abs(vx - x) < 1 and abs(vy - y) < 1 and math.hypot(vx - x, vy - y) < VIA_D + (0.2 if vn == net else 0.25):
            return False
    for a, b, _l, sn in STUBS:
        if sn != net and abs(a[0] - x) < 4 and abs(a[1] - y) < 4 and d_seg(x, y, a, b) < VR + STUB_W / 2 + CLR:
            return False
    return True

def stub_ok(a, b, layer, net, own):
    n = max(2, int(math.dist(a, b) / 0.08))
    for k in range(n + 1):
        x, y = a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n
        for i in near_pads(x, y):
            r = PADS[i]
            if i == own or r[4] == net and not r[7]:
                continue
            if not (r[5] if layer == F else r[6]):
                continue
            if d_rect(x, y, r) < STUB_W / 2 + (0.3 if r[7] else CLR):
                return False
        for vx, vy, vn in VIAS:
            if vn != net and math.hypot(vx - x, vy - y) < VR + STUB_W / 2 + CLR:
                return False
    for c, d, l2, sn in STUBS:
        if sn != net and l2 == layer and abs(c[0] - a[0]) < 6 and abs(c[1] - a[1]) < 6:
            for k in range(n + 1):
                x, y = a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n
                if d_seg(x, y, c, d) < STUB_W + CLR:
                    return False
    return True

OFFS = sorted(((ix * 0.25, iy * 0.25) for ix in range(-18, 19) for iy in range(-18, 19)),
              key=lambda o: math.hypot(*o))
todo = []
for ref, fp in REFS.items():
    if (ref == "U1") != (PHASE == "fpga"):
        continue
    for p in fp.Pads():
        if p.GetNetname() in PLANE_NETS and not p.GetDrillSize().x:
            if p.GetNetname() == "+1V0" and p.IsOnLayer(F):
                continue        # sits in the +1V0 copper on the front
            todo.append((0 if ref == "U1" else 1, ref, p))
ROWS = list("ABCDEFGHJKLMNPRTUVWY") + ["AA", "AB"]
def ring(num):
    m = re.match(r"([A-Z]+)(\d+)", num)
    r, c = ROWS.index(m.group(1)) + 1, int(m.group(2))
    return min(r, c, 23 - r, 23 - c)
access = []
for p in REFS["U1"].Pads():
    n = p.GetNetname()
    if PHASE == "fpga" and n and n not in PLANE_NETS and not n.startswith("unconnected") and ring(p.GetNumber()) >= 2:   # ring 1 leaves on the surface; ring 2 can be boxed in by its neighbours' vias
        access.append((-1, "U1", p))
for ref, fp in REFS.items():
    for p in fp.Pads():
        n = p.GetNetname()
        if PHASE == "rest" and ref != "U1" and p.IsOnLayer(F) and not p.GetDrillSize().x and n and n not in PLANE_NETS \
                and not n.startswith("unconnected") and FPGA_BOX[0] - 8 < ToMM(p.GetPosition().x) < FPGA_BOX[2] \
                and FPGA_BOX[1] < ToMM(p.GetPosition().y) < FPGA_BOX[3]:
            access.append((-1, ref, p))
todo = access + sorted(todo, key=lambda t: t[0])
pad_index = {}
k = 0
for fp in board.GetFootprints():
    for p in fp.Pads():
        pad_index[(fp.GetReference(), p.GetNumber(), p.GetPosition().x, p.GetPosition().y)] = k
        k += 1

FAILED = []
if PHASE == "fpga":
    CONNECTED = []              # (x, y, layer, net) of pads that already reach their plane
_bx = [ToMM(p.GetPosition().x) for p in REFS["U1"].Pads()]
_by = [ToMM(p.GetPosition().y) for p in REFS["U1"].Pads()]
FIELD = (min(_bx), min(_by), max(_bx), max(_by))        # FPGA ball field: its vias stay inside, not fencing it in
def try_pad(ref, p, far):
    net = p.GetNetname()
    if ref == "U1":
        _plane = in_plane
        def in_plane_(n, x, y):
            return FIELD[0] < x < FIELD[2] and FIELD[1] < y < FIELD[3] and _plane(n, x, y)
    else:
        in_plane_ = in_plane
    layer = F if p.IsOnLayer(F) else B
    px, py = ToMM(p.GetPosition().x), ToMM(p.GetPosition().y)
    own = pad_index[(ref, p.GetNumber(), p.GetPosition().x, p.GetPosition().y)]
    def ok():
        CONNECTED.append((px, py, layer, net)); return True
    # reuse a via of the same net that is already close
    for vx, vy, vn in sorted(VIAS, key=lambda v: math.hypot(v[0] - px, v[1] - py)):
        if vn == net and net in PLANE_NETS and math.hypot(vx - px, vy - py) < (3.0 if far else 1.3):
            if stub_ok((px, py), (vx, vy), layer, net, own):
                STUBS.append(((px, py), (vx, vy), layer, net)); return ok()
    if far:                     # or a pad of the same net, same side, that is already connected
        for qx, qy, ql, qn in sorted(CONNECTED, key=lambda c: math.hypot(c[0] - px, c[1] - py)):
            if qn == net and ql == layer and 0 < math.hypot(qx - px, qy - py) < 3.0:
                if stub_ok((px, py), (qx, qy), layer, net, own):
                    STUBS.append(((px, py), (qx, qy), layer, net)); return ok()
    for ox, oy in OFFS:
        if math.hypot(ox, oy) > (4.5 if far else REACH):
            break
        x, y = round((px + ox) * 4) / 4, round((py + oy) * 4) / 4
        if in_plane_(net, x, y) and via_ok(x, y, net) and stub_ok((px, py), (x, y), layer, net, own):
            VIAS.append((x, y, net)); STUBS.append(((px, py), (x, y), layer, net)); return ok()
    return False
INPAD = []
retry = [(ref, p) for _prio, ref, p in todo if not try_pad(ref, p, False)]
if PHASE == "rest":
    retry = U1_LEFT + retry     # FPGA balls still open after the first phase get another go
for _round in range(3):
    retry = [(ref, p) for ref, p in retry if not try_pad(ref, p, True)]
NOACCESS = [f"{r}.{p.GetNumber()}" for r, p in retry if p.GetNetname() not in PLANE_NETS]
if PHASE == "fpga":
    assert not NOACCESS, f"FPGA signal balls without a via site: {NOACCESS}"
    U1_LEFT = [(r, p) for r, p in retry if p.GetNetname() in PLANE_NETS]
    print(f"FPGA phase: {len(VIAS)} vias, {len(STUBS)} ball stubs, {len(U1_LEFT)} supply balls still open")
retry = [(r, p) for r, p in retry if p.GetNetname() in PLANE_NETS]
FAILED = [f"{ref}.{p.GetNumber()}({p.GetNetname()})" for ref, p in retry]

def add_stub_copper(brd, nets):
    for x, y, net in VIAS:
        v = pcbnew.PCB_VIA(brd)
        v.SetPosition(V(x, y)); v.SetDrill(FromMM(VIA_H)); v.SetNet(nets[net])
        v.SetLayerPair(F, B)
        try:
            v.SetWidth(F, FromMM(VIA_D))
        except TypeError:
            v.SetWidth(FromMM(VIA_D))
        brd.Add(v)
    for a, b, layer, net in STUBS:
        t = pcbnew.PCB_TRACK(brd)
        t.SetStart(V(*a)); t.SetEnd(V(*b)); t.SetWidth(FromMM(STUB_WIDTHS.get((tuple(a), tuple(b)), STUB_W))); t.SetLayer(layer); t.SetNet(nets[net])
        brd.Add(t)

if PHASE == "rest":
    # pads still open: the autorouter joins each one to the nearest via of its net, under a private net name
    LEFT, PLN = [], {}              # LEFT: (ref, pad number, private net)   PLN: private net -> (real net, via index)
    for ref, p in retry:
        px, py, net = ToMM(p.GetPosition().x), ToMM(p.GetPosition().y), p.GetNetname()
        vi = min((i for i, v in enumerate(VIAS) if v[2] == net), key=lambda i: math.hypot(VIAS[i][0] - px, VIAS[i][1] - py))
        name = f"PLN_{vi}"
        PLN[name] = (net, vi); LEFT.append((ref, p.GetNumber(), name))
    (HERE / "stubs.json").write_text(json.dumps({"vias": VIAS, "stubs": STUBS, "pln": {k: v[0] for k, v in PLN.items()},
                                                    "widths": [[list(a), list(b), w] for (a, b), w in STUB_WIDTHS.items()]}))
    print(f"access vias for routed nets: {len(access) - len(NOACCESS)} placed, {len(NOACCESS)} without: {' '.join(NOACCESS)}")
    print(f"plane stubs: {len(STUBS)} pads on {len(VIAS)} vias ({len(INPAD)} in-pad: {' '.join(INPAD)}); left for the router: {len(FAILED)}: {' '.join(FAILED[:40])}")
