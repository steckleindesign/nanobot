#!/usr/bin/env python3
"""Close the connections the autorouter left open, one at a time, with a grid maze search.

  python3 finish_route.py IN.kicad_pcb OUT.kicad_pcb [net ...]

Every existing track, via and pad stays where it is. For each net that is split into separate
pieces, the smallest piece is joined to any other piece by the cheapest path over F / In2 / In3 / B
(vias allowed). The search core is maze.c. KiCad's DRC is the judge afterwards (drc_final.rpt).
If a pad is walled in, the cheapest blocking track of another net is cut, the pad is connected, and
the cut net is joined again by another path (up to MAXDEPTH levels deep). Loose ends are trimmed.

The whole chain is run by finish_board.py (gen_sch.py -> gen_pcb.py -> route_run.py ab -> route_import.py
-> finish_board.py). Options, all through the environment: EVICT=1 moves other nets' front tracks out of
the +1V0 feed area, ZFIX=1 joins pieces of copper-pour nets their pour does not reach, CLEAN=1 trims loose
ends, WIDEN=1 widens sub-0.1 mm tracks, RIPAT="net:x,y;..." removes a track so it is routed again,
INPAD=1 would allow a via in the net's own pad (off: this board has none), FORCE / PAIR / NOVIA for hand fixes.
"""
import ctypes
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pcbnew
from pcbnew import ToMM, FromMM

HERE = Path(__file__).resolve().parent
G = float(os.environ.get("GRID", 0.05))            # grid pitch, mm
X0 = Y0 = 100.0
SIZE = 100.0
N = int(round(SIZE / G)) + 1
LAYERS = [pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.In3_Cu, pcbnew.B_Cu]
LIDX = {l: i for i, l in enumerate(LAYERS)}
CLR = 0.127
MARG = float(os.environ.get("MARG", 0.02))
VIA_D, VIA_DRILL = 0.45, 0.2
HOLE_CLR = 0.25
EDGE = 0.3
REACH = 0.6
VIACOST = int(os.environ.get("VIACOST", 400))

so = HERE / "maze.so"
if not so.exists() or so.stat().st_mtime < (HERE / "maze.c").stat().st_mtime:
    subprocess.run(["gcc", "-O2", "-shared", "-fPIC", "-o", str(so), str(HERE / "maze.c")], check=True)
lib = ctypes.CDLL(str(so))
u8p = np.ctypeslib.ndpointer(np.uint8, flags="C_CONTIGUOUS")
lib.route.argtypes = [ctypes.c_int] * 3 + [u8p] * 5 + [ctypes.c_int, np.ctypeslib.ndpointer(np.int32), ctypes.c_int,
                                                       ctypes.POINTER(ctypes.c_uint32)]
lib.route.restype = ctypes.c_int


# ---------------------------------------------------------------- geometry of what is on the board
class Item:
    __slots__ = ("kind", "net", "layers", "a", "b", "r", "poly", "hole", "smd", "bbox", "ref")

def seg_d(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 < 1e-12:
        return np.hypot(px - ax, py - ay)
    t = np.clip(((px - ax) * dx + (py - ay) * dy) / L2, 0, 1)
    return np.hypot(px - (ax + t * dx), py - (ay + t * dy))

def poly_d(px, py, pts):
    px = np.asarray(px, float); py = np.asarray(py, float)
    d = np.full(px.shape, 1e9)
    inside = np.zeros(px.shape, bool)
    n = len(pts)
    for i in range(n):
        ax, ay = pts[i]; bx, by = pts[(i + 1) % n]
        d = np.minimum(d, seg_d(px, py, ax, ay, bx, by))
        if ay != by:
            cond = (ay > py) != (by > py)
            xi = ax + (py - ay) * (bx - ax) / (by - ay)
            inside ^= cond & (px < xi)
    return np.where(inside, -d, d)

def item_d(it, px, py):
    """distance from points to the item's copper edge (negative inside)"""
    if it.kind == "poly":
        return poly_d(px, py, it.poly)
    return seg_d(px, py, it.a[0], it.a[1], it.b[0], it.b[1]) - it.r

def load_items(board):
    items = []
    for t in board.GetTracks():
        it = Item(); it.net = t.GetNetname(); it.poly = None; it.hole = 0.0; it.smd = False; it.ref = t
        if t.GetClass() == "PCB_VIA":
            p = t.GetPosition()
            it.kind = "via"; it.a = it.b = (ToMM(p.x), ToMM(p.y)); it.r = ToMM(t.GetWidth(pcbnew.F_Cu)) / 2
            it.layers = {0, 1, 2, 3}; it.hole = ToMM(t.GetDrill()) / 2
        else:
            if t.GetLayer() not in LIDX:
                continue
            s, e = t.GetStart(), t.GetEnd()
            it.kind = "track"; it.a = (ToMM(s.x), ToMM(s.y)); it.b = (ToMM(e.x), ToMM(e.y)); it.r = ToMM(t.GetWidth()) / 2
            it.layers = {LIDX[t.GetLayer()]}
        items.append(it)
    for f in board.GetFootprints():
        for p in f.Pads():
            lays = {i for l, i in LIDX.items() if p.IsOnLayer(l)}
            drill = ToMM(p.GetDrillSize().x) / 2
            if drill > 0:
                lays = {0, 1, 2, 3}
            if not lays:
                continue
            it = Item(); it.net = p.GetNetname(); it.layers = lays; it.hole = drill; it.ref = p
            it.smd = drill == 0
            c = p.GetPosition(); c = (ToMM(c.x), ToMM(c.y))
            lay = pcbnew.F_Cu if p.IsOnLayer(pcbnew.F_Cu) else pcbnew.B_Cu
            sx, sy = ToMM(p.GetSizeX()), ToMM(p.GetSizeY())
            if p.GetShape(lay) == pcbnew.PAD_SHAPE_CIRCLE:
                it.kind = "pad"; it.a = it.b = c; it.r = max(sx / 2, 0.0)
                if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                    it.r = drill
            else:
                ps = p.GetEffectivePolygon(lay, pcbnew.ERROR_OUTSIDE)
                o = ps.Outline(0)
                it.kind = "poly"; it.poly = [(ToMM(o.CPoint(i).x), ToMM(o.CPoint(i).y)) for i in range(o.PointCount())]
                it.a = it.b = c; it.r = 0
            items.append(it)
    for it in items:
        if it.kind == "poly":
            xs = [q[0] for q in it.poly]; ys = [q[1] for q in it.poly]
            it.bbox = (min(xs), min(ys), max(xs), max(ys))
        else:
            it.bbox = (min(it.a[0], it.b[0]) - it.r, min(it.a[1], it.b[1]) - it.r,
                       max(it.a[0], it.b[0]) + it.r, max(it.a[1], it.b[1]) + it.r)
    return items

def window(bbox, reach):
    i0 = max(0, int(math.floor((bbox[0] - reach - X0) / G))); i1 = min(N - 1, int(math.ceil((bbox[2] + reach - X0) / G)))
    j0 = max(0, int(math.floor((bbox[1] - reach - Y0) / G))); j1 = min(N - 1, int(math.ceil((bbox[3] + reach - Y0) / G)))
    if i1 < i0 or j1 < j0:
        return None
    xs = X0 + np.arange(i0, i1 + 1) * G; ys = Y0 + np.arange(j0, j1 + 1) * G
    XX, YY = np.meshgrid(xs, ys)
    return i0, i1, j0, j1, XX, YY

def pieces(it):
    """long tracks are stamped in short pieces so the windows stay small"""
    if it.kind != "track":
        return [it]
    L = math.dist(it.a, it.b)
    n = max(1, int(L / 2.0))
    if n == 1:
        return [it]
    out = []
    for k in range(n):
        s = Item(); s.kind = "track"; s.net = it.net; s.layers = it.layers; s.r = it.r; s.poly = None; s.hole = 0; s.smd = False
        s.a = (it.a[0] + (it.b[0] - it.a[0]) * k / n, it.a[1] + (it.b[1] - it.a[1]) * k / n)
        s.b = (it.a[0] + (it.b[0] - it.a[0]) * (k + 1) / n, it.a[1] + (it.b[1] - it.a[1]) * (k + 1) / n)
        s.bbox = (min(s.a[0], s.b[0]) - s.r, min(s.a[1], s.b[1]) - s.r, max(s.a[0], s.b[0]) + s.r, max(s.a[1], s.b[1]) + s.r)
        out.append(s)
    return out

def stamp(D, it):
    """lower D (L x N x N distance-to-copper) by one item"""
    for s in pieces(it):
        w = window(s.bbox, REACH)
        if not w:
            continue
        i0, i1, j0, j1, XX, YY = w
        d = item_d(s, XX, YY).astype(np.float32)
        if s.hole > 0:   # a drilled hole needs HOLE_CLR to copper: express it as an equivalent copper distance
            dh = (np.hypot(XX - s.a[0], YY - s.a[1]) - s.hole - (HOLE_CLR - CLR)).astype(np.float32)
            d = np.minimum(d, dh)
        for l in s.layers:
            v = D[l, j0:j1 + 1, i0:i1 + 1]
            np.minimum(v, d, out=v)

def stamp2(F, it, fn):
    w = window(it.bbox, REACH)
    if not w:
        return
    i0, i1, j0, j1, XX, YY = w
    v = F[j0:j1 + 1, i0:i1 + 1]
    np.minimum(v, fn(XX, YY).astype(np.float32), out=v)


# ---------------------------------------------------------------- which pieces of a net hang together
def islands(net_items):
    n = len(net_items)
    par = list(range(n))
    def find(i):
        while par[i] != i:
            par[i] = par[par[i]]; i = par[i]
        return i
    def anchors(it):
        return [it.a, it.b] if it.kind == "track" else [it.a]
    for i in range(n):
        A = net_items[i]
        for j in range(n):
            if i == j or find(i) == find(j):
                continue
            B = net_items[j]
            if not (A.layers & B.layers):
                continue
            for (x, y) in anchors(A):
                if x < B.bbox[0] - 0.01 or x > B.bbox[2] + 0.01 or y < B.bbox[1] - 0.01 or y > B.bbox[3] + 0.01:
                    continue
                if float(item_d(B, x, y)) <= 0.002:
                    par[find(i)] = find(j)
                    break
    groups = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(net_items[i])
    return list(groups.values())

def cells_of(group):
    """grid cell (l, j, i) -> exact point on the copper centre line it stands for"""
    out = {}
    def put(l, x, y):
        i = int(round((x - X0) / G)); j = int(round((y - Y0) / G))
        if 0 <= i < N and 0 <= j < N:
            k = (l, j, i)
            cx, cy = X0 + i * G, Y0 + j * G
            if k not in out or math.hypot(x - cx, y - cy) < math.hypot(out[k][0] - cx, out[k][1] - cy):
                out[k] = (x, y)
    for it in group:
        if it.kind == "track":
            L = math.dist(it.a, it.b); n = max(1, int(math.ceil(L / (G / 2))))
            for k in range(n + 1):
                for l in it.layers:
                    put(l, it.a[0] + (it.b[0] - it.a[0]) * k / n, it.a[1] + (it.b[1] - it.a[1]) * k / n)
        else:
            for l in it.layers:
                put(l, it.a[0], it.a[1])
    return out


# ---------------------------------------------------------------- main
# FORCE="net:x,y,dia;..." allows a via of that diameter at that spot for that net even where the normal
# clearance test says no (used for FPGA balls that sit under a decoupling-capacitor pad).
FORCE = {}
for part in filter(None, os.environ.get("FORCE", "").split(";")):
    n_, xyz = part.split(":"); FORCE.setdefault(n_, []).append(tuple(float(v) for v in xyz.split(",")))
# PAIR="net:REF.pad:REF.pad;..." joins two given pads directly (for nets that are otherwise joined by zones)
PAIRS = [tuple(s.split(":")) for s in filter(None, os.environ.get("PAIR", "").split(";"))]
RIP = int(os.environ.get("RIP", 200))        # extra cost per cell for cutting through another net's track
MAXDEPTH = int(os.environ.get("MAXDEPTH", 4))

class Router:
    def __init__(self, board):
        self.board = board
        self.nets = board.GetNetsByName()
        self.items = load_items(board)
        self.by_net = {}
        for it in self.items:
            if it.net:
                self.by_net.setdefault(it.net, []).append(it)
        self.session = set()        # ids of items added in this run: never ripped
        self.journal = []
        self.extra = np.zeros((4, N, N), np.uint8)
        self.fblock = np.zeros((N, N), bool)   # front copper reserved for the +1V0 feed (see EVICT)
        step = 0.5; m = int(SIZE / step) + 1
        for z in board.Zones():     # F.Cu inside the +1V0 feed zone costs extra, so the feed is not cut up without need
            if z.GetLayer() == pcbnew.F_Cu and z.GetBoundingBox().GetWidth() < FromMM(SIZE * 0.8):   # not the board-wide pour
                o = z.Outline(); zb = z.GetBoundingBox()
                coarse = np.zeros((m, m), np.uint8)
                for j in range(m):
                    for i in range(m):
                        p = pcbnew.VECTOR2I_MM(X0 + i * step, Y0 + j * step)
                        if zb.Contains(p) and o.Contains(p):
                            coarse[j, i] = 20
                k = int(round(step / G))
                big = np.kron(coarse, np.ones((k, k), np.uint8))[:N, :N]
                self.extra[0, :big.shape[0], :big.shape[1]] = big
                if os.environ.get("EVICT") and z.GetNetname() == "+1V0":
                    self.fblock[:big.shape[0], :big.shape[1]] = big > 0
                    ub = board.FindFootprintByReference("U1").GetBoundingBox(False, False)     # under the FPGA stays open
                    self.fblock[int((ToMM(ub.GetTop()) - Y0) / G):int((ToMM(ub.GetBottom()) - Y0) / G) + 1,
                                int((ToMM(ub.GetLeft()) - X0) / G):int((ToMM(ub.GetRight()) - X0) / G) + 1] = False
        self.edge = np.ones((N, N), bool)
        e = int(math.ceil((EDGE + 0.25) / G))
        self.edge[e:N - e, e:N - e] = False
        ax = X0 + np.arange(N) * G
        for d in board.GetDrawings():       # round cut-outs inside the board
            if d.GetLayer() == pcbnew.Edge_Cuts and d.GetShape() == pcbnew.SHAPE_T_CIRCLE:
                cx, cy, rr = ToMM(d.GetStart().x), ToMM(d.GetStart().y), ToMM(d.GetRadius())
                self.edge |= np.hypot(ax[None, :] - cx, ax[:, None] - cy) < rr + EDGE + 0.25

    # ---- board edits, journalled so a failed attempt can be undone
    def _mk(self, it):
        if it.kind == "track":
            t = pcbnew.PCB_TRACK(self.board); t.SetStart(pcbnew.VECTOR2I_MM(*it.a)); t.SetEnd(pcbnew.VECTOR2I_MM(*it.b))
            t.SetLayer(LAYERS[next(iter(it.layers))]); t.SetWidth(FromMM(it.r * 2))
        else:
            t = pcbnew.PCB_VIA(self.board); t.SetPosition(pcbnew.VECTOR2I_MM(*it.a)); t.SetDrill(FromMM(it.hole * 2))
            t.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); t.SetWidth(pcbnew.F_Cu, FromMM(it.r * 2))
        t.SetNet(self.nets[it.net]); self.board.Add(t); it.ref = t
    def add(self, it, log=True):
        self._mk(it)
        if it.kind == "track":      # use the coordinates KiCad actually stored
            it.a = (ToMM(it.ref.GetStart().x), ToMM(it.ref.GetStart().y)); it.b = (ToMM(it.ref.GetEnd().x), ToMM(it.ref.GetEnd().y))
        it.bbox = (min(it.a[0], it.b[0]) - it.r, min(it.a[1], it.b[1]) - it.r, max(it.a[0], it.b[0]) + it.r, max(it.a[1], it.b[1]) + it.r)
        self.items.append(it); self.by_net.setdefault(it.net, []).append(it)
        if log:
            self.journal.append(("add", it)); self.session.add(id(it))
    def remove(self, it, log=True):
        self.board.Remove(it.ref); self.items.remove(it); self.by_net[it.net].remove(it)
        if log:
            self.journal.append(("del", it))
    def rollback(self, mark):
        while len(self.journal) > mark:
            op, it = self.journal.pop()
            if op == "add":
                self.remove(it, log=False); self.session.discard(id(it))
            else:
                self.add(it, log=False)
    def new_item(self, kind, net, l, a, b, r, hole=0.0):
        it = Item(); it.kind = kind; it.net = net; it.layers = {l} if kind == "track" else {0, 1, 2, 3}
        it.a = a; it.b = b; it.r = r; it.poly = None; it.hole = hole; it.smd = False; it.ref = None; it.bbox = None
        return it

    # ---- fields
    def fields(self, net, split_soft):
        """D: distance to foreign copper that must be respected. S: distance to foreign tracks that may be cut."""
        D = np.full((4, N, N), 9.0, np.float32)
        S = np.full((4, N, N), 9.0, np.float32) if split_soft else None
        Hd = np.full((N, N), 9.0, np.float32); Pd = np.full((N, N), 9.0, np.float32)
        for it in self.items:
            if it.net != net:
                soft = split_soft and it.kind == "track" and id(it) not in self.session and it.net not in self.frozen
                stamp(S if soft else D, it)
            if it.hole > 0:
                stamp2(Hd, it, lambda X, Y, it=it: np.hypot(X - it.a[0], Y - it.a[1]) - it.hole)
            if it.smd and it.kind in ("pad", "poly"):
                stamp2(Pd, it, lambda X, Y, it=it: item_d(it, X, Y))
        return D, S, Hd, Pd

    def search(self, net, groups, width, rip):
        D, S, Hd, Pd = self.fields(net, rip)
        thr = width / 2 + CLR + MARG
        blocked = (D < thr) | self.edge[None]
        if net != "+1V0":
            blocked[0] |= self.fblock
        allD = np.minimum(D, S) if rip else D
        vthr = VIA_D / 2 + CLR + MARG
        holes = (Hd >= VIA_DRILL / 2 + HOLE_CLR + MARG) & ~self.edge
        clean = (allD.min(axis=0) >= vthr) & holes
        # a via in the middle of one of the net's own SMD pads (needs filled and capped vias) costs double
        own = np.zeros((N, N), bool)
        for it in (self.by_net[net] if os.environ.get("INPAD") else []):     # off unless INPAD=1: no vias in pads
            if it.smd and it.kind in ("pad", "poly") and float(item_d(it, it.a[0], it.a[1])) <= -(VIA_D / 2 - 0.03):
                i = int(round((it.a[0] - X0) / G)); j = int(round((it.a[1] - Y0) / G))
                if abs(X0 + i * G - it.a[0]) < 1e-6 and abs(Y0 + j * G - it.a[1]) < 1e-6:
                    own[j, i] = True
        viaok = np.where(clean & (Pd >= VIA_D / 2 + 0.05), 1, 0).astype(np.uint8)
        viaok[clean & own & (viaok == 0)] = 2
        if rip:      # a via that needs other nets' tracks cut on some layer: five times the cost
            hard = (D.min(axis=0) >= vthr) & holes & ((Pd >= VIA_D / 2 + 0.05) | own)
            viaok[hard & (viaok == 0)] = 5
        extra = self.extra
        if rip:
            extra = self.extra.copy(); extra[(S < thr) & ~blocked] = RIP
        for part in filter(None, os.environ.get("NOVIA", "").split(";")):    # NOVIA="x0,y0,x1,y1;..." no new vias in these boxes
            bx0, by0, bx1, by1 = (int(round((float(v) - X0) / G)) for v in part.split(","))
            viaok[by0:by1 + 1, bx0:bx1 + 1] = 0
        for (fx, fy, fd) in FORCE.get(net, []):      # hand-picked via sites (see FORCE)
            viaok[int(round((fy - Y0) / G)), int(round((fx - X0) / G))] = 1
        blocked = np.ascontiguousarray(blocked.astype(np.uint8)); viaok = np.ascontiguousarray(viaok)
        def ends(group):
            # a new track may start anywhere on existing copper that is at least as wide as itself; on
            # narrower copper only where the wider track still clears the neighbours
            wide = cells_of([it for it in group if it.kind != "track" or it.r * 2 >= width - 1e-6])
            for k, v in cells_of([it for it in group if it.kind == "track" and it.r * 2 < width - 1e-6]).items():
                if not blocked[k]:
                    wide.setdefault(k, v)
            return wide
        best = None
        for grp in groups[:-1]:
            s_cells = ends(grp)
            d_cells = {}
            for g2 in groups:
                if g2 is not grp:
                    d_cells.update(ends(g2))
            for k, v in getattr(self, "extra_dst", {}).items():     # pour copper of the same net counts as a target
                d_cells.setdefault(k, v)
            src = np.zeros((4, N, N), np.uint8); dst = np.zeros((4, N, N), np.uint8)
            for k in s_cells: src[k] = 1
            for k in d_cells: dst[k] = 1
            out = np.zeros(400000, np.int32); cost = ctypes.c_uint32(0)
            n = lib.route(4, N, N, blocked, viaok, extra, src, dst, VIACOST, out, len(out), ctypes.byref(cost))
            if n > 0:
                cand = (cost.value, out[:n][::-1].copy(), s_cells, d_cells)
                if not rip:
                    return cand[1:]
                if best is None or cand[0] < best[0]:
                    best = cand
        return best[1:] if best else None

    def lay(self, net, path, s_cells, d_cells, width):
        nodes = [(int(p // (N * N)), int(p % (N * N) // N), int(p % N)) for p in path]
        pts = [(l, X0 + i * G, Y0 + j * G) for l, j, i in nodes]
        new = []
        def track(l, a, b):
            if math.dist(a, b) < 1e-4:
                return
            it = self.new_item("track", net, l, tuple(a), tuple(b), width / 2); self.add(it); new.append(it)
        # start and end on the existing copper's exact centre line, not on the grid point next to it
        if len(pts) > 1 and pts[1][0] == pts[0][0]:
            pts[0] = (pts[0][0],) + tuple(s_cells[nodes[0]])
        else:
            track(pts[0][0], s_cells[nodes[0]], pts[0][1:])
        if len(pts) > 1 and pts[-2][0] == pts[-1][0]:
            pts[-1] = (pts[-1][0],) + tuple(d_cells[nodes[-1]])
        else:
            track(pts[-1][0], pts[-1][1:], d_cells[nodes[-1]])
        def flush(run):
            k = 0
            while k < len(run) - 1:
                m2 = k + 1
                dx, dy = run[m2][1] - run[k][1], run[m2][2] - run[k][2]
                while m2 + 1 < len(run) and abs((run[m2 + 1][1] - run[m2][1]) - dx) < 1e-9 and abs((run[m2 + 1][2] - run[m2][2]) - dy) < 1e-9:
                    m2 += 1
                track(run[k][0], run[k][1:], run[m2][1:])
                k = m2
        run = [pts[0]]; nv = 0
        for p in pts[1:]:
            if p[0] != run[-1][0]:
                flush(run)
                vd = next((fd for fx, fy, fd in FORCE.get(net, []) if abs(fx - p[1]) < 1e-6 and abs(fy - p[2]) < 1e-6), VIA_D)
                it = self.new_item("via", net, 0, (p[1], p[2]), (p[1], p[2]), vd / 2, VIA_DRILL / 2); self.add(it); new.append(it); nv += 1
                run = [p]
            else:
                run.append(p)
        flush(run)
        length = sum(math.dist(i.a, i.b) for i in new if i.kind == "track")
        return length, nv, pts

    def victims(self, net, path, width):
        """tracks of other nets that the path cuts through"""
        thr = width / 2 + CLR + MARG
        nodes = [(int(p // (N * N)), X0 + int(p % N) * G, Y0 + int(p % (N * N) // N) * G) for p in path]
        vias = [(b[1], b[2]) for a, b in zip(nodes, nodes[1:]) if a[0] != b[0]]
        vthr = VIA_D / 2 + CLR + MARG
        out = []
        for it in self.items:
            if it.kind != "track" or it.net == net or id(it) in self.session or it.net in self.frozen:
                continue
            l = next(iter(it.layers))
            pts = [(x, y) for ll, x, y in nodes if ll == l and it.bbox[0] - thr <= x <= it.bbox[2] + thr and it.bbox[1] - thr <= y <= it.bbox[3] + thr]
            if pts and float(np.min(item_d(it, np.array([q[0] for q in pts]), np.array([q[1] for q in pts])))) < thr:
                out.append(it)
            elif any(it.bbox[0] - vthr <= x <= it.bbox[2] + vthr and it.bbox[1] - vthr <= y <= it.bbox[3] + vthr
                     and float(item_d(it, x, y)) < vthr for x, y in vias):
                out.append(it)
        return out

    def prune(self, net):
        """drop or shorten track ends that lead nowhere, and vias that join nothing"""
        its = self.by_net[net]
        n0 = len(islands(its)); removed = 0
        def touches(o, it, x, y):
            return (o is not it and (o.layers & it.layers) and o.bbox[0] - 0.01 <= x <= o.bbox[2] + 0.01
                    and o.bbox[1] - 0.01 <= y <= o.bbox[3] + 0.01 and float(item_d(o, x, y)) <= 0.002)
        changed = True
        while changed:
            changed = False
            for it in list(its):
                if it.kind == "track":
                    free = [not any(touches(o, it, x, y) for o in its) for (x, y) in (it.a, it.b)]
                    short = math.dist(it.a, it.b) < it.r * 2
                    if not (free[0] or free[1] or short):
                        continue
                elif it.kind == "via":
                    touching = [o for o in its if o is not it and o.kind != "via" and any(
                        math.dist(a, it.a) <= it.r + 0.002 for a in ([o.a, o.b] if o.kind == "track" else [o.a]))]
                    if any(o.kind != "track" for o in touching) or len({next(iter(o.layers)) for o in touching}) >= 2:
                        continue
                else:
                    continue
                self.remove(it)
                if len(islands(its)) <= n0:
                    removed += 1; changed = True
                    continue
                self.journal.pop(); self.add(it, log=False)       # needed: keep it, but cut a free end back to the last junction
                if it.kind != "track" or not (free[0] or free[1]):
                    continue
                dx, dy = it.b[0] - it.a[0], it.b[1] - it.a[1]; L2 = dx * dx + dy * dy
                ts = []
                for o in its:
                    if o is it or not (o.layers & it.layers):
                        continue
                    for (x, y) in ([o.a, o.b] if o.kind == "track" else [o.a]):
                        if it.bbox[0] - 0.01 <= x <= it.bbox[2] + 0.01 and it.bbox[1] - 0.01 <= y <= it.bbox[3] + 0.01 and float(item_d(it, x, y)) <= 0.002:
                            ts.append(min(1.0, max(0.0, ((x - it.a[0]) * dx + (y - it.a[1]) * dy) / L2)))
                if not ts:
                    continue
                t0 = min(ts) if free[0] else 0.0; t1 = max(ts) if free[1] else 1.0
                if t1 - t0 < 1e-6 or (t0 < 1e-6 and t1 > 1 - 1e-6):
                    continue
                na = (it.a[0] + dx * t0, it.a[1] + dy * t0); nb = (it.a[0] + dx * t1, it.a[1] + dy * t1)
                new = self.new_item("track", net, next(iter(it.layers)), na, nb, it.r)
                self.remove(it); self.add(new)
                if len(islands(its)) > n0:        # rounding broke the joint: put the original back
                    self.remove(new); self.add(it)
                    self.journal = self.journal[:-4]; self.session.discard(id(new))
                else:
                    self.session.discard(id(new)); removed += 1; changed = True
        return removed

    def join(self, net, depth=0, pair=None):
        """make the net one piece; returns True on success"""
        ind = "  " * (depth + 1)
        power = net in ("+5V", "VBUS") or net.startswith("SW_")          # the board's "Power" net class
        hw2 = 0.4 if power else 0.2 if net.startswith("+") or net == "GND" else 0.127
        while True:
            groups = islands(self.by_net[net])
            if pair:
                if pair == "done":
                    return True
                groups = [list(pair[0]) if isinstance(pair[0], list) else [pair[0]],
                          list(pair[1]) if isinstance(pair[1], list) else [pair[1]]]; pair = "done"
            if len(groups) < 2:
                return True
            groups.sort(key=len)
            for width in ([0.4, 0.3] if power else [0.4, 0.3, 0.2] if net in self.zone_nets else [hw2, 0.127] if hw2 > 0.127 else [hw2]):
                r = self.search(net, groups, width, rip=False)
                if r:
                    break
            if r:
                length, nv, pts = self.lay(net, *r, width)
                print(f"{ind}{net}: joined, {length:.1f} mm, {nv} vias, width {width}, ({pts[0][1]:.2f},{pts[0][2]:.2f}) -> ({pts[-1][1]:.2f},{pts[-1][2]:.2f})", flush=True)
                continue
            if power:
                print(f"{ind}{net}: no path at power width", flush=True)
                return False
            if depth >= MAXDEPTH:
                print(f"{ind}{net}: no path, rip-up depth limit", flush=True)
                return False
            width = 0.127
            r = self.search(net, groups, width, rip=True)
            if not r:
                print(f"{ind}{net}: NO PATH even when cutting other tracks ({len(groups)} pieces)", flush=True)
                return False
            vic = self.victims(net, r[0], width)
            if not vic:
                print(f"{ind}{net}: rip path found but no victim identified", flush=True)
                return False
            vnets = sorted({v.net for v in vic})
            print(f"{ind}{net}: cutting {len(vic)} track piece(s) of {vnets}", flush=True)
            for v in vic:
                self.remove(v)
            length, nv, pts = self.lay(net, *r, width)
            print(f"{ind}{net}: joined, {length:.1f} mm, {nv} vias, ({pts[0][1]:.2f},{pts[0][2]:.2f}) -> ({pts[-1][1]:.2f},{pts[-1][2]:.2f})", flush=True)
            for vn in vnets:
                if not self.join(vn, depth + 1):
                    return False
                self.prune(vn)

def main():
    src_pcb, out_pcb = sys.argv[1], sys.argv[2]
    only = sys.argv[3:]
    board = pcbnew.LoadBoard(src_pcb)
    if os.environ.get("WIDEN"):         # the autorouter's neck-downs: nothing narrower than 0.1 mm
        k = 0
        for t in board.GetTracks():
            if t.GetClass() == "PCB_TRACK" and ToMM(t.GetWidth()) < 0.0999:
                t.SetWidth(FromMM(0.1)); k += 1
        print("tracks widened to 0.1 mm:", k, flush=True)
    R = Router(board)
    ZN = {z.GetNetname() for z in board.Zones()}          # nets joined by copper pours: not judged by track islands
    R.frozen = {"USB_DP", "USB_DM", "USB_DP_C", "USB_DM_C"} | ZN
    R.zone_nets = ZN
    todo = []
    for net, its in sorted(R.by_net.items()):
        if only and net not in only:
            continue
        if net in ZN:
            continue                      # joined by zones, not judged here (see ZFIX)
        g = islands(its)
        if len(g) > 1:
            todo.append((net, len(g)))
    done, failed = [], []
    for part in filter(None, os.environ.get("RIPAT", "").split(";")):    # RIPAT="net:x,y;..." removes that net's track at that point
        net, xy = part.split(":"); x, y = (float(v) for v in xy.split(","))
        hit = [it for it in R.by_net[net] if it.kind == "track" and float(item_d(it, x, y)) <= 0.002]
        for it in hit:
            R.remove(it)
        print(f"  {net}: removed {len(hit)} track(s) at ({x},{y}), then {R.prune(net)} loose end(s)", flush=True)
        if not any(net == t[0] for t in todo) and len(islands(R.by_net[net])) > 1:
            todo.append((net, 2))
    if os.environ.get("EVICT"):         # other nets' front-side tracks leave the +1V0 feed area beside the FPGA
        hit = set()
        for it in list(R.items):
            if it.kind == "track" and 0 in it.layers and it.net != "+1V0" and any(
                    R.fblock[min(N - 1, max(0, int(round((y - Y0) / G)))), min(N - 1, max(0, int(round((x - X0) / G))))] for x, y in (it.a, it.b)):
                R.remove(it); hit.add(it.net)
        for net in sorted(hit):
            if net not in ZN:
                R.prune(net)
                if not any(net == t[0] for t in todo) and len(islands(R.by_net[net])) > 1 and not only:
                    todo.append((net, 2))
        print("evicted from the +1V0 feed area:", sorted(hit), flush=True)
    print("split nets:", todo, flush=True)
    def zone_groups(net):
        """pieces of a pour net: track-level pieces, merged wherever one filled pour area holds a via or pad of each"""
        its = R.by_net[net]; gs = islands(its)
        idx = {id(it): k for k, g in enumerate(gs) for it in g}; par = list(range(len(gs)))
        def find(i):
            while par[i] != i:
                par[i] = par[par[i]]; i = par[i]
            return i
        for z in board.Zones():
            if z.GetNetname() != net:
                continue
            lay = z.GetLayer(); f = z.GetFilledPolysList(lay); li = LIDX.get(lay)
            for k in range(f.OutlineCount()):
                bb = f.Outline(k).BBox(); first = None
                for it in its:
                    if it.kind == "track" or not (it.kind == "via" or it.hole > 0 or (li is not None and li in it.layers)):
                        continue
                    pt = pcbnew.VECTOR2I_MM(*it.a)
                    if bb.Contains(pt) and f.Contains(pt, k, FromMM(0.05)):
                        if first is None:
                            first = idx[id(it)]
                        else:
                            par[find(idx[id(it)])] = find(first)
        out = {}
        for k, g in enumerate(gs):
            out.setdefault(find(k), []).extend(g)
        return sorted(out.values(), key=len)
    for net, pa, pb in PAIRS:
        def pad(name):
            ref, num = name.split(".")
            return next(it for it in R.by_net[net] if it.kind in ("pad", "poly") and it.ref.GetParentFootprint().GetReference() == ref and it.ref.GetNumber() == num)
        mark = len(R.journal)
        R.frozen.discard(net)
        ok = R.join(net, pair=(pad(pa), pad(pb)))
        R.frozen.add(net)
        if ok:
            done.append(net + " " + pa + "-" + pb)
        else:
            R.rollback(mark); failed.append(net); print(f"  {net}: FAILED, changes undone", flush=True)
    for net, _ in sorted(todo, key=lambda t: t[1]):
        mark = len(R.journal)
        if R.join(net):
            done.append(net)
        else:
            R.rollback(mark); failed.append(net)
            print(f"  {net}: FAILED, changes undone", flush=True)
    if os.environ.get("CLEAN"):         # loose ends anywhere on the board (not on the nets that are joined by zones)
        tot = 0
        for net in sorted(R.by_net):
            if net not in ZN:
                k = R.prune(net); tot += k
                if k:
                    print(f"  clean {net}: {k}", flush=True)
        print("loose ends removed or shortened:", tot)
    if os.environ.get("ZFIX"):          # pour nets: join every piece that its pour does not reach
        for net in sorted(ZN):
            for _round in range(30):
                pcbnew.ZONE_FILLER(board).Fill(board.Zones())
                gs = zone_groups(net)
                if len(gs) < 2:
                    break
                print(f"  {net}: {len(gs)} pieces, smallest has {len(gs[0])} item(s) near ({gs[0][0].a[0]:.1f},{gs[0][0].a[1]:.1f})", flush=True)
                mark = len(R.journal)
                # the pour itself is a target: points well inside a filled area that already holds other pieces
                A = {id(it) for it in gs[0]}; R.extra_dst = {}
                ax0 = min(it.bbox[0] for it in gs[0]) - 15; ax1 = max(it.bbox[2] for it in gs[0]) + 15
                ay0 = min(it.bbox[1] for it in gs[0]) - 15; ay1 = max(it.bbox[3] for it in gs[0]) + 15
                for z in board.Zones():
                    li = LIDX.get(z.GetLayer())
                    if z.GetNetname() != net or li is None:
                        continue
                    f = z.GetFilledPolysList(z.GetLayer())
                    for k in range(f.OutlineCount()):
                        inside = [it for it in R.by_net[net] if it.kind != "track" and (it.kind == "via" or li in it.layers)
                                  and f.Contains(pcbnew.VECTOR2I_MM(*it.a), k, FromMM(0.05))]
                        if not inside or any(id(it) in A for it in inside):
                            continue
                        bb = f.Outline(k).BBox()
                        x = max(ax0, ToMM(bb.GetLeft()))
                        while x <= min(ax1, ToMM(bb.GetRight())):
                            y = max(ay0, ToMM(bb.GetTop()))
                            while y <= min(ay1, ToMM(bb.GetBottom())):
                                gx, gy = X0 + round((x - X0) / G) * G, Y0 + round((y - Y0) / G) * G
                                if all(f.Contains(pcbnew.VECTOR2I_MM(gx + ox, gy + oy), k) for ox, oy in ((0.35, 0), (-0.35, 0), (0, 0.35), (0, -0.35))):
                                    R.extra_dst[(li, int(round((gy - Y0) / G)), int(round((gx - X0) / G)))] = (gx, gy)
                                y += 0.25
                            x += 0.25
                ok = R.join(net, pair=(gs[0], [it for g in gs[1:] for it in g]))
                R.extra_dst = {}
                if not ok:
                    R.rollback(mark); failed.append(net); print(f"  {net}: FAILED, changes undone", flush=True)
                    break
            else:
                failed.append(net)
            if net not in failed:
                done.append(net + " (pour)")
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(out_pcb, board)
    shutil.copy(HERE / "acoustic.kicad_pro", Path(out_pcb).with_suffix(".kicad_pro"))   # SaveBoard writes a default project
    print("joined:", done, "failed:", failed)

if __name__ == "__main__":
    main()
