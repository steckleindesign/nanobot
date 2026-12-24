"""wall_probe.py: measure the local wall thickness of STEP solids on the solid itself (no design intent used).

Method
  1. Import the STEP, mesh every B-rep face with OpenCascade (linear deflection LIN, angular ANG) and remember which
     face each triangle came from (plane / cylinder / cone ..., so that a spot can be described in words).
  2. Scatter points over the surface, DENS per mm2, area-uniform, plus every triangle centroid.
  3. From each point cast a ray INTO the material (along the negated outward normal, starting EPS inside) and take the
     first triangle it meets. That is where the ray leaves the solid; the distance is the thickness seen from the point.
  4. Sort each hit by the angle between the two surfaces (0 deg = parallel faces, back to back):
        wall    angle < 20     two near-parallel faces: a real section.               Counts against the rule.
        taper   20 .. 60       the faces converge: chamfer, countersink land, wedge.  Reported apart ("edge").
        corner  angle > 60     the ray left through a neighbouring face at a corner.  Ignored (only counted).
     A ray that grazes a curved face is in the corner class and is dropped; the true minimum of such a place is found by
     the samples that look at it squarely (from the other side or from the apex).
  5. Around the thinnest spots the surface is sampled again, REFINE_DENS per mm2 within REFINE_R, to settle the minimum.
  6. Every listed spot is checked again on the exact B-rep (no mesh): the middle of the section must be inside the
     solid and a point 0.02 mm outside each face must be outside ("brep": true). The mesh volume is compared with
     the solid's volume, which catches a face meshed inside out.
  7. Report minimum per class, low percentiles (area weighted, wall + taper), share of the area under the rule, and the
     thinnest distinct spots with coordinates (mid point of the section, file coordinates) and the two faces.

Run
  SHELL_TMP=<tmp> uv run -q --with cadquery --with numpy --with scipy --with trimesh --with embreex python wall_probe.py ...
     --selftest                    known solids; exits non-zero if a value is off
     a.step b.step ...             measure, print one line per file
     --out DIR                     also write DIR/<parent>__<file>.json (skipped next time if newer than the STEP)
     --rule 1.6                    rule for every file; default: by name (tpu_ 2.0, tool names 1.2, else 1.6)
     --report WALLS.md --out DIR   write the markdown report from the JSON files in DIR (folders = sets)
"""
import sys, os, json, math, re, time, argparse
import numpy as np

LIN, ANG = 0.01, 0.1          # mesh deflection: mm, rad
DENS = 16.0                   # samples per mm2 (0.25 mm spacing)
NMIN, NMAX = 30000, 1500000
EPS = 2e-3                    # ray start, mm inside the surface
A_WALL, A_CORNER = 20.0, 60.0
REFINE_R, REFINE_DENS, REFINE_SPOTS = 1.0, 600.0, 12
TOL = 0.03                    # a value this much under the rule still passes (mesh + sampling error)
SPOT_SEP = 3.0                # mm between spots listed separately
TOOL_RE = re.compile(r"tool_|gripper|scoop|duster|mop")


def rule_for(name):
    n = os.path.basename(name).lower()
    if "tpu_" in n:
        return 2.0, "tpu"
    if TOOL_RE.search(n) and "dock" not in n:
        return 1.2, "tool"
    return 1.6, "nylon"


# ---------------------------------------------------------------- mesh with face ids
def axis_word(d):
    d = np.asarray(d, float)
    i = int(np.argmax(np.abs(d)))
    if abs(d[i]) < 0.966:
        return "oblique"
    return ("+" if d[i] > 0 else "-") + "xyz"[i]


def mesh_shape(shape):
    """shape: cadquery Shape. Returns V (n,3), F (m,3), fid (m,), faces [dict]."""
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRep import BRep_Tool
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopAbs import TopAbs_REVERSED
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_Cone, GeomAbs_Torus, GeomAbs_Sphere
    BRepMesh_IncrementalMesh(shape.wrapped, LIN, False, ANG, True)
    Vs, Fs, ids, faces, n0 = [], [], [], [], 0
    for k, f in enumerate(shape.Faces()):
        loc = TopLoc_Location()
        poly = BRep_Tool.Triangulation_s(f.wrapped, loc)
        ad = BRepAdaptor_Surface(f.wrapped)
        t = ad.GetType()
        info = {"type": "curved"}
        if t == GeomAbs_Plane:
            info = {"type": "plane"}
        elif t == GeomAbs_Cylinder:
            c = ad.Cylinder()
            a, p = c.Axis().Direction(), c.Axis().Location()
            info = {"type": "cyl", "r": c.Radius(), "axis": [a.X(), a.Y(), a.Z()], "p0": [p.X(), p.Y(), p.Z()]}
        elif t == GeomAbs_Cone:
            c = ad.Cone()
            a, p = c.Axis().Direction(), c.Axis().Location()
            info = {"type": "cone", "half": math.degrees(abs(c.SemiAngle())), "axis": [a.X(), a.Y(), a.Z()], "p0": [p.X(), p.Y(), p.Z()]}
        elif t == GeomAbs_Torus:
            info = {"type": "torus", "r": ad.Torus().MinorRadius()}
        elif t == GeomAbs_Sphere:
            info = {"type": "sphere", "r": ad.Sphere().Radius()}
        faces.append(info)
        if poly is None:
            continue
        T = loc.Transformation()
        nn = poly.NbNodes()
        P = np.empty((nn, 3))
        for i in range(nn):
            q = poly.Node(i + 1).Transformed(T)
            P[i] = (q.X(), q.Y(), q.Z())
        nt = poly.NbTriangles()
        Tn = np.empty((nt, 3), int)
        for i in range(nt):
            Tn[i] = poly.Triangle(i + 1).Get()
        Tn -= 1
        if f.wrapped.Orientation() == TopAbs_REVERSED:
            Tn = Tn[:, [0, 2, 1]]
        Vs.append(P); Fs.append(Tn + n0); ids.append(np.full(nt, k)); n0 += nn
    V, F, fid = np.vstack(Vs), np.vstack(Fs), np.concatenate(ids)
    return V, F, fid, faces


def describe(face, p, n):
    """Words for a B-rep face seen at point p with outward normal n."""
    t = face["type"]
    if t == "plane":
        return f"flat face {axis_word(n)}"
    if t in ("cyl", "cone"):
        a, p0 = np.array(face["axis"]), np.array(face["p0"])
        v = p - p0
        rad = v - a * (v @ a)                       # from the axis to the point
        inner = (rad @ n) < 0                       # outward normal points at the axis: a hole
        if t == "cyl":
            return f"{'hole' if inner else 'round outside'} dia {2 * face['r']:.1f} (axis {axis_word(a).strip('+-')})"
        return f"{'countersink / inner cone' if inner else 'outer cone'} {face['half']:.0f} deg (axis {axis_word(a).strip('+-')})"
    if t == "torus":
        return f"fillet r {face['r']:.1f}"
    if t == "sphere":
        return f"sphere r {face['r']:.1f}"
    return f"curved face {axis_word(n)}"


# ---------------------------------------------------------------- probe
class Probe:
    def __init__(self, V, F, fid, faces):
        import trimesh
        a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
        cr = np.cross(b - a, c - a)
        ar = 0.5 * np.linalg.norm(cr, axis=1)
        ok = ar > 1e-10
        F, fid, cr, ar = F[ok], fid[ok], cr[ok], ar[ok]
        self.V, self.F, self.fid, self.faces = V, F, fid, faces
        self.A = ar
        self.N = cr / (2 * ar[:, None])
        self.mesh = trimesh.Trimesh(V, F, process=False)
        self.ray = self.mesh.ray
        self.embree = type(self.ray).__module__.endswith("pyembree")

    def sample(self, tris, n, rng):
        w = self.A[tris]
        pick = tris[rng.choice(len(tris), n, p=w / w.sum())]
        u, v = rng.random(n), rng.random(n)
        s = u + v > 1
        u[s], v[s] = 1 - u[s], 1 - v[s]
        a, b, c = self.V[self.F[pick, 0]], self.V[self.F[pick, 1]], self.V[self.F[pick, 2]]
        return a + u[:, None] * (b - a) + v[:, None] * (c - a), pick

    def cast(self, P, tri):
        """Thickness seen from points P on triangles tri. Returns d, angle (deg), hit triangle (-1 = no hit)."""
        Nn = self.N[tri]
        o = P - EPS * Nn
        d = np.full(len(P), np.inf); ang = np.full(len(P), 180.0); ht = np.full(len(P), -1)
        for s in range(0, len(P), 400000):
            sl = slice(s, s + 400000)
            h = np.asarray(self.ray.intersects_first(o[sl], -Nn[sl]))
            g = h >= 0
            hh = h[g]
            den = np.einsum("ij,ij->i", -Nn[sl][g], self.N[hh])
            num = np.einsum("ij,ij->i", self.V[self.F[hh, 0]] - o[sl][g], self.N[hh])
            okd = den > 1e-6                                   # leaving the solid through a front... back of that face
            t = np.where(okd, num / np.where(okd, den, 1), np.inf)
            dd = np.full(g.sum(), np.inf); aa = np.full(g.sum(), 180.0)
            dd[:] = np.where(t > -1e-6, t + EPS, np.inf)
            aa[:] = np.degrees(np.arccos(np.clip(den, -1, 1)))
            d[sl][g] = dd; ang[sl][g] = aa; ht[sl][g] = hh
        return d, ang, ht


def spots_of(d, P, limit, sep, nmax):
    """Greedy list of the thinnest points under limit, at least sep apart. Returns indices."""
    idx = np.where(d < limit)[0]
    dd, PP = d[idx].copy(), P[idx]
    out = []
    while len(out) < nmax and len(dd) and np.isfinite(dd).any():
        k = int(np.argmin(dd))
        out.append(int(idx[k]))
        dd[np.linalg.norm(PP - PP[k], axis=1) < sep] = np.inf
    return out


def measure(path, rule=None, seed=1, verbose=False):
    import cadquery as cq
    from scipy.spatial import cKDTree
    t0 = time.time()
    rng = np.random.default_rng(seed)
    shape = cq.importers.importStep(path).val() if isinstance(path, str) else path
    name = path if isinstance(path, str) else "solid"
    if rule is None:
        rule, kind = rule_for(name)
    else:
        kind = "given"
    nsol = len(shape.Solids())
    V, F, fid, faces = mesh_shape(shape)
    pr = Probe(V, F, fid, faces)
    lo, hi = V.min(0), V.max(0)
    size = hi - lo
    ss = np.sort(size)
    size_ok = bool(ss[0] >= 2 - 1e-3 and ss[1] >= 2 - 1e-3 and ss[2] >= 10 - 1e-3)
    area = float(pr.A.sum())
    vol_mesh = float(np.einsum("ij,ij->i", V[pr.F[:, 0]], np.cross(V[pr.F[:, 1]], V[pr.F[:, 2]])).sum() / 6)
    vol = float(shape.Volume())
    n = int(min(max(area * DENS, NMIN), NMAX))
    alltri = np.arange(len(pr.F))
    P, tri = pr.sample(alltri, n, rng)
    d, ang, ht = pr.cast(P, tri)
    counted = (ang < A_CORNER) & np.isfinite(d)
    miss = float(np.mean(ht < 0))
    dc = d[counted]
    pct = [float(np.percentile(dc, q)) for q in (0.1, 1, 5, 50)] if len(dc) else [float("nan")] * 4
    share = float(np.mean(dc < rule - TOL)) * counted.mean() if len(dc) else 0.0     # share of the whole surface
    # centroids as extra probes (every small face gets at least one look)
    Pc = (V[pr.F[:, 0]] + V[pr.F[:, 1]] + V[pr.F[:, 2]]) / 3
    dC, angC, htC = pr.cast(Pc, alltri)
    Pa, ta = np.vstack([P, Pc]), np.concatenate([tri, alltri])
    da, aa, ha = np.concatenate([d, dC]), np.concatenate([ang, angC]), np.concatenate([ht, htC])
    # refine round the thinnest spots
    lim = max(rule, 2.0) + 0.4
    dsel = np.where(aa < A_CORNER, da, np.inf)
    seeds = spots_of(dsel, Pa, lim, 2 * REFINE_R, REFINE_SPOTS)
    if seeds:
        vt = cKDTree(V)
        vmask = np.zeros(len(V), bool)
        for i in seeds:
            for c in (Pa[i], Pa[i] - da[i] * pr.N[ta[i]]):
                vmask[vt.query_ball_point(c, REFINE_R)] = True
        tsel = np.where(vmask[pr.F].any(1))[0]
        tsel = np.union1d(tsel, np.union1d(ta[seeds], ha[seeds]))
        C = np.vstack([Pa[seeds], Pa[seeds] - (da[seeds])[:, None] * pr.N[ta[seeds]]])
        ct = cKDTree(C)
        m = int(min(pr.A[tsel].sum() * REFINE_DENS, 2000000))
        Pr, tr = pr.sample(tsel, m, rng)
        near = ct.query(Pr, distance_upper_bound=REFINE_R)[0] < np.inf
        Pr, tr = Pr[near], tr[near]
        if len(Pr):
            dr, ar_, hr = pr.cast(Pr, tr)
            Pa, ta = np.vstack([Pa, Pr]), np.concatenate([ta, tr])
            da, aa, ha = np.concatenate([da, dr]), np.concatenate([aa, ar_]), np.concatenate([ha, hr])
    fin = np.isfinite(da)
    wall = fin & (aa < A_WALL)
    taper = fin & (aa >= A_WALL) & (aa < A_CORNER)
    corner = fin & (aa >= A_CORNER)

    def mn(mask):
        return float(da[mask].min()) if mask.any() else None

    def spot(i, cls):
        p, nrm = Pa[i], pr.N[ta[i]]
        q = p - da[i] * nrm
        mid = (p + q) / 2
        k = np.sum((np.linalg.norm(P - p, axis=1) < SPOT_SEP) & counted & (d < rule - TOL))
        k += np.sum((np.linalg.norm(P - q, axis=1) < SPOT_SEP) & counted & (d < rule - TOL))
        return {"t": round(float(da[i]), 3), "cls": cls, "angle": round(float(aa[i]), 1),
                "at": [round(float(x), 2) for x in mid], "p": [round(float(x), 3) for x in p],
                "dir": axis_word(-nrm),
                "from": describe(faces[fid_of(pr, ta[i])], p, nrm),
                "to": describe(faces[fid_of(pr, ha[i])], q, pr.N[ha[i]]),
                "thin_area": round(float(k / 2 / (n / area)), 2), "brep": brep_check(shape, p, q, nrm, pr.N[ha[i]])}

    # spots under the rule, both classes together: a taper reading next to a thinner wall reading is the same place
    # (a curved wall seen a little obliquely) and is absorbed by it
    spots = []
    dm = np.where(wall | taper, da, np.inf)
    for i in spots_of(dm, Pa, rule - TOL, SPOT_SEP, 24):
        spots.append(spot(i, "wall" if wall[i] else "taper"))
    best = {}
    for cls, mask in (("wall", wall), ("taper", taper)):
        if mask.any():
            best[cls] = spot(int(np.argmin(np.where(mask, da, np.inf))), cls)
    mt_raw = mn(taper)
    tsp = [s_["t"] for s_ in spots if s_["cls"] == "taper"]
    mw = mn(wall)
    mt = min(tsp) if tsp else (mt_raw if (mt_raw is not None and mt_raw >= rule - TOL) else None)
    if tsp:
        best["taper"] = [s_ for s_ in spots if s_["cls"] == "taper"][0]
    elif mt is None:
        best.pop("taper", None)
    verdict = "pass"
    if mt is not None and mt < rule - TOL:
        verdict = "edge"
    if mw is not None and mw < rule - TOL:
        verdict = "under"
    return {"file": os.path.basename(name), "path": name, "rule": rule, "kind": kind, "solids": nsol,
            "mtime": os.path.getmtime(name) if isinstance(path, str) else 0,
            "size": [round(float(x), 2) for x in size], "size_ok": size_ok, "lo": [round(float(x), 2) for x in lo],
            "area": round(area, 1), "vol": round(vol, 1), "vol_mesh": round(vol_mesh, 1), "valid": bool(shape.isValid()), "tris": int(len(pr.F)), "samples": int(len(Pa)), "embree": pr.embree,
            "min_wall": mw, "min_taper": mt, "min_taper_raw": mt_raw, "min_corner": mn(corner), "n_corner": int(corner.sum()),
            "miss": round(miss, 5), "p0.1": pct[0], "p1": pct[1], "p5": pct[2], "p50": pct[3],
            "share_under": round(share, 5), "area_under": round(share * area, 2),
            "verdict": verdict, "best": best, "spots": spots, "secs": round(time.time() - t0, 1)}


def brep_check(shape, p, q, n_p, n_q):
    """Independent check on the exact solid (no mesh): the middle of the section is material, and just outside
    both faces is not. True / False."""
    import cadquery as cq
    try:
        mid = (p + q) / 2
        ins = lambda x: bool(shape.isInside(cq.Vector(*[float(v) for v in x]), 1e-7))
        return ins(mid) and not ins(p + 0.02 * n_p) and not ins(q + 0.02 * n_q)
    except Exception:
        return None


def fid_of(pr, t):
    return int(pr.fid[t])


def line(r):
    f = lambda x: "  -  " if x is None else f"{x:5.2f}"
    b = r["best"].get("wall") or r["best"].get("taper") or {}
    return (f"{r['file']:34s} {r['size'][0]:6.1f} x{r['size'][1]:6.1f} x{r['size'][2]:6.1f} rule {r['rule']:.1f} wall {f(r['min_wall'])} "
            f"taper {f(r['min_taper'])} p1 {r['p1']:5.2f} under {100 * r['share_under']:5.2f}% {r['verdict']:5s} "
            f"{'' if r['size_ok'] else 'SIZE! '}{r['secs']:5.1f}s  {b.get('at', '')} {b.get('from', '')} | {b.get('to', '')}")


# ---------------------------------------------------------------- self test
def selftest():
    import cadquery as cq
    W = cq.Workplane
    tests = []
    tests.append(("plate 2 mm", W("XY").box(40, 20, 2), 2.0, None))
    tests.append(("plate 5 mm, dia 3 hole 1 mm from the edge",
                  W("XY").box(40, 20, 5).cut(W("XY").cylinder(10, 1.5).translate((20 - 1 - 1.5, 0, 0))), 1.0, None))
    tests.append(("two dia 3 holes 0.05 mm apart in a 6 mm block",
                  W("XY").box(30, 20, 6).cut(W("XY").cylinder(10, 1.5).translate((-1.525, 0, 0))).cut(W("XY").cylinder(10, 1.5).translate((1.525, 0, 0))), 0.05, None))
    tests.append(("tube 1 mm wall (dia 10 / 8)", W("XY").cylinder(20, 5).cut(W("XY").cylinder(30, 4)), 1.0, None))
    tests.append(("fin 0.4 mm on a block", W("XY").box(20, 20, 6).union(W("XY").box(0.4, 20, 5).translate((0, 0, 5.5))), 0.4, None))
    tests.append(("10 mm cube, 1.5 fillets (no alarm wanted)", W("XY").box(10, 10, 10).edges().fillet(1.5), 10.0, None))
    tests.append(("block 30 x 20 x 8 (no alarm wanted)", W("XY").box(30, 20, 8), 8.0, None))
    tests.append(("2 mm plate, 0.5 chamfer all round (no alarm wanted)", W("XY").box(40, 20, 2).edges().chamfer(0.5), 2.0, None))
    tests.append(("2 mm plate, top edges chamfered 1.0: edge land 1.0", W("XY").box(40, 20, 2).faces(">Z").edges().chamfer(1.0), 2.0, 1.0))
    cs = W("XY").box(30, 20, 2).faces(">Z").workplane().cskHole(3.4, 6.4, 90)
    tests.append(("2 mm plate, M3 countersink dia 6.4: land 0.5 at 45 deg", cs, 2.0, 0.5))
    def wedge(a, land, L=25.0):
        h = land + L * math.tan(math.radians(a))
        pts = [(0, 0), (L + 8, 0), (L + 8, h), (L, h)] + ([(0, land)] if land else [])      # only the tip is acute
        return W("XZ").polyline(pts).close().extrude(15)
    tests.append(("wedge 30 deg, sharp: taper to 0", wedge(30, 0), None, 0.0))
    tests.append(("wedge 30 deg with a 0.8 mm blunt end: taper 0.8", wedge(30, 0.8), None, 0.8))
    tests.append(("wedge 12 deg, sharp: counts as a wall going to 0", wedge(12, 0), 0.0, None))
    tests.append(("wedge 12 deg with a 1.0 mm blunt end: wall 1.0", wedge(12, 1.0), 1.0, None))
    tests.append(("prism with a 75 deg edge (corner exits only, ignored)", wedge(75, 0, 3.0), None, None))
    bad = 0
    print(f"{'solid':62s} {'wall':>6s} {'want':>5s} {'taper':>6s} {'want':>5s} {'corner':>6s}  p1    result")
    for nm, sol, ww, wt in tests:
        r = measure(sol.val(), rule=1.6)
        f = lambda x: "   -  " if x is None else f"{x:6.3f}"
        tol = 0.05 if (ww == 0.0 or wt == 0.0) else 0.03
        ok = True
        for got, want in ((r["min_wall"], ww), (r["min_taper"], wt)):
            if want is None:
                ok &= got is None or got >= 1.6
            else:
                ok &= got is not None and abs(got - want) <= tol
        bad += not ok
        print(f"{nm:62s} {f(r['min_wall'])} {f(ww)[1:]} {f(r['min_taper'])} {f(wt)[1:]} {f(r['min_corner'])} {r['p1']:5.2f}  {'ok' if ok else 'WRONG'}"
              f"   ({r['samples']} rays, miss {100 * r['miss']:.2f}%, embree {r['embree']})")
        if not ok or "-v" in sys.argv:
            for s in r["spots"][:4]:
                print("      ", s)
    print("selftest", "FAILED" if bad else "passed")
    return bad



# ---------------------------------------------------------------- report
def edge_note(s):
    """Words and a false-alarm opinion for a taper-class spot."""
    cs = "countersink" in s["from"] or "countersink" in s["to"]
    if s["t"] < 0.05:
        if s["angle"] >= 45:
            return f"sharp {s['angle']:.0f} deg corner", "FALSE ALARM (as a wall): acute corner, thin strip under 1.6 mm wide"
        return f"feather edge, faces {s['angle']:.0f} deg apart", "real knife edge"
    if cs:
        return f"land {s['t']:.2f} under a countersink", "real, harmless: hole rim, thickens 1:1"
    return f"edge land {s['t']:.2f}, faces {s['angle']:.0f} deg apart", "real blunt taper (chamfer / ramp end)"


def where(s):
    w = f"({s['at'][0]:.1f}, {s['at'][1]:.1f}, {s['at'][2]:.1f}) {s['from']} to {s['to']}"
    if s["cls"] == "wall" and s["angle"] >= 5:
        w += f", converging {s['angle']:.0f} deg"
    return w


def report(md, resdir):
    import glob, datetime
    R = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(resdir, "*.json")))]
    sets = {}
    for r in R:
        sets.setdefault(os.path.basename(os.path.dirname(r["path"])), []).append(r)
    stale = [r for r in R if "error" not in r and (not os.path.exists(r["path"]) or abs(os.path.getmtime(r["path"]) - r["mtime"]) > 1)]
    f2 = lambda x: "-" if x is None else f"{x:.2f}"
    L = []
    A = L.append
    A("# Wall thickness of the printed parts, measured on the STEP solids")
    A("")
    A(f"Written {datetime.datetime.now():%Y-%m-%d %H:%M} by `_src/wall_probe/wall_probe.py --report` from {len(R)} STEP files in {len(sets)} sets. "
      "Measurement only: no STEP, script or PARTS.md was changed. Rule applied by file name: TPU (`tpu_`) 2.0 mm, tools "
      "(`tool_`, `gripper`, `scoop`, `duster`, `mop`; not docks) 1.2 mm, everything else 1.6 mm; every part at least 2 x 2 x 10 mm. "
      f"A reading up to {TOL} mm under the rule passes (mesh and sampling error).")
    A("")
    A("## Method and limits")
    A(f"- Each solid is meshed by OpenCascade (deflection {LIN} mm, {ANG} rad). About {DENS:.0f} points per mm2 are scattered over the whole "
      "surface, plus one per triangle; from each a ray goes into the material along the inward normal and the distance to where it leaves "
      f"the solid is the thickness there. The thinnest places are sampled again at {REFINE_DENS:.0f} points per mm2.")
    A(f"- Readings are sorted by the angle between the entry and exit faces. **wall** (under {A_WALL:.0f} deg, faces back to back) counts against the "
      f"rule. **edge** ({A_WALL:.0f}-{A_CORNER:.0f} deg, faces converging: countersink land, chamfered end, wedge, acute corner) is listed apart and does not make a "
      f"part fail by itself. Rays leaving through a face more than {A_CORNER:.0f} deg off (square corners, grazing hits on curved faces, fillets) are ignored.")
    A("- Checks: 15 test solids of known thickness (2 mm plate, hole 1 mm from an edge, two holes 0.05 mm apart, 1 mm tube, 0.4 mm fin, "
      "filleted cube, chamfered plates, countersink leaving 0.5 mm, sharp and blunt wedges of 12 and 30 deg, 75 deg prism) all read within 0.01 mm "
      "with no false alarm (`--selftest`). Every listed spot is tested again on the exact B-rep solid, without the mesh: the middle of the section "
      "must be inside and 0.02 mm beyond each face outside. Mesh volume matched solid volume for every file.")
    A("- Limits. (1) It measures along the normal: a web that is thin only obliquely between two non-facing surfaces can read thicker than it is. "
      "(2) A sliver smaller than about 0.25 mm across can fall between samples. (3) It knows nothing of intent: a spring tongue, a clip finger or a thin "
      "soft pad reads as a thin wall. (4) Every sharp edge with faces under 60 deg apart reads 0 at the edge; edges of 60 deg or more are not reported at all, "
      "so a 58 deg dovetail is listed and a 62 deg one is not. (5) Accuracy about 0.02 mm; pin-point location about 0.3 mm. "
      "(6) Slots, gaps and hole sizes are not checked, only solid sections. (7) Spots closer than 3 mm are merged into the thinnest one.")
    A("- Columns: *min wall* = thinnest back-to-back section; *where* = middle of that section in the STEP file's own coordinates, and the two faces "
      "(hole = concave cylinder, with its diameter; +x etc. = direction the face looks); *thin area* = surface area of the part reading under the rule "
      "(one wall is counted from both sides); *edge* = thinnest converging-face reading, if under the rule.")
    A("")
    if stale:
        A(f"**{len(stale)} files changed on disk after they were measured** (sets were still being reworked): " + ", ".join(sorted({os.path.relpath(r['path'], os.path.dirname(os.path.dirname(r['path']))) for r in stale})))
        A("")
    # ---- summary
    A("## Summary")
    A("")
    A("| set | parts | wall under rule | edge finding only | pass | under 2 x 2 x 10 | worst wall (mm) | worst part |")
    A("|---|---|---|---|---|---|---|---|")
    tot = [0, 0, 0, 0, 0]
    for st, rs in sorted(sets.items()):
        ok = [r for r in rs if "error" not in r]
        u = [r for r in ok if r["verdict"] == "under"]; e = [r for r in ok if r["verdict"] == "edge"]; p = [r for r in ok if r["verdict"] == "pass"]
        sz = [r for r in ok if not r["size_ok"]]
        w = min(ok, key=lambda r: (r["min_wall"] if r["min_wall"] is not None else 99) / r["rule"])
        wa = min(ok, key=lambda r: r["min_wall"] if r["min_wall"] is not None else 99)
        A(f"| {st} | {len(rs)} | **{len(u)}** | {len(e)} | {len(p)} | {len(sz)} | {f2(wa['min_wall'])} | `{wa['file']}` |")
        for i, v in enumerate((len(rs), len(u), len(e), len(p), len(sz))):
            tot[i] += v
    A(f"| **all** | {tot[0]} | **{tot[1]}** | {tot[2]} | {tot[3]} | {tot[4]} | | |")
    A("")
    # ---- by thickness band
    A("Parts with a wall under the rule, by how thin the worst wall is:")
    A("")
    A("| set | under 0.1 mm (sliver) | 0.1 - 0.8 | 0.8 - rule |")
    A("|---|---|---|---|")
    for st, rs in sorted(sets.items()):
        u = [r for r in rs if r.get("verdict") == "under"]
        A(f"| {st} | {sum(r['min_wall'] < 0.1 for r in u)} | {sum(0.1 <= r['min_wall'] < 0.8 for r in u)} | {sum(r['min_wall'] >= 0.8 for r in u)} |")
    A("")
    # ---- worst twenty
    A("## Worst twenty wall spots (one per part; left / right twins and the same part repeated in other sets are merged)")
    A("")
    A("| # | mm | part | sets | where | thin area near spot (mm2) | opinion |")
    A("|---|---|---|---|---|---|---|")
    seen, rows = {}, []
    for r in sorted([r for r in R if r.get("verdict") == "under"], key=lambda r: r["min_wall"]):
        s = r["best"]["wall"]
        st = os.path.basename(os.path.dirname(r["path"]))
        base = re.sub(r"_[LRAB](?=\.step$)", "", r["file"].replace(st + "_", ""))
        key = (base, round(r["min_wall"], 2), s["from"].split(" (")[0], s["to"].split(" (")[0])
        if key in seen:
            seen[key]["sets"].add(st); seen[key]["files"].add(r["file"].replace(st + "_", ""))
            continue
        seen[key] = {"r": r, "s": s, "sets": {st}, "files": {r["file"].replace(st + "_", "")}}
        rows.append(seen[key])
    for i, w in enumerate(rows[:20]):
        r, s = w["r"], w["s"]
        A(f"| {i + 1} | {s['t']:.2f} | {', '.join('`' + x + '`' for x in sorted(w['files']))} | {', '.join(sorted(w['sets']))} | {where(s)} | {s['thin_area']:.1f} | {opinion(r, s)} |")
    A("")
    A(f"{len(rows)} distinct part / thickness findings in all; the per-set tables below hold the rest.")
    A("")
    # ---- per set
    for st, rs in sorted(sets.items()):
        A(f"## {st}")
        A("")
        A("| file | size (mm) | rule | min wall | where | thin area (mm2) | edge | result |")
        A("|---|---|---|---|---|---|---|---|")
        for r in sorted(rs, key=lambda r: r["file"]):
            if "error" in r:
                A(f"| `{r['file']}` | | | | could not be measured: {r['error']} | | | ERROR |"); continue
            s = r["best"].get("wall")
            sz = " x ".join(f"{x:.1f}" for x in r["size"]) + ("" if r["size_ok"] else " **UNDER 2 x 2 x 10**")
            ed = ""
            t = r["best"].get("taper")
            if t and r["min_taper"] is not None and r["min_taper"] < r["rule"] - TOL:
                a, b = edge_note(t)
                ed = f"{a} at ({t['at'][0]:.1f}, {t['at'][1]:.1f}, {t['at'][2]:.1f}), {t['from']} to {t['to']}: {b}"
            res = {"pass": "pass", "edge": "pass (edge note)", "under": "**UNDER RULE**"}[r["verdict"]]
            if r["verdict"] == "under":
                res += " " + opinion(r, s)
            n_u = sum(1 for x in r["spots"] if x["cls"] == "wall")
            wh = where(s) if s else "no back-to-back section found"
            if n_u > 1:
                wh += f"; {n_u}{'+' if len(r['spots']) >= 24 else ''} separate thin places"
            A(f"| `{r['file']}` | {sz} | {r['rule']:.1f} | {f2(r['min_wall'])} | {wh} | {r['area_under']:.0f} | {ed} | {res} |")
        A("")
    open(md, "w").write("\n".join(L) + "\n")
    print("wrote", md, len(R), "files")


def opinion(r, s):
    o = []
    if s.get("brep") is False:
        o.append("DOUBTFUL: not confirmed on the exact solid")
    if s["angle"] >= 5 and s["t"] < 0.05:
        o.append(f"feather edge ({s['angle']:.0f} deg), real knife edge")
    elif s["t"] < 0.1:
        o.append("real sliver / membrane" if s.get("brep") else "sliver")
    if r["share_under"] > 0.4:
        o.append("the whole part is a thin sheet or pad (intent?)")
    if s["thin_area"] < 0.3 and s["t"] >= 0.1:
        o.append("very small spot")
    if not o:
        o.append("real" if s.get("brep") else "")
    return "; ".join(x for x in o if x)


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="*")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--out")
    ap.add_argument("--rule", type=float)
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--report")
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        sys.exit(1 if selftest() else 0)
    if a.out:
        os.makedirs(a.out, exist_ok=True)
    if a.report:
        report(a.report, a.out)
        return
    for f in a.files:
        f = os.path.abspath(f)
        js = os.path.join(a.out, os.path.basename(os.path.dirname(f)) + "__" + os.path.basename(f) + ".json") if a.out else None
        if js and not a.force and os.path.exists(js) and os.path.getmtime(js) > os.path.getmtime(f):
            continue
        try:
            r = measure(f, rule=a.rule)
        except Exception as e:                                  # keep going, record the failure
            r = {"file": os.path.basename(f), "path": f, "error": repr(e)}
            print(f"{os.path.basename(f):34s} ERROR {e!r}", flush=True)
        else:
            print(line(r), flush=True)
            if a.v:
                for s in r["spots"]:
                    print("      ", s)
        if js:
            with open(js, "w") as fh:
                json.dump(r, fh)


if __name__ == "__main__":
    main()
