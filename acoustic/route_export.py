# Run by gen_pcb.py (shares its namespace), after the real board has been saved WITHOUT stub copper.
# Builds what the autorouter sees: plane nets removed, their vias and stubs as keep-outs,
# plane layers closed to signals. Then adds the real stub copper to the saved board.
ROUTE = HERE / "acoustic_route.kicad_pcb"
rb = pcbnew.LoadBoard(str(PCB))
for z in list(rb.Zones()):
    if z.GetZoneName() not in ("gnd_1", "p3v3"):      # the two full planes stay, so the router keeps signals off them
        rb.Remove(z)
for fp in rb.GetFootprints():
    for p in fp.Pads():
        if p.GetNetname() in PLANE_NETS:
            p.SetNetCode(0)
pln_item = {}
for name in PLN:
    it = pcbnew.NETINFO_ITEM(rb, name); rb.Add(it); pln_item[name] = it
for ref, num, name in LEFT:
    for p in rb.FindFootprintByReference(ref).Pads():
        if p.GetNumber() == num and p.GetNetCode() == 0 and not p.GetDrillSize().x:
            p.SetNet(pln_item[name])
            break
    else:
        raise SystemExit(f"left-over pad {ref}.{num} not found")
for name, (_net, vi) in PLN.items():
    v = pcbnew.PCB_VIA(rb)
    v.SetPosition(V(VIAS[vi][0], VIAS[vi][1])); v.SetDrill(FromMM(VIA_H)); v.SetNet(pln_item[name]); v.SetLayerPair(F, B)
    v.SetWidth(F, FromMM(VIA_D)); v.SetLocked(True)
    rb.Add(v)
PLN_VIAS = {vi for _n, vi in PLN.values()}
for lay in (I1, I4):
    rb.SetLayerType(lay, pcbnew.LT_POWER)

def keepout(pts, layers, tracks=True, vias=True):
    z = pcbnew.ZONE(rb)
    z.SetIsRuleArea(True)
    z.SetDoNotAllowTracks(tracks); z.SetDoNotAllowVias(vias)
    z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False)
    ls = pcbnew.LSET()
    for l in layers:
        ls.AddLayer(l)
    z.SetLayerSet(ls)
    z.Outline().NewOutline()
    for px, py in pts:
        z.Outline().Append(FromMM(px), FromMM(py))
    rb.Add(z)

ALL = (F, I1, I2, I3, I4, B)
def octagon(x, y, r):
    r2 = r / math.cos(math.pi / 8)
    return [(x + r2 * math.cos(math.pi / 8 + i * math.pi / 4), y + r2 * math.sin(math.pi / 8 + i * math.pi / 4)) for i in range(8)]
rnets = rb.GetNetsByName()
for i, (x, y, n) in enumerate(VIAS):
    if n not in PLANE_NETS:                 # access via of a routed net: real, locked copper
        v = pcbnew.PCB_VIA(rb)
        v.SetPosition(V(x, y)); v.SetDrill(FromMM(VIA_H)); v.SetNet(rnets[n]); v.SetLayerPair(F, B)
        v.SetWidth(F, FromMM(VIA_D)); v.SetLocked(True); rb.Add(v)
    elif i not in PLN_VIAS:
        keepout(octagon(x, y, VR), ALL)
for a, b, layer, n in STUBS:
    L = math.dist(a, b)
    if L < 1e-6:
        continue
    if n not in PLANE_NETS:
        t = pcbnew.PCB_TRACK(rb)
        t.SetStart(V(*a)); t.SetEnd(V(*b)); t.SetWidth(FromMM(STUB_WIDTHS.get((tuple(a), tuple(b)), STUB_W))); t.SetLayer(layer); t.SetNet(rnets[n])
        t.SetLocked(True); rb.Add(t)
        continue
    ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
    _w = STUB_WIDTHS.get((tuple(a), tuple(b)), STUB_W)
    nx, ny = -uy * _w / 2, ux * _w / 2
    # start a little way out of the pad so the keep-out does not cover the pad's own neighbours' access
    s = (a[0] + ux * min(0.2, L / 2), a[1] + uy * min(0.2, L / 2))
    keepout([(s[0] + nx, s[1] + ny), (b[0] + nx, b[1] + ny), (b[0] - nx, b[1] - ny), (s[0] - nx, s[1] - ny)], (layer,))
keepout(octagon(CX, CY, CAMERA_R + 0.5), ALL)                 # camera opening
# keepout(LANE, (F,), tracks=True, vias=False)   (a track keep-out also stops the router placing vias)                  # 1.0 V copper on the front
# keepout(FULL, (I1, I4), tracks=True, vias=False)          # planes: vias may pass, tracks may not
pcbnew.SaveBoard(str(ROUTE), rb)
import shutil
shutil.copy(HERE / "acoustic.kicad_pro", HERE / "acoustic_route.kicad_pro")
rb = pcbnew.LoadBoard(str(ROUTE))
pcbnew.ExportSpecctraDSN(rb, str(HERE / "acoustic.dsn"))
dsn = (HERE / "acoustic.dsn").read_text()
print("router input: keep-outs", dsn.count("keepout"), "| power layers", dsn.count("(type power)"),
      "| plane nets present:", [n for n in PLANE_NETS if f"(net {n}" in dsn or f'(net "{n}"' in dsn])

add_stub_copper(board, NETS)
pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(str(PCB), board)
