#!/usr/bin/env python3
"""Bring the autorouter's result (acoustic.ses) into the board -> acoustic_routed.kicad_pcb, then run DRC.

acoustic.kicad_pcb itself is left alone (gen_pcb.py owns it).
"""
import json
import re
import shutil
import subprocess
from pathlib import Path

import sys
import pcbnew
from pcbnew import VECTOR2I_MM as V, FromMM

HERE = Path(__file__).resolve().parent
info = json.loads((HERE / "stubs.json").read_text())

# private net names the router used for left-over plane pads -> real nets
def fixed_ses(name):
    ses = (HERE / name).read_text()
    for pln, real in info["pln"].items():
        ses = re.sub(rf'\(net "?{pln}"?(?=[\s)])', f'(net "{real}"', ses)
    out = HERE / name.replace(".ses", "_fixed.ses")
    out.write_text(ses)
    return str(out)
def key(t):
    if t.GetClass() == "PCB_VIA":
        return ("v", t.GetPosition().x, t.GetPosition().y)
    return ("t", t.GetStart().x, t.GetStart().y, t.GetEnd().x, t.GetEnd().y, t.GetLayer())
# stage A copper (FPGA nets), in case the stage B result does not repeat it
stage_a = []
FINAL = "acoustic_c.ses" if "c" in sys.argv[1:] else "acoustic.ses"
if FINAL == "acoustic.ses" and (HERE / "stage_a.ses").exists():
    ba = pcbnew.LoadBoard(str(HERE / "acoustic.kicad_pcb"))
    assert pcbnew.ImportSpecctraSES(ba, fixed_ses("stage_a.ses"))
    stage_a = [(key(t), t.GetNetname(), t.GetWidth() if t.GetClass() == "PCB_TRACK" else None) for t in ba.GetTracks()]

board = pcbnew.LoadBoard(str(HERE / "acoustic.kicad_pcb"))
before = len(board.GetTracks())
assert pcbnew.ImportSpecctraSES(board, fixed_ses(FINAL))
nets = board.GetNetsByName()
have_k = {key(t) for t in board.GetTracks()}
from_a = 0
for k, net, width in stage_a:
    if k in have_k:
        continue
    if k[0] == "v":
        t = pcbnew.PCB_VIA(board); t.SetPosition(pcbnew.VECTOR2I(k[1], k[2])); t.SetDrill(FromMM(0.2))
        t.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); t.SetWidth(pcbnew.F_Cu, FromMM(0.45))
    else:
        t = pcbnew.PCB_TRACK(board); t.SetStart(pcbnew.VECTOR2I(k[1], k[2])); t.SetEnd(pcbnew.VECTOR2I(k[3], k[4]))
        t.SetLayer(k[5]); t.SetWidth(width)
    t.SetNet(nets[net]); board.Add(t); have_k.add(k); from_a += 1
print("stage A items added back:", from_a)
have = {(t.GetPosition().x, t.GetPosition().y) for t in board.GetTracks() if t.GetClass() == "PCB_VIA"}
added = 0
for x, y, net in info["vias"]:
    if (FromMM(x), FromMM(y)) in have:
        continue
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(V(x, y)); v.SetDrill(FromMM(0.2)); v.SetNet(nets[net]); v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    v.SetWidth(pcbnew.F_Cu, FromMM(0.45)); board.Add(v); added += 1
segs = {(t.GetStart().x, t.GetStart().y, t.GetEnd().x, t.GetEnd().y, t.GetLayer())
        for t in board.GetTracks() if t.GetClass() == "PCB_TRACK"}
WIDTHS = {(tuple(a), tuple(b)): w for a, b, w in info.get("widths", [])}     # pre-drawn tracks that are not 0.2 mm
for a, b, layer, net in info["stubs"]:
    key = (FromMM(a[0]), FromMM(a[1]), FromMM(b[0]), FromMM(b[1]), layer)
    if key in segs:
        continue
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(V(*a)); t.SetEnd(V(*b)); t.SetWidth(FromMM(WIDTHS.get((tuple(a), tuple(b)), 0.2))); t.SetLayer(layer); t.SetNet(nets[net])
    board.Add(t); added += 1
# drop duplicate vias (the router returns the fixed target vias too)
seen = set()
for t in list(board.GetTracks()):
    if t.GetClass() == "PCB_VIA":
        k = (t.GetPosition().x, t.GetPosition().y)
        if k in seen:
            board.Remove(t)
        seen.add(k)
pcbnew.ZONE_FILLER(board).Fill(board.Zones())
out = HERE / "acoustic_routed.kicad_pcb"
pcbnew.SaveBoard(str(out), board)
shutil.copy(HERE / "acoustic.kicad_pro", HERE / "acoustic_routed.kicad_pro")
print(f"tracks+vias: {before} before import, {len(board.GetTracks())} after ({added} plane stubs re-added)")
layers = {}
for t in board.GetTracks():
    if t.GetClass() == "PCB_TRACK":
        n = board.GetLayerName(t.GetLayer()); layers[n] = layers.get(n, 0) + t.GetLength() / 1e6
print("track length by layer, mm:", {k: round(v) for k, v in sorted(layers.items())})

subprocess.run(["kicad-cli", "pcb", "drc", "--severity-all", "-o", str(HERE / "drc_routed.rpt"), str(out)],
               capture_output=True, text=True)
rpt = (HERE / "drc_routed.rpt").read_text()
kinds = {}
for m in re.finditer(r"^\[(\w+)\]", rpt, re.M):
    kinds[m.group(1)] = kinds.get(m.group(1), 0) + 1
skip = ("silk_over_copper", "silk_overlap", "text_height", "silk_edge_clearance", "lib_footprint_mismatch")
print("DRC:", {k: v for k, v in sorted(kinds.items()) if k not in skip})
opens = {}
for blk in re.findall(r"^\[unconnected_items\].*?\n(?:    .*\n)+", rpt, re.M):
    n = re.search(r"\[([^\]]+)\] (?:of|on)", blk)
    if n:
        opens[n.group(1)] = opens.get(n.group(1), 0) + 1
print("open connections by net:", dict(sorted(opens.items(), key=lambda kv: -kv[1])))
