#!/usr/bin/env python3
"""Finish the autorouted board: acoustic_routed.kicad_pcb -> acoustic_final.kicad_pcb, checked by KiCad DRC.

Run after gen_pcb.py, route_run.py ab and route_import.py. Steps:
  1  finish_route.py with EVICT, ZFIX, CLEAN: close what the autorouter left open, keep the +1V0 feed area on
     the front free of other nets, join split copper pours, trim loose ends
  2  widen the autorouter's sub-0.1 mm neck-downs to 0.1 mm
  3  DRC; any track in a clearance / hole / edge violation is removed and routed again; repeat until clean
Exit status 0 only if DRC ends with no unconnected items and no errors other than silkscreen ones.
"""
import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC, OUT, RPT = HERE / "acoustic_routed.kicad_pcb", HERE / "acoustic_final.kicad_pcb", HERE / "drc_final.rpt"
COSMETIC = ("silk_over_copper", "silk_overlap", "text_height", "silk_edge_clearance", "lib_footprint_mismatch")

def finish(src, extra_env, args=()):
    env = {**os.environ, "ZFIX": "1", "CLEAN": "1", "MAXDEPTH": "8", **extra_env}
    r = subprocess.run([sys.executable, str(HERE / "finish_route.py"), str(src), str(OUT), *args], env=env, capture_output=True, text=True)
    lines = [l for l in r.stdout.splitlines() if not l.startswith("  clean ")]
    print("\n".join(lines), flush=True)
    assert r.returncode == 0, r.stderr[-2000:]
    return "failed: []" in lines[-1]

def drc():
    subprocess.run(["kicad-cli", "pcb", "drc", "--severity-all", "-o", str(RPT), str(OUT)], capture_output=True)
    rpt = RPT.read_text()
    kinds = {}
    for m in re.finditer(r"^\[(\w+)\]", rpt, re.M):
        kinds[m.group(1)] = kinds.get(m.group(1), 0) + 1
    return rpt, {k: v for k, v in kinds.items() if k not in COSMETIC}

finish(SRC, {"EVICT": "1"})
ok = finish(OUT, {"EVICT": "1", "WIDEN": "1", "MAXDEPTH": "10"})      # all nets again: one that found no path the first time often does now
for rnd in range(6):
    rpt, kinds = drc()
    print("DRC:", kinds or "clean (silkscreen warnings aside)", flush=True)
    rip = []
    for blk in re.findall(r"^\[(?:clearance|hole_clearance|copper_edge_clearance|shorting_items|tracks_crossing)\].*?\n(?:    .*\n)+", rpt, re.M):
        m = re.search(r"@\(([\d.]+) mm, ([\d.]+) mm\): Track \[([^\]]+)\]", blk)
        if m and m.group(3) not in ("GND", "+3V3", "+1V0", "+3V3_MIC"):
            rip.append(f"{m.group(3)}:{m.group(1)},{m.group(2)}")
    if not rip:
        break
    ok = finish(OUT, {"EVICT": "1", "RIPAT": ";".join(sorted(set(rip)))}, ["NONE"]) and ok
rpt, kinds = drc()
loose = re.findall(r"^\[via_dangling\].*\n.*\n\s+@\(([\d.]+) mm, ([\d.]+) mm\): Via", rpt, re.M)
if loose:                        # a via left joining nothing after its net was routed another way: remove it
    import pcbnew, shutil
    b = pcbnew.LoadBoard(str(OUT))
    spots = {(round(float(x) * 1e6), round(float(y) * 1e6)) for x, y in loose}
    gone = [t for t in b.GetTracks() if t.GetClass() == "PCB_VIA" and any(abs(t.GetPosition().x - x) < 200 and abs(t.GetPosition().y - y) < 200 for x, y in spots)]
    for t in gone:
        b.Remove(t)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones()); pcbnew.SaveBoard(str(OUT), b)
    shutil.copy(HERE / "acoustic.kicad_pro", OUT.with_suffix(".kicad_pro"))
    print("unused vias removed:", len(gone))
    ok = finish(OUT, {"EVICT": "1"}) and ok       # two tracks may have met in such a via on one layer: join them directly
    rpt, kinds = drc()
r = subprocess.run([sys.executable, str(HERE / "silk.py"), str(OUT)], capture_output=True, text=True)
print(r.stdout.strip().splitlines()[-1] if r.returncode == 0 else r.stderr[-1500:], flush=True)
rpt = (subprocess.run(["kicad-cli", "pcb", "drc", "--severity-all", "-o", str(RPT), str(OUT)], capture_output=True), RPT.read_text())[1]
kinds = {}
for m in re.finditer(r"^\[(\w+)\]", rpt, re.M):
    if m.group(1) != "lib_footprint_mismatch":       # after silk.py the legend warnings count too
        kinds[m.group(1)] = kinds.get(m.group(1), 0) + 1
ok = ok and r.returncode == 0
print("final DRC:", kinds or "clean, silkscreen included", "| finisher reported", "no failures" if ok else "FAILURES")
sys.exit(0 if ok and not kinds else 1)
