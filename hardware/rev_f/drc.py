#!/usr/bin/env python3
"""Fill zones and run DRC with schematic parity; print a grouped summary. python3 drc.py board.kicad_pcb [max lines per type]"""
import json, subprocess, sys, collections, pcbnew
f = sys.argv[1]; m = int(sys.argv[2]) if len(sys.argv) > 2 else 6
b = pcbnew.LoadBoard(f); pcbnew.ZONE_FILLER(b).Fill(b.Zones()); pcbnew.SaveBoard(f, b)
j = f.replace(".kicad_pcb", "_drc.json"); subprocess.run(["kicad-cli", "pcb", "drc", "--format", "json", "--severity-all", "--schematic-parity", "-o", j, f], capture_output=True)
d = json.load(open(j)); g = collections.defaultdict(list)
for k in ("violations", "unconnected_items", "schematic_parity"):
    for v in d.get(k, []): g[(k, v["type"], v["severity"])].append(" | ".join(f'{i["description"]} @{i.get("pos", {}).get("x", 0) - 100:.2f},{i.get("pos", {}).get("y", 0) - 100:.2f}' for i in v["items"]))
for k, l in sorted(g.items()):
    if k[1].startswith("silk"): print(len(l), *k); continue
    if k[1] == "unconnected_items" and "-u" not in sys.argv: print(len(l), *k); continue
    print(len(l), *k)
    for q in l[:m]: print("    ", q[:230])
