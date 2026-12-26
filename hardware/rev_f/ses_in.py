#!/usr/bin/env python3
"""Import a router session into a copy of the board and list the open connections. python3 ses_in.py tag"""
import sys, re, json, subprocess, collections, pcbnew
t = sys.argv[1]; b = pcbnew.LoadBoard("rev_f.kicad_pcb"); fixed = [x.Duplicate() for x in b.GetTracks()]
def key(x): return ("v", x.GetPosition().x, x.GetPosition().y) if x.GetClass() == "PCB_VIA" else ("t", *sorted([(x.GetStart().x, x.GetStart().y), (x.GetEnd().x, x.GetEnd().y)]), x.GetLayer())
assert pcbnew.ImportSpecctraSES(b, f"route_{t}.ses")
have = {key(x) for x in b.GetTracks()}; back = 0
for x in fixed:
    if key(x) not in have: b.Add(x); have.add(key(x)); back += 1
seen = {}; 
for x in list(b.GetTracks()):                       # session copies of locked copper carry no net: keep the original
    k = key(x)
    if x.GetNetCode() == 0: b.Remove(x)
print("fixed copper put back", back); 
have = {key(x) for x in b.GetTracks()}
for x in fixed:
    if key(x) not in have: b.Add(x); have.add(key(x))
for x in b.GetTracks():
    if x.GetClass() == "PCB_VIA": x.SetWidth(pcbnew.F_Cu, x.GetWidth(pcbnew.F_Cu))
pcbnew.SaveBoard(f"routed_{t}.kicad_pcb", b); import shutil; shutil.copy("rev_f.kicad_pro", f"routed_{t}.kicad_pro"); shutil.copy("rev_f.kicad_sch", f"routed_{t}.kicad_sch")
