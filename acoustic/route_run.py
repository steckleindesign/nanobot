#!/usr/bin/env python3
"""Autoroute in two stages (run after gen_pcb.py, before route_import.py).

  A  only the nets that touch the FPGA, on an otherwise empty board
  B  everything else, with stage A's copper locked in place

Routing everything at once let the other nets wall the FPGA in. Output: stage_a.ses, acoustic.ses.
"""
import re
import subprocess
import sys
import glob
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
TOOLS = Path.home() / ".local/share/pcb-tools"
JAVA = glob.glob(str(TOOLS / "jdk-25*/bin/java"))[0]

def freeroute(dsn, ses, passes, log):
    Path(ses).unlink(missing_ok=True)
    with open(log, "w") as f:
        subprocess.run([JAVA, "-Djava.awt.headless=true", "-jar", str(TOOLS / "freerouting.jar"), "-de", str(dsn),
                        "-do", str(ses), "-mp", str(passes), "--gui.enabled=false"], stdout=f, stderr=subprocess.STDOUT)
    tail = [l for l in open(log) if "Auto-routing stage completed" in l]
    print(Path(ses).name, "|", re.search(r"completed in [\d.]+ seconds.*?violations\)", tail[-1]).group(0) if tail else "NO RESULT")
    sys.stdout.flush()

stage = sys.argv[1] if len(sys.argv) > 1 else "ab"
dsn = (HERE / "acoustic.dsn").read_text()

if "a" in stage:
    def keep(m):
        body = m.group(0)
        npins = len(re.findall(r"[A-Z]+\d+-\S+", re.search(r"\(pins ([^)]*)\)", body).group(1)))
        return body if npins < 2 or "U1-" in body or m.group(1).startswith("PLN_") else ""
    a = re.sub(r'\(net ("[^"]+"|\S+)\s*\(pins [^)]*\)\s*\)\s*', keep, dsn)
    (HERE / "stage_a.dsn").write_text(a)
    freeroute(HERE / "stage_a.dsn", HERE / "stage_a.ses", int(sys.argv[2]) if len(sys.argv) > 2 else 14, HERE / "freerouting_a.log")

if "b" in stage:
    rb = pcbnew.LoadBoard(str(HERE / "acoustic_route.kicad_pcb"))
    fixed = [t.Duplicate() for t in rb.GetTracks()]            # access vias and stubs already in the router board
    assert pcbnew.ImportSpecctraSES(rb, str(HERE / "stage_a.ses"))
    def key(t):
        if t.GetClass() == "PCB_VIA":
            return ("v", t.GetPosition().x, t.GetPosition().y)
        return ("t", t.GetStart().x, t.GetStart().y, t.GetEnd().x, t.GetEnd().y, t.GetLayer())
    have = {key(t) for t in rb.GetTracks()}
    for t in fixed:
        if key(t) not in have:
            rb.Add(t); have.add(key(t))
    seen = set()
    for t in list(rb.GetTracks()):
        if key(t) in seen:
            rb.Remove(t)
            continue
        seen.add(key(t)); t.SetLocked(True)
    pcbnew.SaveBoard(str(HERE / "acoustic_route_b.kicad_pcb"), rb)
    rb = pcbnew.LoadBoard(str(HERE / "acoustic_route_b.kicad_pcb"))
    pcbnew.ExportSpecctraDSN(rb, str(HERE / "stage_b.dsn"))
    print("stage B input:", len(rb.GetTracks()), "locked tracks and vias")
    freeroute(HERE / "stage_b.dsn", HERE / "acoustic.ses", 10, HERE / "freerouting.log")

if "c" in stage:
    # clean-up: everything routed so far goes back in unlocked, so the router may move stage A copper to finish
    rb = pcbnew.LoadBoard(str(HERE / "acoustic_route.kicad_pcb"))
    fixed = [t.Duplicate() for t in rb.GetTracks()]
    def key(t):
        if t.GetClass() == "PCB_VIA":
            return ("v", t.GetPosition().x, t.GetPosition().y)
        return ("t", t.GetStart().x, t.GetStart().y, t.GetEnd().x, t.GetEnd().y, t.GetLayer())
    fixed_keys = {key(t) for t in fixed}
    ra = pcbnew.LoadBoard(str(HERE / "acoustic_route.kicad_pcb"))
    assert pcbnew.ImportSpecctraSES(ra, str(HERE / "stage_a.ses"))
    a_tracks = [t.Duplicate() for t in ra.GetTracks()]
    assert pcbnew.ImportSpecctraSES(rb, str(HERE / "acoustic.ses"))
    have = {key(t) for t in rb.GetTracks()}
    for t in a_tracks + fixed:
        if key(t) not in have:
            rb.Add(t); have.add(key(t))
    seen = set()
    for t in list(rb.GetTracks()):
        if key(t) in seen:
            rb.Remove(t)
            continue
        seen.add(key(t)); t.SetLocked(key(t) in fixed_keys)
    pcbnew.SaveBoard(str(HERE / "acoustic_route_c.kicad_pcb"), rb)
    import shutil
    shutil.copy(HERE / "acoustic.kicad_pro", HERE / "acoustic_route_c.kicad_pro")
    rb = pcbnew.LoadBoard(str(HERE / "acoustic_route_c.kicad_pcb"))
    pcbnew.ExportSpecctraDSN(rb, str(HERE / "stage_c.dsn"))
    print("stage C input:", len(rb.GetTracks()), "tracks and vias")
    freeroute(HERE / "stage_c.dsn", HERE / "acoustic_c.ses", 10, HERE / "freerouting_c.log")
