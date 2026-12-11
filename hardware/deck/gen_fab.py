#!/usr/bin/env python3
"""Export the JLCPCB manufacturing files for the sensor deck (deck.kicad_pcb) into fab/.

  fab/deck_gerbers.zip     Gerbers + drill files
  fab/bom_jlcpcb.csv       BOM, every part including the through-hole connectors (the fab solders them)
  fab/cpl_jlcpcb.csv       placement file
Same conventions and rotation corrections as ../rev_e/gen_fab.py. Run after gen_pcb.py:  python3 gen_fab.py
"""
import collections
import math
import csv
import re
import subprocess
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
FAB = HERE / "fab"
GER = FAB / "gerber"
PCB = str(HERE / "deck.kicad_pcb")

# (schematic value, footprint or None) -> (BOM comment, JLCPCB part number)
PARTS = {
    # numbers found by web search 2026-12-02 or reused from the rev D order; confirm each in JLCPCB's library at upload
    ("AP63205WU", None): ("AP63205WU-7", "C2071056"),
    ("4.7uH 3A", None): ("Sunlord SWPA5040S4R7MT 4.7uH", "C48496"),
    ("10uF", None): ("10uF 50V X5R", "C13585"),
    ("22uF", None): ("22uF 25V X5R", "C45783"),
    ("47u 16V", None): ("47uF 16V X5R", "C77101"),
    ("100nF", None): ("100nF 50V X7R", "C14663"),
    ("1k", None): ("1k 1%", "C21190"),
    ("green", None): ("green LED KT-0805G", "C2297"),
    ("I2C (MCU)", None): ("SM04B-SRSS-TB", "C160404"),
    ("I2C (Pi)", None): ("SM04B-SRSS-TB", "C160404"),
    ("MAIN BOARD", None): ("2x10 1.27mm SMD pin header (male), BOOMELE 1.27-2*10P", "C59981"),
    # through-hole
    ("12V IN", None): ("JST B2B-PH-K-S(LF)(SN)", "C131337"),
    ("LIDAR", None): ("JST B4B-ZR(LF)(SN)", "C157997"),
    ("RASPBERRY PI", None): ("2x20 2.54mm female socket, 8.5 mm, through-hole (ZHOURI 2.54-2*20)", "C2977589"),
    ("EXPANSION", None): ("2x10 2.54mm male pin header, straight, through-hole", "C42372518"),
}


def run(*args):
    subprocess.run(["kicad-cli", *args], check=True, capture_output=True)


def nat(s):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", s)]


GER.mkdir(parents=True, exist_ok=True)
for old in GER.iterdir():
    old.unlink()
run("pcb", "export", "gerbers", "--no-x2", "--subtract-soldermask", "--layers",
    "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts", "-o", str(GER) + "/", PCB)
run("pcb", "export", "drill", "--format", "excellon", "--excellon-separate-th", "--excellon-units", "mm",
    "-o", str(GER) + "/", PCB)
for junk in GER.glob("*.gbrjob"):
    junk.unlink()
with zipfile.ZipFile(FAB / "deck_gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z:
    for f in sorted(GER.iterdir()):
        z.write(f, f.name)

raw = FAB / "_pos.csv"
run("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "-o", str(raw), PCB)
rows = list(csv.DictReader(open(raw)))
raw.unlink()

# Through-hole parts have their KiCad origin on pin 1; the fab places by the body centre,
# so use the centre of the pads for those.
import pcbnew
_board = pcbnew.LoadBoard(PCB)
for r in rows:
    fp = _board.FindFootprintByReference(r["Ref"])
    pads = [p for p in fp.Pads() if p.HasHole() and p.GetNumber()]
    if not pads:                                  # every through-hole connector on the deck
        continue
    xs = [pcbnew.ToMM(p.GetPosition().x) for p in pads]
    ys = [pcbnew.ToMM(p.GetPosition().y) for p in pads]
    r["PosX"], r["PosY"] = (min(xs) + max(xs)) / 2, -(min(ys) + max(ys)) / 2


def part(r):
    p = PARTS.get((r["Val"], r["Package"])) or PARTS.get((r["Val"], None))
    assert p, f"no BOM entry for {r['Ref']} {r['Val']} {r['Package']}"
    return p


# Rotation corrections. JLCPCB's part drawings are turned relative to KiCad's footprints for
# some packages, and bottom-side angles are read mirrored. Worked out from JLCPCB's placement
# preview of this board on 2026-11-12 (pin-1 dots against the silkscreen pin-1 marks):
#   top:     angle = KiCad angle + offset
#   bottom:  angle = 180 - KiCad angle + offset
ROT_FIX = [                    # (footprint-name prefix, offset in degrees)
    ("LQFP-", 270),
    ("TSSOP-", 270),
    ("VSSOP-", 270),
    ("TSOT-23", 270),
    ("Texas_R-PDSO-G8", 270),
    ("TO-252", 180),
    ("R_Array_Convex_", 90),
    ("PinHeader_1x", 90),
    # JST PH top-entry header (B2B-PH-K-S, C131337): JLCPCB's drawing is half a turn from KiCad's footprint.
    # Measured on JLCPCB's top-down preview of rev E J17 at rotation 0 (2026-12-03): their body reached 2.67 mm
    # above the pin row and 1.72 mm below it; KiCad's footprint is 1.7 above and 2.8 below. Pads are symmetric
    # about the placement point, so only the angle changes.
    ("JST_PH_B2B-PH-K", 180),
    # Seen in JLCPCB's preview of the deck at the unmodified angles (2026-12-03):
    #  - JST ZH top-entry header (B4B-ZR, C157997): body 2.26 mm on one side of the pin row and 1.2 mm on the other,
    #    the mirror image of KiCad's 1.3 / 2.2 -> half a turn, like the PH header.
    #  - 2x20 socket (C2977589) and 2x10 2.54 mm header (C42372518): drawn lying ACROSS their two pad rows -> a
    #    quarter turn (neither is polarised, so the sense does not matter).
    ("JST_ZH_B4B-ZR", 180),
    ("PinHeader_2x20_P2.54mm", 90),
    ("PinHeader_2x10_P2.54mm", 90),
    ("PinHeader_2x05_P1.27mm", 90),
    ("PinHeader_2x10_P1.27mm", 90),      # assumed like the 2x5; check in the placement preview
]
# Parts whose KiCad origin is not where JLCPCB's footprint has its origin: (dx, dy) in footprint
# coordinates (KiCad, y down, before rotation), mm.
#   J1: found from the placement preview.
#   J6: JLCPCB's footprint for C3020560 has its origin at the centre of the pad bounding box,
#       1.298 mm towards the signal pads from KiCad's origin (compared pad by pad on 2026-11-14,
#       after the order: the ordered CPL had J6 at the KiCad origin, 1.3 mm towards the board edge).
POS_FIX = {
    "BarrelJack_CUI_PJ-063AH_Horizontal": (0.0, 5.5),
    "USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal": (0.0, -1.298),
}

def rotation(r):
    rot = float(r["Rot"])
    off = next((o for prefix, o in ROT_FIX if r["Package"].startswith(prefix)), 0)
    if r["Side"] != "top":
        return (180 - rot + off) % 360
    return (rot + off) % 360

for r in rows:
    if r["Package"] in POS_FIX:
        assert r["Side"] == "top", r                     # rotation below assumes the top side
        dx, dy = POS_FIX[r["Package"]]
        a = math.radians(float(r["Rot"]))
        bx = dx * math.cos(a) + dy * math.sin(a)         # board frame, y down
        by = -dx * math.sin(a) + dy * math.cos(a)
        r["PosX"], r["PosY"] = float(r["PosX"]) + bx, float(r["PosY"]) - by   # PosY is y up


def write(suffix, skip):
    use = [r for r in rows if r["Ref"] not in skip]
    with open(FAB / f"cpl_jlcpcb{suffix}.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for r in use:
            w.writerow([r["Ref"], f"{float(r['PosX']):.3f}mm", f"{float(r['PosY']):.3f}mm",
                        "Top" if r["Side"] == "top" else "Bottom", f"{rotation(r):g}"])
    groups = collections.OrderedDict()
    for r in sorted(use, key=lambda r: nat(r["Ref"])):
        comment, lcsc = part(r)
        groups.setdefault((comment, r["Package"], lcsc), []).append(r["Ref"])
    with open(FAB / f"bom_jlcpcb{suffix}.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (comment, pkg, lcsc), refs in groups.items():
            w.writerow([comment, ",".join(refs), pkg, lcsc])
    missing = [c for (c, _p, l) in groups if not l]
    print(f"bom_jlcpcb{suffix}.csv: {len(use)} placements, {len(groups)} lines, without part number: {missing}")


write("", set())
