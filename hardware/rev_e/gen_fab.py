#!/usr/bin/env python3
"""Export the JLCPCB manufacturing files for the REV E pdb.kicad_pcb into fab/.

  fab/nanobot_gerbers.zip        Gerbers + drill files (upload under "Add gerber file")
  fab/bom_jlcpcb_no_imu.csv      BOM, IMU U11 left unpopulated (out of stock), all other parts
  fab/cpl_jlcpcb_no_imu.csv      matching placement file
  fab/bom_jlcpcb.csv / cpl_jlcpcb.csv   the same with the IMU included

Through-hole parts (servo headers, UART header, barrel jack) are included so the fab
solders them. Part numbers are the ones selected in the JLCPCB parts library on 2026-11-12.
Run after gen_pcb.py:  python3 gen_fab.py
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
PCB = str(HERE / "pdb.kicad_pcb")

# (schematic value, footprint or None) -> (BOM comment, JLCPCB part number)
PARTS = {
    ("STM32G474QBT6", None): ("STM32G474QBT6", "C730127"),
    ("TPS54560BDDA", None): ("TPS54560BDDAR", "C1850354"),
    ("ICM-42686-P", None): ("ICM-42686-P", "C19191783"),
    # U10 (2026-12-03): adjustable version with divider R68 / R69 + C99, because AP63203WU-7 was out of stock.
    # AP63201WU-7 (C2071044, forced PWM) is an equally good fit if AP63200WU-7 is short: see bom_*_U10_AP63201.csv
    ("AP63200WU", None): ("AP63200WU-7", "C2071868"),
    ("1.5k", None): ("1.5k 1%", "C22843"),
    ("INA226", None): ("INA226AIDGSR", "C49851"),
    ("74HCT541", None): ("SN74HCT541PWR", "C436096"),
    # Q1 reverse-polarity P-FET. SUD50P04-08-GE3 (C506582, 8.1 mOhm) was out of stock at JLCPCB on 2026-12-03.
    # Any -40 V DPAK P-FET with the standard pinout (1 = G, tab = D, 3 = S) and Vgs +-20 V drops in: no board change.
    # AOD4185 (AOS): -40 V, 40 A, 15 mOhm at 10 V -> 0.74 W at the 7 A fuse limit instead of 0.40 W.
    # Equivalent alternatives if this is short too: C5346822 (UMW AOD4185), C239041 (GOFORD 45P40), C18164393 (HL 50P04).
    ("SUD50P04-08", None): ("AOD4185 (substitute for SUD50P04-08-GE3)", "C400894"),
    ("8.2uH 10A", None): ("SRP1245A-8R2M 8.2uH", "C2047609"),
    ("4.7uH 1.5A", None): ("SRN4018-4R7M 4.7uH", "C780206"),
    ("220u 25V", None): ("220uF 25V electrolytic 8x10", "C165536"),
    ("470uF poly", None): ("470uF 16V polymer 8x10", "C46550462"),
    ("47u 16V", None): ("47uF 16V X5R", "C77101"),
    ("10uF", None): ("10uF 50V X5R", "C13585"),
    ("22uF", None): ("22uF 25V X5R", "C45783"),
    ("100nF", "C_0603_1608Metric"): ("100nF 50V X7R", "C14663"),
    ("100nF", "C_0402_1005Metric"): ("100nF 16V X7R", "C60474"),
    ("4.7nF", None): ("4.7nF 50V X7R", "C53987"),
    ("47pF", None): ("47pF 50V C0G", "C1671"),
    ("10pF", None): ("10pF 50V C0G", "C1634"),
    ("4.7uF", None): ("4.7uF 16V X5R", "C19666"),
    ("1uF", None): ("1uF 50V X5R", "C15849"),
    ("SS56", None): ("SS56 SMC", "C698825"),
    ("BZT52C10", None): ("BZT52C10", "C19077408"),
    ("SMBJ16A TVS", None): ("SMBJ16A", "C19077571"),
    ("green", None): ("green LED KT-0805G", "C2297"),
    ("7A SMD", None): ("7A fuse 0451007.MRL", "C99548"),
    ("600R@100MHz", None): ("ferrite bead GZ1608D601TF", "C1002"),
    ("2m 3W", None): ("2mOhm 1% 2512 shunt", "C500614"),
    ("4.7k", None): ("4.7k 1%", "C23162"),
    ("243k", None): ("243k 1%", "C7467321"),
    ("35.7k", None): ("35.7k 1%", "C2933207"),
    ("52.3k", None): ("52.3k 1%", "C2933235"),
    ("10k", None): ("10k 1%", "C25804"),
    ("47k", None): ("47k 1%", "C25819"),     # VIN LED resistor; confirmed 2026-12-02: UNI-ROYAL 0603WAF4702T5E, basic part
    ("1k", None): ("1k 1%", "C21190"),
    ("5.1k", None): ("5.1k 1%", "C23186"),
    ("100k", "R_Array_Convex_4x0603"): ("100k 0603x4 array", "C1996"),
    ("100R", "R_Array_Convex_4x0603"): ("100R 0603x4 array", "C25506"),
    ("RESET", None): ("B3U-1000P", "C231329"),
    ("BOOT", None): ("B3U-1000P", "C231329"),
    ("16MHz", None): ("16MHz crystal NX3225SA 8pF", "C880097"),
    ("USB-C", None): ("USB4105-GF-A", "C3020560"),
    ("I2C (Qwiic)", None): ("SM04B-SRSS-TB", "C160404"),
    ("SWD", None): ("2x5 1.27mm SMD pin header (male)", "C41376037"),
    # through-hole
    ("DC_IN 5.5x2.1mm", None): ("CUI PJ-063AH barrel jack", "C22434582"),
    ("UART (USART3)", None): ("1x4 2.54mm male pin header, straight, through-hole", "C55629811"),
    # ---- new on rev E (numbers found by web search 2026-12-02; confirm each in JLCPCB's library at upload) ----
    ("USBLC6-2SC6", None): ("USBLC6-2SC6 (ST)", "C7519"),
    ("1.1A PTC", None): ("1812L110/16DR 1.1A 16V PTC", "C142746"),
    ("DECK 12V", None): ("JST B2B-PH-K-S(LF)(SN)", "C131337"),
    ("DECK", None): ("2x10 1.27mm SMD pin header (male), BOOMELE 1.27-2*10P", "C59981"),
    ("FOOT1", None): ("1x2 2.54mm male pin header, straight, through-hole", "C124375"),
    ("FOOT2", None): ("1x2 2.54mm male pin header, straight, through-hole", "C124375"),
    ("FOOT3", None): ("1x2 2.54mm male pin header, straight, through-hole", "C124375"),
    ("FOOT4", None): ("1x2 2.54mm male pin header, straight, through-hole", "C124375"),
}
SERVO = ("1x3 2.54mm male pin header, straight, through-hole", "C49257")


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
with zipfile.ZipFile(FAB / "nanobot_gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z:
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
    if not pads or not re.match(r"J1\d\d$|J8$|J1[1-47]$", r["Ref"]):   # servo headers, foot headers J11-J14, deck 12 V J17
        continue
    xs = [pcbnew.ToMM(p.GetPosition().x) for p in pads]
    ys = [pcbnew.ToMM(p.GetPosition().y) for p in pads]
    r["PosX"], r["PosY"] = (min(xs) + max(xs)) / 2, -(min(ys) + max(ys)) / 2


def part(r):
    if re.match(r"J1\d\d$", r["Ref"]):
        return SERVO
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
    ("SOT-23-6", 270),                  # U15 (new on rev E): assumed like TSOT-23-6, same pin-1 corner; NOT seen in a preview yet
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

# Per-part corrections seen in JLCPCB's preview of rev E (2026-12-03). JLCPCB's drawing depends on the PART NUMBER,
# not only the package: AP63200WU-7 (C2071868) is drawn a quarter turn from AP63203WU-7 (C780769, which was right
# at 270 on rev D). At 270 the preview showed U10's pins across the pads with pin 1 at the bottom-left (bottom
# view); it has to turn a quarter turn clockwise in that view. 180 is the best estimate of that; the direction a
# bottom-side angle turns was never pinned down on rev D (all its polarised bottom parts sat at 0 or 180), so
# this must be looked at again in the preview. If it comes out half a turn wrong, use 0.
ROT_OVERRIDE = {"U10": 180}

def rotation(r):
    if r["Ref"] in ROT_OVERRIDE:
        return ROT_OVERRIDE[r["Ref"]]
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
write("_no_imu", {"U11"})
for _f in ("bom_jlcpcb", "bom_jlcpcb_no_imu"):          # same boards with the other adjustable regulator
    _t = (FAB / f"{_f}.csv").read_text()
    assert "AP63200WU-7,U10,TSOT-23-6,C2071868" in _t
    (FAB / f"{_f}_U10_AP63201.csv").write_text(_t.replace("AP63200WU-7,U10,TSOT-23-6,C2071868", "AP63201WU-7,U10,TSOT-23-6,C2071044"))
