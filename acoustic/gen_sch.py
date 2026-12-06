#!/usr/bin/env python3
"""Generate the acoustic array board schematic (KiCad 9), then verify it.

64 Knowles SPH0641LU4H-1 PDM microphones on 32 shared data lines, an Artix-7 XC7A50T-FGG484,
an FT232H USB link, three sequenced buck converters. Facts behind every connection are in
parts.md. Usage:  python3 gen_sch.py      (writes acoustic.kicad_sch + sheets, exports the
netlist with kicad-cli and checks pin-level connectivity, then runs ERC)
"""
import csv
import math
import re
import subprocess
import sys
from pathlib import Path

import kisch
from kisch import U, Sheet, named_uuid, ROOT_UUID

OUT = Path(__file__).resolve().parent
PROJ = kisch.PROJ

R0402 = "Resistor_SMD:R_0402_1005Metric"
C0402 = "Capacitor_SMD:C_0402_1005Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
C0805 = "Capacitor_SMD:C_0805_2012Metric"
C1206 = "Capacitor_SMD:C_1206_3216Metric"
C1210 = "Capacitor_SMD:C_1210_3225Metric"

EXPECT = []        # (net, ref, pin) collected while drawing; checked against the exported netlist
NOCONN = []        # (ref, pin) that must stay unconnected

# ------------------------------------------------------------------ helpers
_seq = {"U": 1, "J": 1}      # U1 is the FPGA and J1 the USB connector (placed by name below)
def ref(prefix):
    _seq[prefix] = _seq.get(prefix, 0) + 1
    return f"{prefix}{_seq[prefix]}"

def net(sh, inst, pin, name, ulen=2):
    """Connect a pin to a named net: GND symbol or a global label, and record the expectation."""
    if name == "GND":
        sh.gnd(inst, pin, ulen)
    else:
        sh.g(inst, pin, name, ulen)
    EXPECT.append((name, inst.ref, str(pin)))

def nc(sh, inst, pin):
    sh.nc(inst, pin)
    NOCONN.append((inst.ref, str(pin)))

def two_pin(sh, lib, name, prefix, value, ux, uy, n1, n2, fp, rot=0):
    r = ref(prefix)
    p = sh.place(lib, name, r, value, str(ux), str(uy), rot=rot, fp=fp,
                 ref_at=((ux + 2) * U, (uy - 2) * U), value_at=((ux + 2) * U, uy * U))
    net(sh, p, 1, n1)
    net(sh, p, 2, n2)
    return p

def cap(sh, value, ux, uy, n1, fp=C0402, n2="GND"):
    return two_pin(sh, "Device", "C", "C", value, ux, uy, n1, n2, fp)

def res(sh, value, ux, uy, n1, n2, fp=R0402):
    return two_pin(sh, "Device", "R", "R", value, ux, uy, n1, n2, fp)

def cap_row(sh, values, ux, uy, rail, title, pitch=10):
    sh.text(title, ux, uy - 6)
    for i, (val, fp) in enumerate(values):
        cap(sh, val, ux + i * pitch, uy, rail, fp)

# ------------------------------------------------------------- FPGA symbol
def read_pins():
    rows = []
    for line in (OUT / "xc7a50tfgg484pkg.txt").read_text().splitlines():
        f = line.split()
        if len(f) >= 2 and re.fullmatch(r"[A-Z]{1,2}\d{1,2}", f[0]):
            bank = f[3] if len(f) > 3 else "NA"
            rows.append((f[0], f[1], bank))
    assert len(rows) == 484, len(rows)
    return rows

BALLS = read_pins()
BALL_NAME = {b: n for b, n, _ in BALLS}
def ball_key(b):
    m = re.fullmatch(r"([A-Z]+)(\d+)", b)
    return (len(m.group(1)), m.group(1), int(m.group(2)))

def balls_where(pred):
    return sorted([b for b, n, k in BALLS if pred(n, k)], key=ball_key)

IO_BANKS = ("14", "15", "16", "34", "35")
UNIT_OF = {}       # ball -> unit number
units = []
def add_unit(pins):
    units.append(pins)
    for _s, _n, num, _t in pins:
        UNIT_OF[num] = len(units)

def split_lr(balls, typ="bidirectional"):
    half = (len(balls) + 1) // 2
    return [("L" if i < half else "R", BALL_NAME[b], b, typ) for i, b in enumerate(balls)]

cfg = balls_where(lambda n, k: k == "0")
add_unit(split_lr(cfg, "passive"))                                              # 1: bank 0
for bank in IO_BANKS:                                                           # 2..6: I/O banks
    add_unit(split_lr(balls_where(lambda n, k, bank=bank: k == bank and n.startswith("IO_"))))
pwr = balls_where(lambda n, k: n.startswith(("VCCINT", "VCCBRAM", "VCCAUX")) or (n.startswith("VCCO_") and k != "0"))
add_unit(split_lr(pwr, "power_in"))                                             # 7: supplies
gnd = balls_where(lambda n, k: n == "GND")
add_unit(split_lr(gnd, "power_in"))                                             # 8: ground
gtp = balls_where(lambda n, k: n.startswith("MGT"))
add_unit(split_lr(gtp, "passive"))                                              # 9: unused transceivers
ncb = balls_where(lambda n, k: n == "NC")
add_unit(split_lr(ncb, "no_connect"))                                           # 10: not connected
assert len(UNIT_OF) == 484, len(UNIT_OF)
kisch.CUSTOM["acoustic:XC7A50T-FGG484"] = kisch.make_symbol(
    "XC7A50T-FGG484", "U", "Package_BGA:Xilinx_FGG484", "Artix-7 FPGA, 484-ball 1.0 mm BGA", units)
assert (Path("/usr/share/kicad/footprints/Package_BGA.pretty") / "Xilinx_FGG484.kicad_mod").exists()

FPGA = {}          # unit -> Inst
FPGA_NET = {}      # ball -> net (every ball must end up here or in FPGA_NC)
FPGA_NC = set()

def fpga_unit(sh, unit, ux, uy):
    inst = sh.place("acoustic", "XC7A50T-FGG484", "U1", "XC7A50T-2FGG484I", str(ux), str(uy), unit=unit,
                    ref_at=(ux * U, (uy - 4) * U), value_at=(ux * U, (uy - 2) * U))
    FPGA[unit] = inst
    return inst

def fpga_wire_unit(sh, unit, default_nc=True):
    """Label or flag every pin of one FPGA unit from FPGA_NET."""
    inst = FPGA[unit]
    for _s, _n, ball, _t in units[unit - 1]:
        if ball in FPGA_NET:
            net(sh, inst, ball, FPGA_NET[ball], 3)
        else:
            assert default_nc, ball
            FPGA_NC.add(ball)
            nc(sh, inst, ball)

def by_name(fragment):
    hits = [b for b, n, _ in BALLS if fragment in n]
    assert len(hits) == 1, (fragment, hits)
    return hits[0]

# ----- fixed-function balls
for frag, n in (("DONE_0", "FPGA_DONE"), ("PROGRAM_B_0", "FPGA_PROG_B"), ("INIT_B_0", "FPGA_INIT_B"),
                ("CCLK_0", "CFG_CCLK"), ("TCK_0", "JTAG_TCK"), ("TMS_0", "JTAG_TMS"), ("TDI_0", "JTAG_TDI"),
                ("TDO_0", "JTAG_TDO"), ("M0_0", "CFG_M0"), ("M1_0", "GND"), ("M2_0", "GND"),
                ("CFGBVS_0", "+3V3"), ("VCCADC_0", "+1V8"), ("GNDADC_0", "GND"), ("VREFP_0", "GND"),
                ("VREFN_0", "GND"), ("VP_0", "GND"), ("VN_0", "GND"), ("DXP_0", "GND"), ("DXN_0", "GND"),
                ("VCCBATT_0", "GND"),
                ("D00_MOSI_14", "CFG_D0"), ("D01_DIN_14", "CFG_D1"), ("_D02_14", "CFG_D2"),
                ("_D03_14", "CFG_D3"), ("FCS_B_14", "CFG_CS_B"), ("PUDC_B_14", "CFG_PUDC"),
                ("IO_L12P_T1_MRCC_14", "CLK50"), ("IO_L13P_T2_MRCC_14", "FT_CLKOUT")):
    FPGA_NET[by_name(frag)] = n
for b, n, k in BALLS:
    if n == "VCCO_0" or n.startswith("VCCO_"):
        FPGA_NET[b] = "+3V3"            # bank 0, all I/O banks, and the unbonded bank 13 (common supply)
    elif n in ("VCCINT", "VCCBRAM"):
        FPGA_NET[b] = "+1V0"
    elif n == "VCCAUX":
        FPGA_NET[b] = "+1V8"
    elif n == "GND":
        FPGA_NET[b] = "GND"
    elif n in ("MGTAVCC", "MGTAVTT") or n.startswith(("MGTRREF", "MGTPRX")):
        FPGA_NET[b] = "GND"             # UG482 Table 5-4, unused quad

def free_io(bank):
    return [b for b in balls_where(lambda n, k: k == bank and n.startswith("IO_")) if b not in FPGA_NET]

# ----- general I/O. Ball choices here are provisional: the layout step may reassign within a bank.
FT_SIGNALS = [f"FT_D{i}" for i in range(8)] + ["FT_RXF_B", "FT_TXE_B", "FT_RD_B", "FT_WR_B", "FT_SIWU",
                                               "FT_OE_B", "FT_PWRSAV_B", "FT_AC8", "FT_AC9"]
# The FPGA sits in a board corner, so only two package edges face the board: the high-numbered columns
# and the last rows. Signals take the free I/O balls nearest those edges (all banks run at 3.3 V).
_ROWS = list("ABCDEFGHJKLMNPRTUVWY") + ["AA", "AB"]
def _rc(ball):
    m = re.match(r"([A-Z]+)(\d+)", ball)
    return _ROWS.index(m.group(1)) + 1, int(m.group(2))
def _depth(ball):
    r, c = _rc(ball)
    return min(22 - r, 22 - c)
_pool = sorted((b for bank in IO_BANKS for b in free_io(bank)), key=lambda b: (_depth(b), b))
_gen = FT_SIGNALS + [f"MIC_D{i}" for i in range(32)] + ["MIC_CLK", "MIC_CLK_EN", "LED1", "LED2", "LED3", "BTN1", "PG_3V3"]
_pool = _pool[:len(_gen)]
# USB chip is below the FPGA: its signals take the balls closest to the last row, low columns first
_pool.sort(key=lambda b: (22 - _rc(b)[0], _rc(b)[1]))
for sig, b in zip(_gen, _pool):
    FPGA_NET[b] = sig
NET_BALL = {n: b for b, n in FPGA_NET.items() if n not in ("GND", "+3V3", "+1V0", "+1V8")}

# ------------------------------------------------------- microphone grouping
MICS = [(float(r["x_mm"]), float(r["y_mm"])) for r in csv.DictReader(open(OUT / "mic_positions.csv"))]
assert len(MICS) == 64
def group_mics():
    """8 clock groups of 8 by angle; inside a group, pair nearest neighbours onto one data line."""
    order = sorted(range(64), key=lambda i: math.atan2(MICS[i][1], MICS[i][0]))
    groups = [order[g * 8:(g + 1) * 8] for g in range(8)]
    pairs = []
    for g in groups:
        left = list(g)
        while left:
            a = max(left, key=lambda i: math.hypot(*MICS[i]))      # outermost first
            left.remove(a)
            b = min(left, key=lambda i: math.hypot(MICS[i][0] - MICS[a][0], MICS[i][1] - MICS[a][1]))
            left.remove(b)
            pairs.append((a, b))
    return groups, pairs
MIC_GROUPS, MIC_PAIRS = group_mics()
MIC_CLKGRP = {m: g for g, ms in enumerate(MIC_GROUPS) for m in ms}
MIC_LINE = {}      # mic index -> (data line, select net)
for line, (a, b) in enumerate(MIC_PAIRS):
    MIC_LINE[a] = (line, "GND")          # SELECT low: FPGA latches on the rising edge
    MIC_LINE[b] = (line, "+3V3_MIC")     # SELECT high: FPGA latches on the falling edge

# =================================================================== ROOT ===
def sub(name, title, paper="A3"):
    return Sheet(f"{name}.kicad_sch", named_uuid(f"file-{name}"), f"/{ROOT_UUID}/{named_uuid('sheetsym-' + name)}",
                 title, paper)

root = Sheet("acoustic.kicad_sch", ROOT_UUID, f"/{ROOT_UUID}", "Acoustic array - USB input and power")
root.text("ACOUSTIC IMAGING ARRAY - 64 PDM MICROPHONES + ARTIX-7", 16, 14, 3.0)
root.text("Board 100 x 100 mm. All parts on the back; the front carries only the 64 sound holes.", 16, 18)
root.text("Rails come up in the order AMD requires: 1.0 V, then 1.8 V, then 3.3 V (each converter enables the next).", 16, 21)

# --- USB-C input
j1 = root.place("Connector", "USB_C_Receptacle_USB2.0_16P", "J1", "USB-C 2.0 (HRO TYPE-C-31-M-12)", "30", "60",
                fp="Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
                ref_at=(20 * U, 38 * U), value_at=(20 * U, 40 * U))
for p in ("A4", "A9", "B4", "B9"):
    net(root, j1, p, "VBUS")
for p in ("A1", "A12", "B1", "B12", "S1"):
    net(root, j1, p, "GND")
net(root, j1, "A5", "USB_CC1"); net(root, j1, "B5", "USB_CC2")
for p in ("A6", "B6"):
    net(root, j1, p, "USB_DP_C")
for p in ("A7", "B7"):
    net(root, j1, p, "USB_DM_C")
nc(root, j1, "A8"); nc(root, j1, "B8")
res(root, "5.1k", 60, 44, "USB_CC1", "GND")
res(root, "5.1k", 72, 44, "USB_CC2", "GND")
two_pin(root, "Device", "FerriteBead", "FB", "120R 2A", 86, 44, "VBUS", "+5V", "Inductor_SMD:L_0603_1608Metric")
cap(root, "10u", 98, 44, "+5V", C0805)
root.text("CC resistors: 5.1k each to ground makes a USB-C source supply 5 V.", 56, 30)

# --- three buck converters, chained by power-good
def buck(ox, oy, rail, r_top, r_bot, en_net, pg_net, pg_pull):
    u = root.place("Regulator_Switching", "TLV62569DDC", ref("U"), "TLV62569PDDCR", str(ox), str(oy),
                   flatten_from="TLV62568DDC", ref_at=((ox - 6) * U, (oy - 8) * U), value_at=((ox - 6) * U, (oy - 6) * U))
    tag = rail[1:]
    net(root, u, 4, "+5V"); net(root, u, 1, en_net); net(root, u, 2, "GND")
    net(root, u, 3, f"SW_{tag}"); net(root, u, 6, f"FB_{tag}"); net(root, u, 5, pg_net)
    cap(root, "4.7u", ox - 22, oy, "+5V", C0603)
    two_pin(root, "Device", "L", "L", "2.2u 2.9A", ox + 22, oy - 6, f"SW_{tag}", rail,
            "Inductor_SMD:L_Sunlord_SWPA4030S", rot=90)
    res(root, r_top, ox + 34, oy, rail, f"FB_{tag}")
    res(root, r_bot, ox + 34, oy + 12, f"FB_{tag}", "GND")
    cap(root, "10u", ox + 46, oy, rail, C0805)
    cap(root, "10u", ox + 56, oy, rail, C0805)
    res(root, "100k", ox + 68, oy, pg_pull, pg_net)
    root.text(f"{rail}: 0.6 V x (1 + {r_top}/{r_bot})", ox - 24, oy - 12)
    return u

root.text("POWER - TLV62569P, 2 A each", 130, 30, 1.5)
buck(150, 50, "+1V0", "20k", "30k", "+5V", "PG_1V0", "+5V")
buck(150, 90, "+1V8", "200k", "100k", "PG_1V0", "PG_1V8", "+5V")
buck(150, 130, "+3V3", "180k", "40.2k", "PG_1V8", "PG_3V3", "+3V3")
two_pin(root, "Device", "FerriteBead", "FB", "600R 200mA", 250, 50, "+3V3", "+3V3_MIC", "Inductor_SMD:L_0603_1608Metric")
cap(root, "10u", 262, 50, "+3V3_MIC", C0805)
root.text("Microphone supply: 3.3 V through a ferrite bead, about 64 mA total.", 244, 36)
for i, n in enumerate(("VBUS", "+5V", "+1V0", "+1V8", "+3V3", "+3V3_MIC", "GND")):
    root.flag_island(30 + i * 22, 150, n)

SUBS = [("fpga_cfg", "FPGA configuration, power, decoupling", "A2"), ("fpga_io", "FPGA I/O banks", "A2"),
        ("usb", "FT232H USB link", "A3"), ("mics", "64 microphones, clock fan-out, bypass header", "A1")]
for i, (name, title, _p) in enumerate(SUBS):
    x, y, w, h = 280 * U, (70 + i * 16) * U, 36 * U, 10 * U
    root.body.append(
        f'(sheet (at {kisch.fmt(x)} {kisch.fmt(y)}) (size {kisch.fmt(w)} {kisch.fmt(h)}) (exclude_from_sim no)'
        f' (in_bom yes) (on_board yes) (dnp no) (fields_autoplaced yes)\n'
        f' (stroke (width 0.1524) (type solid)) (fill (color 0 0 0 0.0000))\n (uuid "{named_uuid("sheetsym-" + name)}")\n'
        f' (property "Sheetname" "{name}" (at {kisch.fmt(x)} {kisch.fmt(y - 0.8)} 0) (effects (font (size 1.27 1.27)) (justify left bottom)))\n'
        f' (property "Sheetfile" "{name}.kicad_sch" (at {kisch.fmt(x)} {kisch.fmt(y + h + 0.6)} 0) (effects (font (size 1.27 1.27)) (justify left top)))\n'
        f' (instances (project "{PROJ}" (path "/{ROOT_UUID}" (page "{i + 2}"))))\n)')
root.extra.append('(sheet_instances (path "/" (page "1")))')

# =============================================================== FPGA CFG ===
fc = sub(*SUBS[0])
fc.text("FPGA: configuration bank, supplies, ground, unused transceivers", 16, 12, 2.0)
fpga_unit(fc, 1, 60, 30); fpga_wire_unit(fc, 1, default_nc=False)
fpga_unit(fc, 7, 60, 80); fpga_wire_unit(fc, 7, default_nc=False)
fpga_unit(fc, 8, 130, 30); fpga_wire_unit(fc, 8, default_nc=False)
fpga_unit(fc, 9, 200, 30); fpga_wire_unit(fc, 9)          # TX and REFCLK pairs float (UG482)
fpga_unit(fc, 10, 200, 80); fpga_wire_unit(fc, 10)
fc.text("Unused transceivers (UG482 Table 5-4): supplies, RREF and RX to ground; TX and REFCLK open.", 190, 22)
fc.text("Unused analogue inputs (UG480): VCCADC to 1.8 V, all the others to ground.", 16, 22)

# configuration straps and pull-ups (UG470 Table 2-4, Figure 2-14)
x0, y0 = 270, 40
fc.text("CONFIGURATION - Master SPI: M2 M1 M0 = 0 0 1", x0, y0 - 10, 1.5)
res(fc, "1k", x0, y0, "+3V3", "CFG_M0")
res(fc, "4.7k", x0 + 12, y0, "+3V3", "FPGA_PROG_B")
res(fc, "4.7k", x0 + 24, y0, "+3V3", "FPGA_INIT_B")
res(fc, "330R", x0 + 36, y0, "+3V3", "FPGA_DONE")
res(fc, "1k", x0 + 48, y0, "+3V3", "CFG_PUDC")
res(fc, "4.7k", x0 + 60, y0, "+3V3", "CFG_CS_B")
res(fc, "4.7k", x0 + 72, y0, "+3V3", "CFG_D2")
res(fc, "4.7k", x0 + 84, y0, "+3V3", "CFG_D3")
fc.text("PUDC high: no pull-ups on the I/O pins while the FPGA is configuring.", x0, y0 + 14)
sw = fc.place("Switch", "SW_Push", ref("SW"), "PROG", str(x0 + 4), str(y0 + 30), fp="Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A",
              ref_at=((x0) * U, (y0 + 24) * U), value_at=((x0) * U, (y0 + 26) * U))
net(fc, sw, 1, "FPGA_PROG_B"); net(fc, sw, 2, "GND")
rl = res(fc, "1k", x0 + 30, y0 + 30, "FPGA_DONE", "LED_DONE_A")
dl = two_pin(fc, "Device", "LED", "D", "green DONE", x0 + 44, y0 + 30, "GND", "LED_DONE_A", "LED_SMD:LED_0603_1608Metric")

# configuration flash
uf = fc.place("Memory_Flash", "MX25L3233FM2", ref("U"), "MX25L3233FM2I-08G", str(x0 + 20), str(y0 + 64),
              flatten_from="MX25R3235FM2xx1", ref_at=((x0 + 10) * U, (y0 + 52) * U), value_at=((x0 + 10) * U, (y0 + 54) * U))
for pin, n in ((1, "CFG_CS_B"), (6, "CFG_CCLK"), (5, "CFG_D0"), (2, "CFG_D1"), (3, "CFG_D2"), (7, "CFG_D3"),
               (8, "+3V3"), (4, "GND")):
    net(fc, uf, pin, n, 3)
cap(fc, "100n", x0 + 50, y0 + 64, "+3V3")
fc.text("32 Mbit flash, on Vivado's supported list. FPGA image is 17.5 Mbit.", x0, y0 + 80)

# JTAG (AMD 2x7, 2 mm)
jt = fc.place("Connector_Generic", "Conn_02x07_Odd_Even", ref("J"), "JTAG 2x7 2mm", str(x0 + 20), str(y0 + 110),
              fp="Connector_Molex_Milligrid:Molex_8783214xx_2x07_P2.0mm_Header_Vertical_Polarized",
              ref_at=((x0 + 10) * U, (y0 + 96) * U), value_at=((x0 + 10) * U, (y0 + 98) * U))
for pin in (1, 3, 5, 7, 9, 11, 13):
    net(fc, jt, pin, "GND")
for pin, n in ((2, "+3V3"), (4, "JTAG_TMS"), (6, "JTAG_TCK"), (8, "JTAG_TDO"), (10, "JTAG_TDI")):
    net(fc, jt, pin, n)
nc(fc, jt, 12); nc(fc, jt, 14)

# oscillator
uo = fc.place("Oscillator", "ASE-xxxMHz", ref("Y"), "50MHz OT2EL4C4JI-111OLP-50M", str(x0 + 70), str(y0 + 110),
              ref_at=((x0 + 62) * U, (y0 + 100) * U), value_at=((x0 + 62) * U, (y0 + 102) * U))
net(fc, uo, 4, "+3V3"); net(fc, uo, 2, "GND"); net(fc, uo, 1, "+3V3")
net(fc, uo, 3, "CLK50_R")
res(fc, "33R", x0 + 90, y0 + 110, "CLK50_R", "CLK50")
cap(fc, "100n", x0 + 100, y0 + 110, "+3V3")

# decoupling, UG483 Table 2-2 for XC7A50T-FGG484
fc.text("DECOUPLING (UG483 Table 2-2)", 16, 150, 1.5)
cap_row(fc, [("330u tant", "Capacitor_Tantalum_SMD:CP_EIA-7343-31_Kemet-D")] + [("4.7u", C0603)] * 3 + [("470n", C0402)] * 5,
        20, 164, "+1V0", "VCCINT 1.0 V")
cap_row(fc, [("100u", C1210), ("470n", C0402)], 120, 164, "+1V0", "VCCBRAM 1.0 V (same supply as VCCINT)")
cap_row(fc, [("47u", C1210)] + [("4.7u", C0603)] * 2 + [("470n", C0402)] * 5, 150, 164, "+1V8", "VCCAUX 1.8 V")
cap_row(fc, [("47u", C1210)] * 3, 240, 164, "+3V3", "VCCO bulk: bank 0, and one per four I/O banks")
for i, bank in enumerate(IO_BANKS):
    cap_row(fc, [("4.7u", C0603)] * 2 + [("470n", C0402)] * 4, 20 + i * 70, 190, "+3V3", f"VCCO bank {bank}")
cap(fc, "100n", 280, 164, "+1V8")
fc.text("VCCADC", 278, 158)

# ================================================================ FPGA IO ===
fi = sub(*SUBS[1])
fi.text("FPGA I/O banks. Ball choices within a bank are provisional until layout.", 16, 12, 2.0)
for i, bank in enumerate(IO_BANKS):
    fpga_unit(fi, 2 + i, 50 + i * 84, 30)
    fpga_wire_unit(fi, 2 + i)
    fi.text(f"Bank {bank}", 40 + i * 84, 24, 1.5)
# LEDs, button, pulls
for i in range(3):
    res(fi, "1k", 40 + i * 30, 130, f"LED{i + 1}", f"LED{i + 1}_A")
    two_pin(fi, "Device", "LED", "D", "red", 54 + i * 30, 130, "GND", f"LED{i + 1}_A", "LED_SMD:LED_0603_1608Metric")
sb = fi.place("Switch", "SW_Push", ref("SW"), "USER", "150", "132", fp="Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A",
              ref_at=(146 * U, 126 * U), value_at=(146 * U, 128 * U))
net(fi, sb, 1, "BTN1"); net(fi, sb, 2, "GND")
res(fi, "10k", 170, 130, "+3V3", "BTN1")
res(fi, "10k", 190, 130, "MIC_CLK_EN", "GND")
res(fi, "10k", 204, 130, "MIC_CLK", "GND")
fi.text("Pull-downs hold the microphone clock off until the FPGA is configured.", 186, 120)

# ==================================================================== USB ===
us = sub(*SUBS[2])
us.text("FT232H USB 2.0 link (serial at first; fast parallel mode pins are all wired)", 16, 12, 2.0)
ue = us.place("Power_Protection", "USBLC6-2SC6", ref("U"), "USBLC6-2SC6", "40", "50", flatten_from="USBLC6-2P6",
              ref_at=(32 * U, 40 * U), value_at=(32 * U, 42 * U))
net(us, ue, 1, "USB_DM_C"); net(us, ue, 6, "USB_DM")
net(us, ue, 3, "USB_DP_C"); net(us, ue, 4, "USB_DP")
net(us, ue, 2, "GND"); net(us, ue, 5, "VBUS")
ut = us.place("Interface_USB", "FT232H", ref("U"), "FT232HL", "120", "80", fp="Package_QFP:LQFP-48_7x7mm_P0.5mm",
              ref_at=(100 * U, 34 * U), value_at=(100 * U, 36 * U))
FT = {40: "+3V3", 39: "+3V3", 12: "+3V3", 24: "+3V3", 46: "+3V3", 38: "FT_VCORE", 37: "FT_VCCA", 3: "FT_VPHY",
      8: "FT_VPLL", 6: "USB_DM", 7: "USB_DP", 34: "+3V3", 5: "FT_REF", 45: "FT_EECS", 44: "FT_EECLK",
      43: "FT_EEDATA", 1: "FT_XI", 2: "FT_XO", 42: "GND"}
for p in (4, 9, 41, 10, 11, 22, 23, 35, 36, 47, 48):
    FT[p] = "GND"
for i in range(8):
    FT[13 + i] = f"FT_D{i}"
for p, n in ((21, "FT_RXF_B"), (25, "FT_TXE_B"), (26, "FT_RD_B"), (27, "FT_WR_B"), (28, "FT_SIWU"),
             (29, "FT_CLKOUT"), (30, "FT_OE_B"), (31, "FT_PWRSAV_B"), (32, "FT_AC8"), (33, "FT_AC9")):
    FT[p] = n
for p, n in sorted(FT.items()):
    net(us, ut, p, n, 3)
us.text("Supply: VREGIN, VCCD and VCCIO all on the board's 3.3 V (datasheet figure 6.3).", 16, 20)
res(us, "12k 1%", 180, 40, "FT_REF", "GND")
cap(us, "100n", 192, 40, "FT_VCORE")
cap(us, "100n", 204, 40, "FT_VCCA")
two_pin(us, "Device", "FerriteBead", "FB", "600R", 220, 40, "+3V3", "FT_VPHY", "Inductor_SMD:L_0603_1608Metric")
cap(us, "4.7u", 232, 40, "FT_VPHY", C0603); cap(us, "100n", 242, 40, "FT_VPHY")
two_pin(us, "Device", "FerriteBead", "FB", "600R", 256, 40, "+3V3", "FT_VPLL", "Inductor_SMD:L_0603_1608Metric")
cap(us, "4.7u", 268, 40, "FT_VPLL", C0603); cap(us, "100n", 278, 40, "FT_VPLL")
us.flag_island(240, 60, "FT_VPHY"); us.flag_island(262, 60, "FT_VPLL")
for i in range(4):
    cap(us, "100n", 180 + i * 10, 64, "+3V3")
cap(us, "4.7u", 224, 64, "+3V3", C0603)
yx = us.place("Device", "Crystal_GND24", ref("Y"), "12MHz 20pF", "200", "96", fp="Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
              ref_at=(194 * U, 88 * U), value_at=(194 * U, 90 * U))
net(us, yx, 1, "FT_XI"); net(us, yx, 3, "FT_XO"); net(us, yx, 2, "GND"); net(us, yx, 4, "GND")
cap(us, "27p", 184, 108, "FT_XI"); cap(us, "27p", 216, 108, "FT_XO")
um = us.place("Memory_EEPROM", "93LCxxB", ref("U"), "93LC56B-I/SN", "250", "100", flatten_from="93LCxxA",
              fp="Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", ref_at=(242 * U, 88 * U), value_at=(242 * U, 90 * U))
net(us, um, 1, "FT_EECS"); net(us, um, 2, "FT_EECLK"); net(us, um, 3, "FT_EEDATA"); net(us, um, 4, "FT_EEDO")
net(us, um, 8, "+3V3"); net(us, um, 5, "GND"); nc(us, um, 6); nc(us, um, 7)
res(us, "2.2k", 280, 96, "FT_EEDO", "FT_EEDATA")
res(us, "10k", 292, 96, "+3V3", "FT_EEDO")
cap(us, "100n", 304, 96, "+3V3")
us.text("EEPROM must be the 16-bit 93LC56B. DO reaches EEDATA through 2.2k and is pulled up.", 236, 82)

# =================================================================== MICS ===
mi = sub(*SUBS[3])
mi.text("64 microphones: two per data line (opposite clock edges), eight per clock output", 16, 12, 2.5)
mi.text("MK numbers follow mic_positions.csv (MK1 = row 0). SELECT low: data valid for the rising clock edge. "
        "SELECT high: falling edge.", 16, 18)
ub = None
kisch.CUSTOM["acoustic:CDCLVC1108"] = kisch.make_symbol(
    "CDCLVC1108", "U", "Package_SO:TSSOP-16_4.4x5mm_P0.65mm", "1:8 LVCMOS clock fan-out buffer",
    [[("L", "CLKIN", "1", "input"), ("L", "1G", "2", "input"), ("L", "VDD", "5", "power_in"),
      ("L", "VDD", "10", "power_in"), ("L", "VDD", "14", "power_in"), ("L", "GND", "4", "power_in"),
      ("L", "GND", "7", "power_in"), ("L", "GND", "12", "power_in"),
      ("R", "Y0", "3", "output"), ("R", "Y1", "16", "output"), ("R", "Y2", "13", "output"), ("R", "Y3", "15", "output"),
      ("R", "Y4", "6", "output"), ("R", "Y5", "11", "output"), ("R", "Y6", "8", "output"), ("R", "Y7", "9", "output")]])
ub = mi.place("acoustic", "CDCLVC1108", ref("U"), "CDCLVC1108PWR", "40", "40",
              ref_at=(30 * U, 34 * U), value_at=(30 * U, 36 * U))
net(mi, ub, 1, "MIC_CLK"); net(mi, ub, 2, "MIC_CLK_EN")
for p in (5, 10, 14):
    net(mi, ub, p, "+3V3")
for p in (4, 7, 12):
    net(mi, ub, p, "GND")
for g, p in enumerate((3, 16, 13, 15, 6, 11, 8, 9)):
    net(mi, ub, p, f"MIC_CLKB{g}", 3)
    res(mi, "33R", 80 + g * 14, 40, f"MIC_CLKB{g}", f"MIC_CLK{g}")
for i in range(3):
    cap(mi, "100n", 200 + i * 10, 40, "+3V3")
mi.text("33R in series at each buffer output; the buffer's edges are under 1 ns.", 76, 30)

MIC_REF = {}
for g, members in enumerate(MIC_GROUPS):
    mi.text(f"Clock group {g}", 16, 78 + g * 34, 1.5)
    ordered = sorted(members, key=lambda m: (MIC_LINE[m][0], MIC_LINE[m][1] != "GND"))
    for k, m in enumerate(ordered):
        line, sel = MIC_LINE[m]
        ux, uy = 50 + k * 56, 90 + g * 34
        r = f"MK{m + 1}"
        mk = mi.place("Sensor_Audio", "SPH0641LU4H-1", r, "SPH0641LU4H-1", str(ux), str(uy),
                      ref_at=((ux - 8) * U, (uy - 10) * U), value_at=((ux - 8) * U, (uy - 8) * U), hide_value=True)
        MIC_REF[m] = r
        net(mi, mk, 1, f"MIC_D{line}", 3); net(mi, mk, 2, sel, 3); net(mi, mk, 3, "GND")
        net(mi, mk, 4, f"MIC_CLK{g}", 3); net(mi, mk, 5, "+3V3_MIC")
        cap(mi, "100n C0G", ux + 28, uy, "+3V3_MIC", C1206)

# bypass / test header
jh = mi.place("Connector_Generic", "Conn_02x20_Odd_Even", ref("J"), "MIC BYPASS 2x20 1.27mm", "560", "60",
              fp="Connector_PinHeader_1.27mm:PinHeader_2x20_P1.27mm_Vertical",
              ref_at=(552 * U, 30 * U), value_at=(552 * U, 32 * U))
for i in range(32):
    net(mi, jh, i + 1, f"MIC_D{i}", 3)
for p, n in ((33, "MIC_CLK"), (34, "MIC_CLK_EN"), (35, "+3V3"), (36, "GND"), (37, "GND"), (38, "GND"), (39, "GND"), (40, "GND")):
    net(mi, jh, p, n, 3)
mi.text("Bypass header: lets a development board drive the microphones if the FPGA section is faulty.", 520, 24)

# ================================================================== output ===
sheets = [root, fc, fi, us, mi]
for sh in sheets:
    (OUT / sh.filename).write_text(sh.emit(), encoding="utf-8")
(OUT / f"{PROJ}.kicad_pro").write_text(
    '{\n  "meta": {"filename": "acoustic.kicad_pro", "version": 3},\n  "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []},\n'
    '  "sheets": [], "text_variables": {}\n}\n', encoding="utf-8")
(OUT / f"{PROJ}.kicad_sym").write_text(
    '(kicad_symbol_lib (version 20241209) (generator "gen_sch") (generator_version "9.0")\n'
    + "\n".join(kisch.CUSTOM[k] for k in sorted(kisch.CUSTOM)) + "\n)\n", encoding="utf-8")
(OUT / "sym-lib-table").write_text(
    '(sym_lib_table\n  (version 7)\n  (lib (name "acoustic")(type "KiCad")(uri "${KIPRJMOD}/acoustic.kicad_sym")(options "")(descr ""))\n)\n',
    encoding="utf-8")
print("wrote", ", ".join(s.filename for s in sheets))

# ================================================================== verify ===
def verify():
    net_file = OUT / f"{PROJ}.net"
    r = subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr", "-o", str(net_file),
                        str(OUT / f"{PROJ}.kicad_sch")], capture_output=True, text=True)
    if r.returncode != 0:
        print("NETLIST EXPORT FAILED:\n", r.stdout, r.stderr); sys.exit(1)
    text = net_file.read_text(encoding="utf-8")
    blob = text[text.find("(nets"):]
    node_net, net_nodes = {}, {}
    for m in re.finditer(r'\(net \(code "?\d+"?\) \(name "([^"]*)"\)', blob):
        block = kisch._extract_sexpr(blob[m.start():], "(net ")
        for nd in re.finditer(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"\)', block):
            node_net[(nd.group(1), nd.group(2))] = m.group(1)
            net_nodes.setdefault(m.group(1), set()).add((nd.group(1), nd.group(2)))
    base = lambda n: n.rsplit("/", 1)[-1]
    errors = []
    for name, r_, pin in EXPECT:
        actual = node_net.get((r_, pin))
        if actual is None:
            errors.append(f"{r_}.{pin}: not in netlist (expected {name})")
        elif base(actual) != name:
            errors.append(f"{r_}.{pin}: on {actual}, expected {name}")
    for r_, pin in NOCONN:
        actual = node_net.get((r_, pin))
        if actual is not None and not base(actual).startswith("unconnected-"):
            errors.append(f"{r_}.{pin}: expected no connection, is on {actual}")
    # every FPGA ball accounted for exactly once
    for b, _n, _k in BALLS:
        if (b in FPGA_NET) == (b in FPGA_NC):
            errors.append(f"U1.{b}: not assigned exactly once")
        if ("U1", b) not in node_net:
            errors.append(f"U1.{b}: missing from netlist")
    # structural checks independent of how the sheet was drawn
    for line in range(32):
        on = sorted(r_ for r_, p in net_nodes.get(f"MIC_D{line}", ()) if r_.startswith("MK"))
        if len(on) != 2:
            errors.append(f"MIC_D{line}: {len(on)} microphones, expected 2")
        else:
            sels = sorted(base(node_net[(r_, "2")]) for r_ in on)
            if sels != ["+3V3_MIC", "GND"]:
                errors.append(f"MIC_D{line}: SELECT pins {sels}, expected one high and one low")
            clk = {base(node_net[(r_, "4")]) for r_ in on}
            if len(clk) != 1:
                errors.append(f"MIC_D{line}: paired microphones on different clocks {clk}")
        if ("U1", NET_BALL[f"MIC_D{line}"]) not in net_nodes.get(f"MIC_D{line}", ()):
            errors.append(f"MIC_D{line}: not on its FPGA ball")
    for g in range(8):
        n_m = sum(1 for r_, p in net_nodes.get(f"MIC_CLK{g}", ()) if r_.startswith("MK") and p == "4")
        if n_m != 8:
            errors.append(f"MIC_CLK{g}: {n_m} microphones, expected 8")
    comp_refs = re.findall(r'\(comp \(ref "([^"]+)"\)', text)
    for r_ in sorted({r_ for r_ in comp_refs if comp_refs.count(r_) > 1}):
        errors.append(f"reference {r_} used by more than one part")
    mics = {r_ for r_, _ in node_net if r_.startswith("MK")}
    if len(mics) != 64:
        errors.append(f"{len(mics)} microphones in netlist, expected 64")
    single = [n for n, nodes in net_nodes.items() if len(nodes) == 1 and not base(n).startswith("unconnected-")]
    for n in single:
        errors.append(f"net {n} has only one pin: {sorted(net_nodes[n])}")
    if errors:
        print(f"VERIFY: {len(errors)} errors")
        for e in errors[:50]:
            print("  -", e)
        sys.exit(1)
    print(f"VERIFY: passed ({len(EXPECT)} pin checks, {len(node_net)} nodes, {len(net_nodes)} nets, "
          f"{len(FPGA_NC)} FPGA balls unused)")

verify()
r = subprocess.run(["kicad-cli", "sch", "erc", "--severity-all", "-o", str(OUT / "erc.rpt"), str(OUT / f"{PROJ}.kicad_sch")],
                   capture_output=True, text=True)
print((r.stdout + r.stderr).strip().splitlines()[-1] if (r.stdout + r.stderr).strip() else "erc ran")
