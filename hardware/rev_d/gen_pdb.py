#!/usr/bin/env python3
"""Generate the nanobot main board (power distribution + STM32G474 MCU) KiCad 9 project.

Creates pdb.kicad_pro / pdb.kicad_sch (root) / bucks.kicad_sch / distribution.kicad_sch /
mcu.kicad_sch with symbols embedded from the system KiCad libraries, then verifies the result by
exporting a netlist with kicad-cli and asserting expected pin-level connectivity.

Usage:  python3 gen_pdb.py          # generate + verify + ERC
"""
import re
import subprocess
import sys
import uuid
from pathlib import Path

SYMDIR = Path("/usr/share/kicad/symbols")
OUT = Path(__file__).resolve().parent
U = 1.27  # schematic grid unit, mm
PROJ = "pdb"
DATE = "2026-11-12"

ROOT_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-pdb-root"))
BUCKS_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-pdb-bucks"))
DIST_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-pdb-dist"))
SHEETSYM_BUCKS = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-pdb-sheetsym-bucks"))
SHEETSYM_DIST = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-pdb-sheetsym-dist"))
MCU_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-pdb-mcu"))
SHEETSYM_MCU = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-pdb-sheetsym-mcu"))

_uuid_seq = 0
def uid():
    global _uuid_seq
    _uuid_seq += 1
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"nanobot-pdb-item-{_uuid_seq}"))

def fmt(v):
    v = round(v, 2)
    return str(int(v)) if v == int(v) else f"{v}"

# ---------------------------------------------------------------- symbol lib
def _extract_sexpr(text, token):
    idx = text.find(token)
    if idx < 0:
        return None
    depth = 0
    for i in range(idx, len(text)):
        if text[i] == "(":
            depth += 1
        elif text[i] == ")":
            depth -= 1
            if depth == 0:
                return text[idx : i + 1]
    return None

class SymbolDef:
    def __init__(self, lib, name, text):
        self.lib_id = f"{lib}:{name}"
        # rename outer symbol to fully-qualified lib id for embedding
        self.text = text.replace(f'(symbol "{name}"', f'(symbol "{lib}:{name}"', 1)
        self.pins = {}  # number -> (x, y, angle_deg)
        pos = 0
        while True:
            idx = text.find("(pin ", pos)
            if idx < 0:
                break
            block = _extract_sexpr(text[idx:], "(pin ")
            pos = idx + len(block)
            m = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\)", block)
            n = re.search(r'\(number\s+"([^"]+)"', block)
            if m and n:
                self.pins[n.group(1)] = (float(m.group(1)), float(m.group(2)), int(float(m.group(3))))

_symcache = {}
CUSTOM = {}      # "lib:name" -> symbol text (symbols this project defines itself)
def load_symbol(lib, name, parent=None):
    """Load a symbol; if `parent` is given, `name` is a derived symbol (extends parent):
    pin geometry comes from the parent and both symbols are embedded verbatim."""
    key = f"{lib}:{name}"
    if key in _symcache:
        return _symcache[key]
    if key in CUSTOM:
        d = SymbolDef(lib, name, CUSTOM[key])
        d.embed = {d.lib_id: d.text}
        _symcache[key] = d
        return d
    text = (SYMDIR / f"{lib}.kicad_sym").read_text(encoding="utf-8")
    src_name = parent or name
    sym = _extract_sexpr(text, f'(symbol "{src_name}"')
    assert sym, f"symbol {src_name} not found in {lib}"
    if parent:
        # Flatten the way KiCad caches derived symbols into a schematic:
        # parent graphics/pins + the derived symbol's own property fields.
        derived = _extract_sexpr(text, f'(symbol "{name}"')
        assert derived, f"symbol {name} not found in {lib}"
        dprops = []
        pos = 0
        while True:
            i = derived.find("(property ", pos)
            if i < 0:
                break
            blk = _extract_sexpr(derived[i:], "(property ")
            dprops.append(blk)
            pos = i + len(blk)
        flat = sym
        insert_at = flat.find("(property ")
        dnames = {re.match(r'\(property "([^"]+)"', d_).group(1) for d_ in dprops}
        while True:
            i = flat.find("(property ")
            if i < 0:
                break
            blk = _extract_sexpr(flat[i:], "(property ")
            flat = flat[:i] + flat[i + len(blk):]
            pname = re.match(r'\(property "([^"]+)"', blk).group(1)
            if pname not in dnames:          # parent-only field: inherited
                dprops.append(blk)
        flat = flat.replace(f'"{parent}', f'"{name}')
        sym = flat[:insert_at] + "\n".join(dprops) + "\n" + flat[insert_at:]
    d = SymbolDef(lib, name, sym)
    d.embed = {d.lib_id: d.text}
    _symcache[key] = d
    return d

# ------------------------------------------------------------------- sheets
def rot_point(px, py, rot):
    """Symbol-space point -> schematic-space offset for a given rotation."""
    x, y = px, -py  # flip y (symbol space is y-up, schematic is y-down)
    for _ in range((rot // 90) % 4):
        x, y = y, -x  # 90 deg visually-CCW step in y-down coords
    return x, y

class Inst:
    def __init__(self, sym, ref, x, y, rot):
        self.sym, self.ref, self.x, self.y, self.rot = sym, ref, x, y, rot

    def pin_pos(self, num):
        px, py, _ = self.sym.pins[str(num)]
        dx, dy = rot_point(px, py, self.rot)
        return self.x + dx, self.y + dy

    def pin_outward(self, num):
        _, _, ang = self.sym.pins[str(num)]
        import math
        ox, oy = -math.cos(math.radians(ang)), -math.sin(math.radians(ang))
        dx, dy = rot_point(ox, oy, self.rot)
        return round(dx), round(dy)

class Sheet:
    def __init__(self, filename, file_uuid, path_uuid, title, paper="A3"):
        self.filename, self.file_uuid, self.path_uuid = filename, file_uuid, path_uuid
        self.title, self.paper = title, paper
        self.body = []
        self.libs = {}
        self.extra = []

    def place(self, lib, name, ref, value, ux, uy, rot=0, fp=None, flatten_from=None,
              value_at=None, ref_at=None, hide_ref=False, hide_value=False):
        sym = load_symbol(lib, name, flatten_from)
        self.libs.update(sym.embed)
        x, y = float(ux) * U, float(uy) * U
        inst = Inst(sym, ref, x, y, rot)
        if fp is None:
            m = re.search(r'\(property "Footprint"\s+"([^"]*)"', sym.text)
            fp = m.group(1) if m else ""
        rx, ry = ref_at or (x + 2.54, y - 2.54)
        vx, vy = value_at or (x + 2.54, y)
        # schematic property text angle is relative to the symbol; compensate so
        # ref/value always read horizontally
        pang = (360 - rot) % 360
        props = []
        props.append(self._prop("Reference", ref, rx, ry, hide=hide_ref, ang=pang))
        props.append(self._prop("Value", value, vx, vy, hide=hide_value, ang=pang))
        props.append(self._prop("Footprint", fp, x, y, hide=True))
        props.append(self._prop("Datasheet", "", x, y, hide=True))
        props.append(self._prop("Description", "", x, y, hide=True))
        pins = "".join(f'(pin "{n}" (uuid "{uid()}"))' for n in sym.pins)
        self.body.append(
            f'(symbol (lib_id "{sym.lib_id}") (at {fmt(x)} {fmt(y)} {inst.rot}) (unit 1)\n'
            f' (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no) (fields_autoplaced yes)\n'
            f' (uuid "{uid()}")\n{"".join(props)}{pins}\n'
            f' (instances (project "{PROJ}" (path "{self.path_uuid}" (reference "{ref}") (unit 1))))\n)'
        )
        return inst

    def _prop(self, name, val, x, y, hide=False, ang=0):
        h = "(hide yes)" if hide else ""
        val = val.replace('"', '\\"')
        return (f' (property "{name}" "{val}" (at {fmt(x)} {fmt(y)} {ang})'
                f' (effects (font (size 1.27 1.27)) (justify left) {h}))\n')

    def junction(self, x, y):
        self.body.append(f'(junction (at {fmt(x)} {fmt(y)}) (diameter 0)'
                         f' (color 0 0 0 0) (uuid "{uid()}"))')

    def hrail(self, y, x_start, x_end, tees):
        """Horizontal bus wire split into segments at each tee (KiCad requires
        wires to be broken at junction points for connectivity)."""
        pts = [x_start] + sorted(tees) + [x_end]
        for a, b in zip(pts, pts[1:]):
            self.wire(a, y, b, y)
        for t in tees:
            self.junction(t, y)

    def wire(self, x1, y1, x2, y2):
        self.body.append(
            f'(wire (pts (xy {fmt(x1)} {fmt(y1)}) (xy {fmt(x2)} {fmt(y2)}))'
            f' (stroke (width 0) (type default)) (uuid "{uid()}"))'
        )

    def _dir_angle(self, dx, dy):
        if dx > 0: return 0
        if dx < 0: return 180
        if dy < 0: return 90
        return 270

    def glabel_at(self, text, x, y, ang, shape="bidirectional"):
        just = "left" if ang in (0, 90) else "right"
        self.body.append(
            f'(global_label "{text}" (shape {shape}) (at {fmt(x)} {fmt(y)} {ang})\n'
            f' (effects (font (size 1.27 1.27)) (justify {just}))\n (uuid "{uid()}")\n'
            f' (property "Intersheetrefs" "${{INTERSHEET_REFS}}" (at {fmt(x)} {fmt(y)} 0)'
            f' (effects (font (size 1.27 1.27)) (hide yes)))\n)'
        )

    def llabel_at(self, text, x, y, ang):
        just = "left bottom" if ang in (0, 90) else "right bottom"
        self.body.append(
            f'(label "{text}" (at {fmt(x)} {fmt(y)} {ang})'
            f' (effects (font (size 1.27 1.27)) (justify {just})) (uuid "{uid()}"))'
        )

    def stub(self, inst, pin, ulen=2):
        """Draw a wire from a pin outward; return (endx, endy, angle-for-label)."""
        x, y = inst.pin_pos(pin)
        dx, dy = inst.pin_outward(pin)
        ex, ey = x + dx * ulen * U, y + dy * ulen * U
        self.wire(x, y, ex, ey)
        return ex, ey, self._dir_angle(dx, dy)

    def g(self, inst, pin, net, ulen=2, shape="bidirectional"):
        ex, ey, ang = self.stub(inst, pin, ulen)
        self.glabel_at(net, ex, ey, ang, shape)

    def l(self, inst, pin, net, ulen=2):
        ex, ey, ang = self.stub(inst, pin, ulen)
        self.llabel_at(net, ex, ey, ang)

    def gnd(self, inst, pin, ulen=2):
        ex, ey, _ = self.stub(inst, pin, ulen)
        self.gnd_at(ex / U, ey / U)

    def gnd_at(self, ux, uy):
        global _pwr_seq
        _pwr_seq += 1
        self.place("power", "GND", f"#PWR0{_pwr_seq:03d}", "GND", ux, uy,
                   ref_at=((ux) * U, (uy + 2) * U), value_at=(ux * U, (uy + 2) * U),
                   hide_ref=True)

    def flag_island(self, ux, uy, net):
        """PWR_FLAG + short wire + global label (or GND symbol)."""
        global _flg_seq
        _flg_seq += 1
        x, y = ux * U, uy * U
        self.wire(x, y, x + 2 * U, y)
        self.place("power", "PWR_FLAG", f"#FLG0{_flg_seq:02d}", "PWR_FLAG", ux, uy,
                   ref_at=(x, y - 4 * U), value_at=(x - 2 * U, y - 3 * U), hide_ref=True)
        if net == "GND":
            self.gnd_at(ux + 2, uy)
        else:
            self.glabel_at(net, x + 2 * U, y, 0)

    def nc(self, inst, pin):
        x, y = inst.pin_pos(pin)
        self.body.append(f'(no_connect (at {fmt(x)} {fmt(y)}) (uuid "{uid()}"))')

    def text(self, s, ux, uy, size=1.27):
        s = s.replace('"', '\\"')
        self.body.append(
            f'(text "{s}" (exclude_from_sim no) (at {fmt(ux * U)} {fmt(uy * U)} 0)'
            f' (effects (font (size {size} {size})) (justify left bottom)) (uuid "{uid()}"))'
        )

    def emit(self):
        libs = "\n".join(self.libs[k] for k in sorted(self.libs))
        parts = [
            "(kicad_sch",
            "(version 20250114)",
            '(generator "eeschema")',
            '(generator_version "9.0")',
            f'(uuid "{self.file_uuid}")',
            f'(paper "{self.paper}")',
            f'(title_block (title "{self.title}") (date "{DATE}") (rev "D")'
            f' (company "nanobot") )',
            f"(lib_symbols\n{libs}\n)",
        ]
        parts += self.body
        parts += self.extra
        parts.append("(embedded_fonts no)")
        parts.append(")")
        return "\n".join(parts) + "\n"

_pwr_seq = 0
_flg_seq = 0

# ================================================================== ROOT ===
root = Sheet("pdb.kicad_sch", ROOT_UUID, f"/{ROOT_UUID}",
             "Nanobot main board - input, protection, current monitor")

root.text("NANOBOT MAIN BOARD - POWER + STM32G474 MCU", 16, 14, 3.0)
root.text("16 servo channels: 4 legs x 3 servos (one leg per board corner) + lidar + claw + 2 spare", 16, 18)
root.text("Input: 12 V DC wall adapter on the barrel jack (v1 is wall-power only). Board 100 x 60 mm.", 16, 21)

# --- input connectors ----------------------------------------------------
j1 = root.place("Connector", "Barrel_Jack_MountingPin", "J1", "DC_IN 5.5x2.1mm",
                "32", "44", fp="Connector_BarrelJack:BarrelJack_CUI_PJ-063AH_Horizontal",
                ref_at=(26 * U, 39 * U), value_at=(14 * U, 51 * U))
ex, ey, _ = root.stub(j1, 2)
root.wire(ex, ey, ex, ey + 2 * U)
root.gnd_at(ex / U, ey / U + 2)
root.gnd(j1, "MP")                           # shield / mounting lugs

# --- fuse, reverse-polarity FET, shunt -----------------------------------
f1 = root.place("Device", "Fuse", "F1", "7A SMD", "56", "42", rot=90,
                fp="Fuse:Fuse_Littelfuse-NANO2-451_453",
                ref_at=(53 * U, 39 * U), value_at=(50 * U, 46 * U))
tx, ty, _ = root.stub(j1, 1)                 # jack tip -> fuse, wire + label on it
root.wire(tx, ty, *f1.pin_pos(1))
root.glabel_at("VIN_RAW", 46 * U, 42 * U, 90)
root.l(f1, 2, "VIN_F")

# SUD50P04-08: -40 V / 8.1 mOhm P-FET in TO-252 with numbered pins (1 = G, 2 = D tab, 3 = S)
q1 = root.place("Transistor_FET", "SUD50P04-08", "Q1", "SUD50P04-08", "72", "44",
                flatten_from="SUD19P06-60",
                fp="Package_TO_SOT_SMD:TO-252-2",
                ref_at=(64 * U, 56 * U), value_at=(64 * U, 58 * U))
root.l(q1, 2, "VIN_F")
root.l(q1, 3, "VIN_P")
root.l(q1, 1, "Q1_G")

d1 = root.place("Device", "D_Zener", "D1", "BZT52C10", "84", "44", rot=90,
                fp="Diode_SMD:D_SOD-123",
                ref_at=(86 * U, 40 * U), value_at=(86 * U, 46 * U))
root.l(d1, 1, "VIN_P")   # K -> source
root.l(d1, 2, "Q1_G")    # A -> gate

r1 = root.place("Device", "R", "R1", "10k", "60", "52",
                fp="Resistor_SMD:R_0603_1608Metric",
                ref_at=(62 * U, 50 * U), value_at=(62 * U, 52 * U))
root.l(r1, 1, "Q1_G")
root.gnd(r1, 2)

r2 = root.place("Device", "R", "R2", "2m 3W", "98", "42", rot=90,
                fp="Resistor_SMD:R_2512_6332Metric",
                ref_at=(95 * U, 39 * U), value_at=(95 * U, 45 * U))
root.l(r2, 1, "VIN_P")
root.g(r2, 2, "VIN")

# --- input bulk, LED ------------------------------------------------------
for i, ux in enumerate((110,)):
    c = root.place("Device", "C_Polarized", f"C{i+1}", "220u 25V", str(ux), "46",
                   fp="Capacitor_SMD:CP_Elec_8x10",
                   ref_at=((ux + 2) * U, 44 * U), value_at=((ux + 2) * U, 46 * U))
    root.g(c, 1, "VIN")
    root.gnd(c, 2)

r6 = root.place("Device", "R", "R6", "4.7k", "132", "44",
                fp="Resistor_SMD:R_0603_1608Metric",
                ref_at=(134 * U, 42 * U), value_at=(134 * U, 44 * U))
root.g(r6, 1, "VIN")
d2 = root.place("Device", "LED", "D2", "green", "132", "52", rot=90,
                fp="LED_SMD:LED_0805_2012Metric",
                ref_at=(134 * U, 50 * U), value_at=(134 * U, 52 * U))
root.wire(*r6.pin_pos(2), *d2.pin_pos(2))   # R bottom -> LED anode
root.gnd(d2, 1)

# --- input TVS: clamps hot-plug ringing / surges on VIN (after the rev-pol FET) ---
d3 = root.place("Device", "D_Zener", "D3", "SMBJ16A TVS", "142", "46", rot=270,
                fp="Diode_SMD:D_SMB",
                ref_at=(144 * U, 45 * U), value_at=(144 * U, 47 * U))
root.g(d3, 1, "VIN")     # K
root.gnd(d3, 2)          # A

# --- INA226 current/voltage monitor ---------------------------------------
u1 = root.place("Sensor_Energy", "INA226", "U1", "INA226", "150", "70",
                ref_at=(146 * U, 56 * U), value_at=(152 * U, 56 * U))
root.g(u1, 8, "VIN")        # VBUS
root.l(u1, 10, "VIN_P")     # IN+
root.g(u1, 9, "VIN")        # IN-
root.g(u1, 6, "+3V3")    # VS
root.gnd(u1, 7)
root.gnd(u1, 1, 2)          # A1
root.gnd(u1, 2, 5)          # A0
root.g(u1, 4, "INA_SDA")
root.g(u1, 5, "INA_SCL")
root.g(u1, 3, "INA_ALERT")

c3 = root.place("Device", "C", "C3", "100nF", "166", "56",
                fp="Capacitor_SMD:C_0603_1608Metric",
                ref_at=(168 * U, 54 * U), value_at=(168 * U, 56 * U))
root.g(c3, 1, "+3V3")
root.gnd(c3, 2)

for ux, ref, net in ((178, "R3", "INA_SDA"), (190, "R4", "INA_SCL"), (202, "R5", "INA_ALERT")):
    r = root.place("Device", "R", ref, "10k", str(ux), "56",
                   fp="Resistor_SMD:R_0603_1608Metric",
                   ref_at=((ux + 2) * U, 54 * U), value_at=((ux + 2) * U, 56 * U))
    root.g(r, 1, "+3V3")
    root.g(r, 2, net)

root.text("Reverse polarity: Q1 PMOS (D toward input), D1 clamps Vgs. R2 = INA226 shunt (40 A range).", 16, 98)
root.text("INA226 at I2C address 0x40 on the MCU's I2C4 (PF14 SCL / PF15 SDA), ALERT on PF13.", 16, 101)

# --- power flags ----------------------------------------------------------
root.flag_island(32, 86, "VIN_RAW")
root.flag_island(52, 86, "VIN")
root.flag_island(72, 86, "GND")

# --- sheet symbols --------------------------------------------------------
def sheet_symbol(parent, name, file, sheet_uuid, ux, uy, uw, uh, page):
    x, y, w, h = ux * U, uy * U, uw * U, uh * U
    parent.body.append(
        f'(sheet (at {fmt(x)} {fmt(y)}) (size {fmt(w)} {fmt(h)}) (exclude_from_sim no)'
        f' (in_bom yes) (on_board yes) (dnp no) (fields_autoplaced yes)\n'
        f' (stroke (width 0.1524) (type solid)) (fill (color 0 0 0 0.0000))\n'
        f' (uuid "{sheet_uuid}")\n'
        f' (property "Sheetname" "{name}" (at {fmt(x)} {fmt(y - 0.8)} 0)'
        f' (effects (font (size 1.27 1.27)) (justify left bottom)))\n'
        f' (property "Sheetfile" "{file}" (at {fmt(x)} {fmt(y + h + 0.6)} 0)'
        f' (effects (font (size 1.27 1.27)) (justify left top)))\n'
        f' (instances (project "{PROJ}" (path "/{ROOT_UUID}" (page "{page}"))))\n)'
    )

sheet_symbol(root, "bucks", "bucks.kicad_sch", SHEETSYM_BUCKS, 240, 36, 60, 24, "2")
sheet_symbol(root, "distribution", "distribution.kicad_sch", SHEETSYM_DIST, 240, 72, 60, 24, "3")
sheet_symbol(root, "mcu", "mcu.kicad_sch", SHEETSYM_MCU, 240, 108, 60, 24, "4")

root.extra.append('(sheet_instances (path "/" (page "1")))')

# ================================================================= BUCKS ===
bucks = Sheet("bucks.kicad_sch", BUCKS_UUID, f"/{ROOT_UUID}/{SHEETSYM_BUCKS}",
              "Nanobot main board - 2x 5V servo buck regulators (TPS54560)")

RAILS = [
    ("A", "+5V_SA", "LEFT LEGS (SERVOS 1-3, 7-9) + AUX 13, 15 + BUFFER U7"),
    ("B", "+5V_SB", "RIGHT LEGS (SERVOS 4-6, 10-12) + AUX 14, 16 + BUFFER U8"),
]

def buck(sh, ox, oy, idx):
    sfx, rail, title = RAILS[idx]
    b = 10 * (idx + 1)
    sh.text(f"RAIL {sfx}: {title}  -  5.0 V / 5 A", ox - 48, oy - 16, 1.7)
    u = sh.place("Regulator_Switching", "TPS54560BDDA", f"U{2+idx}", "TPS54560BDDA",
                 str(ox), str(oy), ref_at=((ox - 8) * U, (oy - 7) * U),
                 value_at=((ox - 6) * U, (oy + 14) * U))
    sh.g(u, 2, "VIN")               # VIN
    sh.nc(u, 3)                     # EN floating = enabled (internal pull-up)
    sh.l(u, 6, f"COMP_{sfx}")
    sh.l(u, 4, f"RT_{sfx}")
    sh.gnd(u, 7)                    # pins 7+9 stacked
    sh.l(u, 5, f"FB_{sfx}")

    cin1 = sh.place("Device", "C", f"C{b}", "10uF", str(ox - 28), str(oy),
                    fp="Capacitor_SMD:C_1206_3216Metric",
                    ref_at=((ox - 27) * U, (oy - 2) * U), value_at=((ox - 27) * U, oy * U))
    sh.g(cin1, 1, "VIN")
    sh.gnd(cin1, 2)
    cin2 = sh.place("Device", "C", f"C{b+1}", "100nF", str(ox - 22), str(oy),
                    fp="Capacitor_SMD:C_0603_1608Metric",
                    ref_at=((ox - 21) * U, (oy - 2) * U), value_at=((ox - 21) * U, oy * U))
    sh.g(cin2, 1, "VIN")
    sh.gnd(cin2, 2)

    rt = sh.place("Device", "R", f"R{b}", "243k", str(ox - 34), str(oy),
                  fp="Resistor_SMD:R_0603_1608Metric",
                  ref_at=((ox - 33) * U, (oy - 2) * U), value_at=((ox - 33) * U, oy * U))
    sh.l(rt, 1, f"RT_{sfx}")
    sh.gnd(rt, 2)

    rz = sh.place("Device", "R", f"R{b+1}", "35.7k", str(ox - 40), str(oy - 4),
                  fp="Resistor_SMD:R_0603_1608Metric",
                  ref_at=((ox - 39) * U, (oy - 6) * U), value_at=((ox - 39) * U, (oy - 4) * U))
    sh.l(rz, 1, f"COMP_{sfx}")
    cz = sh.place("Device", "C", f"C{b+3}", "4.7nF", str(ox - 40), str(oy + 5),
                  fp="Capacitor_SMD:C_0603_1608Metric",
                  ref_at=((ox - 39) * U, (oy + 3) * U), value_at=((ox - 39) * U, (oy + 5) * U))
    sh.wire(*rz.pin_pos(2), *cz.pin_pos(1))
    sh.gnd(cz, 2)
    cp = sh.place("Device", "C", f"C{b+4}", "47pF", str(ox - 46), str(oy - 4),
                  fp="Capacitor_SMD:C_0603_1608Metric",
                  ref_at=((ox - 45) * U, (oy - 6) * U), value_at=((ox - 45) * U, (oy - 4) * U))
    sh.l(cp, 1, f"COMP_{sfx}")
    sh.gnd(cp, 2)

    # BOOT: direct wire from pin 1 to the bootstrap cap
    cb = sh.place("Device", "C", f"C{b+2}", "100nF", str(ox + 17), str(oy - 4), rot=90,
                  fp="Capacitor_SMD:C_0603_1608Metric",
                  ref_at=((ox + 14) * U, (oy - 8) * U), value_at=((ox + 19) * U, (oy - 8) * U))
    sh.wire(*u.pin_pos(1), *cb.pin_pos(1))

    # SW node: segmented wire from pin 8 to the inductor; diode and boot cap tee in
    ind = sh.place("Device", "L", f"L{idx+1}", "8.2uH 10A", str(ox + 28), str(oy), rot=90,
                   fp="Inductor_SMD:L_Bourns_SRP1245A",
                   ref_at=((ox + 25) * U, (oy - 4) * U), value_at=((ox + 23) * U, (oy + 3) * U))
    dc = sh.place("Device", "D_Schottky", f"D{11+idx}", "SS56", str(ox + 16), str(oy + 6),
                  rot=270, fp="Diode_SMD:D_SMC",
                  ref_at=((ox + 18) * U, (oy + 5) * U), value_at=((ox + 18) * U, (oy + 7) * U))
    cbx, cby = cb.pin_pos(2)
    dkx, dky = dc.pin_pos(1)
    sh.wire(cbx, cby, cbx, oy * U)
    sh.wire(dkx, dky, dkx, oy * U)
    sh.hrail(oy * U, u.pin_pos(8)[0], ind.pin_pos(1)[0], [dkx, cbx])
    sh.llabel_at(f"SW_{sfx}", (ox + 12) * U, oy * U, 0)
    sh.gnd(dc, 2)

    # output rail: segmented wire with caps / divider / LED teed in, label at the end
    rail_end = ox + 80
    tees = []
    for k, (dx, val, ref, fp) in enumerate((
            (38, "47u 16V", f"C{b+5}", "Capacitor_SMD:C_1210_3225Metric"),
            (46, "47u 16V", f"C{b+6}", "Capacitor_SMD:C_1210_3225Metric"),
            (54, "470uF poly", f"C{b+7}", "Capacitor_SMD:CP_Elec_8x10"))):
        kind = "C_Polarized" if "poly" in val else "C"
        c = sh.place("Device", kind, ref, val, str(ox + dx), str(oy + 4), fp=fp,
                     ref_at=((ox + dx + 1) * U, (oy + 2) * U), value_at=((ox + dx + 1) * U, (oy + 4) * U))
        cx, cy = c.pin_pos(1)
        sh.wire(cx, cy, cx, oy * U)
        tees.append(cx)
        sh.gnd(c, 2)

    rfb1 = sh.place("Device", "R", f"R{b+2}", "52.3k", str(ox + 67), str(oy + 4),
                    fp="Resistor_SMD:R_0603_1608Metric",
                    ref_at=((ox + 68) * U, (oy + 2) * U), value_at=((ox + 68) * U, (oy + 4) * U))
    fx, fy = rfb1.pin_pos(1)
    sh.wire(fx, fy, fx, oy * U)
    tees.append(fx)
    rfb2 = sh.place("Device", "R", f"R{b+3}", "10k", str(ox + 67), str(oy + 14),
                    fp="Resistor_SMD:R_0603_1608Metric",
                    ref_at=((ox + 68) * U, (oy + 12) * U), value_at=((ox + 68) * U, (oy + 14) * U))
    sh.wire(*rfb1.pin_pos(2), *rfb2.pin_pos(1))
    mx, my = rfb1.pin_pos(2)
    sh.llabel_at(f"FB_{sfx}", mx, my + 2 * U, 0)
    sh.gnd(rfb2, 2)

    rled = sh.place("Device", "R", f"R{b+4}", "1k", str(ox + 76), str(oy + 4),
                    fp="Resistor_SMD:R_0603_1608Metric",
                    ref_at=((ox + 77) * U, (oy + 2) * U), value_at=((ox + 77) * U, (oy + 4) * U))
    lx, ly = rled.pin_pos(1)
    sh.wire(lx, ly, lx, oy * U)
    tees.append(lx)
    led = sh.place("Device", "LED", f"D{21+idx}", "green", str(ox + 76), str(oy + 12), rot=90,
                   fp="LED_SMD:LED_0805_2012Metric",
                   ref_at=((ox + 77) * U, (oy + 10) * U), value_at=((ox + 77) * U, (oy + 12) * U))
    sh.wire(*rled.pin_pos(2), *led.pin_pos(2))
    sh.gnd(led, 1)

    sh.hrail(oy * U, ind.pin_pos(2)[0], rail_end * U, tees)
    sh.glabel_at(rail, rail_end * U, oy * U, 0)

    sh.flag_island(ox - 48, oy + 16, rail)

for i in range(2):
    buck(bucks, 60, 36 + 50 * i, i)
bucks.text("Each rail feeds the two corners on its side of the board. 6 leg servos stalled together draw"
           " about 4.5 A, so a rail is near its 5 A limit only in that worst case.", 12, 140)

# ============================================================ DISTRIBUTION ===
dist = Sheet("distribution.kicad_sch", DIST_UUID, f"/{ROOT_UUID}/{SHEETSYM_DIST}",
             "Nanobot main board - servo headers + PWM buffers")

# Signal chain per channel n:
#   MCU timer pin -> PWMn (100k pull-down, RN1-4) -> 74HCT541 -> DRVn
#   -> 100R series (RN5-8) -> SPWMn at the servo header
# 74HCT541 gate g: input A<g> on pin 2+g, output Y<g> on pin 18-g (flow-through pinout).
# U7 sits left of the MCU and serves the two left corners, U8 the two right corners.
# Gate order follows the MCU pin order on that side, so nothing crosses on the PCB.
U7_CH = {7: 1, 6: 2, 5: 3, 4: 13, 3: 7, 2: 8, 1: 9, 0: 15}      # gate -> channel
U8_CH = {0: 14, 1: 6, 2: 5, 3: 4, 4: 12, 5: 11, 6: 10, 7: 16}
BUFS = (("U7", U7_CH, "C60", ("RN1", "RN2"), ("RN5", "RN6")),
        ("U8", U8_CH, "C61", ("RN3", "RN4"), ("RN7", "RN8")))

def buffer_ic(sh, ref, ox, oy, chmap, cref, rail):
    b = sh.place("74xx", "74HCT541", ref, "74HCT541", str(ox), str(oy),
                 flatten_from="74LS541", fp="Package_SO:TSSOP-20_4.4x6.5mm_P0.65mm",
                 ref_at=((ox - 4) * U, (oy - 18) * U), value_at=((ox + 2) * U, (oy - 18) * U))
    for g, n in chmap.items():
        sh.g(b, 2 + g, f"PWM{n}")
        sh.g(b, 18 - g, f"DRV{n}")
    sh.g(b, 20, rail)
    sh.gnd(b, 10)
    sh.gnd(b, 1, 2)    # G1: outputs always enabled
    sh.gnd(b, 19, 5)   # G2 (staggered stub)
    c = sh.place("Device", "C", cref, "100nF", str(ox + 26), str(oy - 14),
                 fp="Capacitor_SMD:C_0603_1608Metric",
                 ref_at=((ox + 27) * U, (oy - 16) * U), value_at=((ox + 27) * U, (oy - 14) * U))
    sh.g(c, 1, rail)
    sh.gnd(c, 2)

buffer_ic(dist, "U7", 60, 48, U7_CH, "C60", "+5V_SA")
buffer_ic(dist, "U8", 60, 112, U8_CH, "C61", "+5V_SB")
dist.text("74HCT541: 3.3 V timer outputs in -> 5 V PWM out; keeps servo-cable faults away from the MCU pins", 30, 20)
dist.text("U7 = left corners (TIM3, TIM1), powered from rail A", 40, 26)
dist.text("U8 = right corners (TIM8, TIM4, TIM15), powered from rail B", 40, 92)

# --- resistor packs (4x0603 arrays) ----------------------------------------
RPACK_PAIRS = ((5, 4), (6, 3), (7, 2), (8, 1))   # (left pin, right pin), top -> bottom at rot=90

def rpack(sh, ref, val, ox, oy, left, right):
    """R_Pack04 with elements running left->right. left/right: 4 net names top to
    bottom. 'GND' entries on one side are bussed to one GND symbol."""
    rn = sh.place("Device", "R_Pack04", ref, val, str(ox), str(oy), rot=90,
                  fp="Resistor_SMD:R_Array_Convex_4x0603",
                  ref_at=((ox - 3) * U, (oy - 5) * U), value_at=((ox + 2) * U, (oy - 5) * U))
    gnd_ends = []
    for (lp, rp), ln, rnet in zip(RPACK_PAIRS, left, right):
        for pin, net in ((lp, ln), (rp, rnet)):
            if net == "GND":
                ex, ey, _ = sh.stub(rn, pin)
                gnd_ends.append((ex, ey))
            else:
                sh.g(rn, pin, net)
    if gnd_ends:
        gx = gnd_ends[0][0]
        assert all(abs(x - gx) < 1e-6 for x, _ in gnd_ends)
        bottom = (oy + 6) * U
        ys = [y for _, y in gnd_ends] + [bottom]
        for a, b in zip(ys, ys[1:]):
            sh.wire(gx, a, gx, b)
        for y in ys[1:-1]:
            sh.junction(gx, y)
        sh.gnd_at(gx / U, oy + 6)
    return rn

# Array element i (0..3) of a pack: pins 1+i and 8-i. Pull-down packs (on the bottom
# side of the board) carry the PWM net on pin 1+i and GND on pin 8-i; series packs have
# DRV on pin 1+i and SPWM on pin 8-i. (Chosen so the PCB runs are straight, see gen_pcb.py.)
dist.text("BUFFER INPUT PULL-DOWNS 100k - outputs idle LOW (no pulses) while the MCU is in reset", 110, 30, 1.5)
dist.text("SERVO OUTPUT SERIES 100R - protects the buffer from shorted / mis-plugged servo leads", 110, 96, 1.5)
k = 0
for ref, chmap, _c, pds, sers in BUFS:
    for half in (0, 1):
        chans = [chmap[4 * half + i] for i in (3, 2, 1, 0)]       # schematic rows, top -> bottom
        px = 124 + 38 * k
        rpack(dist, pds[half], "100k", px, 44, ["GND"] * 4, [f"PWM{n}" for n in chans])
        rpack(dist, sers[half], "100R", px, 110, [f"SPWM{n}" for n in chans], [f"DRV{n}" for n in chans])
        k += 1

GROUPS = [
    ("A", "+5V_SA", "CORNER 1 (top-left): servos 1-3 + AUX 13 (lidar)", 34, 152, [1, 2, 3, 13]),
    ("B", "+5V_SB", "CORNER 2 (top-right): servos 4-6 + AUX 14 (claw)", 100, 152, [4, 5, 6, 14]),
    ("A", "+5V_SA", "CORNER 3 (bottom-left): servos 7-9 + AUX 15", 166, 152, [7, 8, 9, 15]),
    ("B", "+5V_SB", "CORNER 4 (bottom-right): servos 10-12 + AUX 16", 232, 152, [10, 11, 12, 16]),
]
FAR_BULK = (1, 2)     # corners that sit away from their rail's regulator get a second 470 uF
for gi, (sfx, rail, title, cx, cy, servos) in enumerate(GROUPS):
    dist.text(title, cx - 12, cy - 12, 1.3)
    for i, n in enumerate(servos):
        j = dist.place("Connector_Generic", "Conn_01x03", f"J1{n:02d}", f"SERVO{n}",
                       str(cx), str(cy + 10 * i),
                       fp="Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
                       ref_at=((cx + 2) * U, (cy + 10 * i - 2) * U),
                       value_at=((cx + 2) * U, (cy + 10 * i) * U))
        dist.g(j, 1, f"SPWM{n}")
        dist.g(j, 2, rail, 5)
        dist.gnd(j, 3, 8)
    if gi in FAR_BULK:
        cbulk = dist.place("Device", "C_Polarized", f"C7{gi}", "470uF poly",
                           str(cx + 16), str(cy + 2), fp="Capacitor_SMD:CP_Elec_8x10",
                           ref_at=((cx + 17) * U, cy * U), value_at=((cx + 17) * U, (cy + 2) * U))
        dist.g(cbulk, 1, rail)
        dist.gnd(cbulk, 2)
    cc = dist.place("Device", "C", f"C7{gi+4}", "10uF", str(cx + 30), str(cy + 2),
                    fp="Capacitor_SMD:C_1206_3216Metric",
                    ref_at=((cx + 31) * U, cy * U), value_at=((cx + 31) * U, (cy + 2) * U))
    dist.g(cc, 1, rail)
    dist.gnd(cc, 2)
dist.text("Servo header pinout: 1=PWM  2=+5V  3=GND", 22, 196)

# ===================================================================== MCU ===
mcu = Sheet("mcu.kicad_sch", MCU_UUID, f"/{ROOT_UUID}/{SHEETSYM_MCU}",
            "Nanobot main board - STM32G474QBT6, 3.3 V supply, USB, SWD, IMU")

def _pin(typ, x, y, ang, name, num):
    return (f'(pin {typ} line (at {x} {y} {ang}) (length 2.54)'
            f' (name "{name}" (effects (font (size 1.27 1.27))))'
            f' (number "{num}" (effects (font (size 1.27 1.27)))))\n')

def _symprop(name, val, x, y, hide):
    h = " (hide yes)" if hide else ""
    return (f'(property "{name}" "{val}" (at {x} {y} 0)'
            f' (effects (font (size 1.27 1.27)) (justify left){h}))\n')

IMU_SYM = (
    '(symbol "ICM-42686-P" (exclude_from_sim no) (in_bom yes) (on_board yes)\n'
    + _symprop("Reference", "U", -7.62, 11.43, False)
    + _symprop("Value", "ICM-42686-P", 1.27, 11.43, False)
    + _symprop("Footprint", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y", 0, 0, True)
    + _symprop("Datasheet", "", 0, 0, True)
    + _symprop("Description", "6-axis IMU, SPI/I2C, LGA-14", 0, 0, True)
    + '(symbol "ICM-42686-P_0_1" (rectangle (start -7.62 10.16) (end 7.62 -10.16)'
      ' (stroke (width 0.254) (type default)) (fill (type background))))\n'
    + '(symbol "ICM-42686-P_1_1"\n'
    + _pin("input", -10.16, 5.08, 0, "AP_CS", 12)
    + _pin("input", -10.16, 2.54, 0, "AP_SCLK", 13)
    + _pin("input", -10.16, 0, 0, "AP_SDI", 14)
    + _pin("output", -10.16, -2.54, 0, "AP_SDO", 1)
    + _pin("output", 10.16, 5.08, 180, "INT1", 4)
    + _pin("bidirectional", 10.16, 2.54, 180, "INT2", 9)
    + _pin("passive", 10.16, 0, 180, "RESV", 2)
    + _pin("passive", 10.16, -2.54, 180, "RESV", 3)
    + _pin("passive", 10.16, -5.08, 180, "RESV", 10)
    + _pin("passive", 10.16, -7.62, 180, "RESV", 11)
    + _pin("power_in", -2.54, 12.7, 270, "VDD", 8)
    + _pin("power_in", 2.54, 12.7, 270, "VDDIO", 5)
    + _pin("power_in", -2.54, -12.7, 90, "GND", 6)
    + _pin("passive", 2.54, -12.7, 90, "RESV_GND", 7)
    + ')\n(embedded_fonts no))'
)
CUSTOM["pdb:ICM-42686-P"] = IMU_SYM

# --- pin assignment (LQFP-128). One timer per board corner. ----------------
MCU_NETS = {
    1: "PWM1", 2: "PWM2", 3: "PWM3", 4: "PWM13",              # PE2-PE5   TIM3 CH1-4  corner 1
    22: "PWM7", 23: "PWM8", 24: "PWM9", 25: "PWM15",          # PC0-PC3   TIM1 CH1-4  corner 3
    80: "PWM4", 81: "PWM5", 87: "PWM6", 88: "PWM14",          # PC6-PC9   TIM8 CH1-4  corner 2
    74: "PWM10", 75: "PWM11", 76: "PWM12",                    # PD12-PD14 TIM4 CH1-3  corner 4
    68: "PWM16",                                              # PB14      TIM15 CH1   corner 4 aux
    19: "HSE_IN", 20: "HSE_OUT", 21: "NRST",                  # PF0, PF1, PG10
    33: "IMU_CS", 34: "IMU_SCK", 35: "IMU_MISO", 36: "IMU_MOSI",    # PA4-PA7 SPI1
    37: "IMU_INT1", 38: "IMU_INT2",                           # PC4, PC5
    50: "INA_ALERT", 51: "INA_SCL", 52: "INA_SDA",            # PF13, PF14/PF15 I2C4
    92: "USB_DM", 93: "USB_DP",                               # PA11, PA12
    96: "SWDIO", 98: "SWCLK", 118: "SWO",                     # PA13, PA14, PB3
    100: "UART_TX", 101: "UART_RX",                           # PC10, PC11 USART3
    105: "QW_SCL", 106: "QW_SDA",                             # PG7, PG8 I2C3
    123: "BOOT0", 126: "LED",                                 # PB8, PE1
    6: "+3V3",                                                # VBAT
    43: "VDDA", 44: "VDDA", 45: "VDDA",                       # VREF+ (x2), VDDA
    12: "GND", 42: "GND",                                     # VSS (all stacked), VSSA
}
VDD_PINS = (13, 31, 47, 64, 79, 95, 111, 128)
VSS_PINS = (12, 30, 46, 63, 78, 94, 110, 127)
for _p in VDD_PINS:
    MCU_NETS[_p] = "+3V3"

mcu.text("STM32G474QBT6 - LQFP-128", 110, 14, 2.5)
mcu.text("Servo PWM: TIM3 = corner 1, TIM8 = corner 2, TIM1 = corner 3, TIM4 (+TIM15 CH1 for AUX 16) = corner 4."
         "  CH4 of TIM3/TIM8/TIM1 is the AUX channel of that corner.", 110, 18)
u9 = mcu.place("MCU_ST_STM32G4", "STM32G474QBTx", "U9", "STM32G474QBT6", "150", "112",
               flatten_from="STM32G474Q_B-C-E_Tx",
               ref_at=(134 * U, 30 * U), value_at=(160 * U, 30 * U))
_seen_pos = set()
_gnd_len = 2
for num in sorted(u9.sym.pins, key=int):
    pos = u9.sym.pins[num][:2]
    n = int(num)
    if n in VSS_PINS and n != 12:
        continue                       # hidden pins stacked on pin 12
    assert pos not in _seen_pos, num
    _seen_pos.add(pos)
    net = MCU_NETS.get(n)
    if net is None:
        mcu.nc(u9, n)
    elif net == "GND":
        mcu.gnd(u9, n, _gnd_len)
        _gnd_len += 3
    else:
        mcu.g(u9, n, net)

def cap(sh, ref, val, ux, uy, net, fp="Capacitor_SMD:C_0603_1608Metric", net2="GND"):
    c = sh.place("Device", "C", ref, val, str(ux), str(uy), fp=fp,
                 ref_at=((ux + 1) * U, (uy - 2) * U), value_at=((ux + 1) * U, uy * U))
    sh.g(c, 1, net)
    if net2 == "GND":
        sh.gnd(c, 2)
    else:
        sh.g(c, 2, net2)
    return c

def res(sh, ref, val, ux, uy, net1, net2):
    r = sh.place("Device", "R", ref, val, str(ux), str(uy),
                 fp="Resistor_SMD:R_0603_1608Metric",
                 ref_at=((ux + 2) * U, (uy - 2) * U), value_at=((ux + 2) * U, uy * U))
    sh.g(r, 1, net1)
    if net2 == "GND":
        sh.gnd(r, 2)
    else:
        sh.g(r, 2, net2)
    return r

# --- decoupling: one 100 nF (0402) per VDD pin, bulk, VDDA filter -----------
mcu.text("DECOUPLING - one 100 nF per VDD/VSS pair, placed at the pins", 200, 26, 1.5)
for i in range(8):
    cap(mcu, f"C{80+i}", "100nF", 204 + 10 * i, 36, "+3V3", fp="Capacitor_SMD:C_0402_1005Metric")
cap(mcu, "C88", "4.7uF", 284, 36, "+3V3")
fb = mcu.place("Device", "FerriteBead_Small", "FB1", "600R@100MHz", "298", "36",
               fp="Inductor_SMD:L_0603_1608Metric",
               ref_at=(300 * U, 34 * U), value_at=(300 * U, 36 * U))
mcu.g(fb, 1, "+3V3")
mcu.g(fb, 2, "VDDA")
cap(mcu, "C89", "1uF", 312, 36, "VDDA")
mcu.flag_island(296, 48, "VDDA")

# --- 3.3 V regulator ---------------------------------------------------------
mcu.text("3.3 V buck straight from VIN (AP63203: fixed 3.3 V, 2 A) - the MCU keeps running when a servo rail sags",
         14, 26, 1.5)
u10 = mcu.place("Regulator_Switching", "AP63203WU", "U10", "AP63203WU", "50", "36",
                flatten_from="AP63200WU",
                ref_at=(44 * U, 29 * U), value_at=(50 * U, 29 * U))
mcu.g(u10, 3, "VIN")                    # IN
mcu.g(u10, 2, "VIN", 12)                # EN tied to VIN: always on
mcu.gnd(u10, 4)
mcu.g(u10, 5, "SW_3V3")
mcu.g(u10, 6, "BST_3V3", 14)
mcu.g(u10, 1, "+3V3", 28)               # FB senses the output directly (fixed-voltage version)
cap(mcu, "C90", "10uF", 18, 54, "VIN", fp="Capacitor_SMD:C_1206_3216Metric")
cap(mcu, "C91", "22uF", 30, 54, "+3V3", fp="Capacitor_SMD:C_0805_2012Metric")
cap(mcu, "C97", "22uF", 42, 54, "+3V3", fp="Capacitor_SMD:C_0805_2012Metric")
c98 = mcu.place("Device", "C", "C98", "100nF", "70", "46", rot=90,
                fp="Capacitor_SMD:C_0603_1608Metric",
                ref_at=(68 * U, 43 * U), value_at=(68 * U, 49 * U))
mcu.g(c98, 1, "BST_3V3")
mcu.g(c98, 2, "SW_3V3")
l6 = mcu.place("Device", "L", "L6", "4.7uH 1.5A", "92", "54", rot=90,
               fp="Inductor_SMD:L_Bourns-SRN4018",
               ref_at=(88 * U, 51 * U), value_at=(88 * U, 57 * U))
mcu.g(l6, 1, "SW_3V3")
mcu.g(l6, 2, "+3V3")
mcu.flag_island(62, 58, "+3V3")

# --- USB-C (device, full speed) ----------------------------------------------
mcu.text("USB-C device port (data only: VBUS is not used, the board runs from the 12 V input)", 20, 64, 1.5)
j6 = mcu.place("Connector", "USB_C_Receptacle_USB2.0_16P", "J6", "USB-C", "36", "92",
               fp="Connector_USB:USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal",
               ref_at=(28 * U, 72 * U), value_at=(36 * U, 72 * U))
mcu.g(j6, "A4", "VBUS")                # VBUS (A4/A9/B4/B9 stacked): pads joined, otherwise unused
mcu.g(j6, "A5", "USB_CC1")
mcu.g(j6, "B5", "USB_CC2")
mcu.g(j6, "A7", "USB_DM")
mcu.g(j6, "B7", "USB_DM")
mcu.g(j6, "A6", "USB_DP")
mcu.g(j6, "B6", "USB_DP")
mcu.nc(j6, "A8")
mcu.nc(j6, "B8")
mcu.gnd(j6, "A1")
mcu.gnd(j6, "S1")
res(mcu, "R60", "5.1k", 70, 76, "USB_CC1", "GND")
res(mcu, "R61", "5.1k", 86, 76, "USB_CC2", "GND")

# --- SWD ---------------------------------------------------------------------
mcu.text("SWD - 10-pin Cortex debug header (1.27 mm)", 20, 122, 1.5)
j5 = mcu.place("Connector", "Conn_ARM_JTAG_SWD_10", "J5", "SWD", "36", "140",
               fp="Connector_PinHeader_1.27mm:PinHeader_2x05_P1.27mm_Vertical_SMD",
               ref_at=(28 * U, 126 * U), value_at=(40 * U, 126 * U))
mcu.g(j5, 1, "+3V3")
mcu.gnd(j5, 3, 2)
mcu.gnd(j5, 9, 5)
mcu.g(j5, 10, "NRST")
mcu.g(j5, 4, "SWCLK")
mcu.g(j5, 2, "SWDIO")
mcu.g(j5, 6, "SWO")
mcu.nc(j5, 8)

# --- reset / boot buttons, LED -------------------------------------------------
mcu.text("RESET, BOOT (hold while resetting for the USB DFU bootloader), status LED", 20, 166, 1.5)
sw1 = mcu.place("Switch", "SW_Push", "SW1", "RESET", "30", "176",
                fp="Button_Switch_SMD:SW_SPST_B3U-1000P",
                ref_at=(28 * U, 172 * U), value_at=(28 * U, 180 * U))
mcu.g(sw1, 1, "NRST")
mcu.gnd(sw1, 2)
cap(mcu, "C94", "100nF", 54, 176, "NRST")
sw2 = mcu.place("Switch", "SW_Push", "SW2", "BOOT", "30", "194",
                fp="Button_Switch_SMD:SW_SPST_B3U-1000P",
                ref_at=(28 * U, 190 * U), value_at=(28 * U, 198 * U))
mcu.g(sw2, 1, "+3V3")
mcu.g(sw2, 2, "BOOT0")
res(mcu, "R62", "10k", 54, 194, "BOOT0", "GND")
r43 = mcu.place("Device", "R", "R63", "1k", "76", "176",
                fp="Resistor_SMD:R_0603_1608Metric",
                ref_at=(78 * U, 174 * U), value_at=(78 * U, 176 * U))
mcu.g(r43, 1, "LED")
d30 = mcu.place("Device", "LED", "D30", "green", "76", "186", rot=90,
                fp="LED_SMD:LED_0805_2012Metric",
                ref_at=(78 * U, 184 * U), value_at=(78 * U, 186 * U))
mcu.wire(*r43.pin_pos(2), *d30.pin_pos(2))
mcu.gnd(d30, 1)

# --- crystal -------------------------------------------------------------------
mcu.text("HSE 16 MHz (optional: USB also runs from HSI48 with CRS)", 200, 62, 1.5)
y1 = mcu.place("Device", "Crystal_GND24", "Y1", "16MHz", "224", "76",
               fp="Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
               ref_at=(220 * U, 68 * U), value_at=(226 * U, 68 * U))
mcu.g(y1, 1, "HSE_IN")
mcu.g(y1, 3, "HSE_OUT")
mcu.gnd(y1, 2)
cap(mcu, "C92", "10pF", 252, 78, "HSE_IN")
cap(mcu, "C93", "10pF", 272, 78, "HSE_OUT")

# --- IMU -----------------------------------------------------------------------
mcu.text("IMU - ICM-42686-P on SPI1 (check the RESV pin treatment against the datasheet)", 200, 100, 1.5)
u11 = mcu.place("pdb", "ICM-42686-P", "U11", "ICM-42686-P", "236", "124",
                ref_at=(228 * U, 110 * U), value_at=(238 * U, 110 * U))
mcu.g(u11, 12, "IMU_CS")
mcu.g(u11, 13, "IMU_SCK")
mcu.g(u11, 14, "IMU_MOSI")
mcu.g(u11, 1, "IMU_MISO")
mcu.g(u11, 4, "IMU_INT1")
mcu.g(u11, 9, "IMU_INT2")
for _p in (2, 3, 10, 11):
    mcu.nc(u11, _p)
mcu.g(u11, 8, "+3V3")
mcu.g(u11, 5, "+3V3")
mcu.gnd(u11, 6)
mcu.gnd(u11, 7, 5)
cap(mcu, "C95", "100nF", 268, 124, "+3V3")
cap(mcu, "C96", "100nF", 284, 124, "+3V3")

# --- expansion connectors --------------------------------------------------------
mcu.text("EXPANSION", 200, 150, 1.5)
j7 = mcu.place("Connector_Generic_MountingPin", "Conn_01x04_MountingPin", "J7", "I2C (Qwiic)",
               "216", "164", fp="Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal",
               ref_at=(218 * U, 158 * U), value_at=(218 * U, 172 * U))
mcu.gnd(j7, 1, 12)
mcu.g(j7, 2, "+3V3")
mcu.g(j7, 3, "QW_SDA")
mcu.g(j7, 4, "QW_SCL")
mcu.gnd(j7, "MP")
res(mcu, "R64", "4.7k", 250, 160, "+3V3", "QW_SDA")
res(mcu, "R65", "4.7k", 270, 160, "+3V3", "QW_SCL")
j8 = mcu.place("Connector_Generic", "Conn_01x04", "J8", "UART (USART3)",
               "216", "190", fp="Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
               ref_at=(218 * U, 184 * U), value_at=(218 * U, 198 * U))
mcu.gnd(j8, 1, 12)
mcu.g(j8, 2, "+5V_SB")
mcu.g(j8, 3, "UART_TX")
mcu.g(j8, 4, "UART_RX")
mcu.text("J8 pin 2 is +5 V from servo rail B (for a lidar or other 5 V serial device)", 236, 190)

# =================================================================== write ===
OUT.mkdir(exist_ok=True)
(OUT / "pdb.kicad_sch").write_text(root.emit(), encoding="utf-8")
(OUT / "bucks.kicad_sch").write_text(bucks.emit(), encoding="utf-8")
(OUT / "distribution.kicad_sch").write_text(dist.emit(), encoding="utf-8")
(OUT / "mcu.kicad_sch").write_text(mcu.emit(), encoding="utf-8")
# project-local symbol library (the IMU) so KiCad can resolve the "pdb:" lib id
(OUT / "pdb.kicad_sym").write_text(
    '(kicad_symbol_lib (version 20241209) (generator "gen_pdb") (generator_version "9.0")\n'
    + IMU_SYM + "\n)\n", encoding="utf-8")
(OUT / "sym-lib-table").write_text(
    '(sym_lib_table\n  (version 7)\n  (lib (name "pdb")(type "KiCad")'
    '(uri "${KIPRJMOD}/pdb.kicad_sym")(options "")(descr "nanobot main board parts"))\n)\n',
    encoding="utf-8")
if not (OUT / "pdb.kicad_pcb").exists():
    (OUT / "pdb.kicad_pcb").write_text(
        '(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n)',
        encoding="utf-8")
if not (OUT / "pdb.kicad_pro").exists():
    (OUT / "pdb.kicad_pro").write_text(
        '{\n  "meta": { "filename": "pdb.kicad_pro", "version": 3 },\n'
        '  "board": { "design_settings": {}, "layer_presets": [], "viewports": [] },\n'
        '  "boards": [], "libraries": { "pinned_footprint_libs": [], "pinned_symbol_libs": [] },\n'
        '  "sheets": [], "text_variables": {}\n}\n', encoding="utf-8")
print("wrote pdb.kicad_sch / bucks.kicad_sch / distribution.kicad_sch / mcu.kicad_sch")

# ================================================================== verify ===
def verify():
    net_file = OUT / "pdb.net"
    r = subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr",
                        "-o", str(net_file), str(OUT / "pdb.kicad_sch")],
                       capture_output=True, text=True)
    if r.returncode != 0:
        print("NETLIST EXPORT FAILED:\n", r.stdout, r.stderr)
        sys.exit(1)
    text = net_file.read_text(encoding="utf-8")
    nets_blob = text[text.find("(nets"):]
    node_net = {}
    net_nodes = {}
    pos = 0
    while True:
        idx = nets_blob.find("(net ", pos)
        if idx < 0:
            break
        block = _extract_sexpr(nets_blob[idx:], "(net ")
        pos = idx + len(block)
        name = re.search(r'\(name "([^"]+)"\)', block).group(1)
        for node in re.finditer(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"\)', block):
            node_net[(node.group(1), node.group(2))] = name
            net_nodes.setdefault(name, set()).add((node.group(1), node.group(2)))

    errors = []
    def basename(netname):
        return netname.rsplit("/", 1)[-1]

    def expect(net, *nodes):
        for ref, pin in nodes:
            actual = node_net.get((ref, str(pin)))
            if actual is None:
                errors.append(f"{ref}.{pin}: not in netlist (expected {net})")
            elif basename(actual) != net:
                errors.append(f"{ref}.{pin}: on net {actual}, expected {net}")

    def same_net(a, b):
        na, nb = node_net.get(a), node_net.get(b)
        if na is None or nb is None or na != nb:
            errors.append(f"{a} and {b} should share a net (got {na} vs {nb})")

    def unconnected(ref, pin):
        actual = node_net.get((ref, str(pin)))
        if actual is not None and not basename(actual).startswith("unconnected-"):
            errors.append(f"{ref}.{pin}: expected no connection, is on {actual}")

    # ---- input section
    expect("VIN_RAW", ("J1", 1), ("F1", 1))
    expect("VIN_F", ("F1", 2), ("Q1", 2))
    expect("VIN_P", ("Q1", 3), ("D1", 1), ("R2", 1), ("U1", 10))
    expect("Q1_G", ("Q1", 1), ("D1", 2), ("R1", 1))
    expect("VIN", ("R2", 2), ("U1", 8), ("U1", 9), ("C1", 1), ("R6", 1),
           ("U2", 2), ("U3", 2), ("C10", 1), ("C20", 1), ("D3", 1),
           ("U10", 3), ("U10", 2), ("C90", 1))
    expect("+3V3", ("U1", 6), ("C3", 1), ("R3", 1), ("R4", 1), ("R5", 1))
    expect("INA_SDA", ("U1", 4), ("R3", 2))
    expect("INA_SCL", ("U1", 5), ("R4", 2))
    expect("INA_ALERT", ("U1", 3), ("R5", 2))
    # ---- bucks
    for i, (sfx, rail, _) in enumerate(RAILS):
        un = f"U{2+i}"
        b = 10 * (i + 1)
        expect(f"SW_{sfx}", (un, 8), (f"C{b+2}", 2), (f"D{11+i}", 1), (f"L{i+1}", 1))
        same_net((un, "1"), (f"C{b+2}", "1"))  # BOOT wire (unnamed net)
        expect(f"FB_{sfx}", (un, 5), (f"R{b+2}", 2), (f"R{b+3}", 1))
        expect(f"COMP_{sfx}", (un, 6), (f"R{b+1}", 1), (f"C{b+4}", 1))
        expect(f"RT_{sfx}", (un, 4), (f"R{b}", 1))
        same_net((f"R{b+1}", "2"), (f"C{b+3}", "1"))
        expect(rail, (f"L{i+1}", 2), (f"C{b+5}", 1), (f"C{b+6}", 1), (f"C{b+7}", 1),
               (f"R{b+2}", 1), (f"R{b+4}", 1))
        same_net((f"R{b+4}", "2"), (f"D{21+i}", "2"))
        expect("GND", (un, 7), (f"R{b}", 2), (f"C{b+3}", 2), (f"C{b+5}", 2),
               (f"R{b+3}", 2), (f"D{11+i}", 2), (f"D{21+i}", 1))
    expect("+5V_SA", ("U7", 20), ("C60", 1))
    expect("+5V_SB", ("U8", 20), ("C61", 1), ("J8", 2))
    expect("SW_3V3", ("U10", 5), ("C98", 2), ("L6", 1))
    expect("BST_3V3", ("U10", 6), ("C98", 1))
    expect("+3V3", ("U10", 1), ("L6", 2), ("C91", 1), ("C97", 1))
    for gone in ("J2", "J4", "J9", "U4", "U5", "U6", "C2", "C70", "C73"):
        if any(r == gone for r, _p in node_net):
            errors.append(f"{gone} should no longer exist")
    # ---- every servo channel end to end: MCU pin -> buffer -> arrays -> header
    mcu_pin = {net: p for p, net in MCU_NETS.items()}
    hdr_rail = {n: rail for _s, rail, _t, _x, _y, servos in GROUPS for n in servos}
    seen_ch = set()
    for ref, chmap, _c, pds, sers in BUFS:
        for g, n in chmap.items():
            i, half = g % 4, g // 4
            expect(f"PWM{n}", ("U9", mcu_pin[f"PWM{n}"]), (ref, 2 + g), (pds[half], 1 + i))
            expect("GND", (pds[half], 8 - i))
            expect(f"DRV{n}", (ref, 18 - g), (sers[half], 1 + i))
            expect(f"SPWM{n}", (sers[half], 8 - i), (f"J1{n:02d}", 1))
            expect(hdr_rail[n], (f"J1{n:02d}", 2))
            expect("GND", (f"J1{n:02d}", 3))
            seen_ch.add(n)
    assert seen_ch == set(range(1, 17)), seen_ch
    for gi, (_s, rail, _t, _x, _y, _sv) in enumerate(GROUPS):
        expect(rail, (f"C7{gi+4}", 1))
        if gi in FAR_BULK:
            expect(rail, (f"C7{gi}", 1))
    expect("GND", ("U7", 1), ("U7", 10), ("U7", 19), ("U8", 1), ("U8", 10), ("U8", 19),
           ("R1", 2), ("C1", 2), ("C3", 2), ("D3", 2),
           ("D2", 1), ("U1", 7), ("U1", 1), ("U1", 2), ("J1", 2), ("J1", "MP"))
    # ---- MCU
    used = set()
    for p, net in MCU_NETS.items():
        expect(net, ("U9", p))
        used.add(p)
    for p in VSS_PINS:
        expect("GND", ("U9", p))
        used.add(p)
    for p in range(1, 129):
        if p not in used:
            unconnected("U9", p)
    for i in range(8):
        expect("+3V3", (f"C{80+i}", 1))
        expect("GND", (f"C{80+i}", 2))
    expect("+3V3", ("C88", 1), ("FB1", 1), ("J5", 1), ("SW2", 1),
           ("U11", 8), ("U11", 5), ("C95", 1), ("C96", 1), ("J7", 2), ("R64", 1), ("R65", 1))
    expect("VDDA", ("FB1", 2), ("C89", 1))
    expect("NRST", ("J5", 10), ("SW1", 1), ("C94", 1))
    expect("SWCLK", ("J5", 4)); expect("SWDIO", ("J5", 2)); expect("SWO", ("J5", 6))
    expect("BOOT0", ("SW2", 2), ("R62", 1))
    expect("LED", ("R63", 1))
    same_net(("R63", "2"), ("D30", "2"))
    expect("HSE_IN", ("Y1", 1), ("C92", 1)); expect("HSE_OUT", ("Y1", 3), ("C93", 1))
    expect("USB_DM", ("J6", "A7"), ("J6", "B7")); expect("USB_DP", ("J6", "A6"), ("J6", "B6"))
    expect("VBUS", ("J6", "A4"), ("J6", "A9"), ("J6", "B4"), ("J6", "B9"))
    expect("USB_CC1", ("J6", "A5"), ("R60", 1)); expect("USB_CC2", ("J6", "B5"), ("R61", 1))
    expect("IMU_CS", ("U11", 12)); expect("IMU_SCK", ("U11", 13)); expect("IMU_MOSI", ("U11", 14))
    expect("IMU_MISO", ("U11", 1)); expect("IMU_INT1", ("U11", 4)); expect("IMU_INT2", ("U11", 9))
    expect("QW_SDA", ("J7", 3), ("R64", 2)); expect("QW_SCL", ("J7", 4), ("R65", 2))
    expect("UART_TX", ("J8", 3)); expect("UART_RX", ("J8", 4))
    expect("GND", ("U10", 4), ("C90", 2), ("C91", 2), ("C97", 2), ("C88", 2), ("C89", 2), ("R60", 2), ("R61", 2),
           ("J5", 3), ("J5", 5), ("J5", 9), ("SW1", 2), ("C94", 2), ("R62", 2), ("D30", 1),
           ("Y1", 2), ("Y1", 4), ("C92", 2), ("C93", 2), ("U11", 6), ("U11", 7), ("C95", 2), ("C96", 2),
           ("J7", 1), ("J7", "MP"), ("J8", 1), ("J6", "A1"), ("J6", "A12"), ("J6", "B1"), ("J6", "B12"),
           ("J6", "S1"))

    if errors:
        print(f"VERIFY: {len(errors)} connectivity errors")
        for e in errors[:40]:
            print("  -", e)
        sys.exit(1)
    print(f"VERIFY: all pin-level connectivity checks passed "
          f"({len(node_net)} nodes, {len(net_nodes)} nets)")

verify()
