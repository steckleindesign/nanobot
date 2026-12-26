#!/usr/bin/env python3
"""Generate the REV F main board schematic (KiCad 9): 12 Dynamixel X330 servos on two half-duplex buses,
XT30 + USB-C PD input (9-20 V), three 5 V bucks, per-leg eFuses with current monitors, STM32G474 (LQFP-64), one Raspberry Pi Zero 2 W plugged straight on.

Schematic stage only: no PCB. Framework (symbol embedding, sheets, labels) copied from ../rev_e/gen_pdb.py.
Every placed pin declares its net; verify() exports a netlist with kicad-cli and compares EVERY pin with
that declaration, then runs hand-written checks (independent of the placement code) and ERC.

Usage:  uv run python gen_sch.py          # generate + verify + ERC + bom.csv + area estimate
        uv run python gen_sch.py pdf      # the same, then rev_f.pdf and pages/*.png
"""
import csv
import re
import subprocess
import sys
import uuid
from pathlib import Path

SYMDIR = Path("/usr/share/kicad/symbols")
FPDIR = Path("/usr/share/kicad/footprints")
OUT = Path(__file__).resolve().parent
U = 1.27  # schematic grid unit, mm
PROJ = "rev_f"
DATE = "2026-12-24"

def _u(tag):
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"revf-{tag}"))
ROOT_UUID = _u("root")

_uuid_seq = 0
def uid():
    global _uuid_seq
    _uuid_seq += 1
    return _u(f"item-{_uuid_seq}")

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
        if net == "GND" and False:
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
            f'(title_block (title "{self.title}") (date "{DATE}") (rev "F")'
            f' (company "") )',
            f"(lib_symbols\n{libs}\n)",
        ]
        parts += self.body
        parts += self.extra
        parts.append("(embedded_fonts no)")
        parts.append(")")
        return "\n".join(parts) + "\n"

_pwr_seq = 0
_flg_seq = 0


# =========================================================== custom symbols ===
def _pin(x, y, ang, name, num, typ="passive"):
    return (f'(pin {typ} line (at {fmt(x)} {fmt(y)} {ang}) (length 2.54)'
            f' (name "{name}" (effects (font (size 1.27 1.27))))'
            f' (number "{num}" (effects (font (size 1.27 1.27)))))\n')

def _symprop(name, val, x, y, hide):
    h = " (hide yes)" if hide else ""
    return (f'(property "{name}" "{val}" (at {fmt(x)} {fmt(y)} 0)'
            f' (effects (font (size 1.27 1.27)) (justify left){h}))\n')

SYMBOX = {}     # name -> (half width, half height) in mm
def mksym(name, fp, desc, left, right, w=8):
    """Box symbol, pins on the left and right (lists of (pin name, pin number), top to bottom). All pins are
    passive: connectivity is checked from the netlist, not by ERC pin types."""
    n = max(len(left), len(right))
    hw, hh = w * U, (n + 1) * U
    s = (f'(symbol "{name}" (exclude_from_sim no) (in_bom yes) (on_board yes)\n'
         + _symprop("Reference", "U", -hw, hh + 1.27, False)
         + _symprop("Value", name, -hw + 5.08, hh + 1.27, False)
         + _symprop("Footprint", fp, 0, 0, True)
         + _symprop("Datasheet", "", 0, 0, True)
         + _symprop("Description", desc, 0, 0, True)
         + f'(symbol "{name}_0_1" (rectangle (start {fmt(-hw)} {fmt(hh)}) (end {fmt(hw)} {fmt(-hh)})'
           ' (stroke (width 0.254) (type default)) (fill (type background))))\n'
         + f'(symbol "{name}_1_1"\n')
    for side, pins in ((-1, left), (1, right)):
        for i, (pn, num) in enumerate(pins):
            y = (len(pins) - 1) * U - i * 2 * U
            s += _pin(side * (hw + 2.54), y, 0 if side < 0 else 180, pn, num)
    s += ')\n(embedded_fonts no))'
    CUSTOM[f"revf:{name}"] = s
    SYMBOX[name] = (hw, hh)

# Pin numbers below are from the manufacturers' datasheets (see README "What was read").
mksym("TPS56A37", "", "28 V 10 A synchronous buck, D-CAP3, 500 kHz",
      [("VIN", 8), ("EN", 1), ("SS", 5), ("MODE", 10), ("AGND", 3)],
      [("BOOT", 7), ("SW", 6), ("FB", 2), ("PG", 4), ("PGND", 9)])
mksym("TPS259470A", "", "23 V 5.5 A eFuse, reverse blocking, current limit + monitor, auto-retry",
      [("IN", 5), ("EN/UVLO", 1), ("OVLO", 2), ("DVDT", 7), ("ITIMER", 10)],
      [("OUT", 6), ("ILM", 9), ("~{FLT}", 4), ("AUXOFF", 3), ("GND", 8)], w=9)
mksym("HUSB238", "Package_DFN_QFN:DFN-10-1EP_3x3mm_P0.5mm_EP1.65x2.38mm", "USB PD sink controller, I2C 0x08",
      [("VIN", 1), ("CC1", 4), ("CC2", 5), ("D+", 2), ("D-", 3)],
      [("GATE", 10), ("VSET", 8), ("ISET", 9), ("SCL", 7), ("SDA", 6), ("GND", 11)])
mksym("74LVC2G241", "Package_SO:VSSOP-8_2.3x2mm_P0.5mm", "dual buffer, 1OE active low, 2OE active high",
      [("1A", 2), ("~{1OE}", 1), ("2OE", 7), ("2A", 5)],
      [("VCC", 8), ("1Y", 6), ("2Y", 3), ("GND", 4)], w=7)
mksym("74AHCT125", "Package_SO:TSSOP-14_4.4x5mm_P0.65mm", "quad buffer, 5 V, TTL inputs, enables active low",
      [("1A", 2), ("~{1OE}", 1), ("2A", 5), ("~{2OE}", 4), ("3A", 9), ("~{3OE}", 10), ("4A", 12), ("~{4OE}", 13)],
      [("VCC", 14), ("1Y", 3), ("2Y", 6), ("3Y", 8), ("4Y", 11), ("GND", 7)], w=7)
mksym("NMOS_SO8FL", "Package_TO_SOT_SMD:TDSON-8-1", "40 V N-MOSFET, 5x6 mm power package, S = 1-3, G = 4, D = 5-8/tab",
      [("S", 1), ("S", 2), ("S", 3), ("G", 4)], [("D", 5)], w=5)
mksym("ICM-42686-P", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y", "6-axis IMU, SPI, LGA-14",
      [("AP_CS", 12), ("AP_SCLK", 13), ("AP_SDI", 14), ("AP_SDO", 1), ("VDD", 8), ("VDDIO", 5), ("GND", 6)],
      [("INT1", 4), ("INT2", 9), ("RESV", 2), ("RESV", 3), ("RESV", 10), ("RESV", 11), ("RESV_GND", 7)])

# ================================================================ placement ===
TODO_FP = {"TPS56A37": "revf:TI_RPA_VQFN-HR-10_3x3mm", "TPS259470A": "revf:TI_RPW_QFN-10_2x2mm"}
INTENT = {}     # (ref, pin) -> net name, or None for "not connected"
PARTS = []      # (sheet, ref, value, footprint)

def part(sh, lib, name, ref, value, ux, uy, nets, rot=0, fp=None, flatten_from=None, glen=2,
         ref_at=None, value_at=None):
    """Place a symbol and give EVERY pin a net (global label), GND symbol or no-connect flag."""
    if lib == "revf" and ref_at is None:
        hw, hh = SYMBOX[name]
        ref_at = (ux * U - hw, uy * U - hh - 1.6)
        value_at = (ux * U - hw + 6.5, uy * U - hh - 1.6)
    if fp is None:
        m = re.search(r'\(property "Footprint"\s+"([^"]*)"', load_symbol(lib, name, flatten_from).text)
        fp = TODO_FP.get(name, m.group(1) if m else "")
    # "revf:" footprints are in revf.pretty (gen_fp.py)
    inst = sh.place(lib, name, ref, value, ux, uy, rot=rot, fp=fp,
                    flatten_from=flatten_from, ref_at=ref_at, value_at=value_at)
    nets = {str(k): v for k, v in nets.items()}
    assert set(nets) == set(inst.sym.pins), (ref, sorted(set(nets) ^ set(inst.sym.pins)))
    groups = {}
    for num, (px, py, _a) in inst.sym.pins.items():
        groups.setdefault((px, py), []).append(num)
    ng = 0
    for nums in groups.values():
        ns = {nets[n] for n in nums}
        assert len(ns) == 1, (ref, nums, ns)        # stacked pins must share one net
        net = ns.pop()
        if net is None:
            assert len(nums) == 1, (ref, nums)      # a flag on stacked pins would join them
            sh.nc(inst, nums[0])
        elif net == "GND":
            sh.gnd(inst, nums[0], glen + 3 * (ng % 2))
            ng += 1
        else:
            sh.g(inst, nums[0], net, glen)
        for n in nums:
            assert (ref, n) not in INTENT, (ref, n)
            INTENT[(ref, n)] = net
    PARTS.append((sh.filename, ref, value, fp))
    return inst

FP = {"R": "Resistor_SMD:R_0402_1005Metric", "C": "Capacitor_SMD:C_0402_1005Metric",
      "0603": "Capacitor_SMD:C_0603_1608Metric", "0805": "Capacitor_SMD:C_0805_2012Metric",
      "1206": "Capacitor_SMD:C_1206_3216Metric", "1210": "Capacitor_SMD:C_1210_3225Metric",
      "R0603": "Resistor_SMD:R_0603_1608Metric", "R1206": "Resistor_SMD:R_1206_3216Metric",
      "R2512": "Resistor_SMD:R_2512_6332Metric", "CAN": "Capacitor_SMD:CP_Elec_6.3x7.7", "CAN54": "Capacitor_SMD:CP_Elec_6.3x5.4",
      "SOD123": "Diode_SMD:D_SOD-123", "SOD323": "Diode_SMD:D_SOD-323", "SMB": "Diode_SMD:D_SMB"}

def _ref(sh, prefix):
    sh.cnt[prefix] = sh.cnt.get(prefix, sh.base) + 1
    return f"{prefix}{sh.cnt[prefix]}"

def two(sh, sym, prefix, val, ux, uy, n1, n2, fp, rot=0):
    """Vertical two-pin part, pin 1 at the top."""
    ref = _ref(sh, prefix)
    part(sh, "Device", sym, ref, val, ux, uy, {1: n1, 2: n2}, rot=rot, fp=FP.get(fp, fp),
         ref_at=((ux + 1.6) * U, (uy - 1.2) * U), value_at=((ux + 1.6) * U, (uy + 0.8) * U))
    return ref

def R(sh, val, ux, uy, n1, n2, fp="R"):
    return two(sh, "R", "R", val, ux, uy, n1, n2, fp)
def C(sh, val, ux, uy, n1, n2="GND", fp="C"):
    return two(sh, "C", "C", val, ux, uy, n1, n2, fp)
def CP(sh, val, ux, uy, n1, n2="GND", fp="CAN"):
    return two(sh, "C_Polarized", "C", val, ux, uy, n1, n2, fp)
def D(sh, val, ux, uy, k, a, fp="SOD123", sym="D"):
    return two(sh, sym, "D", val, ux, uy, k, a, fp, rot=270)      # cathode (pin 1) at the top
def L(sh, val, ux, uy, n1, n2, fp):
    return two(sh, "L", "L", val, ux, uy, n1, n2, fp)

class Row:
    """A row of vertical two-pin parts at a fixed pitch."""
    def __init__(self, sh, ux, uy, dx=12):
        self.sh, self.x, self.y, self.dx = sh, ux, uy, dx
    def _n(self):
        x = self.x
        self.x += self.dx
        return x
    def R(self, val, n1, n2, fp="R"): return R(self.sh, val, self._n(), self.y, n1, n2, fp)
    def C(self, val, n1, n2="GND", fp="C"): return C(self.sh, val, self._n(), self.y, n1, n2, fp)
    def CP(self, val, n1, n2="GND", fp="CAN"): return CP(self.sh, val, self._n(), self.y, n1, n2, fp)
    def D(self, val, k, a, fp="SOD123", sym="D"): return D(self.sh, val, self._n(), self.y, k, a, fp, sym)
    def L(self, val, n1, n2, fp): return L(self.sh, val, self._n(), self.y, n1, n2, fp)

def new_sheet(tag, title, base, page):
    fn = f"{PROJ}.kicad_sch" if tag == "root" else f"{tag}.kicad_sch"
    if tag == "root":
        sh = Sheet(fn, ROOT_UUID, f"/{ROOT_UUID}", title)
    else:
        sh = Sheet(fn, _u(tag), f"/{ROOT_UUID}/{_u('sheetsym-' + tag)}", title)
    sh.tag, sh.base, sh.cnt, sh.page = tag, base, {}, page
    return sh

def sheet_symbol(parent, sh, ux, uy, uw, uh):
    x, y, w, h = ux * U, uy * U, uw * U, uh * U
    parent.body.append(
        f'(sheet (at {fmt(x)} {fmt(y)}) (size {fmt(w)} {fmt(h)}) (exclude_from_sim no)'
        f' (in_bom yes) (on_board yes) (dnp no) (fields_autoplaced yes)\n'
        f' (stroke (width 0.1524) (type solid)) (fill (color 0 0 0 0.0000))\n'
        f' (uuid "{_u("sheetsym-" + sh.tag)}")\n'
        f' (property "Sheetname" "{sh.tag}" (at {fmt(x)} {fmt(y - 0.8)} 0)'
        f' (effects (font (size 1.27 1.27)) (justify left bottom)))\n'
        f' (property "Sheetfile" "{sh.filename}" (at {fmt(x)} {fmt(y + h + 0.6)} 0)'
        f' (effects (font (size 1.27 1.27)) (justify left top)))\n'
        f' (instances (project "{PROJ}" (path "/{ROOT_UUID}" (page "{sh.page}"))))\n)'
    )

# ==================================================================== ROOT ===
root = new_sheet("root", "Rev F main board - overview", 0, 1)
power = new_sheet("power_in", "Rev F - XT30 + USB-C PD input, ORing, input monitor", 100, 2)
bucks = new_sheet("bucks", "Rev F - 5 V servo rails A/B, 5 V computer rail, 3.3 V", 200, 3)
legs = new_sheet("legs", "Rev F - per-leg eFuses, Dynamixel bus buffers and ports", 300, 4)
io = new_sheet("io", "Rev F - hobby servos, lights, buzzer, Raspberry Pi and ToF connectors", 400, 5)
mcu = new_sheet("mcu", "Rev F - STM32G474MBT6, USB, SWD, IMU", 500, 6)
SHEETS = [root, power, bucks, legs, io, mcu]

root.text("REV F MAIN BOARD - 12 x DYNAMIXEL X330 ON TWO BUSES, STM32G474, XT30 + USB-C PD INPUT", 16, 14, 3.0)
for i, s in enumerate((
    "Input 9-20 V:  XT30 -> fuse -> ideal diode (LM74700 + N-FET)  --+",
    "               USB-C PD (HUSB238 asks for 20 V, falls back) -> eFuse (8 V UVLO, 3.5 A, reverse blocking)  --+--> 3 mOhm shunt (INA226) -> VIN",
    "VIN -> buck A 5.1 V / 10 A (+5V_SA) -> eFuse leg 1 (front left), eFuse leg 2 (front right), eFuse tools (3 hobby servos)",
    "VIN -> buck B 5.1 V / 10 A (+5V_SB) -> eFuse leg 3 (back left),  eFuse leg 4 (back right)",
    "VIN -> buck P 5.1 V (+5V_P) -> Raspberry Pi Zero 2 W + camera, lights -> 3.3 V buck (MCU, IMU, ToF, bus buffers)",
    "Legs off / computers on: slide switch SW201 or MCU pin SRV_OFF pulls the EN of bucks A and B low. Rails A/B are OFF until the MCU enables them; each leg also has its own enable (LEG_ENn).",
    "MCU: 2 half-duplex Dynamixel buses (USART2, USART3 with hardware DE), Pi UART, 3 servo PWM, 2 light PWM, 2 I2C (ToF 1 + monitors, ToF 2), IMU on SPI1, 9 ADC inputs.",
    "Schematic only: no PCB yet. Values and pin numbers come from the manufacturers' datasheets; what is not verified is listed in README.md.",
)):
    root.text(s, 16, 22 + 4 * i)
for i, sh in enumerate(SHEETS[1:]):
    sheet_symbol(root, sh, 20 + 60 * i, 70, 50, 20)
root.flag_island(30, 112, "GND")
root.flag_island(60, 112, "+3V3")
root.flag_island(90, 112, "VDDA")
root.flag_island(120, 112, "VIN")
root.extra.append('(sheet_instances (path "/" (page "1")))')

# ================================================================ POWER IN ===
p = power
p.text("XT30 INPUT 9-20 V: fuse, ideal diode (also blocks a reversed plug and back-feed to the plug)", 10, 14, 1.6)
part(p, "Connector_Generic", "Conn_01x02", "J1", "XT30PW-M", 34, 36, {1: "GND", 2: "XT_RAW"},
     fp="Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal",
     ref_at=(28 * U, 30 * U), value_at=(28 * U, 42 * U), glen=3)
two(p, "Fuse", "F", "15A", 46, 36, "XT_RAW", "XT_F", "Fuse:Fuse_Littelfuse-NANO2-451_453")
D(p, "SMBJ24CA", 60, 36, "XT_F", "GND", "SMB", "D_TVS")
part(p, "Power_Management", "LM74700", "U101", "LM74700QDBVRQ1", 84, 36,
     {1: "XT_VCAP", 2: "GND", 3: "XT_F", 4: "VIN_OR", 5: "XT_GATE", 6: "XT_F"},
     ref_at=(66 * U, 20 * U), value_at=(66 * U, 22 * U))
C(p, "100n 50V", 104, 36, "XT_VCAP", "XT_F", "0603")
part(p, "revf", "NMOS_SO8FL", "Q101", "40V <4mR", 138, 36, {1: "XT_F", 2: "XT_F", 3: "XT_F", 4: "XT_GATE", 5: "VIN_OR"})
p.flag_island(40, 56, "XT_F")
p.text("Q101 source = plug side (body diode conducts plug -> board), drain = board side", 100, 50)

p.text("INPUT MONITOR: INA226 (0x40 on I2C1) across the 3 mOhm shunt, both inputs", 170, 14, 1.6)
R(p, "3m 2W", 176, 36, "VIN_OR", "VIN", "R2512")
part(p, "Sensor_Energy", "INA226", "U104", "INA226", 204, 38,
     {8: "VIN", 10: "VIN_OR", 9: "VIN", 6: "+3V3", 7: "GND", 1: "GND", 2: "GND", 4: "TOF1_SDA", 5: "TOF1_SCL", 3: None},
     ref_at=(196 * U, 24 * U), value_at=(204 * U, 24 * U))
r = Row(p, 232, 36)
r.C("100n", "+3V3"); r.R("2.2k", "+3V3", "TOF1_SDA"); r.R("2.2k", "+3V3", "TOF1_SCL")
r.D("SMBJ20A", "VIN", "GND", "SMB", "D_Zener"); r.CP("100u 35V", "VIN"); r.CP("47u 35V", "VIN", fp="CAN54")        # C104: 5.4 mm can, it stands 0.5 mm from the Pi's micro-USB power socket (8.0 mm free there)

p.text("USB-C PD INPUT: HUSB238 requests the highest source voltage up to 20 V that offers 3 A (VSET open, ISET 22.6k);"
       " contract readable on I2C1 (0x08)", 10, 70, 1.6)
part(p, "Connector", "USB_C_Receptacle_USB2.0_16P", "J2", "USB-C PD IN", 30, 110,
     {"A4": "VBUS_PD", "A9": "VBUS_PD", "B4": "VBUS_PD", "B9": "VBUS_PD", "A5": "PD_CC1", "B5": "PD_CC2",
      "A6": "PD_DP", "B6": None, "A7": "PD_DM", "B7": None, "A8": None, "B8": None,
      "A1": "GND", "A12": "GND", "B1": "GND", "B12": "GND", "S1": "GND"},
     fp="Connector_USB:USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal",
     ref_at=(20 * U, 88 * U), value_at=(28 * U, 88 * U))
part(p, "revf", "HUSB238", "U102", "HUSB238_002DD", 96, 104,
     {1: "PD_VDD", 4: "PD_CC1", 5: "PD_CC2", 2: "PD_DP", 3: "PD_DM", 10: None, 8: None, 9: "PD_ISET",
      7: "PD_SCL", 6: "PD_SDA", 11: "GND"})
r = Row(p, 70, 142)
r.R("10R", "VBUS_PD", "PD_VDD"); r.C("1u 50V", "PD_VDD", fp="0603"); r.R("22.6k", "PD_ISET", "GND")
r.C("1u 50V", "VBUS_PD", fp="0603"); r.D("SMBJ20A", "VBUS_PD", "GND", "SMB", "D_Zener")
p.text("VSET open = 20 V. GATE unused (U103 is the switch).", 70, 160)

p.text("USB eFuse: on above 8.0 V only (a 5 V-only charger never reaches VIN), off above 22 V, 3.5 A limit,"
       " slow start 0.6 V/ms, blocks back-feed from the XT30", 150, 78, 1.6)
part(p, "revf", "TPS259470A", "U103", "TPS259470ARPWR", 190, 104,
     {5: "VBUS_PD", 1: "USB_UV", 2: "USB_OV", 7: "USB_DVDT", 10: "USB_ITMR",
      6: "VIN_OR", 9: "USB_ILM", 4: None, 3: None, 8: "GND"})
r = Row(p, 150, 142)
r.R("470k", "VBUS_PD", "USB_UV"); r.R("53.6k", "USB_UV", "USB_OV"); r.R("30k", "USB_OV", "GND")
r.C("3.3n 50V", "USB_DVDT"); r.C("2.2n", "USB_ITMR"); r.R("953R", "USB_ILM", "GND")
r.R("10k", "USB_ILM", "IMON_USB"); r.C("10n", "IMON_USB"); r.C("1u 50V", "VIN_OR", fp="0603")
p.text("IMON_USB = I x 182 uA/A x 953 R = 0.173 V/A", 150, 160)
r = Row(p, 264, 142)
r.R("0R", "TOF1_SDA", "PD_SDA"); r.R("0R", "TOF1_SCL", "PD_SCL")       # last on this sheet: keeps every other reference number
p.text("0R links: lift both if the HUSB238 loads I2C1 while unpowered", 240, 160)

# =================================================================== BUCKS ===
b = bucks
def buck(ox, oy, sfx, rail, en, pg, title, bulk):
    b.text(title, ox, oy, 1.6)
    part(b, "revf", "TPS56A37", f"U20{'ABP'.index(sfx) + 1}", "TPS56A37RPAR", ox + 40, oy + 16,
         {8: "VIN", 1: en, 5: f"SS_{sfx}", 10: f"MODE_{sfx}", 3: "GND",
          7: f"BST_{sfx}", 6: f"SW_{sfx}", 2: f"FB_{sfx}", 4: pg, 9: "GND"})
    r = Row(b, ox + 2, oy + 44)
    r.C("22u 35V", "VIN", fp="1210"); r.C("22u 35V", "VIN", fp="1210"); r.C("100n 50V", "VIN", fp="0603")
    r.C("47n", f"SS_{sfx}"); r.R("52.3k", f"MODE_{sfx}", "GND"); r.C("100n 50V", f"BST_{sfx}", f"SW_{sfx}", "0603")
    r.L("3.3uH 10A", f"SW_{sfx}", rail, "Inductor_SMD:L_Changjiang_FXL0650")
    r = Row(b, ox + 2, oy + 74)
    r.R("75k", rail, f"FB_{sfx}"); r.C("150p", rail, f"FB_{sfx}"); r.R("10k", f"FB_{sfx}", "GND")
    r.C("22u 25V", rail, fp="1210"); r.C("22u 25V", rail, fp="1210"); r.C("22u 25V", rail, fp="1210")
    if bulk:
        r.CP("220u 10V", rail, fp="CAN54")        # 5.4 mm tall: C220 sits under the Pi's HDMI socket (7.8 mm free)
    r = Row(b, ox + 2, oy + 104)
    return r

buck(14, 14, "A", "+5V_SA", "SRV_EN", "SRV_PG", "SERVO RAIL A  5.1 V / 10 A  (front legs, tools)", True)
buck(118, 14, "B", "+5V_SB", "SRV_EN", "SRV_PG", "SERVO RAIL B  5.1 V / 10 A  (back legs)", True)
rp = buck(222, 14, "P", "+5V_P", "EN_P", None, "COMPUTER RAIL  5.1 V  (Pi Zero 2 W, lights, 3.3 V)", False)
rp.R("68k", "VIN", "EN_P"); rp.R("12k", "EN_P", "GND")
b.text("EN_P: on at 7.8 V, off at 6.9 V", 250, 136)

b.text("LEGS ON/OFF: bucks A and B share SRV_EN (on at 7.7 V, off at 6.8 V). SW201 in OFF or SRV_OFF high (default, pull-up) = legs off.",
       10, 144, 1.6)
r = Row(b, 16, 166)
r.R("33k", "VIN", "SRV_EN"); r.R("5.9k", "SRV_EN", "GND"); r.R("100k", "+3V3", "SRV_OFF"); r.R("100k", "+3V3", "SRV_PG")
part(b, "Transistor_FET", "2N7002", "Q201", "2N7002", 70, 166, {1: "SRV_OFF", 2: "GND", 3: "SRV_EN"},
     flatten_from="Q_NMOS_GSD", ref_at=(74 * U, 162 * U), value_at=(74 * U, 164 * U))
part(b, "Switch", "SW_SPDT", "SW201", "LEGS OFF-ON", 100, 166, {2: "SRV_EN", 1: "GND", 3: None},
     fp="Button_Switch_SMD:SW_SPDT_Shouhan_MSK12C02", ref_at=(96 * U, 158 * U), value_at=(96 * U, 160 * U), glen=4)
b.text("SRV_PG: open-drain PG of both servo bucks, high = both rails good", 12, 184)

b.text("3.3 V: TLV62569 from +5V_P, or from the MCU USB port when the main input is off (diode OR)", 150, 144, 1.6)
part(b, "Regulator_Switching", "TLV62569DBV", "U204", "TLV62569DBVR", 196, 164,
     {4: "V3_IN", 1: "V3_IN", 2: "GND", 3: "SW_3V3", 5: "FB_3V3"}, flatten_from="TLV62568DBV",
     ref_at=(188 * U, 154 * U), value_at=(196 * U, 154 * U), glen=3)
b.flag_island(226, 160, "V3_IN")
r = Row(b, 150, 194)
r.D("B5819W", "V3_IN", "+5V_P", "SOD123", "D_Schottky"); r.D("B5819W", "V3_IN", "VBUS_MCU", "SOD123", "D_Schottky")
r.C("10u 16V", "V3_IN", fp="0805"); r.L("2.2uH 2A", "SW_3V3", "+3V3", "Inductor_SMD:L_Coilcraft_XAL4020-XXX")
r.R("453k", "+3V3", "FB_3V3"); r.C("6.8p", "+3V3", "FB_3V3"); r.R("100k", "FB_3V3", "GND"); r.C("10u 16V", "+3V3", fp="0805"); r.C("10u 16V", "+3V3", fp="0805")

# ==================================================================== LEGS ===
g = legs
LEGPORTS = [  # (n, name, feeding rail, bus)
    (1, "LEG 1 front left", "+5V_SA", "A"), (2, "LEG 2 front right", "+5V_SA", "A"),
    (3, "LEG 3 back left", "+5V_SB", "B"), (4, "LEG 4 back right", "+5V_SB", "B")]
def efuse(ox, oy, ref, title, rail, out, tag, rilm, imon, en):
    g.text(title, ox, oy, 1.5)
    part(g, "revf", "TPS259470A", ref, "TPS259470ARPWR", ox + 44, oy + 14,
         {5: rail, 1: en, 2: "GND", 7: f"{tag}_DV", 10: f"{tag}_IT",
          6: out, 9: f"{tag}_ILM", 4: "LEG_FLT", 3: None, 8: "GND"})
    r = Row(g, ox + 2, oy + 40, 11)
    r.R("100k", en, "GND")                       # off until the MCU drives it high
    r.C("3.3n", f"{tag}_DV"); r.C("22n", f"{tag}_IT"); r.R(rilm, f"{tag}_ILM", "GND")
    if imon:
        r.R("10k", f"{tag}_ILM", imon); r.C("10n", imon)
    r.C("1u 16V", rail, fp="0603"); r.C("22u 10V", out, fp="0805")

for i, (n, name, rail, bus) in enumerate(LEGPORTS):
    efuse(14 + 104 * (i % 3), 12 + 62 * (i // 3), f"U30{n}", f"{name}: 5.0 A limit, IMON_L{n} = 0.121 V/A, on when LEG_EN{n} high",
          rail, f"+5V_L{n}", f"L{n}", "665R", f"IMON_L{n}", en=f"LEG_EN{n}")
efuse(14 + 104 * 2, 12 + 62, "U305", "TOOLS (3 hobby servos): 3.0 A limit, enabled by TOOL_EN, from +5V_SA",
      "+5V_SA", "+5V_T", "LT", "1.1k", None, en="TOOL_EN")
R(g, "10k", 316, 114, "+3V3", "LEG_FLT")

def busbuf(ox, oy, bus, ref):
    g.text(f"BUS {bus} half-duplex buffer (ROBOTIS 3.3 V reference circuit): DE high = transmit", ox, oy, 1.5)
    n = f"DXL{bus}"
    part(g, "revf", "74LVC2G241", ref, "SN74LVC2G241DCUR", ox + 36, oy + 14,
         {2: f"{n}_DATA", 1: f"{n}_DE", 7: f"{n}_DE", 5: f"{n}_TX", 8: "+3V3", 6: f"{n}_RX", 3: f"{n}_DATA", 4: "GND"})
    r = Row(g, ox + 62, oy + 14)
    r.R("10k", "+3V3", f"{n}_DATA"); r.R("10k", "+3V3", f"{n}_RX"); r.R("10k", f"{n}_DE", "GND")
    r.C("100n", "+3V3"); r.D("PESD5V0S1BA", f"{n}_DATA", "GND", "SOD323", "D_TVS")
busbuf(14, 140, "A", "U307")
busbuf(14, 172, "B", "U308")
g.text("DYNAMIXEL PORTS: JST S3B-EH-A side entry, pin 1 = GND, 2 = VDD (5 V), 3 = DATA (ROBOTIS e-manual)", 150, 140, 1.5)
for i, (n, name, rail, bus) in enumerate(LEGPORTS):
    jx = 170 + 32 * i
    part(g, "Connector_Generic", "Conn_01x03", f"J1{n}", f"LEG {n} BUS {bus}", jx, 160,
         {1: "GND", 2: f"+5V_L{n}", 3: f"DXL{bus}_DATA"}, fp="Connector_JST:JST_EH_S3B-EH_1x03_P2.50mm_Horizontal",
         ref_at=((jx - 2) * U, 153 * U), value_at=((jx - 2) * U, 168 * U), glen=3)

# ====================================================================== IO ===
o = io
o.text("HOBBY SERVO OUTPUTS (two claws + chassis gripper): 50 mOhm shunt + INA180A2 each, IS_Tn = 2.5 V/A (1.3 A full scale)", 10, 12, 1.6)
TOOLS = [(1, "J21", "CLAW 1"), (2, "J22", "CLAW 2"), (3, "J23", "NOSE TOOL")]
for i, (n, jref, name) in enumerate(TOOLS):
    ox = 14 + 104 * i
    part(o, "Amplifier_Current", "INA180A2", f"U40{n}", "INA180A2IDBVR", ox + 20, 36,
         {3: "+5V_T", 4: f"+5V_T{n}", 5: "+3V3", 2: "GND", 1: f"IS_T{n}_O"}, flatten_from="INA180A1",
         ref_at=((ox + 22) * U, 28 * U), value_at=((ox + 22) * U, 30 * U), glen=3)
    r = Row(o, ox + 2, 64, 11)
    r.R("50m 1%", "+5V_T", f"+5V_T{n}", "R1206"); r.R("1k", f"IS_T{n}_O", f"IS_T{n}"); r.C("10n", f"IS_T{n}")
    r.C("100n", "+3V3"); r.R("220R", f"PWM{n}_5V", f"SPWM{n}"); r.C("22u 10V", f"+5V_T{n}", fp="0805")
    if n < 3:
        part(o, "Connector_Generic", "Conn_01x03", jref, name, ox + 62, 36,
             {1: f"SPWM{n}", 2: f"+5V_T{n}", 3: "GND"}, fp="Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
             ref_at=((ox + 60) * U, 29 * U), value_at=((ox + 60) * U, 43 * U), glen=3)
    else:
        part(o, "Connector_Generic", "Conn_01x04", jref, name, ox + 62, 36,
             {1: f"SPWM{n}", 2: f"+5V_T{n}", 3: "GND", 4: "TOOL_ID_IN"},
             fp="Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
             ref_at=((ox + 60) * U, 29 * U), value_at=((ox + 60) * U, 45 * U), glen=3)
        r.R("10k", "+3V3", "TOOL_ID_IN"); r.R("1k", "TOOL_ID_IN", "TOOL_ID"); r.C("100n", "TOOL_ID")
o.text("Servo plug: pin 1 = PWM, 2 = +5 V, 3 = GND. J23 pin 4 = tool ID: resistor to GND inside each tool, 10k pull-up here", 10, 84)

o.text("LIGHTS: two PWM low-side switches. LED + from +5V_P, LED - switched here, 0.5 A each; the LED strip carries its own resistors. PTC per output. 4.7k gate pull-downs: PB4 has a pull-up at reset.", 10, 96, 1.6)
for n in (1, 2):
    ox = 14 + 84 * (n - 1)
    part(o, "Transistor_FET", "AO3400A", f"Q40{n}", "AO3400A", ox + 14, 118, {1: f"LED{n}_G", 2: "GND", 3: f"LED{n}_D"},
         flatten_from="Q_NMOS_GSD", ref_at=((ox + 18) * U, 114 * U), value_at=((ox + 18) * U, 116 * U))
    r = Row(o, ox + 30, 118, 11)
    r.R("100R", f"LED_PWM{n}", f"LED{n}_G"); r.R("4.7k", f"LED{n}_G", "GND"); two(o, "Polyfuse", "F", "PTC 0.75A", r._n(), 118, "+5V_P", f"LIGHT{n}_5V", "Fuse:Fuse_1206_3216Metric")
    part(o, "Connector_Generic", "Conn_01x02", f"J2{3 + n}", f"LIGHT {n}", ox + 76, 118, {1: f"LIGHT{n}_5V", 2: f"LED{n}_D"},
         fp="Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical",
         ref_at=((ox + 74) * U, 112 * U), value_at=((ox + 74) * U, 124 * U), glen=3)
o.text("SERVO PWM BUFFER, 3.3 V to 5 V, supplied from the tool rail", 222, 140, 1.5)
part(o, "revf", "74AHCT125", "U404", "74HCT125PW", 252, 160,
     {2: "PWM1", 5: "PWM2", 9: "PWM3", 12: "GND", 1: "GND", 4: "GND", 10: "GND", 13: "GND",
      14: "+5V_T", 3: "PWM1_5V", 6: "PWM2_5V", 8: "PWM3_5V", 11: None, 7: "GND"})
r = Row(o, 280, 160, 11)
r.C("100n", "+5V_T"); r.R("100k", "PWM1", "GND"); r.R("100k", "PWM2", "GND"); r.R("100k", "PWM3", "GND")

o.text("RASPBERRY PI ZERO 2 W, plugged straight on: FACE DOWN, its ordinary top-side pins into this 2x20 socket (KiCad socket footprint = HAT pin order).",
       10, 140, 1.6)
_pi = {n: None for n in range(1, 41)}
_pi.update({n: "GND" for n in (6, 9, 14, 20, 25, 30, 34, 39)})
_pi.update({2: "+5V_P", 4: "+5V_P", 8: "PI1_RXC", 10: "PI1_TXC", 11: "PI1_SDC", 13: "PI_RST_G", 15: "PI_BOOT"})
part(o, "Connector_Generic", "Conn_02x20_Odd_Even", "J31", "PI ZERO 2 W", 40, 172, _pi,
     fp="Connector_PinSocket_2.54mm:PinSocket_2x20_P2.54mm_Vertical", ref_at=(36 * U, 144 * U), value_at=(42 * U, 144 * U), glen=3)
r = Row(o, 72, 160)
r.R("330R", "PI1_TX", "PI1_TXC"); r.R("330R", "PI1_RXC", "PI1_RX"); r.R("330R", "PI1_SD", "PI1_SDC")
r.C("22u 10V", "+5V_P", fp="0805"); r.C("22u 10V", "+5V_P", fp="0805"); r.R("1k", "PI_BOOT", "BOOT0"); r.R("100k", "PI_RST_G", "GND")
part(o, "Transistor_FET", "2N7002", "Q403", "2N7002", 160, 160, {1: "PI_RST_G", 2: "GND", 3: "NRST"},
     flatten_from="Q_NMOS_GSD", ref_at=(164 * U, 156 * U), value_at=(164 * U, 158 * U))
o.text("Pi pin 8 = TXD, 10 = RXD, 11 = GPIO17 shutdown / status, 13 = GPIO27 high resets the MCU, 15 = GPIO22 high = boot loader. The MCU ROM loader listens on the same UART pins.", 72, 178, 1.2)

o.text("ToF PORTS: two Qwiic-compatible JST SH 4-pin (top entry), one I2C bus each (VL53L5CX/L7CX breakouts share one address). 1 = GND  2 = 3V3  3 = SDA  4 = SCL",
       10, 186, 1.6)
for n in (1, 2):
    ox = 14 + 74 * (n - 1)
    part(o, "Connector_Generic_MountingPin", "Conn_01x04_MountingPin", f"J4{n}", f"TOF {n}", ox + 22, 204,
         {1: "GND", 2: "+3V3", 3: f"TOF{n}_SDA", 4: f"TOF{n}_SCL", "MP": "GND"},
         fp="Connector_JST:JST_SH_BM04B-SRSS-TB_1x04-1MP_P1.00mm_Vertical",
         ref_at=((ox + 24) * U, 196 * U), value_at=((ox + 24) * U, 198 * U), glen=3)
    if n == 1:
        continue                     # ToF 1 shares I2C1 with the monitors; its 2.2k pull-ups are on the power sheet
    r = Row(o, ox + 46, 204)
    r.R("4.7k", "+3V3", f"TOF{n}_SDA"); r.R("4.7k", "+3V3", f"TOF{n}_SCL")

# ===================================================================== MCU ===
m = mcu
from pinmap import PINMAP, POWER, UNUSED
m.text("STM32G474RBT6 - LQFP-64 (pin map: pinmap.py, checked against the datasheet by check_pinmap.py)", 96, 12, 2.0)
_mn = {num: net for num, _port, net, _fn, _af in PINMAP}
_mn.update(POWER)
_mn.update({k: None for k in UNUSED})
assert sorted(_mn) == list(range(1, 65)), sorted(set(range(1, 65)) ^ set(_mn))
u = part(m, "MCU_ST_STM32G4", "STM32G474RBTx", "U501", "STM32G474RBT6", 150, 86, _mn,
         flatten_from="STM32G474R_B-C-E_Tx", ref_at=(134 * U, 36 * U), value_at=(150 * U, 36 * U))
for num, port, _n, _f, _a in PINMAP:           # the symbol's pin names must agree with the pin map
    assert re.search(rf'\(name "{port}".{{0,400}}?\(number "{num}"', u.sym.text, re.S), (num, port)

m.text("DECOUPLING: 100 nF per VDD pin + VBAT, 4.7 uF bulk, VDDA/VREF+ through a ferrite", 200, 20, 1.5)
r = Row(m, 204, 40, 10)
for _ in range(5):
    r.C("100n", "+3V3")
r.C("4.7u", "+3V3", fp="0603")
two(m, "FerriteBead_Small", "FB", "600R@100M", 278, 40, "+3V3", "VDDA", "Inductor_SMD:L_0603_1608Metric")
r = Row(m, 290, 40, 10)
r.C("1u", "VDDA", fp="0603"); r.C("100n", "VDDA")

m.text("HSE 16 MHz (as rev D/E firmware)", 204, 62, 1.5)
part(m, "Device", "Crystal_GND24", "Y501", "16MHz", 216, 78, {1: "HSE_IN", 3: "HSE_OUT", 2: "GND", 4: "GND"},
     fp="Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm", ref_at=(212 * U, 70 * U), value_at=(218 * U, 70 * U))
r = Row(m, 244, 80)
r.C("10p", "HSE_IN"); r.C("10p", "HSE_OUT")

m.text("IMU: ICM-42670-P on SPI1", 204, 100, 1.5)
part(m, "revf", "ICM-42686-P", "U502", "ICM-42670-P", 226, 122,
     {12: "IMU_CS", 13: "IMU_SCK", 14: "IMU_MOSI", 1: "IMU_MISO", 8: "+3V3", 5: "+3V3", 6: "GND",
      4: "IMU_INT1", 9: None, 2: None, 3: None, 10: None, 11: None, 7: "GND"})
r = Row(m, 262, 122)
r.C("100n", "+3V3"); r.C("100n", "+3V3"); r.C("2.2u", "+3V3", fp="0603")

m.text("STATUS LEDS", 204, 150, 1.5)
for i, (net, col) in enumerate((("LED1", "green"), ("LED2", "red"), ("+3V3", "green"))):
    x = 206 + 14 * i
    two(m, "R", "R", "4.7k", x, 162, net, f"LEDA{i + 1}", "R")
    two(m, "LED", "D", col, x, 192, "GND", f"LEDA{i + 1}", "LED_SMD:LED_0603_1608Metric", rot=90)

m.text("USB-C (MCU, full speed device). Its VBUS can run the 3.3 V rail alone for flashing.", 10, 20, 1.5)
part(m, "Connector", "USB_C_Receptacle_USB2.0_16P", "J3", "USB-C MCU", 30, 58,
     {"A4": "VBUS_MCU", "A9": "VBUS_MCU", "B4": "VBUS_MCU", "B9": "VBUS_MCU", "A5": "USB_CC1", "B5": "USB_CC2",
      "A6": "USB_DP", "B6": "USB_DP", "A7": "USB_DM", "B7": "USB_DM", "A8": None, "B8": None,
      "A1": "GND", "A12": "GND", "B1": "GND", "B12": "GND", "S1": "GND"},
     fp="Connector_USB:USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal",
     ref_at=(20 * U, 36 * U), value_at=(28 * U, 36 * U))
r = Row(m, 62, 44)
r.R("5.1k", "USB_CC1", "GND"); r.R("5.1k", "USB_CC2", "GND"); r.C("1u 16V", "VBUS_MCU", fp="0603")
part(m, "Power_Protection", "USBLC6-2SC6", "U503", "USBLC6-2SC6", 76, 74,
     {1: "USB_DP", 6: "USB_DP", 3: "USB_DM", 4: "USB_DM", 5: "VBUS_MCU", 2: "GND"}, flatten_from="USBLC6-2P6",
     ref_at=(80 * U, 66 * U), value_at=(80 * U, 82 * U))

m.text("SWD: 10-pin Cortex debug header (1.27 mm)", 10, 100, 1.5)
part(m, "Connector", "Conn_ARM_JTAG_SWD_10", "J5", "SWD", 34, 122,
     {1: "+3V3", 2: "SWDIO", 3: "GND", 4: "SWCLK", 5: "GND", 6: "SWO", 7: None, 8: None, 9: "GND", 10: "NRST"},
     fp="Connector_PinHeader_1.27mm:PinHeader_2x05_P1.27mm_Vertical_SMD",
     ref_at=(26 * U, 108 * U), value_at=(38 * U, 108 * U))

m.text("RESET, BOOT (hold while resetting: USB DFU)", 10, 148, 1.5)
part(m, "Switch", "SW_Push", "SW501", "RESET", 26, 160, {1: "NRST", 2: "GND"},
     fp="Button_Switch_SMD:SW_SPST_B3U-1000P", ref_at=(24 * U, 156 * U), value_at=(24 * U, 164 * U))
part(m, "Switch", "SW_Push", "SW502", "BOOT", 26, 180, {1: "+3V3", 2: "BOOT0"},
     fp="Button_Switch_SMD:SW_SPST_B3U-1000P", ref_at=(24 * U, 176 * U), value_at=(24 * U, 184 * U))
r = Row(m, 56, 164)
r.C("100n", "NRST"); r.R("10k", "BOOT0", "GND")

# =================================================================== write ===
for sh in SHEETS:
    (OUT / sh.filename).write_text(sh.emit(), encoding="utf-8")
(OUT / "revf.kicad_sym").write_text(
    '(kicad_symbol_lib (version 20241209) (generator "gen_sch") (generator_version "9.0")\n'
    + "\n".join(CUSTOM[k].replace('(symbol "revf:', '(symbol "') for k in sorted(CUSTOM)) + "\n)\n", encoding="utf-8")
(OUT / "sym-lib-table").write_text(
    '(sym_lib_table\n  (version 7)\n  (lib (name "revf")(type "KiCad")'
    '(uri "${KIPRJMOD}/revf.kicad_sym")(options "")(descr "rev F main board parts"))\n)\n', encoding="utf-8")
if not (OUT / f"{PROJ}.kicad_pro").exists():
    (OUT / f"{PROJ}.kicad_pro").write_text(
        '{\n  "meta": { "filename": "rev_f.kicad_pro", "version": 3 },\n'
        '  "board": { "design_settings": {}, "layer_presets": [], "viewports": [] },\n'
        '  "boards": [], "libraries": { "pinned_footprint_libs": [], "pinned_symbol_libs": [] },\n'
        '  "sheets": [], "text_variables": {}\n}\n', encoding="utf-8")
print("wrote", ", ".join(sh.filename for sh in SHEETS))

# ================================================================== verify ===
def verify():
    net_file = OUT / f"{PROJ}.net"
    r = subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr",
                        "-o", str(net_file), str(OUT / f"{PROJ}.kicad_sch")], capture_output=True, text=True)
    if r.returncode != 0:
        print("NETLIST EXPORT FAILED:\n", r.stdout, r.stderr)
        sys.exit(1)
    text = net_file.read_text(encoding="utf-8")
    blob = text[text.find("(nets"):]
    node_net, net_nodes, pos = {}, {}, 0
    while True:
        idx = blob.find("(net ", pos)
        if idx < 0:
            break
        block = _extract_sexpr(blob[idx:], "(net ")
        pos = idx + len(block)
        name = re.search(r'\(name "([^"]+)"\)', block).group(1).rsplit("/", 1)[-1]
        for node in re.finditer(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"\)', block):
            node_net[(node.group(1), node.group(2))] = name
            net_nodes.setdefault(name, set()).add((node.group(1), node.group(2)))
    errors = []
    # 1. every placed pin is on the net it was given, nothing else exists, nothing is merged
    for key, net in INTENT.items():
        actual = node_net.get(key)
        if net is None:
            if actual is not None and not actual.startswith("unconnected-"):
                errors.append(f"{key}: expected no connection, is on {actual}")
        elif actual != net:
            errors.append(f"{key}: on {actual}, expected {net}")
    for key in node_net:
        if key not in INTENT:
            errors.append(f"{key}: in the netlist but never declared")
    for net, nodes in net_nodes.items():
        if not net.startswith("unconnected-") and len(nodes) < 2:
            errors.append(f"net {net} has a single pin {sorted(nodes)}")

    # 2. hand-written checks, independent of the placement tables above
    def expect(net, *nodes):
        for ref, pin in nodes:
            actual = node_net.get((ref, str(pin)))
            if actual != net:
                errors.append(f"[hand] {ref}.{pin}: on {actual}, expected {net}")
    def count(net, n):
        if len(net_nodes.get(net, ())) != n:
            errors.append(f"[hand] net {net}: {len(net_nodes.get(net, ()))} pins, expected {n}")
    # XT30 path: plug + -> fuse -> FET source / LM74700 anode; FET drain / cathode -> VIN_OR
    expect("XT_RAW", ("J1", 2), ("F101", 1)); expect("GND", ("J1", 1))
    expect("XT_F", ("F101", 2), ("Q101", 1), ("Q101", 2), ("Q101", 3), ("U101", 6), ("U101", 3))
    expect("XT_GATE", ("Q101", 4), ("U101", 5)); expect("VIN_OR", ("Q101", 5), ("U101", 4), ("U103", 6))
    expect("XT_VCAP", ("U101", 1)); expect("GND", ("U101", 2))
    # USB PD path
    expect("VBUS_PD", ("J2", "A4"), ("J2", "B9"), ("U103", 5)); expect("PD_VDD", ("U102", 1))
    expect("PD_CC1", ("J2", "A5"), ("U102", 4)); expect("PD_CC2", ("J2", "B5"), ("U102", 5))
    expect("PD_DP", ("J2", "A6"), ("U102", 2)); expect("PD_DM", ("J2", "A7"), ("U102", 3))
    expect("TOF1_SDA", ("U104", 4), ("U501", 62)); expect("TOF1_SCL", ("U104", 5), ("U501", 51)); expect("PD_SDA", ("U102", 6)); expect("PD_SCL", ("U102", 7))
    expect("GND", ("U102", 11), ("U103", 8), ("U104", 7), ("U104", 1), ("U104", 2))
    expect("VIN_OR", ("U104", 10)); expect("VIN", ("U104", 9), ("U104", 8))
    expect("IMON_USB", ("U501", 26))
    # bucks: VIN pin 8, SW 6, BOOT 7, FB 2, EN 1, grounds 3 and 9
    for k, (sfx, rail) in enumerate((("A", "+5V_SA"), ("B", "+5V_SB"), ("P", "+5V_P"))):
        un = f"U20{k + 1}"
        expect("VIN", (un, 8)); expect("GND", (un, 3), (un, 9)); expect(f"SW_{sfx}", (un, 6)); expect(f"BST_{sfx}", (un, 7))
        expect(f"FB_{sfx}", (un, 2)); expect("EN_P" if sfx == "P" else "SRV_EN", (un, 1))
        count(f"SW_{sfx}", 3); count(f"FB_{sfx}", 4); count(f"BST_{sfx}", 2)
    expect("SRV_EN", ("Q201", 3), ("SW201", 2)); expect("SRV_OFF", ("Q201", 1), ("U501", 11)); expect("GND", ("Q201", 2), ("SW201", 1))
    expect("SRV_PG", ("U201", 4), ("U202", 4), ("U501", 3))
    expect("V3_IN", ("U204", 4), ("U204", 1)); expect("SW_3V3", ("U204", 3)); expect("FB_3V3", ("U204", 5)); expect("GND", ("U204", 2))
    # legs: eFuse IN 5 from the right rail, OUT 6 to the right connector pin 2, data to the right bus
    for n, rail, bus, mpin in ((1, "+5V_SA", "A", 12), (2, "+5V_SA", "A", 8), (3, "+5V_SB", "B", 9),
                               (4, "+5V_SB", "B", 10)):
        expect(rail, (f"U30{n}", 5)); expect(f"+5V_L{n}", (f"U30{n}", 6), (f"J1{n}", 2)); expect("GND", (f"J1{n}", 1), (f"U30{n}", 8), (f"U30{n}", 2))
        expect(f"DXL{bus}_DATA", (f"J1{n}", 3)); expect(f"IMON_L{n}", ("U501", mpin)); expect("LEG_FLT", (f"U30{n}", 4))
        count(f"+5V_L{n}", 3); count(f"LEG_EN{n}", 3)
        expect(f"LEG_EN{n}", (f"U30{n}", 1), ("U501", {1: 59, 2: 60, 3: 35, 4: 37}[n]))
    expect("+5V_SA", ("U305", 5)); expect("+5V_T", ("U305", 6)); expect("TOOL_EN", ("U305", 1), ("U501", 41)); expect("LEG_FLT", ("U501", 2))
    for bus, un, tx, rx, de in (("A", "U307", 14, 17, 13), ("B", "U308", 30, 33, 36)):
        expect(f"DXL{bus}_DATA", (un, 2), (un, 3)); expect(f"DXL{bus}_DE", (un, 1), (un, 7), ("U501", de))
        expect(f"DXL{bus}_TX", (un, 5), ("U501", tx)); expect(f"DXL{bus}_RX", (un, 6), ("U501", rx))
        expect("+3V3", (un, 8)); expect("GND", (un, 4))
    count("DXLA_DATA", 6); count("DXLB_DATA", 6)
    # hobby servos
    for n, jref, mp, ap in ((1, "J21", 38, 24), (2, "J22", 39, 25), (3, "J23", 40, 34)):
        expect("+5V_T", (f"U40{n}", 3)); expect(f"+5V_T{n}", (f"U40{n}", 4), (jref, 2)); expect("GND", (jref, 3), (f"U40{n}", 2))
        expect(f"SPWM{n}", (jref, 1)); expect(f"PWM{n}", ("U501", mp), ("U404", {1: 2, 2: 5, 3: 9}[n]))
        expect(f"PWM{n}_5V", ("U404", {1: 3, 2: 6, 3: 8}[n])); count(f"PWM{n}_5V", 2); count(f"SPWM{n}", 2); expect(f"IS_T{n}", ("U501", ap)); expect("+3V3", (f"U40{n}", 5))
    expect("+5V_T", ("U404", 14)); expect("GND", *[("U404", q) for q in (1, 4, 7, 10, 12, 13)])
    expect("TOOL_ID_IN", ("J23", 4)); expect("TOOL_ID", ("U501", 23))
    # lights, buzzer, Pi, ToF
    for n in (1, 2):
        expect(f"LIGHT{n}_5V", (f"J2{3 + n}", 1)); expect(f"LED{n}_D", (f"J2{3 + n}", 2), (f"Q40{n}", 3)); expect("GND", (f"Q40{n}", 2))
    # Pi socket: numbers are the Raspberry Pi header's own
    expect("+5V_P", ("J31", 2), ("J31", 4)); expect("GND", *[("J31", q) for q in (6, 9, 14, 20, 25, 30, 34, 39)])
    for q in (1, 17):                       # the Pi's own 3.3 V must stay unconnected
        if not node_net.get(("J31", str(q)), "unconnected-").startswith("unconnected-"): errors.append(f"[hand] J31.{q} (Pi 3V3) is connected")
    expect("PI1_RXC", ("J31", 8)); expect("PI1_TXC", ("J31", 10)); expect("PI1_SDC", ("J31", 11)); expect("PI_RST_G", ("J31", 13), ("Q403", 1)); expect("PI_BOOT", ("J31", 15))
    expect("PI1_TX", ("U501", 52)); expect("PI1_RX", ("U501", 53)); expect("PI1_SD", ("U501", 55)); expect("NRST", ("Q403", 3)); expect("GND", ("Q403", 2))
    for n, scl, sda in ((1, 51, 62), (2, 43, 42)):
        expect("GND", (f"J4{n}", 1)); expect("+3V3", (f"J4{n}", 2))
        expect(f"TOF{n}_SDA", (f"J4{n}", 3), ("U501", sda)); expect(f"TOF{n}_SCL", (f"J4{n}", 4), ("U501", scl))
    # MCU
    expect("+3V3", *[("U501", q) for q in (1, 16, 32, 48, 64)]); expect("GND", *[("U501", q) for q in (15, 27, 31, 47, 63)])
    expect("VDDA", ("U501", 28), ("U501", 29)); expect("USB_DM", ("U501", 45), ("J3", "A7")); expect("USB_DP", ("U501", 46), ("J3", "A6"))
    expect("SWDIO", ("U501", 49), ("J5", 2)); expect("SWCLK", ("U501", 50), ("J5", 4)); expect("NRST", ("U501", 7), ("J5", 10), ("SW501", 1))
    expect("BOOT0", ("U501", 61), ("SW502", 2)); expect("HSE_IN", ("U501", 5), ("Y501", 1)); expect("HSE_OUT", ("U501", 6), ("Y501", 3))
    expect("IMU_CS", ("U501", 18), ("U502", 12)); expect("IMU_SCK", ("U501", 19), ("U502", 13))
    expect("IMU_MOSI", ("U501", 21), ("U502", 14)); expect("IMU_MISO", ("U501", 20), ("U502", 1)); expect("IMU_INT1", ("U501", 22), ("U502", 4))
    expect("VBUS_MCU", ("J3", "A4"), ("U503", 5))
    if errors:
        print(f"VERIFY: {len(errors)} connectivity errors")
        for e in errors[:60]:
            print("  -", e)
        sys.exit(1)
    print(f"VERIFY: all {len(INTENT)} declared pins match the netlist ({len(net_nodes)} nets) and the hand-written checks pass")

verify()
r = subprocess.run(["kicad-cli", "sch", "erc", "--severity-all", "-o", str(OUT / "erc.rpt"),
                    str(OUT / f"{PROJ}.kicad_sch")], capture_output=True, text=True)
erc = (OUT / "erc.rpt").read_text()
nviol = len(re.findall(r"^\[", erc, re.M))
print("ERC:", nviol, "violations")
if nviol:
    print(erc[:3000])
    sys.exit(1)

# ============================================================ BOM and area ===
# JLCPCB part numbers and stock read from the JLCPCB parts search on 2026-12-24; stock changes, recheck before ordering.
LCSC = {"TPS56A37RPAR": "C22392669", "TPS259470ARPWR": "C3662799", "HUSB238_002DD": "C7471904", "LM74700QDBVRQ1": "C2941042",
        "SN74LVC2G241DCUR": "C10430", "INA226": "C49851", "INA180A2IDBVR": "C192764", "TLV62569DBVR": "C141836", "74HCT125PW": "C131316",
        "STM32G474RBT6": "C529413", "ICM-42670-P": "C3288646", "USBLC6-2SC6": "C7519", "2N7002": "C8545", "AO3400A": "C20917",
        "40V <4mR": "C534294", "3.3uH 10A": "C408464", "15A": "C44480", "XT30PW-M": "C431092", "3m 2W": "C154669", "220u 10V": "C970694", "0R": "C17168",
        "22u 35V": "C6120016", "22u 25V": "C52306", "50m 1%": "C127691", "SMBJ24CA": "C78416", "SMBJ20A": "C151922", "PESD5V0S1BA": "C19224",
        "100u 35V": "C350012", "47u 35V": "C7469958", "PI ZERO 2 W": "C25503128", "LIGHT 1": "C131337", "LIGHT 2": "C131337", "TOF 1": "C160390", "TOF 2": "C160390",
        "RESET": "C231329", "BOOT": "C231329", "LEGS OFF-ON": "C431540", "USB-C PD IN": "C5184243", "USB-C MCU": "C5184243", "2.2uH 2A": "C3151182",
        "LEG 1 BUS A": "C263754", "LEG 2 BUS A": "C263754", "LEG 3 BUS B": "C263754", "LEG 4 BUS B": "C263754",
        # read from the JLCPCB library 2026-12-24 (stock, value, voltage, package)
        "1.1k": "C25860", "100R": "C25076", "100k": "C25741", "10R": "C25077", "10k": "C25744", "12k": "C25752", "1k": "C11702", "2.2k": "C25879", "22.6k": "C26960", "220R": "C25091", "30k": "C25776", "330R": "C25104", "33k": "C25779", "4.7k": "C25900", "453k": "C27009", "470k": "C2906871", "5.1k": "C25905", "5.9k": "C273691", "52.3k": "C26982", "53.6k": "C53398", "665R": "C25129", "68k": "C2909379", "75k": "C137935", "953R": "C2076894", "100n": "C1525", "100n 50V": "C14663", "10n": "C15195", "10p": "C32949", "10u 16V": "C15850", "150p": "C106998", "1u": "C15849", "1u 16V": "C15849", "1u 50V": "C15849", "2.2n": "C106861", "2.2u": "C23630", "22n": "C1532", "22u 10V": "C45783", "3.3n": "C107028", "3.3n 50V": "C107028", "4.7u": "C19666", "47n": "C272875", "6.8p": "C189470", "600R@100M": "C1002", "B5819W": "C2943878", "PTC 0.75A": "C269118", "16MHz": "C880097", "SWD": "C41376037", "CLAW 1": "C49257", "CLAW 2": "C49257", "NOSE TOOL": "C55629811", "green": "C125098", "red": "C2286"}
AREA = [  # (footprint pattern, mm2 of board taken incl. courtyard, height mm) - estimates for the size study only
    (r"R_0402|C_0402", 1.9, 0.5), (r"_0603_", 4.4, 0.9), (r"_0805_", 6.5, 1.3), (r"_1206_", 10.5, 1.7),
    (r"_1210_", 14, 2.7), (r"R_2512", 28, 0.7), (r"CP_Elec_6.3x7.7", 53, 8.3), (r"CP_Elec_6.3x5.4", 53, 5.8), (r"D_SOD-123", 10, 1.2),
    (r"D_SOD-323", 5.8, 1.0), (r"D_SMB", 27.5, 2.4), (r"SOT-23-[56]", 12, 1.3), (r"SOT-23$", 10, 1.1),
    (r"VSSOP-8", 12, 0.9), (r"VSSOP-10", 19, 1.1), (r"RPW_QFN-10", 6.3, 0.8), (r"RPA_VQFN", 12.3, 1.0),
    (r"DFN-10", 12.3, 0.8), (r"LQFP-64", 160, 1.6), (r"TDSON-8", 39, 1.1), (r"FXL0650", 60, 5.0), (r"PinSocket_2x20", 270, 8.5), (r"BM04B", 28, 4.3), (r"B2B-PH", 40, 6.0),
    (r"XAL4020", 20, 2.1), (r"USB_C_Receptacle", 71, 3.3), (r"XT30PW", 135, 5.3), (r"JST_EH_S3B", 101, 4.0), (r"TSSOP-14", 42, 1.2), (r"Fuse_1206", 10.5, 1.2),
    (r"JST_GH_SM07B", 72, 4.3), (r"JST_SH_SM04B", 27, 3.0), (r"JST_PH_S2B", 59, 4.8), (r"PinHeader_1x03", 30, 8.5),
    (r"PinHeader_1x04_P2.54mm_H", 137, 2.6), (r"PinHeader_1x04_P2.54mm_V", 39.5, 0), (r"PinHeader_2x05_P1.27", 38, 4.5),
    (r"B3U-1000P", 14, 1.6), (r"MSK12C02", 40, 1.4), (r"Crystal_SMD_3225", 11.4, 0.8), (r"LGA-14", 10.5, 0.8),
    (r"Buzzer_MLT", 72, 3.0), (r"NANO2", 26, 2.7), (r"L_0603", 4.4, 0.9),
]
total, tall, rows = 0.0, [], []
for sheet, ref, val, fp in PARTS:
    if ref.startswith("#"):
        continue
    hit = next(((a, h) for pat, a, h in AREA if re.search(pat, fp)), None)
    assert hit, (ref, fp)
    total += hit[0]
    if hit[1] > 4:
        tall.append((ref, hit[1]))
    lib, _, name = fp.partition(":")
    exists = lib == "revf" or (FPDIR / f"{lib}.pretty" / f"{name}.kicad_mod").exists()
    assert exists, (ref, fp)
    rows.append((ref, val, fp, LCSC.get(val, ""), sheet.replace(".kicad_sch", ""), hit[0]))
rows.sort(key=lambda t: (re.sub(r"\d", "", t[0]), int(re.sub(r"\D", "", t[0]) or 0)))
with open(OUT / "bom.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["Ref", "Value", "Footprint", "LCSC (JLCPCB library 2026-12-24)", "Sheet", "Area estimate mm2"])
    w.writerows(rows)
todo = sorted({fp for _s, _r, _v, fp in PARTS if fp.startswith("revf:") and not (OUT / "revf.pretty" / (fp[5:] + ".kicad_mod")).exists()})
print(f"PARTS: {len(rows)}; footprint area incl. courtyards about {total:.0f} mm2; footprints still to draw: {todo}")
print("taller than 4 mm:", ", ".join(f"{r} {h}" for r, h in tall))

if "pdf" in sys.argv[1:]:
    subprocess.run(["kicad-cli", "sch", "export", "pdf", "-o", str(OUT / f"{PROJ}.pdf"),
                    str(OUT / f"{PROJ}.kicad_sch")], check=True, capture_output=True)
    (OUT / "pages").mkdir(exist_ok=True)
    subprocess.run(["pdftoppm", "-png", "-r", "110", str(OUT / f"{PROJ}.pdf"), str(OUT / "pages" / "page")], check=True)
    print("wrote rev_f.pdf and pages/")
