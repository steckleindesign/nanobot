#!/usr/bin/env python3
"""Generate the nanobot SENSOR DECK schematic (KiCad 9): deck.kicad_sch.

The deck is a second board that stands on four pillars above the main board (rev E). It carries
the Raspberry Pi Zero 2 W (on a 2x20 socket, Pi face-up with its header soldered underneath),
the 360-degree lidar (LDROBOT LD19 / STL-19P / STL-27L), a 5 V regulator for both, Qwiic sockets
and a jumper header. It connects to the main board with a 20-way 1.27 mm ribbon (signals, J4 here
= J9 on the main board, pin for pin) and a 2-pin JST PH lead (12 V, J1 here = J17 there).

Usage:  python3 gen_sch.py          # generate + verify + ERC
"""
import re
import subprocess
import sys
import uuid
from pathlib import Path

SYMDIR = Path("/usr/share/kicad/symbols")
OUT = Path(__file__).resolve().parent
U = 1.27  # schematic grid unit, mm
PROJ = "deck"
DATE = "2026-11-14"

ROOT_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-deck-root"))
BUCKS_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-deck-bucks"))
DIST_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-deck-dist"))
SHEETSYM_BUCKS = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-deck-sheetsym-bucks"))
SHEETSYM_DIST = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-deck-sheetsym-dist"))
MCU_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-deck-mcu"))
SHEETSYM_MCU = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-deck-sheetsym-mcu"))
IO_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-deck-io"))
SHEETSYM_IO = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-deck-sheetsym-io"))

_uuid_seq = 0
def uid():
    global _uuid_seq
    _uuid_seq += 1
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"nanobot-deck-item-{_uuid_seq}"))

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
            f'(title_block (title "{self.title}") (date "{DATE}") (rev "A")'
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


# ============================================================= the sheet ===
ROOT_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-deck-root"))
sh = Sheet("deck.kicad_sch", ROOT_UUID, f"/{ROOT_UUID}", "Nanobot sensor deck - Raspberry Pi, lidar, 5 V supply, expansion")
sh.text("NANOBOT SENSOR DECK REV A", 16, 14, 3.0)
sh.text("Stands on four M2.5 pillars above the main board (rev E). Ribbon J4 = main board J9, pin for pin. Power J1 = main board J17.", 16, 18)

# --- 5 V supply ---------------------------------------------------------------
sh.text("5 V / 2 A buck from the 12 V feed (AP63205: fixed 5.0 V) - Raspberry Pi, lidar, expansion header", 14, 26, 1.5)
j1 = sh.place("Connector_Generic", "Conn_01x02", "J1", "12V IN", "22", "36",
              fp="Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical",
              ref_at=(24 * U, 32 * U), value_at=(24 * U, 40 * U))
sh.g(j1, 1, "VIN12")
sh.gnd(j1, 2, 8)
u1 = sh.place("Regulator_Switching", "AP63205WU", "U1", "AP63205WU", "70", "36",
              flatten_from="AP63200WU",
              ref_at=(64 * U, 29 * U), value_at=(70 * U, 29 * U))
sh.g(u1, 3, "VIN12")                    # IN
sh.g(u1, 2, "VIN12", 12)                # EN tied to IN: always on
sh.gnd(u1, 4)
sh.g(u1, 5, "SW")
sh.g(u1, 6, "BST", 14)
sh.g(u1, 1, "+5V", 28)                  # FB senses the output (fixed-voltage version)
cap(sh, "C1", "10uF", 40, 54, "VIN12", fp="Capacitor_SMD:C_1206_3216Metric")
cap(sh, "C2", "22uF", 52, 54, "+5V", fp="Capacitor_SMD:C_0805_2012Metric")
cap(sh, "C3", "22uF", 64, 54, "+5V", fp="Capacitor_SMD:C_0805_2012Metric")
cap(sh, "C5", "47u 16V", 76, 54, "+5V", fp="Capacitor_SMD:C_1210_3225Metric")
c4 = sh.place("Device", "C", "C4", "100nF", "90", "46", rot=90,
              fp="Capacitor_SMD:C_0603_1608Metric",
              ref_at=(88 * U, 43 * U), value_at=(88 * U, 49 * U))
sh.g(c4, 1, "BST")
sh.g(c4, 2, "SW")
l1 = sh.place("Device", "L", "L1", "4.7uH 3A", "108", "54", rot=90,
              fp="Inductor_SMD:L_Sunlord_SWPA5040S",
              ref_at=(104 * U, 51 * U), value_at=(104 * U, 57 * U))
sh.g(l1, 1, "SW")
sh.g(l1, 2, "+5V")
r1 = sh.place("Device", "R", "R1", "1k", "124", "36",
              fp="Resistor_SMD:R_0603_1608Metric",
              ref_at=(126 * U, 34 * U), value_at=(126 * U, 36 * U))
sh.g(r1, 1, "+5V")
d1 = sh.place("Device", "LED", "D1", "green", "124", "46", rot=90,
              fp="LED_SMD:LED_0805_2012Metric",
              ref_at=(126 * U, 44 * U), value_at=(126 * U, 46 * U))
sh.wire(*r1.pin_pos(2), *d1.pin_pos(2))
sh.gnd(d1, 1)
sh.flag_island(20, 62, "VIN12")
sh.flag_island(40, 62, "GND")

# --- Raspberry Pi socket ----------------------------------------------------------
# Socket pad numbers = Raspberry Pi 40-pin header numbers (the Pi sits face-up, its header
# soldered on the underside, so the pins come straight down into the socket).
PI = {1: "3V3_PI", 2: "+5V", 3: "PI_SDA", 4: "+5V", 5: "PI_SCL", 6: "GND", 8: "LINK_RX", 9: "GND",
      10: "PI_RXD", 12: "PI_GPIO18", 14: "GND", 17: "3V3_PI", 18: "PI_GPIO24", 19: "PI_MOSI", 20: "GND",
      21: "PI_MISO", 22: "PI_GPIO25", 23: "PI_SCLK", 24: "PI_CE0", 25: "GND", 30: "GND", 34: "GND", 39: "GND"}
sh.text("RASPBERRY PI ZERO 2 W - 2x20 socket; socket pin numbers = Pi header pin numbers", 150, 26, 1.5)
j2 = sh.place("Connector_Generic", "Conn_02x20_Odd_Even", "J2", "RASPBERRY PI", "200", "70",
              fp="Connector_PinHeader_2.54mm:PinHeader_2x20_P2.54mm_Vertical",   # pin-header pattern on purpose: the
              # KiCad socket footprint is mirrored for a board plugged in face-down; here the Pi is face-up. The part fitted is a 2x20 SOCKET.
              ref_at=(198 * U, 42 * U), value_at=(198 * U, 98 * U))
_gl = 16
for _pin in range(1, 41):
    _n = PI.get(_pin)
    if _n is None:
        sh.nc(j2, _pin)
    elif _n == "GND":
        sh.gnd(j2, _pin, _gl)
        _gl += 3
    else:
        sh.g(j2, _pin, _n)
sh.text("8 = Pi TXD -> MCU (USART3_RX)   10 = Pi RXD <- lidar data (through JP1)   3, 5 = Pi I2C -> Qwiic J5", 150, 104)
sh.text("19, 21, 23, 24 = Pi SPI0 and 12, 18, 22 = GPIO18/24/25: on the jumper header J6 beside the MCU pins", 150, 107)

# --- ribbon to the main board --------------------------------------------------------
RIB = {1: "LIDAR_TX", 3: "QW2_SCL", 5: "QW2_SDA", 7: "X_PG4", 9: "X_PG3", 11: "X_PG2", 13: None, 15: None,
       17: None, 19: "X_PD8", 2: "LIDAR_PWM", 4: "LINK_TX", 6: "LINK_RX", 8: "X_PC12", 10: "+3V3", 12: "GND",
       14: None, 16: None, 18: "GND", 20: "GND"}
sh.text("RIBBON TO THE MAIN BOARD - 2x10 1.27 mm, same pin numbers as main board J9", 14, 76, 1.5)
j4 = sh.place("Connector_Generic", "Conn_02x10_Odd_Even", "J4", "MAIN BOARD", "50", "100",
              fp="Connector_PinHeader_1.27mm:PinHeader_2x10_P1.27mm_Vertical_SMD",
              ref_at=(48 * U, 84 * U), value_at=(48 * U, 116 * U))
_gl = 10
for _pin in range(1, 21):
    _n = RIB[_pin]
    if _n is None:
        sh.nc(j4, _pin)
    elif _n == "GND":
        sh.gnd(j4, _pin, _gl)
        _gl += 3
    else:
        sh.g(j4, _pin, _n)

# --- lidar -----------------------------------------------------------------------------
sh.text("LIDAR - LDROBOT LD19 / STL-19P / STL-27L, JST ZH 1.5 mm 4-pin: 1 = Tx  2 = PWM  3 = GND  4 = 5 V", 14, 126, 1.5)
j3 = sh.place("Connector_Generic", "Conn_01x04", "J3", "LIDAR", "30", "140",
              fp="Connector_JST:JST_ZH_B4B-ZR_1x04_P1.50mm_Vertical",
              ref_at=(32 * U, 134 * U), value_at=(32 * U, 148 * U))
sh.g(j3, 1, "LIDAR_TX")
sh.g(j3, 2, "LIDAR_PWM")
sh.gnd(j3, 3, 14)
sh.g(j3, 4, "+5V")
jp1 = sh.place("Jumper", "SolderJumper_2_Bridged", "JP1", "LIDAR->PI", "70", "140",
               fp="Jumper:SolderJumper-2_P1.3mm_Bridged_RoundedPad1.0x1.5mm",
               ref_at=(66 * U, 136 * U), value_at=(66 * U, 144 * U))
sh.g(jp1, 1, "LIDAR_TX")
sh.g(jp1, 2, "PI_RXD")
sh.text("JP1 is closed as made: the lidar's data goes to the Pi's serial input (and to the MCU through the ribbon).", 14, 152)
sh.text("Cut JP1 to free the Pi's serial input, e.g. for the MCU's LINK_TX on J6.", 14, 155)

# --- Qwiic sockets -------------------------------------------------------------------------
sh.text("QWIIC - J5 on the Raspberry Pi's I2C;  J7, J8 on the MCU's I2C2 (pull-ups are on the main board)", 14, 166, 1.5)
for k, (ref, v33, sda, scl, val) in enumerate((("J5", "3V3_PI", "PI_SDA", "PI_SCL", "I2C (Pi)"),
                                             ("J7", "+3V3", "QW2_SDA", "QW2_SCL", "I2C (MCU)"),
                                             ("J8", "+3V3", "QW2_SDA", "QW2_SCL", "I2C (MCU)"))):
    jq = sh.place("Connector_Generic_MountingPin", "Conn_01x04_MountingPin", ref, val,
                  str(30 + 50 * k), "182", fp="Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal",
                  ref_at=((32 + 50 * k) * U, 176 * U), value_at=((32 + 50 * k) * U, 190 * U))
    sh.gnd(jq, 1, 14)
    sh.g(jq, 2, v33)
    sh.g(jq, 3, sda)
    sh.g(jq, 4, scl)
    sh.gnd(jq, "MP")

# --- jumper header ----------------------------------------------------------------------------
EXPH = {1: "+3V3", 2: "+5V", 3: "GND", 4: "GND", 5: "X_PG2", 6: "PI_SCLK", 7: "X_PG3", 8: "PI_MISO",
        9: "X_PG4", 10: "PI_MOSI", 11: "X_PD8", 12: "PI_CE0", 13: "X_PC12", 14: "PI_GPIO25",
        15: "LINK_TX", 16: "PI_GPIO24", 17: "LIDAR_PWM", 18: "PI_GPIO18", 19: "GND", 20: "GND"}
sh.text("JUMPER HEADER J6 (2x10, 2.54 mm): odd pins = MCU side, even pins = Raspberry Pi side", 250, 126, 1.5)
j6 = sh.place("Connector_Generic", "Conn_02x10_Odd_Even", "J6", "EXPANSION", "290", "152",
              fp="Connector_PinHeader_2.54mm:PinHeader_2x10_P2.54mm_Vertical",
              ref_at=(288 * U, 136 * U), value_at=(288 * U, 168 * U))
_gl = 10
for _pin in range(1, 21):
    _n = EXPH[_pin]
    if _n == "GND":
        sh.gnd(j6, _pin, _gl)
        _gl += 3
    else:
        sh.g(j6, _pin, _n)
sh.text("A jumper cap across 5-6, 7-8, 9-10 and 11-12 links the MCU's SPI1 (PG2 SCK, PG3 MISO, PG4 MOSI, PD8 as select)", 250, 174)
sh.text("to the Pi's SPI0. Left open, every pin is free for jumper wires. All signals are 3.3 V.", 250, 177)
sh.text("1 = +3V3 from the main board   2 = +5 V   3, 4, 19, 20 = GND", 250, 180)

# =================================================================== write ===
sh.extra.append('(sheet_instances (path "/" (page "1")))')
(OUT / "deck.kicad_sch").write_text(sh.emit(), encoding="utf-8")
if not (OUT / "deck.kicad_pcb").exists():
    (OUT / "deck.kicad_pcb").write_text(
        '(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n)', encoding="utf-8")
if not (OUT / "deck.kicad_pro").exists():
    (OUT / "deck.kicad_pro").write_text(
        '{\n  "meta": { "filename": "deck.kicad_pro", "version": 3 },\n'
        '  "board": { "design_settings": {}, "layer_presets": [], "viewports": [] },\n'
        '  "boards": [], "libraries": { "pinned_footprint_libs": [], "pinned_symbol_libs": [] },\n'
        '  "sheets": [], "text_variables": {}\n}\n', encoding="utf-8")
print("wrote deck.kicad_sch")

# ================================================================== verify ===
def verify():
    net_file = OUT / "deck.net"
    r = subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr",
                        "-o", str(net_file), str(OUT / "deck.kicad_sch")], capture_output=True, text=True)
    if r.returncode != 0:
        print("NETLIST EXPORT FAILED:\n", r.stdout, r.stderr)
        sys.exit(1)
    text = net_file.read_text(encoding="utf-8")
    blob = text[text.find("(nets"):]
    node_net, pos = {}, 0
    while True:
        idx = blob.find("(net ", pos)
        if idx < 0:
            break
        block = _extract_sexpr(blob[idx:], "(net ")
        pos = idx + len(block)
        name = re.search(r'\(name "([^"]+)"\)', block).group(1)
        for node in re.finditer(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"\)', block):
            node_net[(node.group(1), node.group(2))] = name.rsplit("/", 1)[-1]
    errors = []
    def expect(net, *nodes):
        for ref, pin in nodes:
            actual = node_net.get((ref, str(pin)))
            if net is None:
                if actual is not None and not actual.startswith("unconnected-"):
                    errors.append(f"{ref}.{pin}: expected no connection, is on {actual}")
            elif actual != net:
                errors.append(f"{ref}.{pin}: on {actual}, expected {net}")
    for pin in range(1, 41):
        expect(PI.get(pin), ("J2", pin))
    for pin in range(1, 21):
        expect(RIB[pin], ("J4", pin))
        expect(EXPH[pin], ("J6", pin))
    expect("VIN12", ("J1", 1), ("U1", 3), ("U1", 2), ("C1", 1))
    expect("SW", ("U1", 5), ("C4", 2), ("L1", 1)); expect("BST", ("U1", 6), ("C4", 1))
    expect("+5V", ("U1", 1), ("L1", 2), ("C2", 1), ("C3", 1), ("C5", 1), ("R1", 1), ("J3", 4))
    expect("LIDAR_TX", ("J3", 1), ("JP1", 1)); expect("PI_RXD", ("JP1", 2)); expect("LIDAR_PWM", ("J3", 2))
    expect("3V3_PI", ("J5", 2)); expect("PI_SDA", ("J5", 3)); expect("PI_SCL", ("J5", 4))
    for ref in ("J7", "J8"):
        expect("+3V3", (ref, 2)); expect("QW2_SDA", (ref, 3)); expect("QW2_SCL", (ref, 4))
    expect("GND", ("J1", 2), ("U1", 4), ("C1", 2), ("C2", 2), ("C3", 2), ("C5", 2), ("D1", 1), ("J3", 3),
           ("J5", 1), ("J5", "MP"), ("J7", 1), ("J7", "MP"), ("J8", 1), ("J8", "MP"))
    if errors:
        print(f"VERIFY: {len(errors)} connectivity errors")
        for e in errors[:40]:
            print("  -", e)
        sys.exit(1)
    print(f"VERIFY: all pin-level connectivity checks passed ({len(node_net)} nodes, {len(set(node_net.values()))} nets)")

verify()
