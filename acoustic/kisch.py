"""KiCad 9 schematic-writing helpers for the acoustic array board.

Copied from ../hardware/rev_d/gen_pdb.py (the Nanobot main board generator) and extended with multi-unit
symbols. See that file and the notes in it for the rules these helpers encode: wires split at
every tee, every coordinate on the 1.27 mm grid, derived symbols flattened.
"""
import math
import re
import uuid
from pathlib import Path

SYMDIR = Path("/usr/share/kicad/symbols")
U = 1.27  # schematic grid unit, mm
PROJ = "acoustic"
DATE = "2026-11-21"
REV = "A"
COMPANY = "nanobot"
ROOT_UUID = str(uuid.uuid5(uuid.NAMESPACE_URL, "nanobot-acoustic-root"))

_uuid_seq = 0
def uid():
    global _uuid_seq
    _uuid_seq += 1
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"nanobot-acoustic-item-{_uuid_seq}"))

def named_uuid(name):
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"nanobot-acoustic-{name}"))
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
        self.unit_pins = {}  # unit -> [pin numbers]; filled for multi-unit custom symbols
        for um in re.finditer(r'\(symbol "[^"]*_(\d+)_1"', text):
            blk = _extract_sexpr(text[um.start():], "(symbol ")
            self.unit_pins[int(um.group(1))] = re.findall(r'\(number\s+"([^"]+)"', blk)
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
              value_at=None, ref_at=None, hide_ref=False, hide_value=False, unit=1):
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
        if len([k for k in sym.unit_pins if k > 0]) > 1:      # multi-unit: this unit's pins + shared (unit 0)
            pin_list = sym.unit_pins.get(unit, []) + sym.unit_pins.get(0, [])
        else:
            pin_list = list(sym.pins)
        pins = "".join(f'(pin "{n}" (uuid "{uid()}"))' for n in pin_list)
        self.body.append(
            f'(symbol (lib_id "{sym.lib_id}") (at {fmt(x)} {fmt(y)} {inst.rot}) (unit {unit})\n'
            f' (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no) (fields_autoplaced yes)\n'
            f' (uuid "{uid()}")\n{"".join(props)}{pins}\n'
            f' (instances (project "{PROJ}" (path "{self.path_uuid}" (reference "{ref}") (unit {unit}))))\n)'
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
            f'(title_block (title "{self.title}") (date "{DATE}") (rev "{REV}")'
            f' (company "{COMPANY}") )',
            f"(lib_symbols\n{libs}\n)",
        ]
        parts += self.body
        parts += self.extra
        parts.append("(embedded_fonts no)")
        parts.append(")")
        return "\n".join(parts) + "\n"

_pwr_seq = 0
_flg_seq = 0

def sym_pin(typ, x, y, ang, name, num, length=2.54):
    return (f'(pin {typ} line (at {fmt(x)} {fmt(y)} {ang}) (length {length})'
            f' (name "{name}" (effects (font (size 1.27 1.27))))'
            f' (number "{num}" (effects (font (size 1.27 1.27)))))\n')

def sym_prop(name, val, x, y, hide):
    h = " (hide yes)" if hide else ""
    return (f'(property "{name}" "{val}" (at {fmt(x)} {fmt(y)} 0)'
            f' (effects (font (size 1.27 1.27)) (justify left){h}))\n')

def make_symbol(name, ref_prefix, footprint, descr, units):
    """Build a custom symbol. `units` is a list of pin lists, one per unit; each pin is
    (side, name, number, type) with side 'L' or 'R'. Pins are stacked 2.54 mm apart."""
    out = [f'(symbol "{name}" (exclude_from_sim no) (in_bom yes) (on_board yes)\n',
           sym_prop("Reference", ref_prefix, -10.16, 5.08, False), sym_prop("Value", name, -10.16, 2.54, False),
           sym_prop("Footprint", footprint, 0, 0, True), sym_prop("Datasheet", "", 0, 0, True),
           sym_prop("Description", descr, 0, 0, True)]
    for ui, pins in enumerate(units, 1):
        left = [p for p in pins if p[0] == "L"]; right = [p for p in pins if p[0] == "R"]
        rows = max(len(left), len(right), 1)
        wl = max([len(p[1]) for p in left] + [0]); wr = max([len(p[1]) for p in right] + [0])
        half = math.ceil(((wl + wr) * 1.1 + 6) / 2 / 2.54) * 2.54
        h = rows * 2.54
        out.append(f'(symbol "{name}_{ui}_1" (rectangle (start {fmt(-half)} 0) (end {fmt(half)} {fmt(-h - 2.54)})'
                   ' (stroke (width 0.254) (type default)) (fill (type background)))\n')
        for i, (_s, nm, num, typ) in enumerate(left):
            out.append(sym_pin(typ, -half - 2.54, -2.54 * (i + 1), 0, nm, num))
        for i, (_s, nm, num, typ) in enumerate(right):
            out.append(sym_pin(typ, half + 2.54, -2.54 * (i + 1), 180, nm, num))
        out.append(')\n')
    out.append('(embedded_fonts no))')
    return "".join(out)
