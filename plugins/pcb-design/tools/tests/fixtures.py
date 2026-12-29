# SPDX-License-Identifier: AGPL-3.0-only
"""Tiny KiCad library and board texts, so that the tests run without KiCad."""
import shutil
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from pcbkit.board import Board  # noqa: E402


def tmpdir(case):
    d = Path(tempfile.mkdtemp(prefix="pcbkit-test-"))
    case.addCleanup(shutil.rmtree, d, True)
    return d


# ---------------------------------------------------------------- symbols

def pin(number, name, x, y, angle, kind="passive", length=1.27, hide=False):
    return ('(pin %s line (at %g %g %d) (length %g) %s(name "%s") (number "%s"))'
            % (kind, x, y, angle, length, "(hide yes) " if hide else "", name, number))


def rect(x0, y0, x1, y1):
    return "(rectangle (start %g %g) (end %g %g))" % (x0, y0, x1, y1)


def symbol(name, ref, pins, body, value=None, power=False, footprint=""):
    return "\n".join([
        '\t(symbol "%s"%s' % (name, " (power)" if power else ""),
        '\t\t(property "Reference" "%s" (at 0 0 0))' % ref,
        '\t\t(property "Value" "%s" (at 0 0 0))' % (value or name),
        '\t\t(property "Footprint" "%s" (at 0 0 0))' % footprint,
        '\t\t(symbol "%s_0_1" %s)' % (name, body),
        '\t\t(symbol "%s_1_1" %s)' % (name, " ".join(pins)),
        "\t)"])


def library(*symbols):
    return '(kicad_symbol_lib\n\t(version 20251024)\n%s\n)\n' % "\n".join(symbols)


def _two(name, ref, half=3.81):
    return symbol(name, ref, [pin("1", "~", 0, half, 270), pin("2", "~", 0, -half, 90)], rect(-1.016, -2.54, 1.016, 2.54))


DEVICE = library(
    _two("R", "R"),
    _two("C", "C"),
    symbol("LED", "D", [pin("1", "K", -3.81, 0, 0), pin("2", "A", 3.81, 0, 180)], rect(-1.27, -1.27, 1.27, 1.27)),
    # pins 2 and 4 stacked below, as in KiCad 10's own Device:Crystal_GND24
    symbol("Crystal_GND24", "Y", [pin("1", "1", -3.81, 0, 0), pin("3", "3", 3.81, 0, 180),
                                  pin("2", "2", 0, -5.08, 90), pin("4", "4", 0, -5.08, 90)], rect(-1.27, -2.54, 1.27, 2.54)),
    # a case pin above and one below
    symbol("Crystal_Case", "Y", [pin("1", "1", -3.81, 0, 0), pin("3", "3", 3.81, 0, 180),
                                 pin("2", "2", 0, 5.08, 270), pin("4", "4", 0, -5.08, 90)], rect(-1.27, -2.54, 1.27, 2.54)),
)


def _poly(*pts):
    return "(polyline (pts %s))" % " ".join("(xy %g %g)" % p for p in pts)


POWER = library(
    symbol("GND", "#PWR", [pin("1", "~", 0, 0, 270, "power_in", 0)], _poly((0, 0), (0, -1.27), (1.27, -1.27), (0, -2.54)), power=True),
    symbol("+3V3", "#PWR", [pin("1", "~", 0, 0, 90, "power_in", 0)], _poly((-0.762, 1.27), (0, 2.54), (0.762, 1.27)), power=True),
    symbol("PWR_FLAG", "#FLG", [pin("1", "~", 0, 0, 90, "power_out", 0)], _poly((0, 0), (0, 1.27), (-1.016, 1.905), (0, 2.54)), power=True),
)

# a chip with two inputs on the left, two ground pins stacked at the bottom, two pins of one name
CHIP = library(symbol("CHIP", "U", [
    pin("1", "PA0", -7.62, 2.54, 0), pin("2", "PA1", -7.62, -2.54, 0),
    pin("3", "IO", 7.62, 2.54, 180), pin("4", "IO", 7.62, -2.54, 180),
    pin("5", "VDD", 0, 7.62, 270, "power_in"), pin("6", "GND", 0, -7.62, 90, "power_in"),
    pin("7", "NC", 7.62, 0, 180, "no_connect"),
], rect(-5.08, -5.08, 5.08, 5.08), footprint="Package:CHIP"))


def symbol_project(root):
    """Writes the project's own symbol libraries, named like KiCad's, into `root`."""
    rows = []
    for nick, text in (("Device", DEVICE), ("power", POWER), ("t", CHIP)):
        (root / (nick + ".kicad_sym")).write_text(text, encoding="utf-8")
        rows.append('(lib (name "%s") (type "KiCad") (uri "${KIPRJMOD}/%s.kicad_sym"))' % (nick, nick))
    (root / "sym-lib-table").write_text("(sym_lib_table %s)\n" % " ".join(rows), encoding="utf-8")
    return root


def nets(path):
    """What a written sheet connects, as a set of frozensets of "REF.pin" (nets of two pins or more).

    Like KiCad: items connect at equal points (wires at their ends; labels anywhere on a wire),
    and by label or supply name.
    """
    from pcbkit import schcheck
    sc = schcheck.load(path)
    parent = {}

    def root(k):
        parent.setdefault(k, k)
        while parent[k] != k:
            parent[k] = parent[parent[k]]
            k = parent[k]
        return k

    def join(a, b):
        parent[root(a)] = root(b)

    def at(x, y):
        return (round(x, 3), round(y, 3))
    for a, b in sc.wires:
        join(at(*a), at(*b))
    for lab in sc.labels:                              # a label also holds on to the middle of a wire
        pt = at(lab[2], lab[3])
        join(pt, ("name", lab[1]))
        for w in sc.wires:
            if schcheck._on(pt, w):
                join(pt, at(*w[0]))
    members = []
    for p in sc.parts:
        for q in p.pins:
            if p.power:
                if p.value != "PWR_FLAG":
                    join(at(q.x, q.y), ("name", p.value))
            else:
                members.append(("%s.%s" % (p.ref, q.number), at(q.x, q.y)))
    groups = {}
    for name, pt in members:
        groups.setdefault(root(pt), set()).add(name)
    for k in list(parent):
        if isinstance(k, tuple) and k[0] == "name" and root(k) in groups:
            groups[root(k)].add(k[1])
    return {frozenset(g) for g in groups.values() if len(g) > 1}


# ---------------------------------------------------------------- boards

X0, Y0 = 100.0, 60.0                    # the board's top-left corner on the drawing sheet


def pad(number, x, y, net="", w=0.6, h=0.6, kind="smd", angle=0, layers=None):
    if layers is None:
        layers = '"*.Cu" "*.Mask"' if "thru" in kind else '"F.Cu" "F.Mask"'
    return ('(pad "%s" %s rect (at %g %g %g) (size %g %g) (layers %s)%s)'
            % (number, kind, x, y, angle, w, h, layers, ' (net "%s")' % net if net else ""))


def footprint(ref, x, y, pads, rot=0, yard=None, value="", side="F", lib="t:FP", props=None, extra=""):
    """x, y from the board's corner; yard = (half width, half height) of the courtyard."""
    rows = ['(footprint "%s" (layer "%s.Cu") (at %g %g %g)' % (lib, side, X0 + x, Y0 + y, rot),
            '(property "Reference" "%s" (at 0 0 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))' % ref,
            '(property "Value" "%s" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 1 1))))' % value]
    rows += ['(property "%s" "%s" (at 0 0 0) (hide yes))' % kv for kv in (props or {}).items()]
    if yard:
        rows.append('(fp_rect (start %g %g) (end %g %g) (layer "%s.CrtYd"))' % (-yard[0], -yard[1], yard[0], yard[1], side))
    return "\n".join(rows + list(pads) + [extra, ")"])


def cap(ref, x, y, hot, value="100n", gnd="GND", **kw):
    """An 0402: pad 1 on the left, pad 2 (ground) on the right."""
    return footprint(ref, x, y, [pad("1", -0.5, 0, hot), pad("2", 0.5, 0, gnd)], yard=(1.0, 0.6), value=value, **kw)


def segment(a, b, net, width=0.2, layer="F.Cu"):
    return '(segment (start %g %g) (end %g %g) (width %g) (layer "%s") (net "%s"))' % (
        X0 + a[0], Y0 + a[1], X0 + b[0], Y0 + b[1], width, layer, net)


def via(at, net, size=0.6, drill=0.3):
    return '(via (at %g %g) (size %g) (drill %g) (layers "F.Cu" "B.Cu") (net "%s"))' % (X0 + at[0], Y0 + at[1], size, drill, net)


def keepout(x0, y0, x1, y1, layers='"F.Cu"', tracks="not_allowed", vias="not_allowed"):
    pts = " ".join("(xy %g %g)" % (X0 + x, Y0 + y) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)))
    return "(zone (layers %s) (keepout (tracks %s) (vias %s)) (polygon (pts %s)))" % (layers, tracks, vias, pts)


def pcb_text(*items, size=(40, 30)):
    return "\n".join(['(kicad_pcb (version 20260206)', '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))',
                      '(gr_rect (start %g %g) (end %g %g) (layer "Edge.Cuts"))' % (X0, Y0, X0 + size[0], Y0 + size[1]),
                      *items, ")"]) + "\n"


def make_board(case, *items, size=(40, 30)):
    path = tmpdir(case) / "t.kicad_pcb"
    path.write_text(pcb_text(*items, size=size), encoding="utf-8")
    return Board(path)
