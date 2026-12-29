# SPDX-License-Identifier: AGPL-3.0-only
"""Draws KiCad schematics from a short Python description.

All coordinates are grid steps of 1.27 mm (50 mil), x to the right, y down. A4 landscape is
233 x 165 steps, A3 is 330 x 233. Pins of the KiCad libraries land on this grid by themselves.
"""
import json
import re
import tomllib
import uuid as _uuid
from pathlib import Path

from . import kicad, symbol
from .sexpr import Q, dump, find, find_all

G = 1.27
PAPER = {"A5": (210, 148), "A4": (297, 210), "A3": (420, 297), "A2": (594, 420), "A1": (841, 594)}
FIELD_NAMES = {"mpn": "MPN", "mfr": "Manufacturer", "lcsc": "LCSC", "decouples": "Decouples",
               "supplier": "Supplier", "sku": "SKU", "note": "Note", "tolerance": "Tolerance",
               "voltage": "Voltage", "dielectric": "Dielectric", "power": "Power", "alt": "Alternate"}
_NS = _uuid.UUID("5f0c3c0e-6b0e-5d0a-9a3e-0c5b7d9e1f21")


STOCK_FIELDS = ("mpn", "mfr", "lcsc", "voltage", "tolerance")
LAST = [0]                              # exit status of the last Project.done(), for `pcb.py run`


class DrawError(ValueError):
    """A mistake in the description; the message says how to fix it."""


class P(tuple):
    """A point on the sheet in grid steps."""

    def __new__(cls, x, y):
        return super().__new__(cls, (x, y))

    x = property(lambda s: s[0])
    y = property(lambda s: s[1])

    def left(self, n):
        return P(self.x - n, self.y)

    def right(self, n):
        return P(self.x + n, self.y)

    def up(self, n):
        return P(self.x, self.y - n)

    def down(self, n):
        return P(self.x, self.y + n)


class Pin(P):
    """A symbol pin's connection point; `out(n)` moves away from the body."""

    def __new__(cls, x, y, part, lib, d):
        o = super().__new__(cls, x, y)
        o.part, o.lib, o.d = part, lib, d
        return o

    def out(self, n):
        return P(self.x + self.d[0] * n, self.y + self.d[1] * n)

    @property
    def horizontal(self):
        return self.d[0] != 0

    def __str__(self):
        return "%s.%s(%s)" % (self.part.ref, self.lib.number, self.lib.name)


def _snap(v):
    r = round(v * 2) / 2
    return (int(r) if r == int(r) else r) if abs(r - v) < 1e-6 else v


class Part:
    def __init__(self, ref, lib_id, sym, at, rot, mirror, unit):
        self.ref, self.lib_id, self.sym, self.rot, self.mirror, self.unit = ref, lib_id, sym, rot, mirror, unit
        self.m = symbol.matrix(rot, mirror)
        self.lib_pins = [p for p in symbol.lib_pins(sym) if p.unit in (0, unit)]
        self.at = at

    def _pin(self, p):
        x, y = symbol.place(self.m, self.at[0], self.at[1], p.x / G, p.y / G)
        return Pin(_snap(x), _snap(y), self, p, symbol.outward(self.m, p.angle))

    @property
    def pins(self):
        return [self._pin(p) for p in self.lib_pins]

    def all(self, name):
        """Every pin with this name (for example all GND pins)."""
        return [q for q in self.pins if q.lib.name == str(name)]

    def __getitem__(self, key):
        key = str(key)
        hits = [q for q in self.pins if q.lib.number == key] or self.all(key)
        if not hits:
            raise DrawError("%s has no pin %r; pins: %s" % (
                self.ref, key, ", ".join("%s=%s" % (p.number, p.name) for p in self.lib_pins)))
        if len({tuple(h) for h in hits}) > 1:
            raise DrawError("%s has several pins named %r: use a number (%s) or .all(%r)" % (
                self.ref, key, ", ".join(h.lib.number for h in hits), key))
        return hits[0]

    @property
    def box(self):
        """Body bounding box on the sheet: x0, y0, x1, y1."""
        b = [v / G for v in symbol.body_box(self.sym, self.unit)]
        return symbol.box_on_sheet(self.m, self.at[0], self.at[1], b)


def _effects(size=1.27, justify=None, bold=False, hide=False):
    font = ["font", ["size", size, size]]
    if bold:
        font.append(["bold", "yes"])
    e = ["effects", font]
    if justify:
        e.append(["justify"] + justify.split())
    return e


class Sheet:
    def __init__(self, project, name, filename, path, uid, page, paper="A4", title=None):
        self.project, self.name, self.filename, self.path, self.uuid, self.page = project, name, filename, path, uid, page
        self.paper, self.title = paper, title
        self.parts, self.lib_symbols = [], {}
        self._wires, self._items, self._sheets, self._extra_pins = [], [], [], []

    # -- helpers
    def _id(self, *key):
        return Q(str(_uuid.uuid5(_NS, "/".join([self.project.name, self.path] + [str(k) for k in key]))))

    def _mm(self, p):
        return [round(p[0] * G, 4), round(p[1] * G, 4)]

    # -- parts
    def part(self, ref, lib_id, at, value=None, fp=None, rot=0, mirror=None, pin=None, unit=1,
             text=None, dnp=False, in_bom=None, **fields):
        """Places a symbol. With `pin=`, that pin (number or name) lands on `at`, not the origin.

        lib_id is a KiCad symbol ("Device:R") or a key of the project's parts file; a value that is a
        key there ("100n") brings its footprint, MPN and supplier number along.
        text: where reference and value go: left, right, top, bottom (default by shape).
        in_bom: False for what nobody buys; test points, holes and fiducials are left out by themselves.
        fields: mpn, mfr, lcsc, decouples="U1.24", voltage, ... are stored as hidden fields.
        """
        stock = self.project.stock
        chosen = stock.get(lib_id) or stock.get(str(value)) or {}
        if lib_id in stock:
            if not chosen.get("symbol"):
                raise DrawError('%r has no symbol in the parts file: name one there, or here with the key as value, part(%r, "Device:C", at, %r)'
                                % (lib_id, ref, lib_id))
            lib_id = chosen["symbol"]
            value = chosen.get("value") if value is None else value
        elif chosen:
            value = chosen.get("value", value)
        fp = fp or chosen.get("footprint")
        fields = dict({k: chosen[k] for k in STOCK_FIELDS if chosen.get(k)}, **fields)
        sym = self.lib_symbols.get(lib_id) or kicad.load_symbol(lib_id, self.project.dir)
        self.lib_symbols[lib_id] = sym
        if unit > symbol.unit_count(sym):
            raise DrawError("%s has only %d unit(s)" % (lib_id, symbol.unit_count(sym)))
        p = Part(ref, lib_id, sym, (0, 0), rot, mirror, unit)
        if pin is not None:
            q = p[pin]
            p.at = (_snap(at[0] - q.x), _snap(at[1] - q.y))
        else:
            p.at = (at[0], at[1])
        self.project.claim(ref, lib_id, unit)
        lib_props = {str(x[1]): str(x[2]) for x in find_all(sym, "property")}
        p.value = lib_props.get("Value", "") if value is None else str(value)
        p.fields = {"Footprint": fp or lib_props.get("Footprint", ""), "Datasheet": lib_props.get("Datasheet", ""),
                    "Description": lib_props.get("Description", "")}
        for k, v in fields.items():
            p.fields[FIELD_NAMES.get(k, k)] = str(v)
        p.dnp, p.text_side = dnp, text
        p.in_bom = not re.search(r":(TestPoint|MountingHole|Fiducial|NetTie|Logo)", lib_id) if in_bom is None else in_bom
        self.parts.append(p)
        return p

    def _field(self, part, name, text, pos, look, hide=False, size=1.27):
        """A property whose text reads horizontally; look: left, right or center justified."""
        a, b, d, e = part.m
        want = -1 if look == "right" else 1
        lx, ly = a * want, b * want              # inverse of the orthogonal matrix applied to (want, 0)
        horizontal = lx != 0
        positive = (lx if horizontal else ly) > 0
        node = ["property", Q(name), Q(text), ["at"] + self._mm(pos) + [0 if horizontal else 90]]
        if hide:
            node.append(["hide", "yes"])
        node.append(_effects(size, None if look == "center" else ("left" if positive else "right")))
        return node

    def _text_spots(self, part):
        x0, y0, x1, y1 = part.box
        pins = part.pins
        side = part.text_side
        two = len(pins) == 2
        if side is None:
            if two:
                side = "top" if pins[0].horizontal else "right"
            else:
                used = {("left", "right", "top", "bottom")[[(-1, 0), (1, 0), (0, -1), (0, 1)].index(q.d)] for q in pins}
                side = next((s for s in ("top", "bottom", "right", "left") if s not in used), "top")
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        if part.text_side is None and side in ("top", "bottom") and not two:
            spot = self._free_corner(part)
            if spot:
                return spot
        if side == "right":
            return (P(x1 + 1, cy - 1), P(x1 + 1, cy + 1)), "left"
        if side == "left":
            return (P(x0 - 1, cy - 1), P(x0 - 1, cy + 1)), "right"
        if side == "top" and two and part.text_side is None:
            return (P(cx, y0 - 1.25), P(cx, y1 + 1.25)), "center"
        if two:
            return ((P(cx, y0 - 3), P(cx, y0 - 1.25)) if side == "top" else (P(cx, y1 + 1.25), P(cx, y1 + 3))), "center"
        if side == "top":
            return (P(x0, y0 - 3), P(x0, y0 - 1.25)), "left"
        return (P(x0, y1 + 1.25), P(x0, y1 + 3)), "left"

    @staticmethod
    def _free_corner(part):
        """The first corner above or below the body where the texts clear the pins on that side."""
        x0, y0, x1, y1 = part.box
        w = max(len(part.ref), len(part.value)) * 0.88
        for dy in (-1, 1):
            xs = [q.x for q in part.pins if q.d == (0, dy)]
            rows = (P(0, y0 - 3), P(0, y0 - 1.25)) if dy < 0 else (P(0, y1 + 1.25), P(0, y1 + 3))
            left, right = min(xs, default=1e9) - 1, max(xs, default=-1e9) + 1
            for x, look, free in ((x0, "left", x0 + w <= left), (right, "left", right + w <= x1 + 12 and bool(xs)),
                                  (left, "right", bool(xs) and left - w >= x0 - 12)):
                if free or not xs:
                    x = x0 if not xs else x
                    return (P(x, rows[0].y), P(x, rows[1].y)), look
        return None

    def _part_node(self, p):
        power = symbol.is_power(p.sym)
        n = ["symbol", ["lib_id", Q(p.lib_id)], ["at"] + self._mm(p.at) + [p.rot % 360]]
        if p.mirror:
            n.append(["mirror", p.mirror])
        n += [["unit", p.unit], ["exclude_from_sim", "no"], ["in_bom", "yes" if p.in_bom else "no"], ["on_board", "yes"],
              ["dnp", "yes" if p.dnp else "no"], ["uuid", self._id("sym", p.ref, p.unit)]]
        if power:
            up = p.box[1] < p.at[1] - 0.1
            n.append(self._field(p, "Reference", p.ref, P(p.at[0], p.at[1]), "center", hide=True))
            y = p.box[1] - 1 if up else p.box[3] + 1
            n.append(self._field(p, "Value", p.value, P(p.at[0], y), "center", hide=p.value == "PWR_FLAG" or p.hide_value))
        else:
            (rp, vp), look = self._text_spots(p)
            n.append(self._field(p, "Reference", p.ref, rp, look))
            n.append(self._field(p, "Value", p.value, vp, look))
        for k, v in p.fields.items():
            n.append(self._field(p, k, v, P(p.at[0], p.at[1]), "center", hide=True))
        for q in p.lib_pins:
            n.append(["pin", Q(q.number), ["uuid", self._id("pin", p.ref, p.unit, q.number)]])
        n.append(["instances", ["project", Q(self.project.name), ["path", Q(self.path),
                 ["reference", Q(p.ref)], ["unit", p.unit]]]])
        return n

    # -- wires
    def wire(self, *pts, first=None):
        """Wires the points in order with right angles. first="h"/"v" picks the first leg."""
        if len(pts) < 2:
            raise DrawError("wire() needs at least two points")
        for a, b in zip(pts, pts[1:]):
            path = self._bend(a, b, first)
            for u, v in zip(path, path[1:]):
                if tuple(u) != tuple(v):
                    self._wires.append(((u[0], u[1]), (v[0], v[1])))
        return P(pts[-1][0], pts[-1][1])

    @staticmethod
    def _bend(a, b, first):
        (ax, ay), (bx, by) = a[:2], b[:2]
        if ax == bx or ay == by:
            return [(ax, ay), (bx, by)]
        pa, pb = isinstance(a, Pin), isinstance(b, Pin)
        if first is None and pa and pb and a.horizontal and b.horizontal:
            if a.d == b.d:                                     # same side: go round
                x = max(ax, bx) + 3 if a.d[0] > 0 else min(ax, bx) - 3
            else:
                x = round((ax + bx) / 2)
            return [(ax, ay), (x, ay), (x, by), (bx, by)]
        if first is None and pa and pb and not a.horizontal and not b.horizontal:
            if a.d == b.d:
                y = max(ay, by) + 3 if a.d[1] > 0 else min(ay, by) - 3
            else:
                y = round((ay + by) / 2)
            return [(ax, ay), (ax, y), (bx, y), (bx, by)]
        if first is None:
            first = ("h" if a.horizontal else "v") if pa else (("v" if b.horizontal else "h") if pb else "h")
        return [(ax, ay), (bx, ay), (bx, by)] if first == "h" else [(ax, ay), (ax, by), (bx, by)]

    # -- power, labels, notes
    def power(self, net, at, stub=2):
        """A supply arrow (or ground symbol). On a pin that points the wrong way a short wire turns it."""
        ground = bool(re.match(r"^(GND|.*GND.*|VSS\w*|EARTH|CHASSIS|VEE|-\w+)$", net, re.I))
        if isinstance(at, Pin):
            good = (0, 1) if ground else (0, -1)
            if at.d != good:
                p = at.out(stub)
                if at.horizontal:
                    q = p.down(1) if ground else p.up(1)
                    self.wire(at, p, q)
                    at = q
                else:                                         # points the wrong way: step aside
                    q = P(p.x + 3, p.y)
                    r = q.down(2) if ground else q.up(2)
                    self.wire(at, p, q, r)
                    at = r
        lib = "power:" + net
        try:
            kicad.load_symbol(lib, self.project.dir)
        except kicad.KicadError:
            lib = "power:GND" if ground else "power:+3V3"
        part = self.part(self.project.next_power(), lib, at, value=net)
        part.hide_value = False
        return P(at[0], at[1])

    def gnd(self, at, net="GND", stub=2):
        return self.power(net, at, stub)

    def rail(self, net, pins, stub=2):
        """Joins pins on one side of a chip with one wire and gives it a supply arrow or a ground symbol."""
        pins = sorted(pins, key=lambda q: (q.x, q.y))
        if len({q.d for q in pins}) > 1:
            raise DrawError("rail %s: the pins point in different directions, join each side on its own" % net)
        ends = [q.out(stub) for q in pins]
        far = [(min if q.d[0] + q.d[1] < 0 else max)(e[0 if q.horizontal else 1] for e in ends) for q in pins]
        ends = [P(f, q.y) if q.horizontal else P(q.x, f) for q, f in zip(pins, far)]
        for q, e in zip(pins, ends):
            self.wire(q, e)
        if len(ends) > 1:
            self.wire(ends[0], ends[-1])
        end = ends[0]
        if pins[0].horizontal:
            ground = bool(re.match(r"^(GND|.*GND.*|VSS\w*|EARTH|CHASSIS|VEE|-\w+)$", net, re.I))
            end = ends[-1] if ground else ends[0]
            self.wire(end, end.down(1) if ground else end.up(1))
            end = end.down(1) if ground else end.up(1)
        self.power(net, end)
        return ends[-1]

    def labels(self, part, names, stub=4):
        """Net names on several pins: labels(u1, {"PA11": "USB_D-", "PA12": "USB_D+"})."""
        for pin, net in names.items():
            self.label(net, part[pin], stub=stub)

    def nc_rest(self, *parts):
        """No-connect marks on every pin that nothing touches so far; prints them, so that none is forgotten."""
        used = {tuple(e) for w in self._wires for e in w} | {tuple(q) for p in self.parts for q in p.pins if p not in parts}
        for p in parts:
            free = [q for q in p.pins if tuple(q) not in used and q.lib.kind != "no_connect" and not self._touched(q)]
            self.nc(*free)
            if free:
                print("%s left open: %s" % (p.ref, " ".join("%s=%s" % (q.lib.number, q.lib.name) for q in free)))

    def _touched(self, q):
        """A wire runs over the point, or a label or no-connect mark sits on it."""
        if any(min(a[0], b[0]) <= q.x <= max(a[0], b[0]) and min(a[1], b[1]) <= q.y <= max(a[1], b[1]) for a, b in self._wires):
            return True
        return any(n[0] in ("label", "global_label", "hierarchical_label", "no_connect") and find(n, "at")[1:3] == self._mm(q)
                   for n in self._items)

    def flag(self, at):
        """PWR_FLAG: tells the ERC that this net is supplied from outside (connector, battery)."""
        part = self.part(self.project.next_flag(), "power:PWR_FLAG", at)
        part.hide_value = True
        return P(at[0], at[1])

    def label(self, net, at, kind="label", shape="bidirectional", stub=3, side=None):
        """A net name. On a pin, a wire of `stub` steps leads to it. kind: label, global, hier."""
        if isinstance(at, Pin):
            d = at.d
            p = at.out(stub)
            if stub:
                self.wire(at, p)
        else:
            d = {"right": (1, 0), "left": (-1, 0), "up": (0, -1), "down": (0, 1), None: (1, 0)}[side]
            p = P(at[0], at[1])
        angle, just = {(1, 0): (0, "left"), (0, -1): (90, "left"), (-1, 0): (180, "right"), (0, 1): (270, "right")}[d]
        tag = {"label": "label", "global": "global_label", "hier": "hierarchical_label"}[kind]
        n = [tag, Q(net)]
        if kind != "label":
            n.append(["shape", shape])
        n += [["at"] + self._mm(p) + [angle], _effects(1.27, just + (" bottom" if kind == "label" else "")),
              ["uuid", self._id(tag, net, p.x, p.y)]]
        self._items.append(n)
        return p

    def nc(self, *pins):
        """No-connect crosses on pins that are open on purpose."""
        for p in pins:
            self._items.append(["no_connect", ["at"] + self._mm(p), ["uuid", self._id("nc", p[0], p[1])]])

    def text(self, text, at, size=1.27, bold=False, look="left"):
        n = ["text", Q(text), ["exclude_from_sim", "no"], ["at"] + self._mm(at) + [0],
             _effects(size, look + " top" if look != "center" else None, bold), ["uuid", self._id("text", at[0], at[1])]]
        self._items.append(n)

    def block(self, title, x, y, w, h, note=None):
        """A dashed frame with a heading round one function."""
        self._items.append(["rectangle", ["start"] + self._mm((x, y)), ["end"] + self._mm((x + w, y + h)),
                            ["stroke", ["width", 0.1524], ["type", "dash"], ["color", 120, 120, 120, 1]],
                            ["fill", ["type", "none"]], ["uuid", self._id("block", title)]])
        self.text(title, (x + 1, y + 1), size=2, bold=True)
        if note:
            self.text(note, (x + 1, y + 3.5), size=1.27)

    def sheet(self, name, filename, at, size, left=(), right=(), paper="A4", title=None):
        """A child sheet drawn as a box. left/right: "NET:in", "NET:out", "NET:bi" in drawing order."""
        child = self.project.add_sheet(self, name, filename, paper, title)
        shapes = {"in": "input", "out": "output", "bi": "bidirectional", "passive": "passive"}
        n = ["sheet", ["at"] + self._mm(at), ["size"] + self._mm(size), ["exclude_from_sim", "no"], ["in_bom", "yes"],
             ["on_board", "yes"], ["dnp", "no"], ["stroke", ["width", 0.1524], ["type", "solid"]],
             ["fill", ["color", 0, 0, 0, 0]], ["uuid", Q(child.path.rsplit("/", 1)[1])],
             ["property", Q("Sheetname"), Q(name), ["at"] + self._mm((at[0], at[1] - 0.5)) + [0], _effects(1.27, "left bottom")],
             ["property", Q("Sheetfile"), Q(filename), ["at"] + self._mm((at[0], at[1] + size[1] + 0.5)) + [0],
              _effects(1.27, "left top")]]
        pins = {}
        for names, x, ang, just in ((left, at[0], 180, "left"), (right, at[0] + size[0], 0, "right")):
            for i, spec in enumerate(names):
                net, _, k = spec.partition(":")
                p = P(x, at[1] + 2 + 2 * i)
                if p.y >= at[1] + size[1]:
                    raise DrawError("sheet %s is too low for its pins: needs a height of %d" % (name, 2 * len(names) + 2))
                n.append(["pin", Q(net), shapes.get(k or "bi", k), ["at"] + self._mm(p) + [ang],
                          ["uuid", self._id("sheetpin", name, net)], _effects(1.27, just)])
                q = Pin(p.x, p.y, Part.__new__(Part), symbol.LibPin(net, net, "passive", 0, 0, 0, 0, 0, False),
                        (-1, 0) if ang == 180 else (1, 0))
                q.part.ref = name
                pins[net] = q
                self._extra_pins.append((p.x, p.y))
        n.append(["instances", ["project", Q(self.project.name), ["path", Q(self.path), ["page", Q(str(child.page))]]]])
        self._sheets.append(n)
        child.ports = pins
        return child

    # -- output
    def _segments(self):
        """Wires merged along each line, then split where another end or a pin touches them."""
        lines = {}
        for (ax, ay), (bx, by) in self._wires:
            if ay == by:
                lines.setdefault(("h", ay), []).append((min(ax, bx), max(ax, bx)))
            else:
                lines.setdefault(("v", ax), []).append((min(ay, by), max(ay, by)))
        merged = []
        for (o, c), spans in lines.items():
            spans.sort()
            cur = list(spans[0])
            for lo, hi in spans[1:]:
                if lo <= cur[1]:
                    cur[1] = max(cur[1], hi)
                else:
                    merged.append((o, c, cur[0], cur[1]))
                    cur = [lo, hi]
            merged.append((o, c, cur[0], cur[1]))
        ends = set()
        for (a, b) in self._wires:
            ends.update((a, b))
        pins = {(q.x, q.y) for p in self.parts for q in p.pins} | set(self._extra_pins)
        stops = ends | pins
        out = []
        for o, c, lo, hi in merged:
            cuts = {lo, hi}
            for x, y in stops:
                along, across = (x, y) if o == "h" else (y, x)
                if across == c and lo < along < hi:
                    cuts.add(along)
            cuts = sorted(cuts)
            # a cut where nothing branches off is no junction: join the pieces again
            for u, v in zip(cuts, cuts[1:]):
                out.append(((u, c), (v, c)) if o == "h" else ((c, u), (c, v)))
        return self._join(out, pins)

    @staticmethod
    def _join(segs, pins):
        def degree(pt, items):
            return sum(pt in s for s in items)
        changed = True
        while changed:
            changed = False
            for i, a in enumerate(segs):
                for b in segs[i + 1:]:
                    shared = set(a) & set(b)
                    if len(shared) != 1:
                        continue
                    pt = shared.pop()
                    if pt in pins or degree(pt, segs) != 2:
                        continue
                    p, q = [e for e in a if e != pt][0], [e for e in b if e != pt][0]
                    if (p[0] == q[0] == pt[0]) or (p[1] == q[1] == pt[1]):
                        segs = [s for s in segs if s not in (a, b)] + [(min(p, q), max(p, q))]
                        changed = True
                        break
                if changed:
                    break
        return sorted(segs)

    def nodes(self):
        segs = self._segments()
        pins = [(q.x, q.y) for p in self.parts for q in p.pins if not q.lib.hidden or symbol.is_power(p.sym)]
        pins += self._extra_pins
        counts = {}
        for s in segs:
            for e in s:
                counts[e] = counts.get(e, 0) + 1
        for q in set(pins):
            if q in counts or pins.count(q) > 1:
                counts[q] = counts.get(q, 0) + pins.count(q)
        out = [["junction", ["at"] + self._mm(p), ["diameter", 0], ["color", 0, 0, 0, 0], ["uuid", self._id("j", *p)]]
               for p, n in sorted(counts.items()) if n >= 3]
        out += self._items
        out += [["wire", ["pts", ["xy"] + self._mm(a), ["xy"] + self._mm(b)], ["stroke", ["width", 0], ["type", "default"]],
                 ["uuid", self._id("w", *a, *b)]] for a, b in segs]
        out += [self._part_node(p) for p in self.parts]
        return out + self._sheets

    def render(self):
        t = ["title_block", ["title", Q(self.title or self.project.title)]]
        for k in ("date", "rev", "company"):
            v = getattr(self.project, k)
            if v:
                t.append([k, Q(v)])
        for i, c in enumerate(self.project.comments, 1):
            t.append(["comment", i, Q(c)])
        libs = ["lib_symbols"] + [self.lib_symbols[k] for k in sorted(self.lib_symbols)]
        root = ["kicad_sch", ["version", 20260306], ["generator", Q("pcbkit")], ["generator_version", Q("10.0")],
                ["uuid", Q(self.uuid)], ["paper", Q(self.paper)], t, libs] + self.nodes()
        if self is self.project.root:
            root.append(["sheet_instances", ["path", Q("/"), ["page", Q("1")]]])
        root.append(["embedded_fonts", "no"])
        return dump(root) + "\n"


class Project:
    """A KiCad project: `Project("hw/sensor", title="Sensor")` writes hw/sensor.kicad_sch and .kicad_pro."""

    def __init__(self, path, title="", rev="", company="", date="", comments=(), paper="A4", parts=None):
        """parts: a TOML file with one table per chosen part: symbol, footprint, value, mpn, mfr, lcsc, ..."""
        self.file = Path(path)
        self.stock = tomllib.loads(Path(parts).read_text(encoding="utf-8")) if parts else {}
        self.dir, self.name = self.file.parent, self.file.name
        self.title, self.rev, self.company, self.date, self.comments = title or self.name, rev, company, date, comments
        self._refs, self._power, self._flags = {}, 0, 0
        root = str(_uuid.uuid5(_NS, self.name + "/root"))
        self.root = Sheet(self, "/", self.name + ".kicad_sch", "/" + root, root, 1, paper)
        self.sheets = [self.root]
        self.expected = {}

    def claim(self, ref, lib_id, unit):
        seen = self._refs.setdefault(ref, {})
        if unit in seen or (seen and next(iter(seen.values())) != lib_id):
            raise DrawError("reference %s is used twice" % ref)
        seen[unit] = lib_id

    def next_power(self):
        self._power += 1
        return "#PWR%03d" % self._power

    def next_flag(self):
        self._flags += 1
        return "#FLG%03d" % self._flags

    def add_sheet(self, parent, name, filename, paper, title):
        uid = str(_uuid.uuid5(_NS, "/".join([self.name, parent.path, name])))
        s = Sheet(self, name, filename, parent.path + "/" + uid, str(_uuid.uuid5(_NS, self.name + "/file/" + filename)),
                  len(self.sheets) + 1, paper, title or "%s: %s" % (self.title, name))
        self.sheets.append(s)
        return s

    def expect(self, net, pins):
        """States what a net must hold ("U1.3 C1.1 ..."); the check compares it with KiCad's netlist."""
        self.expected[net] = set(pins.split())

    def save(self):
        self.dir.mkdir(parents=True, exist_ok=True)
        for s in self.sheets:
            for p in s.parts:
                p.hide_value = getattr(p, "hide_value", False)
            (self.dir / s.filename).write_text(s.render(), encoding="utf-8")
        pro = self.dir / (self.name + ".kicad_pro")
        if not pro.exists():
            pro.write_text(json.dumps({"meta": {"filename": pro.name, "version": 3}}, indent=2) + "\n", encoding="utf-8")
        return self.dir / self.root.filename

    def done(self):
        """Saves, then runs ERC, the netlist comparison and the readability check."""
        from . import schcheck
        LAST[0] = schcheck.report(self.save(), self.expected)
        return LAST[0]
