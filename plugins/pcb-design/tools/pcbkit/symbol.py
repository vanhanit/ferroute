# SPDX-License-Identifier: AGPL-3.0-only
"""Geometry of schematic symbols: pins and body, transformed onto the sheet."""
import re
from dataclasses import dataclass

from .sexpr import find, find_all, flag, value


@dataclass(frozen=True)
class LibPin:
    number: str
    name: str
    kind: str      # input, output, passive, power_in, ...
    x: float       # connection point, library axes (mm, y up)
    y: float
    angle: int     # direction from the connection point to the body
    length: float
    unit: int      # 0 = common to all units
    hidden: bool


def _units(sym):
    for sub in find_all(sym, "symbol"):
        m = re.search(r"_(\d+)_(\d+)$", str(sub[1]))
        unit, style = (int(m.group(1)), int(m.group(2))) if m else (0, 0)
        if style in (0, 1):
            yield unit, sub


def lib_pins(sym):
    out = []
    for unit, sub in _units(sym):
        for p in find_all(sub, "pin"):
            at = find(p, "at")
            out.append(LibPin(str(value(p, "number", "")), str(value(p, "name", "")), str(p[1]),
                              float(at[1]), float(at[2]), int(float(at[3])) % 360 if len(at) > 3 else 0,
                              float(value(p, "length", 0)), unit, flag(p, "hide")))
    return out


def unit_count(sym):
    return max([u for u, _ in _units(sym)] + [1])


def is_power(sym):
    return find(sym, "power") is not None


def body_box(sym, unit=1):
    """Bounding box of the drawn body in library axes (x0, y0, x1, y1), without pins."""
    xs, ys = [], []

    def add(x, y):
        xs.append(float(x))
        ys.append(float(y))

    for u, sub in _units(sym):
        if u not in (0, unit):
            continue
        for g in sub:
            if not isinstance(g, list):
                continue
            if g[0] in ("polyline", "bezier"):
                for xy in find_all(find(g, "pts"), "xy"):
                    add(xy[1], xy[2])
            elif g[0] in ("rectangle", "arc"):
                for k in ("start", "mid", "end"):
                    c = find(g, k)
                    if c:
                        add(c[1], c[2])
            elif g[0] == "circle":
                c, r = find(g, "center"), float(value(g, "radius", 0))
                add(float(c[1]) - r, float(c[2]) - r)
                add(float(c[1]) + r, float(c[2]) + r)
    pins = [p for p in lib_pins(sym) if p.unit in (0, unit)]
    if not xs:
        for p in pins:
            add(p.x, p.y)
    if not xs:
        return 0.0, 0.0, 0.0, 0.0
    x0, y0, x1, y1 = min(xs), min(ys), max(xs), max(ys)
    for p in pins:                      # decoration (an LED's arrows) may reach past a pin's end
        if p.angle % 360 == 0 and x0 < p.x < x1:
            x0 = p.x
        elif p.angle % 360 == 180 and x0 < p.x < x1:
            x1 = p.x
        elif p.angle % 360 == 90 and y0 < p.y < y1:
            y0 = p.y
        elif p.angle % 360 == 270 and y0 < p.y < y1:
            y1 = p.y
    return x0, y0, x1, y1


def matrix(rot, mirror):
    """2x2 matrix from library axes (y up) to sheet axes (y down)."""
    rot %= 360
    c, s = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}[rot]
    a, b, d, e = c, -s, -s, -c          # rotate counter-clockwise, then flip y
    if mirror == "x":                   # upside down on the sheet
        d, e = -d, -e
    elif mirror == "y":                 # left-right on the sheet
        a, b = -a, -b
    return a, b, d, e


def place(m, ox, oy, x, y):
    a, b, d, e = m
    return ox + a * x + b * y, oy + d * x + e * y


def outward(m, angle):
    """Unit vector on the sheet that points away from the body, for a pin's library angle."""
    x, y = {0: (-1, 0), 90: (0, -1), 180: (1, 0), 270: (0, 1)}[angle % 360]
    a, b, d, e = m
    return a * x + b * y, d * x + e * y


def box_on_sheet(m, ox, oy, box):
    x0, y0 = place(m, ox, oy, box[0], box[1])
    x1, y1 = place(m, ox, oy, box[2], box[3])
    return min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)
