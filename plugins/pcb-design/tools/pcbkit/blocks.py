# SPDX-License-Identifier: AGPL-3.0-only
"""Ready-drawn pieces that every schematic needs. All take the sheet first and return points to wire on from.

Coordinates are grid steps as in `sch`. Capacitor and resistor values may be a string or a
(value, fields) pair, for example ("100n", {"mpn": "...", "decouples": "U1.24"}).
"""
from .sch import P

C, R = "Device:C", "Device:R"
FP = {"C": "Capacitor_SMD:C_0402_1005Metric", "R": "Resistor_SMD:R_0402_1005Metric"}


def _spec(v):
    return (v[0], dict(v[1])) if isinstance(v, tuple) else (v, {})


def _cap(item):
    """(ref, value[, "U1.24" the pin it serves][, "0805"]) -> ref, value, fields, size"""
    value, kw = _spec(item[1])
    size = None
    for extra in item[2:]:
        if "." in str(extra):
            kw["decouples"] = extra
        else:
            size = str(extra)
    return item[0], value, kw, size


def _fp(kind, kw, size, s=None, value=None):
    if s is not None and s.project.stock.get(str(value), {}).get("footprint"):
        return kw                       # the parts file names the footprint
    metric = {"0402": "1005", "0603": "1608", "0805": "2012", "1206": "3216", "1210": "3225"}
    if size:
        kw.setdefault("fp", FP[kind].replace("0402_1005", "%s_%s" % (size, metric[size])))
    else:
        kw.setdefault("fp", FP[kind])
    return kw


def caps(s, at, items, rail=None, gnd="GND", pitch=8, end=None):
    """A row of capacitors between a supply rail and ground, in reading order.

    Order them as the current flows: largest first, the smallest nearest to the pin it serves.
    items: [("C1", "10u", "U1.24", "0805"), ("C2", "100n", "U1.24")]: reference, value, the pin it
    serves, size (when the value is not in the parts file); `at` is the rail's left end. With `rail` a
    supply arrow stands there. Returns the rail's right end (run the wire on to `end` with it).
    """
    x, y = at
    first = x + 3
    xs = [first + i * pitch for i in range(len(items))]
    right = P(end[0] if end else xs[-1], y)
    s.wire(P(x, y), right)
    if rail:
        s.power(rail, P(x, y))
    bottom = []
    for cx, it in zip(xs, items):
        ref, value, kw, size = _cap(it)
        part = s.part(ref, C, P(cx, y + 2), value, pin="1", **_fp("C", kw, size, s, value))
        s.wire(P(cx, y), part["1"])
        bottom.append(part["2"])
    if len(bottom) > 1:
        g = [b.down(1) for b in bottom]
        for b, q in zip(bottom, g):
            s.wire(b, q)
        s.wire(g[0], g[-1])
        s.gnd(g[0].down(0), gnd)
    else:
        s.gnd(bottom[0], gnd)
    return right


def pull(s, ref, value, node, net, length=3, size=None):
    """A resistor from the point `node` straight up to a supply, or down to ground."""
    value, kw = _spec(value)
    down = "GND" in net.upper() or net.upper().startswith("VSS")
    a = node.down(length) if down else node.up(length)
    part = s.part(ref, R, a, value, pin="1" if down else "2", **_fp("R", kw, size, s, value))
    s.wire(P(*node[:2]), a)
    s.power(net, part["2" if down else "1"])
    return part


def series(s, ref, value, start, length=3, size=None, lib=R, direction=1):
    """A horizontal two-pin part in line with `start`; returns the point on its far side."""
    value, kw = _spec(value)
    if lib == R:
        kw = _fp("R", kw, size, s, value)
    a = P(start[0] + direction * length, start[1])
    part = s.part(ref, lib, a, value, rot=90, pin="1", **kw)
    if part["2"].x * direction < a.x * direction:
        s.parts.pop()
        s.project._refs.pop(ref)
        part = s.part(ref, lib, a, value, rot=270, pin="1", **kw)
    s.wire(start, a)
    return part["2"]


def divider(s, at, top, bottom, rail=None, gnd="GND"):
    """Two resistors in a column, `top` pin on `at`; returns the tap. top/bottom: (ref, value)."""
    v, kw = _spec(top[1])
    a = s.part(top[0], R, at, v, pin="1", **_fp("R", kw, None, s, v))
    v, kw = _spec(bottom[1])
    tap = a["2"].down(2)
    b = s.part(bottom[0], R, tap.down(2), v, pin="1", **_fp("R", kw, None, s, v))
    s.wire(a["2"], b["1"])
    if rail:
        s.power(rail, a["1"])
    s.gnd(b["2"], gnd)
    return tap


def crystal(s, ref, value, osc_in, osc_out, caps, gnd="GND", dist=12, lib="Device:Crystal_GND24", fp=None, **fields):
    """A crystal beside two oscillator pins on one side of a chip, load capacitors to ground below.

    caps: ((ref, value), (ref, value)) for the in and out pin.
    """
    d = osc_in.d[0]
    ya, yb = sorted((osc_in.y, osc_out.y))
    upper, lower = (osc_in, osc_out) if osc_in.y < osc_out.y else (osc_out, osc_in)
    cup, clo = (caps[0], caps[1]) if upper is osc_in else (caps[1], caps[0])
    # the crystal lies between two vertical wires; the nearer one takes the lower pin
    near, far = P(lower.x + d * dist, yb), P(lower.x + d * (dist + 12), ya)
    y = yb + 7                                      # leaves room for the texts under the pin wires
    kw = dict(fields)
    if fp:
        kw["fp"] = fp
    part = s.part(ref, lib, P((near.x + far.x) / 2, y), value, text="top", **kw)
    left, right = sorted((q for q in part.pins if q.horizontal), key=lambda q: q.x)
    n, f = (left, right) if d > 0 else (right, left)
    s.wire(lower, P(near.x, yb), P(near.x, y))
    s.wire(P(near.x, y), n)
    s.wire(upper, P(far.x, ya), P(far.x, y))
    s.wire(P(far.x, y), f)
    grounds = []
    for (cref, cval), x in ((clo, near.x), (cup, far.x)):
        v, ckw = _spec(cval)
        c = s.part(cref, C, P(x, y + 4), v, pin="1", text="left" if x == min(near.x, far.x) else "right", **_fp("C", ckw, None, s, v))
        s.wire(P(x, y), c["1"])
        grounds.append(c["2"])
    base = grounds[0].down(2)
    for q in grounds:
        s.wire(q, P(q.x, base.y))
    s.wire(base, P(grounds[1].x, base.y))
    case = [q for q in part.pins if not q.horizontal]
    mid = P(part.at[0], base.y)
    for q in case:
        if q.d[1] > 0:
            s.wire(q, mid)
        else:                                       # an upper case pin gets its own ground symbol
            s.gnd(q, gnd)
    s.gnd(P(near.x, base.y), gnd)
    return part


def led(s, ref, value, rref, rvalue, node, net="GND", lib="Device:LED", **fields):
    """A resistor and an LED in line from `node` to the right, ending in ground or a supply."""
    kw = dict(fields)
    if value not in s.project.stock:
        kw.setdefault("fp", "LED_SMD:LED_0603_1608Metric")
    ground = "GND" in net.upper()
    q = series(s, rref, rvalue, node)
    part = s.part(ref, lib, P(q.x + 3, q.y), value, rot=180 if ground else 0, pin="A" if ground else "K", **kw)
    s.wire(q, part["A" if ground else "K"])
    s.power(net, part["K" if ground else "A"])
    return part
