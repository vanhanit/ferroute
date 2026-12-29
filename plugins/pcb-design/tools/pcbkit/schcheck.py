# SPDX-License-Identifier: AGPL-3.0-only
"""Checks a KiCad schematic: ERC, netlist against intent, and how well it reads."""
import json
import math
import re
import tempfile
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from pathlib import Path

from . import kicad, sexpr, symbol
from .sexpr import find, find_all, flag, value

G = 1.27
PAGES = {"A5": (210, 148), "A4": (297, 210), "A3": (420, 297), "A2": (594, 420), "A1": (841, 594), "A0": (1189, 841)}
GROUND = re.compile(r"^(.*GND.*|VSS\w*|EARTH|CHASSIS|VEE|-\d.*)$", re.I)


@dataclass
class SPin:
    number: str
    name: str
    kind: str
    x: float
    y: float
    d: tuple


@dataclass
class SPart:
    ref: str
    lib_id: str
    value: str
    fields: dict
    power: bool
    box: tuple
    pins: list
    texts: list = field(default_factory=list)
    at: tuple = (0, 0)
    units: int = 1


@dataclass
class Scene:
    name: str
    page: tuple
    parts: list
    wires: list
    labels: list      # (kind, net, x, y, angle, shape, box)
    texts: list       # (text, box)
    blocks: list
    sheets: list      # (name, file, box)


def _text_box(x, y, text, size, look, vertical=False, vlook="center"):
    """Estimated box of a text line; look is the side the text starts from."""
    lines = text.split("\n")
    w = max(len(t) for t in lines) * size * 0.88 / G
    h = len(lines) * size * 1.35 / G
    if vertical:
        w, h = h, w
        x0 = x - w / 2 if vlook == "center" else x - w
        y0 = {"left": y - h, "right": y, "center": y - h / 2}[look]
    else:
        x0 = {"left": x, "right": x - w, "center": x - w / 2}[look]
        y0 = {"center": y - h / 2, "bottom": y - h, "top": y}[vlook]
    return (x0, y0, x0 + w, y0 + h)


def _style(node):
    e = find(node, "effects") or []
    size = float((find(find(e, "font") or [], "size") or [0, 1.27])[1])
    just = [str(j) for j in (find(e, "justify") or [])[1:]]
    look = "left" if "left" in just else "right" if "right" in just else "center"
    vlook = "bottom" if "bottom" in just else "top" if "top" in just else "center"
    return size, look, vlook


def load(path):
    """Reads one sheet file into grid-step geometry."""
    root = sexpr.parse(Path(path).read_text(encoding="utf-8"))
    libs = {str(s[1]): s for s in find_all(find(root, "lib_symbols") or [], "symbol")}
    page = str(value(root, "paper", "A4"))
    size = PAGES.get(page)
    if size is None:
        p = find(root, "paper")
        size = (float(p[2]), float(p[3])) if len(p) > 3 else PAGES["A4"]
    if "portrait" in [str(a) for a in find(root, "paper") or []]:
        size = size[::-1]
    sc = Scene(Path(path).name, (size[0] / G, size[1] / G), [], [], [], [], [], [])

    def g(node):
        at = find(node, "at")
        return float(at[1]) / G, float(at[2]) / G, float(at[3]) if len(at) > 3 else 0.0

    for n in find_all(root, "symbol"):
        lib = libs.get(str(value(n, "lib_name", value(n, "lib_id", ""))))
        if lib is None:
            continue
        x, y, rot = g(n)
        unit = int(value(n, "unit", 1))
        m = symbol.matrix(int(rot), value(n, "mirror"))
        pr = sexpr.props(n)
        pins = []
        for p in symbol.lib_pins(lib):
            if p.unit in (0, unit):
                px, py = symbol.place(m, x, y, p.x / G, p.y / G)
                pins.append(SPin(p.number, p.name, p.kind, px, py, symbol.outward(m, p.angle)))
        box = symbol.box_on_sheet(m, x, y, [v / G for v in symbol.body_box(lib, unit)])
        part = SPart(pr.get("Reference", "?"), str(value(n, "lib_id", "")), pr.get("Value", ""), pr,
                     symbol.is_power(lib), box, pins, [], (x, y), symbol.unit_count(lib))
        for p in find_all(n, "property"):
            if flag(p, "hide") or flag(find(p, "effects") or [], "hide") or not str(p[2]):
                continue
            tx, ty, ta = g(p)
            ts, look, _ = _style(p)
            lx, ly = ((1, 0) if int(ta) % 180 == 0 else (0, 1))
            sx, sy = m[0] * lx + m[1] * ly, m[2] * lx + m[3] * ly
            if look != "center" and (sx < 0 or sy > 0):
                look = {"left": "right", "right": "left"}[look]
            part.texts.append((str(p[2]), _text_box(tx, ty, str(p[2]), ts, look, sx == 0)))
        sc.parts.append(part)
    for n in find_all(root, "wire"):
        a, b = [(float(q[1]) / G, float(q[2]) / G) for q in find_all(find(n, "pts"), "xy")][:2]
        sc.wires.append((a, b))
    for kind in ("label", "global_label", "hierarchical_label"):
        for n in find_all(root, kind):
            x, y, a = g(n)
            ts, look, _ = _style(n)
            pad = "" if kind == "label" else "  "
            bx = _text_box(x, y, str(n[1]) + pad, ts, "left" if int(a) in (0, 90) else "right", int(a) % 180 == 90, "bottom" if kind == "label" else "center")
            sc.labels.append((kind, str(n[1]), x, y, int(a), str(value(n, "shape", "")), bx))
    for n in find_all(root, "text"):
        x, y, a = g(n)
        ts, look, vl = _style(n)
        sc.texts.append((str(n[1]), _text_box(x, y, str(n[1]), ts, look, int(a) % 180 == 90, vl)))
    for n in find_all(root, "rectangle"):
        s, e = find(n, "start"), find(n, "end")
        xs, ys = sorted((float(s[1]) / G, float(e[1]) / G)), sorted((float(s[2]) / G, float(e[2]) / G))
        sc.blocks.append((xs[0], ys[0], xs[1], ys[1]))
    for n in find_all(root, "sheet"):
        x, y, _ = g(n)
        s = find(n, "size")
        pr = sexpr.props(n)
        sc.sheets.append((pr.get("Sheetname", pr.get("Sheet name", "?")), pr.get("Sheetfile", pr.get("Sheet file", "")),
                          (x, y, x + float(s[1]) / G, y + float(s[2]) / G)))
    return sc


# ---------------------------------------------------------------- readability

def _overlap(a, b, tol=0.0):
    return a[0] < b[2] - tol and b[0] < a[2] - tol and a[1] < b[3] - tol and b[1] < a[3] - tol


def _seg_in_box(s, b, tol):
    (ax, ay), (bx, by) = s
    return _overlap((min(ax, bx) - 1e-6, min(ay, by) - 1e-6, max(ax, bx) + 1e-6, max(ay, by) + 1e-6),
                    (b[0] + tol, b[1] + tol, b[2] - tol, b[3] - tol)) if b[2] - b[0] > 2 * tol and b[3] - b[1] > 2 * tol else False


def _on(pt, s):
    (ax, ay), (bx, by) = s
    return min(ax, bx) - 1e-6 <= pt[0] <= max(ax, bx) + 1e-6 and min(ay, by) - 1e-6 <= pt[1] <= max(ay, by) + 1e-6 and \
        abs((bx - ax) * (pt[1] - ay) - (by - ay) * (pt[0] - ax)) < 1e-6


def _crossings(wires):
    hor = [w for w in wires if w[0][1] == w[1][1]]
    ver = [w for w in wires if w[0][0] == w[1][0]]
    out = []
    for h in hor:
        x0, x1, y = min(h[0][0], h[1][0]), max(h[0][0], h[1][0]), h[0][1]
        for v in ver:
            y0, y1, x = min(v[0][1], v[1][1]), max(v[0][1], v[1][1]), v[0][0]
            if x0 + 1e-6 < x < x1 - 1e-6 and y0 + 1e-6 < y < y1 - 1e-6:
                out.append((x, y))
    return out


def _groups(sc):
    """Connects wires that touch at an end; returns a function point -> group id."""
    parent = list(range(len(sc.wires)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for i, a in enumerate(sc.wires):
        for j in range(i):
            b = sc.wires[j]
            if any(_on(p, b) for p in a) or any(_on(p, a) for p in b):
                parent[root(i)] = root(j)

    def group(pt):
        for i, w in enumerate(sc.wires):
            if _on(pt, w):
                return root(i)
        return None
    return group


def _pt(p):
    return "(%g,%g)" % (round(p[0], 1), round(p[1], 1))


def _few(items, n=5):
    items = list(dict.fromkeys(items))
    return ", ".join(items[:n]) + (" and %d more" % (len(items) - n) if len(items) > n else "")


def _pins_in_the_way(parts):
    """Parts whose pins run across, or right beside, the body or a pin of another part."""
    def stub(p, q):
        return ((q.x, q.y), (q.x if q.d[0] == 0 else min(max(q.x, p.box[0]), p.box[2]), q.y if q.d[1] == 0 else min(max(q.y, p.box[1]), p.box[3])))

    def box(s, by=0.0):
        (ax, ay), (bx, by_) = s
        return min(ax, bx) - by, min(ay, by_) - by, max(ax, bx) + by, max(ay, by_) + by
    out = []
    for i, a in enumerate(parts):
        for b in parts[:i]:
            if a.ref == b.ref:
                continue
            sa, sb = [stub(a, q) for q in a.pins], [stub(b, q) for q in b.pins]
            hit = any(_seg_in_box(s, o.box, 0.2) for ss, o in ((sa, b), (sb, a)) for s in ss)
            for s in sa:
                for t in sb:
                    if s[0] == t[0] or math.dist(*s) < 0.5 or math.dist(*t) < 0.5:
                        continue                        # joined at their ends, or no line to see
                    flat = s[0][1] == s[1][1], t[0][1] == t[1][1]
                    u, v = box(s), box(t)
                    if flat[0] != flat[1]:
                        hit |= _overlap(box(s, 1e-6), box(t, 1e-6)) and not (_on(s[0], t) or _on(t[0], s))
                    else:                               # side by side, nearer than the pins of one part ever are
                        k = 0 if flat[0] else 1
                        hit |= min(u[k + 2], v[k + 2]) - max(u[k], v[k]) > 0.1 and abs(u[1 - k] - v[1 - k]) < 1.01
            if hit:
                out.append("%s/%s (pins)" % (b.ref, a.ref))
    return out


def lint(sc):
    """Findings as (severity, rule, message). E = wrong or unreadable, W = a reviewer would ask."""
    out = []

    def add(sev, rule, msg):
        out.append((sev, rule, msg))
    real = [p for p in sc.parts if not p.power]
    off = [_pt(e) for w in sc.wires for e in w if any(abs(v - round(v)) > 0.02 for v in e)]
    off += ["%s.%s" % (p.ref, q.number) for p in sc.parts for q in p.pins if any(abs(v - round(v)) > 0.02 for v in (q.x, q.y))]
    if off:
        add("E", "off-grid", _few(off) + ": not on the 1.27 mm grid")
    diag = [_pt(w[0]) for w in sc.wires if abs(w[0][0] - w[1][0]) > 0.01 and abs(w[0][1] - w[1][1]) > 0.01]
    if diag:
        add("E", "diagonal", "wires at " + _few(diag))
    through = []
    for p in real:
        for w in sc.wires:
            if _seg_in_box(w, p.box, 0.4):
                through.append("%s at %s" % (p.ref, _pt(w[0])))
    if through:
        add("E", "wire-through-part", _few(through))
    over = []
    for i, a in enumerate(real):
        for b in real[:i]:
            if _overlap(a.box, b.box, 0.2):
                over.append("%s/%s" % (b.ref, a.ref))
    over += _pins_in_the_way(real)
    if over:
        add("E", "parts-overlap", _few(over))
    W, H = sc.page
    outside = [p.ref for p in real if p.box[0] < 9 or p.box[1] < 9 or p.box[2] > W - 9 or p.box[3] > H - 9]
    title = (W - 94, H - 35, W, H)
    outside += [p.ref + " (title block)" for p in real if _overlap(p.box, title)]
    if outside:
        add("E", "outside-page", _few(outside))

    texts = [(p.ref, t, b) for p in sc.parts for t, b in p.texts] + [("label", l[1], l[6]) for l in sc.labels] + \
            [("text", t, b) for t, b in sc.texts]
    stubs = [((q.x, q.y), (q.x if q.d[0] == 0 else min(max(q.x, p.box[0]), p.box[2]),
                           q.y if q.d[1] == 0 else min(max(q.y, p.box[1]), p.box[3]))) for p in real for q in p.pins]
    clash = []
    for i, (oa, ta, ba) in enumerate(texts):
        for ob, tb, bb in texts[:i]:
            if _overlap(ba, bb, 0.35):
                clash.append("%r on %r" % (ta[:24], tb[:24]))
        for p in real:
            if p.ref != oa and _overlap(ba, p.box, 0.05):
                clash.append("%r on %s" % (ta[:24], p.ref))
        if oa not in ("label",):
            for w in sc.wires + stubs:
                if _seg_in_box(w, ba, 0.35):
                    clash.append("wire through %r of %s" % (ta[:24], oa))
                    break
    if clash:
        add("W", "text-overlap", _few(clash, 6))

    ends = Counter(e for w in sc.wires for e in w)
    # stacked pins (all GND pins of a connector on one spot) count as one branch
    branches = {(round(q.x, 3), round(q.y, 3), q.d) for p in sc.parts for q in p.pins}
    for x, y, _ in branches:
        for e in list(ends):
            if abs(e[0] - x) < 0.01 and abs(e[1] - y) < 0.01:
                ends[e] += 1
    four = [_pt(e) for e, n in ends.items() if n >= 4]
    if four:
        add("W", "4-way-junction", _few(four) + ": offset one branch so that it cannot be read as a crossing")
    cross = _crossings(sc.wires)
    if len(cross) > max(2, len(real) // 8):
        add("W", "crossings", "%d wire crossings, first %s: move or mirror parts, or name one net" % (len(cross), _few([_pt(c) for c in cross])))

    bad = []
    for p in sc.parts:
        if p.power and p.value != "PWR_FLAG" and p.pins:
            up = p.box[1] < p.pins[0].y - 0.2 and abs(p.box[0] + p.box[2] - 2 * p.pins[0].x) < 2
            down = p.box[3] > p.pins[0].y + 0.2 and abs(p.box[0] + p.box[2] - 2 * p.pins[0].x) < 2
            if (GROUND.match(p.value) and not down) or (not GROUND.match(p.value) and not up):
                bad.append("%s at %s" % (p.value, _pt(p.at)))
    if bad:
        add("W", "power-direction", _few(bad) + ": supplies point up, grounds down")
    side = [l[1] for l in sc.labels if (l[5] == "input" and l[4] == 0 and l[2] > W / 2) or (l[5] == "output" and l[4] == 180 and l[2] < W / 2)]
    if side:
        add("W", "flow", _few(side) + ": inputs belong on the left, outputs on the right")

    group = _groups(sc) if len(sc.wires) < 1500 else (lambda pt: None)
    nets = defaultdict(list)
    for l in sc.labels:
        if l[0] == "label":
            nets[l[1]].append(l)
    near = []
    for name, ls in nets.items():
        if len(ls) == 2 and group((ls[0][2], ls[0][3])) != group((ls[1][2], ls[1][3])):
            dx, dy = abs(ls[0][2] - ls[1][2]), abs(ls[0][3] - ls[1][3])
            if dx + dy <= 24 and (dx < 0.01 or dy < 0.01):
                near.append(name)
    inside = []
    for b in sc.blocks:
        for name, ls in nets.items():
            here = {group((l[2], l[3])) or l[2:4] for l in ls if b[0] < l[2] < b[2] and b[1] < l[3] < b[3]}
            if len(here) >= 3:
                inside.append("%s x%d" % (name, len(here)))
    if inside:
        add("W", "labels-in-block", _few(inside) + ": inside one frame join the pins with wires, a label is for what leaves it")
    if near:
        add("W", "label-for-wire", _few(near) + ": both ends face each other, draw the wire")
    pin_groups = Counter(group((q.x, q.y)) for p in sc.parts for q in p.pins)
    lonely = [n for n, ls in nets.items() if len(ls) == 1 and pin_groups[group((ls[0][2], ls[0][3]))] < 2
              and not any(l[0] != "label" and l[1] == n for l in sc.labels)]
    labelled = {group((l[2], l[3])) for l in sc.labels}
    alone = []
    for p in real:
        gs = {group((q.x, q.y)) for q in p.pins} - {None}
        others = {group((q.x, q.y)) for o in real if o is not p for q in o.pins} - {None}
        if len(p.pins) > 1 and gs and gs & labelled and not gs & others:
            alone.append(p.ref)
    if len(real) >= 6 and len(alone) > 0.35 * len(real):
        add("W", "label-soup", "%d of %d parts hang on labels alone (%s): wire parts of one function together" % (len(alone), len(real), _few(alone)))
    if lonely:
        add("W", "single-label", _few(lonely) + ": the label leads nowhere else on the sheet")

    if any(_overlap(b, title) for b in sc.blocks):
        add("W", "block-on-title", "a frame covers the title block: make it lower or take a larger sheet")
    if sc.blocks:
        stray = [p.ref for p in real if not any(b[0] <= p.box[0] and b[1] <= p.box[1] and p.box[2] <= b[2] and p.box[3] <= b[3] for b in sc.blocks)]
        if stray:
            add("W", "outside-block", _few(stray) + ": in none of the framed functions")
    refs = [p.ref for p in real if "?" in p.ref]
    if refs:
        add("E", "not-annotated", _few(refs))
    skip = ("TP", "H", "MH", "FID", "LOGO", "JP", "NT", "#")
    todo = [p for p in real if not p.ref.startswith(skip)]
    nofp = [p.ref for p in todo if not p.fields.get("Footprint")]
    if nofp:
        add("W", "no-footprint", _few(nofp))
    nov = [p.ref for p in todo if not p.value or p.value in ("R", "C", "L", "D", "~")]
    if nov:
        add("W", "no-value", _few(nov))
    names = ("MPN", "Mpn", "mpn", "LCSC", "LCSC Part", "Part Number", "Manufacturer_Part_Number", "PartNumber", "Digikey", "Mouser")
    nompn = [p.ref for p in todo if not any(p.fields.get(k) for k in names)]
    if nompn:
        add("W", "no-part-number", _few(nompn))
    by_ref = {}
    for p in real:
        by_ref.setdefault(p.ref, p)
    far = []
    for p in real:
        t = p.fields.get("Decouples", "").split(".")[0]
        if t in by_ref:
            b = by_ref[t].box
            d = max(b[0] - p.at[0], p.at[0] - b[2], 0) + max(b[1] - p.at[1], p.at[1] - b[3], 0)
            same = any(k[0] <= min(b[0], p.box[0]) and k[1] <= min(b[1], p.box[1]) and k[2] >= max(b[2], p.box[2]) and k[3] >= max(b[3], p.box[3])
                       for k in sc.blocks)
            if d > (90 if same else 45):
                far.append("%s for %s" % (p.ref, t))
    if far:
        add("W", "decoupling-far", _few(far) + ": draw the capacitor beside its chip")
    return out


# ---------------------------------------------------------------- KiCad's own checks

def erc(path):
    """ERC findings as (severity, type, text), without the notes about missing library tables."""
    path = Path(path)
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        rep = Path(tmp).name + "/erc.json"
        kicad.run_cli(["sch", "erc", "--format", "json", "--severity-all", "-o", rep, path.name], cwd=path.parent)
        data = json.loads((path.parent / rep).read_text(encoding="utf-8"))
    out = []
    for sheet in data.get("sheets", []):
        for v in sheet.get("violations", []):
            if v.get("type") in ("lib_symbol_issues", "footprint_link_issues"):
                continue
            items = "; ".join("%s %s" % (i.get("description", ""), _pt([i["pos"]["x"] / 0.0127 / 1000 * 10, i["pos"]["y"] / 0.0127 / 1000 * 10]) if i.get("pos") else "")
                              for i in v.get("items", [])[:2])
            out.append((v.get("severity", "error"), v.get("type", "?"), "%s: %s" % (v.get("description", ""), items)))
    return out


def netlist(path):
    """{net: [(ref, pin, pin name, pin type)]} and {ref: component node} from KiCad's netlist export."""
    path = Path(path)
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        rel = Path(tmp).name + "/n.net"
        kicad.run_cli(["sch", "export", "netlist", "-o", rel, path.name], cwd=path.parent)
        root = sexpr.parse((path.parent / rel).read_text(encoding="utf-8"))
    nets = {}
    for n in find_all(find(root, "nets") or [], "net"):
        nodes = [(str(value(d, "ref")), str(value(d, "pin")), str(value(d, "pinfunction", "")), str(value(d, "pintype", ""))) for d in find_all(n, "node")]
        nets[str(value(n, "name", ""))] = nodes
    comps = {str(value(c, "ref")): c for c in find_all(find(root, "components") or [], "comp")}
    return nets, comps


def _natural(s):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", s)]


def net_lines(nets, limit=90):
    rows = []
    for name, nodes in sorted(nets.items(), key=lambda kv: (-len(kv[1]), kv[0])):
        if name.startswith("unconnected-") or len(nodes) < 2:
            continue
        rows.append("%s: %s" % (name.lstrip("/"), " ".join(sorted(("%s.%s" % n[:2] for n in nodes), key=_natural))))
    more = len(rows) - limit
    return rows[:limit] + (["... %d more nets" % more] if more > 0 else [])


def compare(nets, expected):
    """Differences between stated and drawn nets."""
    out = []
    have = {k.rsplit("/", 1)[-1]: {"%s.%s" % n[:2] for n in v} for k, v in nets.items()}
    for net, pins in expected.items():
        got = have.get(net.lstrip("/"))
        if got is None:
            out.append("net %s does not exist" % net)
            continue
        if pins - got:
            out.append("net %s misses %s" % (net, " ".join(sorted(pins - got, key=_natural))))
    return out


def sheet_files(path):
    """The root file and every child sheet file below it."""
    seen, todo = [], [Path(path)]
    while todo:
        p = todo.pop(0)
        if p in seen or not p.exists():
            continue
        seen.append(p)
        todo += [p.parent / f for _, f, _ in load(p).sheets if f]
    return seen


def report(path, expected=None, show_nets=True):
    """Prints the whole verdict. Returns 1 when something is wrong, else 0."""
    path = Path(path)
    errors = 0
    findings = [("KiCad ERC", s, t, m) for s, t, m in erc(path)]
    nets, comps = netlist(path)
    for d in compare(nets, expected or {}):
        findings.append(("intent", "error", "net", d))
    for f in sheet_files(path):
        for sev, rule, msg in lint(load(f)):
            findings.append((f.name, {"E": "error", "W": "warning"}[sev], rule, msg))
    groups = defaultdict(list)
    for src, sev, rule, msg in findings:
        groups[(sev, src, rule)].append(msg)
        errors += sev == "error"
    print("%s: %d parts, %d nets" % (path, len(comps), sum(len(v) > 1 for v in nets.values())))
    for (sev, src, rule), msgs in sorted(groups.items()):
        print("%s [%s] %s%s" % (sev.upper(), src, rule, " x%d" % len(msgs) if len(msgs) > 1 else ""))
        for m in msgs[:6]:
            print("   " + m)
    if show_nets:
        print("NETS")
        print("\n".join("  " + r for r in net_lines(nets)))
    print("RESULT: %s (%d errors, %d warnings)" % ("FAIL" if errors else "OK", errors, len(findings) - errors))
    return 1 if errors else 0
