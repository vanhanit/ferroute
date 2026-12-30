# SPDX-License-Identifier: AGPL-3.0-only
"""Builds and edits `.kicad_pcb` files: netlist in, footprints, outline, stack-up, pours, tracks.

Positions in all text files are millimetres from the board's top-left corner, x right, y down.
An angle turns counter-clockwise, as in KiCad.
"""
import math
import re
import tomllib
import uuid as _uuid
from pathlib import Path

from . import kicad, sexpr
from .sexpr import Q, find, find_all, flag, num, props, set_value, value

_NS = _uuid.UUID("9d0a1f64-2f0c-5c1c-8b1c-2f1c4e0c7a11")
ORIGIN = (100.0, 60.0)          # where the board's corner lies on the drawing sheet
FABS = tomllib.loads(Path(__file__).with_name("fabs.toml").read_text(encoding="utf-8"))


class BoardError(ValueError):
    pass


def uid(*key):
    return Q(str(_uuid.uuid5(_NS, "/".join(str(k) for k in key))))


def rotate(x, y, deg):
    """Counter-clockwise on the screen (y down)."""
    d = deg % 360
    if d in (0, 90, 180, 270):
        c, s = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}[d]
    else:
        c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    return x * c + y * s, -x * s + y * c


def _swap(layer):
    layer = str(layer)
    return Q({"F": "B", "B": "F"}[layer[0]] + layer[1:]) if layer[:2] in ("F.", "B.") else Q(layer)


# ---------------------------------------------------------------- footprints

def hull(pts):
    pts = sorted(set(pts))
    if len(pts) < 3:
        return pts

    def half(ps):
        out = []
        for p in ps:
            while len(out) > 1 and (out[-1][0] - out[-2][0]) * (p[1] - out[-2][1]) - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0]) <= 1e-9:
                out.pop()
            out.append(p)
        return out[:-1]
    return half(pts) + half(pts[::-1])


def convex_gap(a, b):
    """Separation of two convex polygons along the best axis; negative when they overlap."""
    best = -1e9
    for poly in (a, b):
        for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
            nx, ny = y1 - y0, x0 - x1
            n = math.hypot(nx, ny)
            if n < 1e-9:
                continue
            nx, ny = nx / n, ny / n
            pa, pb = [x * nx + y * ny for x, y in a], [x * nx + y * ny for x, y in b]
            best = max(best, min(pb) - max(pa), min(pa) - max(pb))
    return best


def _chain(segs):
    """Joins the pieces that follow the first one end to end; returns (points, unused pieces)."""
    chain, segs = list(segs[0]), segs[1:]
    while segs and math.dist(chain[0], chain[-1]) > 0.01:
        for i, s in enumerate(segs):
            if min(math.dist(s[0], chain[-1]), math.dist(s[-1], chain[-1])) < 0.01:
                chain += (s if math.dist(s[0], chain[-1]) < 0.01 else s[::-1])[1:]
                segs = segs[:i] + segs[i + 1:]
                break
        else:
            break
    return chain, segs


def convex_pieces(loop):
    """A simple polygon cut at the x of each corner into trapezoids; a convex one stays whole."""
    whole = hull(loop)
    if len(whole) < 3 or abs(_area2(whole) - _area2(loop)) < 1e-3:
        return [whole]
    out, xs = [], sorted({round(x, 6) for x, _ in loop})
    for x0, x1 in zip(xs, xs[1:]):
        if x1 - x0 < 1e-3:
            continue
        cuts = []
        for (ax, ay), (bx, by) in zip(loop, loop[1:] + loop[:1]):
            if min(ax, bx) < x0 + 1e-4 and max(ax, bx) > x1 - 1e-4:
                at = [ay + (by - ay) * (x - ax) / (bx - ax) for x in (x0, x1)]
                cuts.append((sum(at), at))
        cuts.sort()
        for (_, (a0, a1)), (_, (b0, b1)) in zip(cuts[::2], cuts[1::2]):
            out.append(hull([(x0, a0), (x1, a1), (x1, b1), (x0, b0)]))
    return out


def _area2(poly):
    return abs(sum(ax * by - bx * ay for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1])))


def _graphic_points(g):
    pts = []
    for k in ("start", "mid", "end"):
        c = find(g, k)
        if c:
            pts.append((float(c[1]), float(c[2])))
    if g[0].endswith("_rect") and len(pts) == 2:
        (x0, y0), (x1, y1) = pts
        pts += [(x0, y1), (x1, y0)]
    if g[0].endswith("_circle"):
        c, e = find(g, "center"), find(g, "end")
        r = math.hypot(float(e[1]) - float(c[1]), float(e[2]) - float(c[2]))
        pts = [(float(c[1]) + r * dx, float(c[2]) + r * dy) for dx in (-1, 1) for dy in (-1, 1)]
    if find(g, "pts"):
        pts += [(float(q[1]), float(q[2])) for q in find_all(find(g, "pts"), "xy")]
    return pts


class Pad:
    def __init__(self, fp, node):
        at = find(node, "at")
        self.fp, self.node = fp, node
        self.number, self.kind = str(node[1]), str(node[2])
        self.lx, self.ly = float(at[1]), float(at[2])
        self.angle = float(at[3]) if len(at) > 3 else 0.0
        s = find(node, "size")
        self.w, self.h = float(s[1]), float(s[2])
        self.layers = [str(a) for a in find(node, "layers")[1:]]

    net = property(lambda s: str(value(s.node, "net", "")) if len(find(s.node, "net") or []) == 2 else str((find(s.node, "net") or ["", "", ""])[-1]))

    @property
    def at(self):
        dx, dy = rotate(self.lx, self.ly, self.fp.rot)
        return self.fp.x + dx, self.fp.y + dy

    @property
    def box(self):
        """Half extents on the board, for the pad's own rotation."""
        a = math.radians(self.angle)
        c, s = abs(math.cos(a)), abs(math.sin(a))
        return (self.w * c + self.h * s) / 2, (self.w * s + self.h * c) / 2

    @property
    def corners(self):
        (x, y), (w, h) = self.at, self.box
        return [(x - w, y - h), (x + w, y - h), (x + w, y + h), (x - w, y + h)]

    @property
    def drilled(self):
        return self.kind in ("thru_hole", "np_thru_hole")

    @property
    def copper(self):
        """Copper layers as 'F', 'B' or '*'."""
        cu = [a for a in self.layers if a.endswith(".Cu")]
        return "*" if self.drilled or any(a.startswith("*") for a in cu) else (cu[0][0] if cu else "")


def _zone_points(z):
    for k in ("polygon", "filled_polygon"):
        for poly in find_all(z, k):
            yield from find_all(find(poly, "pts"), "xy")


class Footprint:
    def __init__(self, node):
        self.node = node
        at = find(node, "at")
        self.x, self.y = float(at[1]), float(at[2])
        self.rot = float(at[3]) % 360 if len(at) > 3 else 0.0
        self.pads = [Pad(self, p) for p in find_all(node, "pad")]

    lib_id = property(lambda s: str(s.node[1]))
    props = property(lambda s: props(s.node))
    ref = property(lambda s: s.props.get("Reference", ""))
    val = property(lambda s: s.props.get("Value", ""))
    side = property(lambda s: str(value(s.node, "layer"))[0])
    locked = property(lambda s: flag(s.node, "locked"))

    def pad(self, number):
        hits = [p for p in self.pads if p.number == str(number)]
        if not hits:
            raise BoardError("%s has no pad %s (pads: %s)" % (self.ref, number, " ".join(dict.fromkeys(p.number for p in self.pads))))
        return max(hits, key=lambda p: p.w * p.h)

    def local_courtyard(self):
        pts = []
        for g in self.node:
            if isinstance(g, list) and str(g[0]).startswith("fp_") and str(value(g, "layer", "")).endswith(".CrtYd"):
                pts += _graphic_points(g)
        if not pts:
            for p in self.pads:
                r = max(p.w, p.h) / 2 + 0.25
                pts += [(p.lx + r * dx, p.ly + r * dy) for dx in (-1, 1) for dy in (-1, 1)]
        return hull(pts)

    def courtyard(self):
        """The convex hull of the courtyard, on the board."""
        return hull(self._on_board(self.local_courtyard()))

    def courtyard_pieces(self):
        """The courtyard as convex polygons, on the board: modules with an antenna have stepped ones."""
        loops, segs = [], []
        for g in self.node:
            if isinstance(g, list) and str(g[0]).startswith("fp_") and str(value(g, "layer", "")).endswith(".CrtYd"):
                pts = _graphic_points(g)
                loops.append(hull(pts)) if g[0] in ("fp_rect", "fp_circle") else loops.append(pts) if g[0] == "fp_poly" else segs.append(pts)
        while segs:
            loop, segs = _chain(segs)
            if math.dist(loop[0], loop[-1]) > 0.01:
                return [self.courtyard()]                       # not closed
            loops.append(loop[:-1])
        return [self._on_board(p) for loop in loops for p in convex_pieces(loop)] or [self.courtyard()]

    def _on_board(self, pts):
        return [(self.x + dx, self.y + dy) for dx, dy in (rotate(x, y, self.rot) for x, y in pts)]

    def move(self, x=None, y=None, rot=None, side=None):
        """Moves, turns and flips the part and everything that hangs on it."""
        if side and side != self.side:
            self._flip()
        was = (self.x, self.y, self.rot)
        if rot is not None and (rot - self.rot) % 360:
            d = (rot - self.rot) % 360
            for n in self.node:
                if isinstance(n, list) and n[0] in ("pad", "property", "fp_text"):
                    at = find(n, "at")
                    a = (float(at[3]) if len(at) > 3 else 0.0) + d
                    at[3:] = [num(a % 360 if n[0] == "pad" else a % 180)] if a % 360 or n[0] != "pad" else []
            self.rot = rot % 360
        self.x = self.x if x is None else x
        self.y = self.y if y is None else y
        for z in find_all(self.node, "zone"):               # these alone are stored in board coordinates
            for q in _zone_points(z):
                dx, dy = rotate(float(q[1]) - was[0], float(q[2]) - was[1], self.rot - was[2])
                q[1:3] = [num(round(self.x + dx, 6)), num(round(self.y + dy, 6))]
        find(self.node, "at")[1:] = [num(self.x), num(self.y)] + ([num(self.rot)] if self.rot else [])
        self.pads = [Pad(self, p) for p in find_all(self.node, "pad")]

    def _flip(self):
        """Mirrors about the part's own x axis, as KiCad's flip does."""
        def walk(n):
            for c in n:
                if not isinstance(c, list) or not c:
                    continue
                if c[0] in ("start", "mid", "end", "center", "xy") and len(c) > 2:
                    c[2] = num(-float(c[2]))
                elif c[0] == "layer":
                    c[1] = _swap(c[1])
                elif c[0] == "layers":
                    c[1:] = [_swap(a) for a in c[1:]]
                elif c[0] == "chamfer":
                    flipped = {"top_left": "bottom_left", "bottom_left": "top_left", "top_right": "bottom_right", "bottom_right": "top_right"}
                    c[1:] = [flipped.get(a, a) for a in c[1:]]
                elif c[0] != "model":
                    walk(c)
        for z in find_all(self.node, "zone"):
            for q in _zone_points(z):
                q[2] = num(round(2 * self.y - float(q[2]), 6))
            for k in find_all(z, "layer") + find_all(z, "layers"):
                k[1:] = [_swap(a) for a in k[1:]]
        for n in self.node:
            if not isinstance(n, list) or n[0] in ("model", "at", "zone"):
                continue
            if n[0] == "layer":
                n[1] = _swap(n[1])
                continue
            at = find(n, "at") if n[0] in ("pad", "property", "fp_text") else None
            if at:
                at[2] = num(-float(at[2]))
                if len(at) > 3:
                    at[3] = num(-float(at[3]) % 360 if n[0] == "pad" else -float(at[3]) % 180)
                if n[0] == "pad":
                    off = find(find(n, "drill") or [], "offset")
                    if off:
                        off[2] = num(-float(off[2]))
                else:
                    e = find(n, "effects")
                    j = find(e, "justify")
                    if j is None:
                        e.append(["justify", "mirror"])
                    elif "mirror" in j:
                        j.remove("mirror")
                        if len(j) == 1:
                            e.remove(j)
                    else:
                        j.append("mirror")
            walk(n)
        self.rot = -self.rot % 360


# ---------------------------------------------------------------- the board

class Board:
    def __init__(self, path):
        self.path = Path(path)
        self.root = sexpr.parse(self.path.read_text(encoding="utf-8"))
        self.fps = [Footprint(n) for n in find_all(self.root, "footprint")]

    def save(self, path=None):
        Path(path or self.path).write_text(sexpr.dump(self.root) + "\n", encoding="utf-8")

    def part(self, ref):
        for f in self.fps:
            if f.ref == ref:
                return f
        raise BoardError("no part %s on the board" % ref)

    @property
    def outline(self):
        """Outline corners, in order where the edge is one closed chain (else the hull)."""
        segs = []
        for g in self.root:
            if isinstance(g, list) and str(g[0]).startswith("gr_") and str(value(g, "layer", "")) == "Edge.Cuts":
                pts = _graphic_points(g)
                if g[0] == "gr_rect":
                    (x0, y0), (x1, y1) = pts[:2]
                    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
                if g[0] == "gr_poly":
                    return pts
                if g[0] == "gr_circle":
                    return hull(pts)
                segs.append(pts)
        if not segs:
            return []
        chain = list(segs.pop(0))
        while segs:
            for i, s in enumerate(segs):
                if math.dist(s[0], chain[-1]) < 0.01:
                    chain += s[1:]
                elif math.dist(s[-1], chain[-1]) < 0.01:
                    chain += s[::-1][1:]
                else:
                    continue
                segs.pop(i)
                break
            else:
                return hull(chain + [p for s in segs for p in s])
        return chain[:-1] if math.dist(chain[0], chain[-1]) < 0.01 else chain

    @property
    def origin(self):
        o = self.outline
        return (min(p[0] for p in o), min(p[1] for p in o)) if o else ORIGIN

    @property
    def layers(self):
        return [str(l[1]) for l in find(self.root, "layers")[1:] if str(l[1]).endswith(".Cu")]

    def zones(self):
        """(net, layers) of every filled area that is no keep-out and no teardrop."""
        out = []
        for z in find_all(self.root, "zone"):
            if find(z, "keepout") or find(find(z, "attr") or [], "teardrop"):
                continue
            net = str(value(z, "net_name", value(z, "net", "")))
            ls = [str(a) for a in (find(z, "layers") or find(z, "layer"))[1:]]
            out.append((net, ls))
        return out

    def add(self, node):
        self.root.append(node)


LAYER_ROWS = [(9, "F.Adhes", "F.Adhesive"), (11, "B.Adhes", "B.Adhesive"), (13, "F.Paste", None), (15, "B.Paste", None),
              (5, "F.SilkS", "F.Silkscreen"), (7, "B.SilkS", "B.Silkscreen"), (1, "F.Mask", None), (3, "B.Mask", None),
              (17, "Dwgs.User", "User.Drawings"), (19, "Cmts.User", "User.Comments"), (21, "Eco1.User", "User.Eco1"),
              (23, "Eco2.User", "User.Eco2"), (25, "Edge.Cuts", None), (27, "Margin", None), (31, "F.CrtYd", "F.Courtyard"),
              (29, "B.CrtYd", "B.Courtyard"), (35, "F.Fab", None), (33, "B.Fab", None), (39, "User.1", None)]


def copper_names(n):
    return ["F.Cu"] + ["In%d.Cu" % i for i in range(1, n - 1)] + ["B.Cu"]


def stackup_of(cfg):
    s = cfg.get("stackup", "2l-1.6")
    if isinstance(s, str):
        if s not in FABS["stackup"]:
            raise BoardError("unknown stackup %r; known: %s, or give a table" % (s, ", ".join(FABS["stackup"])))
        s = FABS["stackup"][s]
    if len(s["copper"]) != len(s["dielectric"]) + 1:
        raise BoardError("a stackup needs one dielectric fewer than copper layers")
    return s


def _stackup_node(st, finish):
    n = ["stackup", ["layer", Q("F.SilkS"), ["type", Q("Top Silk Screen")]], ["layer", Q("F.Paste"), ["type", Q("Top Solder Paste")]],
         ["layer", Q("F.Mask"), ["type", Q("Top Solder Mask")], ["thickness", 0.01]]]
    names = copper_names(len(st["copper"]))
    for i, (name, t) in enumerate(zip(names, st["copper"])):
        n.append(["layer", Q(name), ["type", Q("copper")], ["thickness", t]])
        if i < len(st["dielectric"]):
            kind, h, er = st["dielectric"][i]
            n.append(["layer", Q("dielectric %d" % (i + 1)), ["type", Q(kind)], ["thickness", h], ["material", Q("FR4")],
                      ["epsilon_r", er], ["loss_tangent", 0.02]])
    n += [["layer", Q("B.Mask"), ["type", Q("Bottom Solder Mask")], ["thickness", 0.01]], ["layer", Q("B.Paste"), ["type", Q("Bottom Solder Paste")]],
          ["layer", Q("B.SilkS"), ["type", Q("Bottom Silk Screen")]], ["copper_finish", Q(finish)], ["dielectric_constraints", "no"]]
    return n


def new_board(cfg, title=""):
    """An empty board with layers, stack-up and rules-relevant setup."""
    st = stackup_of(cfg)
    names = copper_names(len(st["copper"]))
    planes = {l for z in cfg.get("zone", []) for l in z.get("layers", []) if l.startswith("In")}
    ids = {"F.Cu": 0, "B.Cu": 2}
    rows = [[ids.get(n, 2 * i + 2 if n != "B.Cu" else 2), Q(n), "power" if n in planes else "signal"] for i, n in enumerate(names)]
    rows = [rows[0]] + [[4 + 2 * i, r[1], r[2]] for i, r in enumerate(rows[1:-1])] + ([rows[-1]] if len(rows) > 1 else [])
    rows += [[i, Q(n), "user"] + ([Q(long)] if long else []) for i, n, long in LAYER_ROWS]
    thick = round(sum(st["copper"]) + sum(d[1] for d in st["dielectric"]) + 0.02, 4)
    return ["kicad_pcb", ["version", 20260206], ["generator", Q("pcbkit")], ["generator_version", Q("10.0")],
            ["general", ["thickness", thick], ["legacy_teardrops", "no"]], ["paper", Q("A4")],
            ["title_block", ["title", Q(title)]], ["layers"] + rows,
            ["setup", _stackup_node(st, cfg.get("finish", "ENIG")), ["pad_to_mask_clearance", 0],
             ["allow_soldermask_bridges_in_footprints", "no"], ["tenting", ["front", "yes"], ["back", "yes"]]],
            ["embedded_fonts", "no"]]


def _outline_nodes(cfg):
    ox, oy = ORIGIN
    st = [["stroke", ["width", 0.1], ["type", "solid"]], ["layer", Q("Edge.Cuts")]]
    pts = cfg.get("outline_mm")
    if pts:
        pairs = list(zip(pts, pts[1:] + pts[:1]))
        return [["gr_line", ["start", ox + a[0], oy + a[1]], ["end", ox + b[0], oy + b[1]]] + st for a, b in pairs]
    w, h = cfg["size_mm"]
    r = float(cfg.get("corner_mm", 0))
    x0, y0, x1, y1 = ox, oy, ox + w, oy + h
    if r <= 0:
        return [["gr_rect", ["start", x0, y0], ["end", x1, y1]] + [st[0], ["fill", "no"], st[1]]]
    k = r * (1 - math.sqrt(0.5))
    out = [["gr_line", ["start", *a], ["end", *b]] + st for a, b in (
        ((x0 + r, y0), (x1 - r, y0)), ((x1, y0 + r), (x1, y1 - r)), ((x1 - r, y1), (x0 + r, y1)), ((x0, y1 - r), (x0, y0 + r)))]
    out += [["gr_arc", ["start", *a], ["mid", *m], ["end", *b]] + st for a, m, b in (
        ((x1 - r, y0), (x1 - k, y0 + k), (x1, y0 + r)), ((x1, y1 - r), (x1 - k, y1 - k), (x1 - r, y1)),
        ((x0 + r, y1), (x0 + k, y1 - k), (x0, y1 - r)), ((x0, y0 + r), (x0 + k, y0 + k), (x0 + r, y0)))]
    return out


def _corners(cfg, inset):
    ox, oy = ORIGIN
    if cfg.get("outline_mm"):
        return [(ox + x, oy + y) for x, y in cfg["outline_mm"]]
    w, h = cfg["size_mm"]
    return [(ox + inset, oy + inset), (ox + w - inset, oy + inset), (ox + w - inset, oy + h - inset), (ox + inset, oy + h - inset)]


def _zone_node(net, layers, pts, i, z, fab):
    n = ["zone"] + ([["net", Q(net)]] if net else []) + [["layers"] + [Q(l) for l in layers], ["uuid", uid("cfg-zone", i)]]
    if z.get("name"):
        n.append(["name", Q(z["name"])])
    n += [["hatch", "edge", 0.5], ["priority", int(z.get("priority", 0))]]
    if net:
        n.append(["connect_pads"] + ([] if z.get("pads", "thermal") == "thermal" else ["yes" if z["pads"] == "solid" else "thru_hole_only"])
                 + [["clearance", z.get("clearance", max(0.2, fab["space"]))]])
        n += [["min_thickness", z.get("min_width", 0.2)],
              ["fill", ["thermal_gap", z.get("thermal_gap", 0.25)], ["thermal_bridge_width", z.get("thermal_width", 0.3)],
               ["island_removal_mode", 0]]]
    else:
        no = set(z.get("no", ["tracks", "vias", "copperpour"]))
        n += [["connect_pads", ["clearance", 0]], ["min_thickness", 0.2],
              ["keepout"] + [[k, "not_allowed" if k in no else "allowed"] for k in ("tracks", "vias", "pads", "copperpour", "footprints")],
              ["fill", ["thermal_gap", 0.5], ["thermal_bridge_width", 0.5]]]
    n.append(["polygon", ["pts"] + [["xy", x, y] for x, y in pts]])
    return n


def apply_config(board, cfg):
    """Draws outline, pours, keep-outs, mounting holes and texts of the board file (again)."""
    keep = []
    ids = {str(uid(t, i)) for t in ("cfg-zone", "cfg-edge", "cfg-text") for i in range(400)}
    for n in board.root:
        if isinstance(n, list) and str(value(n, "uuid", "")) in ids:
            continue
        keep.append(n)
    board.root = keep
    ox, oy = ORIGIN
    has_edge = any(isinstance(n, list) and str(value(n, "layer", "")) == "Edge.Cuts" for n in board.root)
    if not has_edge:
        for i, n in enumerate(_outline_nodes(cfg)):
            board.add(n + [["uuid", uid("cfg-edge", i)]])
    fab = fab_of(cfg)
    known = set(copper_names(len(stackup_of(cfg)["copper"])))
    for i, z in enumerate(cfg.get("zone", []) + [dict(k, net=None) for k in cfg.get("keepout", [])]):
        layers = z.get("layers") or sorted(known)
        bad = set(layers) - known
        if bad:
            raise BoardError("zone %s: no layer %s on this board" % (z.get("net"), ", ".join(bad)))
        if z.get("rect"):
            x, y, w, h = z["rect"]
            pts = [(ox + x, oy + y), (ox + x + w, oy + y), (ox + x + w, oy + y + h), (ox + x, oy + y + h)]
        elif z.get("outline_mm"):
            pts = [(ox + x, oy + y) for x, y in z["outline_mm"]]
        else:
            pts = _corners(cfg, 0.0 if z.get("net") is None else z.get("inset", fab["edge"]))
        board.add(_zone_node(z.get("net"), layers, pts, i, z, fab))
    for i, t in enumerate(cfg.get("text", [])):
        layer = t.get("layer", "F.SilkS")
        size = t.get("size", 1.0)
        e = ["effects", ["font", ["size", size, size], ["thickness", t.get("width", 0.15)]]]
        if layer.startswith("B."):
            e.append(["justify", "mirror"])
        board.add(["gr_text", Q(t["text"]), ["at", ox + t["at"][0], oy + t["at"][1], t.get("rot", 0)], ["layer", Q(layer)], ["uuid", uid("cfg-text", i)], e])


def fab_of(cfg):
    f = cfg.get("fab", "standard")
    if isinstance(f, str):
        if f not in FABS["fab"]:
            raise BoardError("unknown fab %r; known: %s, or give a table" % (f, ", ".join(FABS["fab"])))
        f = FABS["fab"][f]
    return dict(FABS["fab"]["standard"], **f)


# ---------------------------------------------------------------- schematic -> board

def _embed(lib_id, ref, root):
    """A library footprint as a board footprint."""
    n = kicad.load_footprint(lib_id, root)
    out = ["footprint", Q(lib_id), ["layer", Q("F.Cu")], ["uuid", uid("fp", ref)], ["at", 0, 0]]
    count = 0
    for c in n[2:]:
        if isinstance(c, list) and c[0] in ("version", "generator", "generator_version", "layer", "uuid", "tedit"):
            continue
        if isinstance(c, list) and (str(c[0]).startswith("fp_") or c[0] in ("pad", "property", "zone")):
            c = [x for x in c if not (isinstance(x, list) and x[0] in ("uuid", "tstamp"))]
            c.append(["uuid", uid("fp", ref, count)])
            count += 1
        out.append(c)
    return out


def _pad_shapes(fp):
    keys = ("size", "drill", "layers", "roundrect_rratio", "chamfer_ratio", "chamfer", "options", "primitives")
    return sorted((p.number, p.kind, str(p.node[3]), round(p.at[0], 4), round(p.at[1], 4), round(p.angle % 180, 3),
                   repr([find(p.node, k) for k in keys])) for p in fp.pads)


def _set_props(node, ref, wanted):
    have = {str(p[1]): p for p in find_all(node, "property")}
    for k, v in wanted.items():
        if k in have:
            have[k][2] = Q(v)
        else:
            at = next(i for i, c in enumerate(node) if isinstance(c, list) and c[0] == "property") if have else 5
            node.insert(at + len(have), ["property", Q(k), Q(v), ["at", 0, 0, 0], ["layer", Q("F.Fab")], ["hide", "yes"],
                                         ["uuid", uid("fp", ref, "prop", k)], ["effects", ["font", ["size", 1, 1], ["thickness", 0.15]]]])
            have[k] = True


def _comp_info(c):
    fields = {}
    for f in find_all(find(c, "fields") or [], "field"):
        name = str(value(f, "name", ""))
        text = [a for a in f[1:] if not isinstance(a, list)]
        fields[name] = str(text[0]) if text else ""
    sp = find(c, "sheetpath") or []
    stamps = [str(a) for a in (find(c, "tstamps") or ["", ""])[1:]]
    attrs = {str(value(p, "name", "")) for p in find_all(c, "property")}
    return {"value": str(value(c, "value", "")), "footprint": str(value(c, "footprint", "")), "fields": fields,
            "datasheet": str(value(c, "datasheet", "")), "description": str(value(c, "description", "")),
            "path": str(value(sp, "tstamps", "/")) + (stamps[0] if stamps else ""),
            "sheet": str(value(sp, "names", "/")), "attrs": attrs,
            "sheetfile": next((str(value(p, "value", "")) for p in find_all(c, "property") if str(value(p, "name", "")) == "Sheetfile"), "")}


def sync(sch, pcb, cfg):
    """Brings the board up to date with the schematic. Returns the lines to report."""
    from .schcheck import _natural, netlist
    sch, pcb = Path(sch), Path(pcb)
    nets, comps = netlist(sch)
    log = []
    if pcb.exists():
        board = Board(pcb)
    else:
        board = Board.__new__(Board)
        board.path, board.root, board.fps = pcb, new_board(cfg, sch.stem), []
        log.append("new board, %d copper layers" % len(board.layers))
    apply_config(board, cfg)
    pin_net, pin_info = {}, {}
    for name, nodes in nets.items():
        for ref, pin, fn, kind in nodes:
            pin_net[(ref, pin)] = name
            pin_info[(ref, pin)] = fn, kind
    infos = {r: _comp_info(c) for r, c in comps.items()}
    by_path = {str(value(f.node, "path", "")): f for f in board.fps}
    out = board.outline
    right = max((p[0] for p in out), default=ORIGIN[0]) + 5
    top = min((p[1] for p in out), default=ORIGIN[1])
    cx, cy, row = right, top, 0.0
    alive = set()
    for ref in sorted(infos, key=_natural):
        info = infos[ref]
        if "exclude_from_board" in info["attrs"]:
            continue
        if not info["footprint"]:
            log.append("%s has no footprint: left out" % ref)
            continue
        fp = by_path.get(info["path"]) or next((f for f in board.fps if f.ref == ref), None)
        fresh = None
        if fp and (fp.lib_id != info["footprint"] or kicad.is_own("fp", fp.lib_id, pcb.parent)):
            fresh = Footprint(_embed(info["footprint"], ref, pcb.parent))
            fresh.move(fp.x, fp.y, fp.rot, fp.side)
            if fp.lib_id == fresh.lib_id and _pad_shapes(fp) == _pad_shapes(fresh):
                fresh = None                            # the project's own footprint has not been edited
        if fresh:
            if fp.locked:
                fresh.node.insert(2, ["locked", "yes"])
            i = next(i for i, n in enumerate(board.root) if n is fp.node)
            board.root[i] = fresh.node
            board.fps[board.fps.index(fp)] = fresh
            log.append("%s: footprint %s" % (ref, "%s -> %s" % (fp.lib_id, fresh.lib_id) if fp.lib_id != fresh.lib_id else "read again from " + fp.lib_id))
            fp = fresh
        if fp is None:
            fp = Footprint(_embed(info["footprint"], ref, pcb.parent))
            c = fp.courtyard()
            w, h = max(p[0] for p in c) - min(p[0] for p in c), max(p[1] for p in c) - min(p[1] for p in c)
            if cx + w > right + 60:
                cx, cy, row = right, cy + row + 1, 0.0
            fp.move(round(cx - min(p[0] for p in c), 2), round(cy - min(p[1] for p in c), 2))
            cx, row = cx + w + 1, max(row, h)
            board.add(fp.node)
            board.fps.append(fp)
            log.append("+ %s" % ref)
        alive.add(id(fp))
        n = fp.node
        wanted = {"Reference": ref, "Value": info["value"], "Datasheet": info["datasheet"], "Description": info["description"]}
        wanted.update({k: v for k, v in info["fields"].items() if k not in ("Footprint", "Reference", "Value")})
        _set_props(n, ref, wanted)
        set_value(n, "path", Q(info["path"]))
        set_value(n, "sheetname", Q(info["sheet"]))
        set_value(n, "sheetfile", Q(info["sheetfile"] or sch.name))
        attr = find(n, "attr")
        for flag_ in ("dnp", "exclude_from_bom"):       # the schematic decides, as KiCad's parity check wants it
            want = flag_ in info["attrs"]
            if want and attr is None:
                attr = ["attr", flag_]
                n.append(attr)
            elif attr is not None and want != (flag_ in attr):
                attr.append(flag_) if want else attr.remove(flag_)
        for p in fp.pads:
            net = pin_net.get((ref, p.number))
            p.node[:] = [c for c in p.node if not (isinstance(c, list) and c[0] in ("net", "pinfunction", "pintype"))]
            if net:
                p.node.append(["net", Q(net)])
                for key, text in zip(("pinfunction", "pintype"), pin_info[(ref, p.number)]):
                    if text:
                        p.node.append([key, Q(text)])
        order = {"model": 2, "embedded_fonts": 1}
        n[2:] = sorted(n[2:], key=lambda c: order.get(c[0], 0) if isinstance(c, list) else 0)
    for f in list(board.fps):
        if id(f) not in alive and "board_only" not in (find(f.node, "attr") or []):
            board.fps.remove(f)
            board.root = [x for x in board.root if x is not f.node]
            log.append("- %s (not in the schematic)" % f.ref)
    for i, h in enumerate(cfg.get("hole", [])):
        ref = h.get("ref", "H%d" % (i + 1))
        lib = h.get("fp", "MountingHole:MountingHole_3.2mm_M3")
        f = next((f for f in board.fps if f.ref == ref), None)
        if f is None:
            f = Footprint(_embed(lib, ref, pcb.parent))
            f.node.insert(2, ["locked", "yes"])
            _set_props(f.node, ref, {"Reference": ref})
            attr = find(f.node, "attr")
            extra = ["board_only", "exclude_from_pos_files", "exclude_from_bom"]
            if attr is None:
                f.node.append(["attr"] + extra)
            else:
                attr += [a for a in extra if a not in attr]
            board.add(f.node)
            board.fps.append(f)
        f.move(ORIGIN[0] + h["at"][0], ORIGIN[1] + h["at"][1])
        for p in f.pads:
            if h.get("net") and p.kind != "np_thru_hole":
                set_value(p.node, "net", Q(h["net"]))
    fonts = [n for n in board.root if isinstance(n, list) and n[0] == "embedded_fonts"]
    board.root = [n for n in board.root if n not in fonts] + fonts
    board.save()
    added = [l for l in log if l.startswith("+ ")]
    return [l for l in log if not l.startswith("+ ")] + (["added %d parts beside the outline: %s" % (len(added), " ".join(l[2:] for l in added))] if added else [])


# ---------------------------------------------------------------- placement file

def read_place(text):
    """Lines `REF x y [rot] [F|B] [lock]`; `#` starts a comment."""
    out = {}
    for i, line in enumerate(text.splitlines(), 1):
        t = line.split("#")[0].split()
        if not t:
            continue
        try:
            spec = {"x": float(t[1]), "y": float(t[2]), "rot": 0.0, "side": "F", "lock": False}
            for a in t[3:]:
                if a in ("F", "B"):
                    spec["side"] = a
                elif a == "lock":
                    spec["lock"] = True
                else:
                    spec["rot"] = float(a)
        except (IndexError, ValueError):
            raise BoardError("placement line %d is not `REF x y [rot] [F|B] [lock]`: %s" % (i, line)) from None
        if t[0] in out:
            raise BoardError("placement line %d: %s is placed twice" % (i, t[0]))
        out[t[0]] = spec
    return out


def set_lock(node, lock):
    node[:] = [c for c in node if not (isinstance(c, list) and c[0] == "locked")]
    if lock:
        node.insert(2, ["locked", "yes"])


def apply_place(board, places):
    ox, oy = board.origin
    for ref, s in places.items():
        f = board.part(ref)
        f.move(round(ox + s["x"], 4), round(oy + s["y"], 4), s["rot"], s["side"])
        set_lock(f.node, s["lock"])


def dump_place(board):
    from .schcheck import _natural
    ox, oy = board.origin
    rows = []
    for f in sorted(board.fps, key=lambda f: _natural(f.ref)):
        if "board_only" in (find(f.node, "attr") or []):
            continue
        rows.append("%-6s %7s %7s %4s%s%s" % (f.ref, num(f.x - ox), num(f.y - oy), num(f.rot), " B" if f.side == "B" else "", " lock" if f.locked else ""))
    return "\n".join(rows) + "\n"


# ---------------------------------------------------------------- hand-laid tracks

def _pad_axis(q):
    """The direction in which a trace should leave a pad: along its longer side, "any" for a compact one."""
    w, h = q.box
    return "x" if w > 1.3 * h else "y" if h > 1.3 * w else "any"


def _box_round(a, b, half):
    """Four corners of a trace from a to b."""
    n = math.dist(a, b) or 1.0
    ux, uy = (b[0] - a[0]) / n * half, (b[1] - a[1]) / n * half
    return [(a[0] - uy, a[1] + ux), (b[0] - uy, b[1] + ux), (b[0] + uy, b[1] - ux), (a[0] + uy, a[1] - ux)]


class _Run:
    """One hand-laid trace on one layer."""

    def __init__(self, net, layer, width, pts=()):
        self.net, self.layer, self.width, self.pts, self.fixed = net, layer, width, list(pts), set()

    def chamfered(self, joints, free, most=1.0):
        """The points with right angles cut off.

        joints: points of the net's other traces, which must stay on copper. free(a, b): whether a trace fits there."""
        out = self.pts[:1]
        for a, p, b in zip(self.pts, self.pts[1:], self.pts[2:]):
            u, v = (a[0] - p[0], a[1] - p[1]), (b[0] - p[0], b[1] - p[1])
            lu, lv = math.hypot(*u), math.hypot(*v)
            cut, new = min(lu / 2, lv / 2, most), [p]
            square = lu and lv and abs(u[0] * v[0] + u[1] * v[1]) < 1e-6 * lu * lv
            while square and p not in self.fixed and cut >= 0.05:
                q, r = ((round(p[0] + w[0] / l * cut, 6), round(p[1] + w[1] / l * cut, 6)) for w, l in ((u, lu), (v, lv)))
                lost = any(math.dist(j, p) + math.dist(j, e) < math.dist(p, e) + 1e-6 and math.dist(j, e) > 1e-6 for j in joints for e in (q, r))
                if free(q, r) and not lost:
                    new = [q, r]
                    break
                cut /= 2
            out += new[1:] if math.dist(out[-1], new[0]) < 1e-5 else new
        return out + self.pts[1:][-1:]


def _octilinear(a, b, before=None, start=None, end=None):
    """The way from a to b in 0/45/90 degree legs that turns least sharply out of direction `before`.

    start, end: the axis of a pad at that end ("x", "y" or "any"); a trace crosses the pad's edge squarely.
    """
    dx, dy = b[0] - a[0], b[1] - a[1]
    if abs(dx) < 1e-5 or abs(dy) < 1e-5 or abs(abs(dx) - abs(dy)) < 1e-5:
        return [a, b]
    d = min(abs(dx), abs(dy))
    sx, sy = math.copysign(1, dx), math.copysign(1, dy)
    flat = abs(dx) > abs(dy)
    long = max(abs(dx), abs(dy)) - d

    def way(first):                                 # length of the straight part before the diagonal
        p = (a[0] + sx * first, a[1]) if flat else (a[0], a[1] + sy * first)
        q = (p[0] + sx * d, p[1] + sy * d)
        return [r for i, r in enumerate((a, p, q, b)) if i in (0, 3) or math.dist(r, a) > 1e-6 and math.dist(r, b) > 1e-6]

    def cost(path):
        legs = [(v[0] - u[0], v[1] - u[1]) for u, v in zip(path, path[1:])]
        c = 0.1 * len(legs)
        if before:
            k = (before[0] * legs[0][0] + before[1] * legs[0][1]) / (math.hypot(*before) * math.hypot(*legs[0]) or 1)
            c += 0 if k > 0.99 else 0.3 if k > 0.6 else 10
        for axis, leg in ((start, legs[0]), (end, legs[-1])):
            across, up = abs(leg[0]) > 1e-6, abs(leg[1]) > 1e-6
            if axis and (across and up or axis == "x" and up or axis == "y" and across):
                c += 1 if axis == "any" else 3
        return c
    return min((way(long / 2), way(0), way(long)), key=cost)


def _pair(board, t, i):
    """The two route lines of a `pair` line."""
    try:
        nets, width, gap, layer = t[1:3], float(t[3]), float(t[4]), t[5]
        middle = [tuple(float(v) for v in p.split(",")) for p in t[8:-2]]
        if len(middle) < 2 or any("," in p for p in t[6:8] + t[-2:]):
            raise ValueError
    except (ValueError, IndexError):
        raise BoardError("route line %d is not `pair NET+ NET- width gap layer PAD+ PAD- x,y x,y ... PAD+ PAD-`" % i) from None
    line = [middle[0]]
    for p in middle[1:]:
        line += _octilinear(line[-1], p, (line[-1][0] - line[-2][0], line[-1][1] - line[-2][1]) if len(line) > 1 else None)[1:]
    half = (width + gap) / 2
    ox, oy = board.origin
    first = board.part(t[6].partition(".")[0]).pad(t[6].partition(".")[2]).at
    dx, dy = line[1][0] - line[0][0], line[1][1] - line[0][1]
    side = 1 if dx * (first[1] - oy - line[0][1]) - dy * (first[0] - ox - line[0][0]) > 0 else -1
    out = []
    for k, net in enumerate(nets):
        h = half * side * (1 - 2 * k)
        pts = []
        for j, p in enumerate(line):
            dirs = [(b[0] - a[0], b[1] - a[1]) for a, b in zip(line, line[1:])]
            use = [dirs[m] for m in (j - 1, j) if 0 <= m < len(dirs)]
            normals = [(-v / math.hypot(u, v), u / math.hypot(u, v)) for u, v in use]
            nx, ny = sum(q[0] for q in normals), sum(q[1] for q in normals)
            f = h * len(normals) / (nx * nx + ny * ny)
            pts.append("%.8f,%.8f" % (p[0] + nx * f, p[1] + ny * f))
        out.append([net, str(width), layer, t[6 + k]] + pts + [t[-2 + k]])
    return out


def apply_routes(board, text, fab):
    """Lines `NET width layer point point ...`, for the few traces that are laid by hand.

    A point is `C5.1` (pad centre), `x,y` or `+dx,dy` from the point before. `v` drops a via there,
    `v:B.Cu` also goes on in that layer, `v0.6/0.3` sets its size. Everything is locked, so that the
    router builds round it. A second run replaces the first.
    `pair NET+ NET- width gap layer U1.1 U1.2 x,y x,y ... J1.3 J1.2`: a coupled pair along the centre
    line x,y ...; the pads at both ends stand in the order of the nets.
    Right angles between the points are cut to 45 degrees, unless another line of the net joins there.
    `drop GND +3V3`: a via beside the pads of these nets, see `routed.drops`.
    """
    ids = {str(uid("hand", i)) for i in range(4000)}
    board.root = [n for n in board.root if not (isinstance(n, list) and str(value(n, "uuid", "")) in ids)]
    ox, oy = board.origin
    n, made, drops, todo, runs = 0, [], [], [], []
    for i, line in enumerate(text.splitlines(), 1):
        t = line.split("#")[0].split()
        if not t:
            continue
        if t[0] == "drop":
            drops += t[1:]
            continue
        if t[0] == "pair":
            lines = _pair(board, t, i)
        else:
            lines = [t]
        todo += [(i, line, u) for u in lines]
    for i, line, t in todo:
        if len(t) < 5:
            raise BoardError("route line %d needs `NET width layer point point`: %s" % (i, line))
        net, layer, pts = t[0], t[2], t[3:]
        width = float(t[1])
        if layer not in board.layers:
            raise BoardError("route line %d: no layer %s" % (i, layer))
        prev, before, axis = None, None, None
        runs.append(_Run(net, layer, width))
        for tok in pts:
            m = re.match(r"^v(?:([\d.]+)/([\d.]+))?(?::(\S+))?$", tok)
            if m:
                if prev is None:
                    raise BoardError("route line %d: a via needs a point before it" % i)
                size, drill = float(m.group(1) or fab["via"]), float(m.group(2) or fab["drill"])
                board.add(["via", ["at", prev[0], prev[1]], ["size", size], ["drill", drill], ["layers", Q("F.Cu"), Q("B.Cu")],
                           ["locked", "yes"], ["net", Q(net)], ["uuid", uid("hand", n)]])
                n += 1
                layer = m.group(3) or layer
                runs.append(_Run(net, layer, width, [prev]))
                continue
            if re.match(r"^\+?-?[\d.]+,-?[\d.]+$", tok):
                x, y = (float(v) for v in tok.lstrip("+").split(","))
                p = (prev[0] + x, prev[1] + y) if tok.startswith("+") else (ox + x, oy + y)
                here = None
            else:
                ref, _, pad = tok.partition(".")
                q = board.part(ref).pad(pad)
                here = _pad_axis(q)
                if q.net != net:
                    raise BoardError("route line %d: %s is on net %s, not %s" % (i, tok, q.net or "-", net))
                if q.copper not in ("*", layer[0]):
                    raise BoardError("route line %d: %s is not on %s" % (i, tok, layer))
                p = q.at
            p = (round(p[0], 6), round(p[1], 6))
            if prev and p != prev:
                path = _octilinear(prev, p, before, axis, here)
                before = (path[-1][0] - path[-2][0], path[-1][1] - path[-2][1])
                runs[-1].pts += path[len(runs[-1].pts) > 0:]
            if here:
                runs[-1].fixed.add(p)
            prev, axis = p, here
        made.append(net)
    space = max(fab.get("space", 0), 0.2)

    def free(r, a, b):
        bar = _box_round(a, b, r.width / 2)
        return not any(convex_gap(bar, p.corners) < space for f in board.fps for p in f.pads if p.net != r.net and p.copper in ("*", r.layer[0])) and \
            not any(convex_gap(bar, _box_round(c, d, o.width / 2)) < space for o in runs if o.net != r.net and o.layer == r.layer for c, d in zip(o.pts, o.pts[1:]))
    for r in runs:
        path = r.chamfered([p for o in runs if o is not r and o.net == r.net for p in o.pts], lambda a, b: free(r, a, b))
        for a, b in zip(path, path[1:]):
            board.add(["segment", ["start", *a], ["end", *b], ["width", r.width], ["locked", "yes"], ["layer", Q(r.layer)],
                       ["net", Q(r.net)], ["uuid", uid("hand", n)]])
            n += 1
    return n, drops
