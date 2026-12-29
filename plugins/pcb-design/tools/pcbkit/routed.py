# SPDX-License-Identifier: AGPL-3.0-only
"""Checks on routed copper: supply paths through the capacitors, fast nets, corners; KiCad and ferroute."""
import heapq
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
from collections import defaultdict
from pathlib import Path

from . import kicad, place
from .board import uid
from .sexpr import Q, find, find_all, value


def _xy(n, key):
    c = find(n, key)
    return round(float(c[1]), 4), round(float(c[2]), 4)


class Copper:
    """Tracks and vias of one net as a graph; pads are nodes `("pad", ref, number, i)`."""

    def __init__(self, board, net):
        self.edges = defaultdict(list)
        self.vias = []
        segs = []
        for n in board.root:
            if not isinstance(n, list) or n[0] not in ("segment", "arc", "via") or str((find(n, "net") or ["", ""])[-1]) != net:
                continue
            if n[0] == "via":
                self.vias.append(_xy(n, "at"))
            else:
                a, b = _xy(n, "start"), _xy(n, "end")
                segs.append((a, b, str(value(n, "layer")), float(value(n, "width", 0.2)), math.dist(a, b)))
        ends = defaultdict(set)
        for a, b, l, _, _ in segs:
            ends[l] |= {a, b}
        for v in self.vias:
            for l in board.layers:
                ends[l].add(v)
        self.pads = [p for f in board.fps for p in f.pads if p.net == net]
        for a, b, l, _, d in segs:
            on = [(0.0, a), (d, b)]
            for p in ends[l]:
                if p not in (a, b) and place._seg_dist(p, a, b) < 0.005:
                    on.append((math.dist(a, p), p))
            on.sort()
            for (d0, p), (d1, q) in zip(on, on[1:]):
                self._link((p, l), (q, l), d1 - d0)
        for v in self.vias:
            for l in board.layers[1:]:
                self._link((v, board.layers[0]), (v, l), 1.6)
        self.pad_nodes, self.pad_points = {}, defaultdict(set)
        for i, p in enumerate(self.pads):
            node = ("pad", p.fp.ref, p.number, i)
            self.pad_nodes[id(p)] = node
            (x, y), (w, h) = p.at, p.box
            for l in board.layers:
                if p.copper != "*" and p.copper != l[0]:
                    continue
                for e in ends[l]:
                    if abs(e[0] - x) <= w + 0.001 and abs(e[1] - y) <= h + 0.001:
                        self._link(node, (e, l), 0.0)
                        self.pad_points[node].add((e, l))
        self.has_tracks = bool(segs)

    def _link(self, a, b, d):
        self.edges[a].append((b, d))
        self.edges[b].append((a, d))

    def reach(self, start, blocked=()):
        """Copper distance from `start` to every node, not passing through `blocked`."""
        dist, heap = {start: 0.0}, [(0.0, 0, start)]
        k = 0
        while heap:
            d, _, u = heapq.heappop(heap)
            if d > dist.get(u, 1e9) or (u in blocked and u != start):
                continue
            for v, w in self.edges[u]:
                if d + w < dist.get(v, 1e9):
                    dist[v] = d + w
                    k += 1
                    heapq.heappush(heap, (d + w, k, v))
        return dist


def _box_dist(a, b, c, half):
    """Distance of the segment a-b from an axis-parallel box round c."""
    x0, y0, x1, y1 = c[0] - half[0], c[1] - half[1], c[0] + half[0], c[1] + half[1]
    t0, t1 = 0.0, 1.0
    for p, d, lo, hi in ((a[0], b[0] - a[0], x0, x1), (a[1], b[1] - a[1], y0, y1)):
        if abs(d) < 1e-12:
            if not lo <= p <= hi:
                t0 = 2
        else:
            u, v = sorted(((lo - p) / d, (hi - p) / d))
            t0, t1 = max(t0, u), min(t1, v)
    if t0 <= t1:
        return 0.0
    ends = [math.hypot(max(x0 - p[0], 0, p[0] - x1), max(y0 - p[1], 0, p[1] - y1)) for p in (a, b)]
    return min(ends + [place._seg_dist(q, a, b) for q in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))])


def _seg_seg(a, b, c, d):
    if place._cross(a, b, c, d):
        return 0.0
    return min(place._seg_dist(a, c, d), place._seg_dist(b, c, d), place._seg_dist(c, a, b), place._seg_dist(d, a, b))


def clashes(board, clearance):
    """Tracks and vias too near to pads, holes or copper of other nets: a fast check before the router runs."""
    items = []
    for n in board.root:
        if isinstance(n, list) and n[0] in ("segment", "via"):
            net = str((find(n, "net") or ["", ""])[-1])
            if n[0] == "via":
                c = _xy(n, "at")
                items.append((net, "*", c, c, float(value(n, "size", 0.6)) / 2, "via"))
            else:
                items.append((net, str(value(n, "layer")), _xy(n, "start"), _xy(n, "end"), float(value(n, "width", 0.2)) / 2, "trace"))
    ox, oy = board.origin
    out, seen = [], set()

    def tell(net, kind, what, p, d, need):
        key = (net, what)
        if key not in seen:
            seen.add(key)
            out.append(("E", "clash", "%s %s near (%.2f,%.2f): %.2f mm from %s, needs %.2f" % (net, kind, p[0] - ox, p[1] - oy, max(d, 0), what, need)))
    pads = [(p, p.at, p.box) for f in board.fps for p in f.pads]
    for net, layer, a, b, r, kind in items:
        for p, at, half in pads:
            if p.net == net and p.net or (layer != "*" and p.copper not in ("*", layer[0])):
                continue
            d = _box_dist(a, b, at, half) - r
            if d < clearance - 1e-3:
                tell(net, kind, "%s.%s (%s)" % (p.fp.ref, p.number, p.net or "no net"), a, d, clearance)
    for net, layer, a, b, r, kind in items:
        for poly, tracks, vias, on in _keepouts(board):
            if (tracks if kind == "trace" else vias) and (layer == "*" or layer in on or any("*" in l or "&" in l for l in on)):
                d = _box_dist_poly(a, b, poly) - r
                if d < -0.002:
                    tell(net, kind, "a keep-out area", a, d, 0)
    for i, (net, layer, a, b, r, kind) in enumerate(items):
        for net2, layer2, c, d, r2, kind2 in items[:i]:
            if net != net2 and ("*" in (layer, layer2) or layer == layer2):
                gap = _seg_seg(a, b, c, d) - r - r2
                if gap < clearance - 1e-3:
                    tell(net, kind, "a %s of %s" % (kind2, net2), a, gap, clearance)
    return out


def _keepouts(board):
    """[(polygon, no tracks, no vias, layers)] of the board's and the footprints' rule areas."""
    out = []
    for z in find_all(board.root, "zone") + [z for f in board.fps for z in find_all(f.node, "zone")]:
        k = find(z, "keepout")
        if k:
            layers = [str(a) for a in (find(z, "layers") or find(z, "layer") or ["", "*.Cu"])[1:]]
            pts = [(float(q[1]), float(q[2])) for q in find_all(find(find(z, "polygon"), "pts"), "xy")]
            out.append((pts, str(value(k, "tracks", "allowed")) == "not_allowed", str(value(k, "vias", "allowed")) == "not_allowed", layers))
    return out


def _box_dist_poly(a, b, poly):
    """Distance of the segment a-b from a polygon's area."""
    if place.inside(poly, a) or place.inside(poly, b):
        return 0.0
    return min(_seg_seg(a, b, c, d) if a != b else place._seg_dist(a, c, d) for c, d in zip(poly, poly[1:] + poly[:1]))


class _Room:
    """Tells where a via of one net fits."""

    def __init__(self, board, net, size, drill, clearance, fab):
        self.r, self.hole, self.c, self.fab = size / 2, drill / 2, clearance, fab
        self.outline = board.outline
        self.pads = [(p.net == net and net != "", p.at, p.box, p.drilled, p.copper) for f in board.fps for p in f.pads]
        self.segs, self.vias, self.no = [], [], []
        for n in board.root:
            if not isinstance(n, list):
                continue
            if n[0] in ("segment", "arc"):
                if str((find(n, "net") or ["", ""])[-1]) != net:
                    self.segs.append((_xy(n, "start"), _xy(n, "end"), float(value(n, "width", 0.2)) / 2))
            elif n[0] == "via":
                self.add(_xy(n, "at"), float(value(n, "size", 0.6)) / 2, float(value(n, "drill", 0.3)) / 2, str((find(n, "net") or ["", ""])[-1]) == net)
        self.no = _keepouts(board)

    def add(self, at, r, hole, same):
        self.vias.append((at, r, hole, same))

    def fits(self, p):
        if place.edge_gap(self.outline, [p]) < self.r + self.fab["edge"]:
            return False
        for same, at, half, drilled, _ in self.pads:
            gap = math.hypot(max(abs(at[0] - p[0]) - half[0], 0), max(abs(at[1] - p[1]) - half[1], 0))
            if gap < (self.hole + 0.1 if same else self.r + self.c) or (drilled and gap < self.hole + self.fab["hole_to_hole"] - 0.1):
                return False
        if any(place._seg_dist(p, a, b) < w + self.r + self.c for a, b, w in self.segs):
            return False
        if any(math.dist(p, at) < max(h + self.hole + self.fab["hole_to_hole"], 0 if same else r + self.r + self.c) for at, r, h, same in self.vias):
            return False
        return not any(vias and _box_dist_poly(p, p, z) < self.r for z, _, vias, _ in self.no)

    def track(self, a, b, half):
        if any(tracks and _box_dist_poly(a, b, z) < half - 0.002 for z, tracks, _, _ in self.no):
            return False
        if any(not same and _box_dist(a, b, at, box) < half + self.c for same, at, box, _, _ in self.pads):
            return False
        return not any(_seg_seg(a, b, c, d) < half + w + self.c for c, d, w in self.segs) and \
            not any(not same and place._seg_dist(at, a, b) < r + half + self.c for at, r, _, same in self.vias)


def drops(board, nets, cfg, fab):
    """A via with a short trace beside every surface pad of a plane net, before anything else takes the room.

    Of a supply net only the capacitors (the largest at each pin) and pins without an own capacitor get one:
    the supply then comes up through the via, passes the capacitors and reaches the pin last (HR-1).
    Returns findings for pads without room.
    """
    size, drill = max(cfg.get("via", 0.6), fab["via"]), max(cfg.get("drill", 0.3), fab["drill"])
    clearance = max(cfg.get("clearance", 0.15), fab["space"])
    out, n = [], 0
    served = defaultdict(list)
    for c, p, v, d, stated in place.decoupling(board):
        if stated:
            served[(p.fp.ref, p.number)].append((v or 0, c.ref))
    for net in nets:
        room = _Room(board, net, size, drill, clearance, fab)
        ground = bool(place.GND.match(net))
        followers = {ref for caps in served.values() for _, ref in sorted(caps, reverse=True)[1:]}
        for f in board.fps:
            if place.off_board(board, f):
                continue
            for p in f.pads:
                if p.net != net or p.copper not in ("F", "B") or p.kind != "smd":
                    continue
                if not ground and (f.ref in followers or (f.ref, p.number) in served):
                    continue
                if any(same and math.dist(at, p.at) < max(p.box) + 1.0 for at, _, _, same in room.vias):
                    continue
                (x, y), (w, h) = p.at, p.box
                width = min(0.4, 2 * min(w, h), 0.4 if ground else 9)
                spots = []
                for ring in (0.05, 0.2, 0.4, 0.7, 1.0, 1.4):
                    dx, dy = w + size / 2 + ring, h + size / 2 + ring
                    for u, v in ((dx, 0), (-dx, 0), (0, dy), (0, -dy), (dx, dy), (-dx, dy), (dx, -dy), (-dx, -dy)):
                        k = min(abs(u), abs(v))
                        if u and v:                 # leave the pad at 45 degrees from its centre line
                            u, v = math.copysign(k, u), math.copysign(k, v)
                        spots.append((math.hypot(u, v), (round(x + u, 3), round(y + v, 3))))
                spot = next((q for _, q in sorted(spots) if room.fits(q) and room.track(p.at, q, width / 2)), None)
                if spot is None:
                    out.append(("W", "no via", "%s.%s (%s): no room for a via beside it; give it some, or lay the trace by hand" % (f.ref, p.number, net)))
                    continue
                room.add(spot, size / 2, drill / 2, True)
                board.add(["via", ["at", *spot], ["size", size], ["drill", drill], ["layers", Q("F.Cu"), Q("B.Cu")], ["locked", "yes"],
                           ["net", Q(net)], ["uuid", uid("hand", 3000 + n)]])
                board.add(["segment", ["start", round(x, 4), round(y, 4)], ["end", *spot], ["width", width], ["locked", "yes"], ["layer", Q(p.copper + ".Cu")],
                           ["net", Q(net)], ["uuid", uid("hand", 3001 + n)]])
                n += 2
    return out, n // 2


def stitch(board, net, pitch, cfg, fab):
    """Vias on a grid that tie the pours of `net` together wherever two layers hold it. Returns their number."""
    size, drill = max(cfg.get("via", 0.6), fab["via"]), max(cfg.get("drill", 0.3), fab["drill"])
    room = _Room(board, net, size, drill, max(cfg.get("clearance", 0.15), fab["space"]), fab)
    fills = defaultdict(list)
    for z in find_all(board.root, "zone"):
        if str(value(z, "net_name", value(z, "net", ""))) == net:
            for poly in find_all(z, "filled_polygon"):
                fills[str(value(poly, "layer"))].append([(float(q[1]), float(q[2])) for q in find_all(find(poly, "pts"), "xy")])
    if len(fills) < 2:
        raise ValueError("%s has no filled pour on two layers: nothing to stitch" % net)
    ox, oy = board.origin
    w, h = max(p[0] for p in board.outline) - ox, max(p[1] for p in board.outline) - oy
    n = 0
    for i in range(int(w / pitch) + 1):
        for j in range(int(h / pitch) + 1):
            cx, cy = ox + (w % pitch) / 2 + i * pitch, oy + (h % pitch) / 2 + j * pitch
            if any(same and math.dist(at, (cx, cy)) < pitch * 0.6 for at, _, _, same in room.vias):
                continue
            for dx, dy in sorted(((a * pitch / 8, b * pitch / 8) for a in range(-3, 4) for b in range(-3, 4)), key=lambda d: math.hypot(*d)):
                p = (round(cx + dx, 3), round(cy + dy, 3))
                ring = [(p[0] + room.r * math.cos(k * math.pi / 4), p[1] + room.r * math.sin(k * math.pi / 4)) for k in range(8)]
                if room.fits(p) and sum(any(all(place.inside(poly, q) for q in ring) for poly in polys) for polys in fills.values()) >= 2:
                    room.add(p, room.r, room.hole, True)
                    board.add(["via", ["at", *p], ["size", size], ["drill", drill], ["layers", Q("F.Cu"), Q("B.Cu")], ["net", Q(net)],
                               ["uuid", uid("stitch", net, i, j)]])
                    n += 1
                    break
    return n


def supply_paths(board):
    """HR-1 on real copper: the supply must pass the capacitors, largest first, to reach the pin."""
    out = []
    groups = defaultdict(list)
    for c, p, v, d, stated in place.decoupling(board):
        if stated:
            groups[id(p)].append((c, p, v or 0))
    pours = {(n, l) for n, ls in board.zones() for l in ls}
    cache = {}
    for caps in groups.values():
        pin = caps[0][1]
        name = "%s.%s" % (pin.fp.ref, pin.number)
        if pin.net not in cache:
            cache[pin.net] = Copper(board, pin.net)
        cu = cache[pin.net]
        if not cu.has_tracks or str(value(pin.node, "pintype", "")).startswith("power_out"):
            continue                                    # nothing arrives at an output, it is the source
        cap_nodes = {}
        for c, _, v in caps:
            q = next(p for p in c.pads if p.net == pin.net)
            cap_nodes[cu.pad_nodes[id(q)]] = (c, v)
        start = cu.pad_nodes[id(pin)]
        dist = cu.reach(start)
        seen = [(dist[n], v, c) for n, (c, v) in cap_nodes.items() if n in dist]
        for n, (c, v) in cap_nodes.items():
            if n not in dist and any(z[0] == pin.net for z in pours) and (pin.net, pin.copper + ".Cu") not in pours:
                out.append(("W", "HR-1 path", "%s is joined to %s only through a plane, not by a trace" % (c.ref, name)))
        seen.sort(key=lambda t: t[0])
        for a, b in zip(seen, seen[1:]):
            if a[1] > b[1] * 1.01:
                out.append(("W", "HR-1 order", "%s: the trace meets %s (%s) before %s (%s)" % (name, a[2].ref, a[2].val, b[2].ref, b[2].val)))
        if seen:
            free = cu.reach(start, blocked=set(cap_nodes) | {p for n in cap_nodes for p in cu.pad_points[n]} - cu.pad_points[start])
            entry = [(d, "a via to the plane") for n, d in free.items() if n[0] != "pad" and isinstance(n[0], tuple) and n[0] in cu.vias and any(z[0] == pin.net for z in pours)]
            entry += [(d, "%s.%s" % n[1:3]) for n, d in free.items() if n[0] == "pad" and n != start and n not in cap_nodes and n[1] != pin.fp.ref]
            if entry:
                out.append(("W", "HR-1 path", "%s: a trace from %s, %.1f mm away, reaches it without passing its capacitor" % (name, min(entry)[1], min(entry)[0])))
    return out


def corners(board):
    """Joints of two tracks at 90 degrees or sharper, away from pads and vias."""
    at = defaultdict(list)
    for n in board.root:
        if isinstance(n, list) and n[0] == "segment":
            a, b = _xy(n, "start"), _xy(n, "end")
            for p, q in ((a, b), (b, a)):
                at[(p, str(value(n, "layer")))].append((q[0] - p[0], q[1] - p[1]))
    skip = {_xy(n, "at") for n in board.root if isinstance(n, list) and n[0] == "via"}
    pads = [(p.at, p.box) for f in board.fps for p in f.pads]
    out = []
    for (p, layer), vs in at.items():
        if len(vs) != 2 or p in skip:
            continue
        (ax, ay), (bx, by) = vs
        c = (ax * bx + ay * by) / ((math.hypot(ax, ay) * math.hypot(bx, by)) or 1)
        if c > -0.02 and not any(abs(p[0] - x) <= w and abs(p[1] - y) <= h for (x, y), (w, h) in pads):
            out.append((p, layer))
    return out


def net_table(board, globs=(), most=60):
    """One line per routed net: length by layer, widths, vias. The longest first."""
    length, width, vias = defaultdict(lambda: defaultdict(float)), defaultdict(set), defaultdict(int)
    for n in board.root:
        if not isinstance(n, list) or n[0] not in ("segment", "arc", "via"):
            continue
        net = str((find(n, "net") or ["", ""])[-1])
        if n[0] == "via":
            vias[net] += 1
            continue
        a, b = _xy(n, "start"), _xy(n, "end")
        length[net][str(value(n, "layer"))] += _arc_length(a, _xy(n, "mid"), b) if n[0] == "arc" else math.dist(a, b)
        width[net].add(float(value(n, "width", 0.2)))
    rows = []
    for net in set(length) | set(vias):
        if globs and not any(place._glob(g, net) for g in globs):
            continue
        by, ws = length[net], sorted(width[net])
        rows.append((-sum(by.values()), "%-20s %6.1f mm  %-26s width %s  %d via(s)" % (
            net, sum(by.values()), " ".join("%s %.1f" % (l, by[l]) for l in board.layers if l in by) or "-",
            "/".join("%g" % w for w in ws) or "-", vias[net])))
    rows = [r for _, r in sorted(rows)]
    return rows[:most] + (["... %d more nets" % (len(rows) - most)] if len(rows) > most else [])


def _arc_length(a, m, b):
    (ax, ay), (bx, by), (cx, cy) = a, m, b
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        return math.dist(a, b)
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
    r = math.dist((ux, uy), a)
    return sum(2 * r * math.asin(min(1.0, math.dist(p, q) / (2 * r))) for p, q in ((a, m), (m, b)))


def fast_nets(board, cfg):
    out = []
    for c in cfg.get("class", []):
        if not c.get("frequency_mhz") and c.get("max_vias") is None:
            continue
        names = c.get("nets", []) + [n for p in c.get("pairs", []) for n in p]
        for net in sorted({p.net for f in board.fps for p in f.pads if p.net}):
            if any(place._glob(g, net) for g in names):
                cu = Copper(board, net)
                limit = c.get("max_vias")
                if cu.vias and (limit is None or len(cu.vias) > limit):
                    out.append(("W", "HR-2 vias", "%s has %d via(s)%s" % (net, len(cu.vias), "" if limit is None else ", limit %d" % limit)))
    return out


# ---------------------------------------------------------------- KiCad and ferroute

def drc(pcb, save=True, parity=True):
    """KiCad's DRC with refilled pours. Returns (violations, unconnected, parity) lists of dicts."""
    pcb = Path(pcb)
    with tempfile.TemporaryDirectory(dir=pcb.parent) as tmp:
        rel = Path(tmp).name + "/drc.json"
        args = ["pcb", "drc", "--format", "json", "--severity-all", "--refill-zones", "-o", rel]
        if save:
            args.append("--save-board")
        if parity and pcb.with_suffix(".kicad_sch").exists():
            args.append("--schematic-parity")
        kicad.run_cli(args + [pcb.name], cwd=pcb.parent)
        data = json.loads((pcb.parent / rel).read_text(encoding="utf-8"))
    return data.get("violations", []), data.get("unconnected_items", []), data.get("schematic_parity", [])


def drc_lines(result, origin=(0, 0), each=5):
    """Compact text, grouped by kind. Returns (lines, number of errors)."""
    rows, errors = [], 0
    groups = defaultdict(list)
    for kind, items in zip(("", "unconnected: ", "parity: "), result):
        for v in items:
            sev = v.get("severity", "error")
            errors += sev == "error"
            where = "; ".join("%s (%.2f,%.2f)" % (re.sub(r"\s+", " ", i.get("description", "")), i["pos"]["x"] - origin[0], i["pos"]["y"] - origin[1])
                              for i in v.get("items", [])[:2] if i.get("pos"))
            groups[(sev, kind + v.get("type", "?"))].append((v.get("description", ""), where))
    for (sev, t), vs in sorted(groups.items()):
        rows.append("%s %s x%d" % (sev.upper(), t, len(vs)))
        rows += ["   %s | %s" % v for v in vs[:each]]
    return rows, errors


def ferroute_path():
    env = os.environ.get("FERROUTE")
    if env:
        return env
    hit = shutil.which("ferroute")
    if hit:
        return hit
    for up in Path(__file__).resolve().parents:
        p = up / "target" / "release" / ("ferroute.exe" if os.name == "nt" else "ferroute")
        if p.exists():
            return str(p)
    raise kicad.KicadError("ferroute not found: unpack a release from https://github.com/vanhanit/ferroute/releases "
                           "and put it on PATH, or set FERROUTE")


def ferroute(args, cwd=None):
    return subprocess.run([ferroute_path()] + args, cwd=cwd, capture_output=True, text=True)


def ferroute_check(pcb, rules=None):
    """ferroute's electrical findings as [(group, text)]."""
    pcb = Path(pcb)
    with tempfile.TemporaryDirectory() as tmp:
        js = Path(tmp) / "f.json"
        args = ["check", str(pcb), "--json", str(js), "-q"] + (["--rules", str(rules)] if rules else [])
        p = ferroute(args)
        if not js.exists():
            raise kicad.KicadError("ferroute check failed: " + (p.stderr or p.stdout).strip()[-600:])
        return json.loads(js.read_text(encoding="utf-8")), p.stdout
