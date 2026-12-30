# SPDX-License-Identifier: AGPL-3.0-only
"""Placement: finds good spots, measures a placement, and checks the house rules on it."""
import math
import re
from collections import defaultdict

from .board import convex_gap, convex_pieces, rotate
from .calc import parse_value
from .sexpr import find, find_all, value

GND = re.compile(r"^/?(.*GND.*|VSS\w*|EARTH|CHASSIS)$", re.I)


def _val(text):
    try:
        return parse_value(text.split("/")[0].split()[0])
    except (ValueError, IndexError):
        return None


def is_cap(f):
    return bool(re.match(r"^C\d", f.ref)) and len({p.number for p in f.pads}) == 2


def is_crystal(f):
    return bool(re.match(r"^(Y|X|XTAL)\d", f.ref)) and len({p.net for p in f.pads if p.net}) <= 4


def is_connector(f):
    return bool(re.match(r"^(J|P|CN|USB|SW|BT)\d", f.ref))


def joins_a_board(f):
    """A socket or header that another board plugs into: it stands wherever that board needs it."""
    said = " ".join([f.lib_id, f.val] + [str(value(f.node, k, "")) for k in ("descr", "tags")])
    return bool(re.search(r"PinSocket|PinHeader|Mezzanine|board.?to.?board|\b(BTB|B2B)\b|\bstack|SlimStack|"
                          r"Hirose_(DF|FX|BM)\d|\bDF(12|17|37|40)|Samtec_(LSHM|QSH|QTH|SEM|TEM|ERF|ERM|HSEC)|"
                          r"Panasonic_AX", said, re.I))


def pad_gap(a, b):
    """Edge-to-edge distance of two pads (their bounding boxes)."""
    (ax, ay), (bx, by), (aw, ah), (bw, bh) = a.at, b.at, a.box, b.box
    return math.hypot(max(abs(ax - bx) - aw - bw, 0), max(abs(ay - by) - ah - bh, 0))


def off_board(board, f):
    """True while a part still waits beside the outline."""
    o = board.outline
    return not o or not inside(o, (f.x, f.y))


def inside(poly, p):
    hit = False
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        if (y0 > p[1]) != (y1 > p[1]) and p[0] < (x1 - x0) * (p[1] - y0) / (y1 - y0) + x0:
            hit = not hit
    return hit


def edge_gap(poly, pts):
    """Smallest distance from any point to the outline; negative when one lies outside."""
    best = 1e9
    for p in pts:
        d = min(_seg_dist(p, a, b) for a, b in zip(poly, poly[1:] + poly[:1]))
        best = min(best, d if inside(poly, p) else -d)
    return best


def _seg_dist(p, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    n = vx * vx + vy * vy
    t = 0 if n == 0 else max(0, min(1, ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / n))
    return math.hypot(p[0] - a[0] - t * vx, p[1] - a[1] - t * vy)


# ---------------------------------------------------------------- ratsnest

def ratsnest(board, skip=()):
    """Shortest tree over the pads of every net: {net: [(padA, padB, length)]}."""
    nets = defaultdict(list)
    for f in board.fps:
        if off_board(board, f):
            continue
        for p in f.pads:
            if p.net and p.net not in skip:
                nets[p.net].append(p)
    out = {}
    for net, pads in nets.items():
        if len(pads) < 2:
            continue
        todo = {i: (1e9, 0) for i in range(1, len(pads))}
        cur, edges = 0, []
        while todo:
            for i, (d, _) in list(todo.items()):
                n = 0.0 if pads[i].fp is pads[cur].fp and pads[i].number == pads[cur].number else math.dist(pads[i].at, pads[cur].at)
                if n < d:
                    todo[i] = (n, cur)
            i = min(todo, key=lambda k: todo[k][0])
            d, j = todo.pop(i)
            edges.append((pads[j], pads[i], d))
            cur = i
        out[net] = edges
    return out


def _cross(a, b, c, d):
    def s(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return s(a, b, c) * s(a, b, d) < -1e-9 and s(c, d, a) * s(c, d, b) < -1e-9


def crossings(rats):
    es = [(n, a, b) for n, edges in rats.items() for a, b, d in edges if d > 0.01]
    boxes = [(min(a.at[0], b.at[0]), min(a.at[1], b.at[1]), max(a.at[0], b.at[0]), max(a.at[1], b.at[1])) for _, a, b in es]
    count, by_net = 0, defaultdict(int)
    for i, (n, a, b) in enumerate(es):
        for j in range(i):
            m, c, d = es[j]
            p, q = boxes[i], boxes[j]
            if n == m or p[0] > q[2] or q[0] > p[2] or p[1] > q[3] or q[1] > p[3]:
                continue
            if _cross(a.at, b.at, c.at, d.at):
                count += 1
                by_net[n] += 1
                by_net[m] += 1
    return count, by_net


def pour_nets(board):
    """Nets that own a pour: their pads connect through a plane, not through the ratsnest."""
    return {n for n, _ in board.zones() if n}


# ---------------------------------------------------------------- finding a spot

def _links(board, part, target, placed):
    """What pulls on `part`: ([(own pad, pads of the same net, weight)], centre of the search)."""
    links = defaultdict(list)
    for f in placed:
        for p in f.pads:
            if p.net:
                links[p.net].append(p)
    mine = [p for p in part.pads if p.net in links]
    if target:
        ref, _, pad = target.partition(".")
        host = board.part(ref)
        if off_board(board, host):
            raise ValueError("place %s before the parts beside it" % ref)
        goal = host.pad(pad) if pad else None
        grounds = [q for q in host.pads if q.net and GND.match(q.net)]
        out = []
        for p in mine:
            if goal is not None and p.net == goal.net:
                out.append((p, [goal], 6.0))
            elif GND.match(p.net) and any(q.net == p.net for q in grounds):
                out.append((p, [q for q in grounds if q.net == p.net], 1.0))    # the loop closes at the same chip
            else:
                out.append((p, links[p.net], 1.0))
        return out, goal.at if goal else (host.x, host.y)
    out = [(p, links[p.net], 0.3 if GND.match(p.net) else 1.0) for p in mine]
    pts = [q.at for _, qs, w in out if w == 1.0 for q in qs] or [q.at for _, qs, _ in out for q in qs]
    if not pts:
        raise ValueError("%s shares no net with a placed part: name a pin to go to, as in %s@U1.5" % (part.ref, part.ref))
    return out, (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))


def no_parts(board, side):
    """Rule areas that keep parts out on this side, as convex polygons."""
    out = []
    for z in find_all(board.root, "zone") + [z for f in board.fps for z in find_all(f.node, "zone")]:
        k = find(z, "keepout")
        if k and str(value(k, "footprints", "allowed")) == "not_allowed":
            layers = [str(a) for a in (find(z, "layers") or find(z, "layer") or ["", "*.Cu"])[1:]]
            if {"*.Cu", "F&B.Cu", side + ".Cu"} & set(layers):
                out += convex_pieces([(float(q[1]), float(q[2])) for q in find_all(find(find(z, "polygon"), "pts"), "xy")])
    return out


ALIGN = 0.4                             # mm of link length that a tidy row is worth


def near(board, ref, target=None, gap=0.25, reach=12.0, side=None, best_only=False):
    """The best free spots for `ref`: shortest links from its pads to the placed parts of its nets.

    target "U1.24" makes that pin count most. `gap` is kept between courtyards. Exact on a 0.1 mm grid:
    0.5 mm cells are visited in the order of the least cost any point in them can have.
    Returns [(cost, x, y, rot)] in board coordinates, the best of each rotation, cheapest first.
    """
    part = board.part(ref)
    side = side or part.side
    if side != part.side:
        part.move(side=side)
    placed = [f for f in board.fps if f is not part and not off_board(board, f)]
    links, center = _links(board, part, target, placed)
    outline, (ox, oy) = board.outline, board.origin
    walls = []
    for f in placed:
        if f.side == side:
            walls += f.courtyard_pieces()
        else:                           # from the other side only the drilled pads are in the way
            walls += [p.corners for p in f.pads if p.drilled]
    walls += no_parts(board, side)
    walls = [(w, min(x for x, _ in w) - gap, min(y for _, y in w) - gap, max(x for x, _ in w) + gap, max(y for _, y in w) + gap) for w in walls]
    rows = [(f.x, f.y) for f in placed if f.side == side and f.lib_id == part.lib_id]
    slack = 0.36 * sum(w for _, _, w in links) + ALIGN
    cx, cy = ox + round((center[0] - ox) * 2) / 2, oy + round((center[1] - oy) * 2) / 2
    n = int(reach * 2)
    original, best, out = part.rot, 1e9, []
    for rot in (0, 90, 180, 270):
        part.move(rot=rot)
        shape = [(x - part.x, y - part.y) for x, y in part.courtyard()]
        bx0, by0, bx1, by1 = min(x for x, _ in shape), min(y for _, y in shape), max(x for x, _ in shape), max(y for _, y in shape)
        pulls = [(p.at[0] - part.x, p.at[1] - part.y, [q.at for q in qs], w) for p, qs, w in links]

        def cost(x, y):
            return sum(w * min(math.hypot(qx - x - px, qy - y - py) for qx, qy in qs) for px, py, qs, w in pulls)

        def free(x, y):
            poly = [(x + a, y + b) for a, b in shape]
            if edge_gap(outline, poly) < 0.3:
                return False
            return not any(x + bx1 > w[1] and x + bx0 < w[3] and y + by1 > w[2] and y + by0 < w[4] and convex_gap(poly, w[0]) < gap - 1e-6 for w in walls)
        if not best_only:
            best = 1e9
        spot = None
        cells = sorted((cost(cx + i / 2, cy + j / 2), i, j) for i in range(-n, n + 1) for j in range(-n, n + 1))
        for c, i, j in cells:
            if c - slack >= best:
                break
            points = []
            for a in range(-2, 3):
                for b in range(-2, 3):
                    x, y = cx + i / 2 + a / 10, cy + j / 2 + b / 10
                    k = cost(x, y)
                    if any(min(abs(x - u), abs(y - v)) < 0.01 and math.dist((x, y), (u, v)) < 6 for u, v in rows):
                        k -= ALIGN
                    points.append((k, x, y))
            for k, x, y in sorted(points):
                if k >= best:
                    break
                if free(x, y):
                    best, spot = k, (round(max(k, 0), 2), round(x - ox, 2), round(y - oy, 2), rot)
                    break
        if spot:
            out.append(spot)
    part.move(rot=original)
    return sorted(out)


# ---------------------------------------------------------------- checks

def decoupling(board):
    """[(cap, target pad, value, gap mm, stated)] for capacitors that serve one IC pin."""
    out = []
    ics = [f for f in board.fps if re.match(r"^(U|IC|Q|M)\d", f.ref) and len(f.pads) >= 3 and not off_board(board, f)]
    for c in board.fps:
        if not is_cap(c) or off_board(board, c):
            continue
        nets = {p.net for p in c.pads}
        hot = [n for n in nets if n and not GND.match(n)]
        if len(hot) != 1 or len(nets) != 2:
            continue
        cp = next(p for p in c.pads if p.net == hot[0])
        stated = c.props.get("Decouples", "")
        if stated:
            ref, _, pin = stated.partition(".")
            t = next((f for f in ics if f.ref == ref), None)
            pads = [p for p in t.pads if p.number == pin] if t else []
            if pads:
                p = min(pads, key=lambda q: pad_gap(cp, q))
                out.append((c, p, _val(c.val), pad_gap(cp, p), True))
                continue
        cands = [(pad_gap(cp, p), i, p) for i, f in enumerate(ics) for p in f.pads if p.net == hot[0]]
        if cands:
            d, _, p = min(cands, key=lambda t: t[:2])
            if d < 15:
                out.append((c, p, _val(c.val), d, False))
    return out


def bare_supply_pins(board, most=5.0):
    """[(chip, pad, mm to the nearest capacitor of its net)] for supply inputs that no capacitor serves."""
    caps = defaultdict(list)
    for c in board.fps:
        if is_cap(c) and not off_board(board, c) and any(GND.match(p.net) for p in c.pads):
            for p in c.pads:
                caps[p.net].append(p)
    out = []
    for f in board.fps:
        if not re.match(r"^(U|IC)\d", f.ref) or off_board(board, f):
            continue
        for net in sorted({p.net for p in f.pads}):
            if not net or GND.match(net):
                continue
            for p in (p for p in f.pads if p.net == net and str(value(p.node, "pintype", "")).startswith("power_in")):
                d = min((pad_gap(p, q) for q in caps[net]), default=1e9)
                if d > most:
                    out.append((f, p, d))
    return out


def has_antenna(f):
    """Modules whose antenna should reach over the edge: by library, or by the rule area their footprint brings along."""
    return f.lib_id.startswith(("RF_Module", "RF_Antenna")) or any(find(z, "keepout") for z in find_all(f.node, "zone"))


def buck_loops(board):
    """[(chip, (input capacitor, diode), mm)]: the loop of a step-down converter with a diode, whose current is chopped."""
    placed = [f for f in board.fps if not off_board(board, f)]
    out = []
    for f in placed:
        if not re.match(r"^(U|IC)\d", f.ref):
            continue
        coil = {p.net for g in placed if re.match(r"^L\d", g.ref) for p in g.pads}
        supply = {p.net for p in f.pads if str(value(p.node, "pintype", "")).startswith("power_in") and not GND.match(p.net)}
        switch = [p for p in f.pads if p.net in coil and p.net not in supply]
        diodes = [(g, k, a) for g in placed if re.match(r"^D\d", g.ref) for k in g.pads for a in g.pads
                  if any(k.net == p.net for p in switch) and GND.match(a.net)]
        caps = [(c, h, g) for c in placed if is_cap(c) for h in c.pads for g in c.pads if h.net in supply and GND.match(g.net)]
        loops = [(min(pad_gap(h, p) for p in f.pads if p.net == h.net) + pad_gap(g, a) + min(pad_gap(k, p) for p in switch if p.net == k.net), i, c, d)
                 for i, ((c, h, g), (d, k, a)) in enumerate((x, y) for x in caps for y in diodes)]
        if loops:
            mm, _, c, d = min(loops, key=lambda t: t[:2])
            out.append((f, (c, d), mm))
    return out


def check(board, cfg=None):
    """Findings [(severity, rule, text)] and figures of merit for the present placement."""
    cfg = cfg or {}
    out = []

    def add(sev, rule, text):
        out.append((sev, rule, text))
    waiting = [f.ref for f in board.fps if off_board(board, f)]
    if waiting:
        add("E", "not-placed", " ".join(waiting))
    placed = [f for f in board.fps if not off_board(board, f)]
    outline = board.outline
    yards = [(f, f.courtyard()) for f in placed]
    boxes = [(min(x for x, _ in y), min(b for _, b in y), max(x for x, _ in y), max(b for _, b in y)) for _, y in yards]
    pieces = [f.courtyard_pieces() for f in placed]
    for i, (f, _) in enumerate(yards):
        for j in range(i):
            g = placed[j]
            a, b = boxes[i], boxes[j]
            if a[0] >= b[2] or b[0] >= a[2] or a[1] >= b[3] or b[1] >= a[3]:
                continue
            depth = -min(convex_gap(y, z) for y in pieces[i] for z in pieces[j]) if f.side == g.side else 0
            if depth > 0.01:
                add("E", "courtyard-overlap", "%s and %s by %.2f mm" % (g.ref, f.ref, depth))
    keep = float(cfg.get("part_edge_mm", 0.5))
    for f, y in yards:
        d = edge_gap(outline, y)
        if is_connector(f):
            if d > 3 and not re.match(r"^(SW|BT)", f.ref) and len(f.pads) > 1 and not joins_a_board(f) and "TestPoint" not in f.lib_id:
                add("W", "connector-inside", "%s is %.1f mm from the edge: a cable has to reach it" % (f.ref, d))
        elif d < keep and not has_antenna(f) and "MountingHole" not in f.lib_id and "Fiducial" not in f.lib_id:
            add("W", "part-at-edge", "%s: %.2f mm to the board edge, keep %.1f mm for depaneling" % (f.ref, d, keep))
    # HR-1 decoupling
    groups = defaultdict(list)
    for c, p, v, d, stated in decoupling(board):
        groups[(p.fp.ref, p.number)].append((d, v or 0, c, p, stated))
    for (ref, pin), caps in sorted(groups.items()):
        ordered = sorted(caps, key=lambda t: t[0])
        for near_, far in zip(ordered, ordered[1:]):
            if near_[4] and far[4] and near_[1] > far[1] * 1.01 and far[1] and far[0] - near_[0] > 0.2:
                add("W", "HR-1 order", "%s.%s: %s (%s, %.1f mm) is closer than %s (%s, %.1f mm); the smallest goes next to the pin"
                    % (ref, pin, near_[2].ref, near_[2].val, near_[0], far[2].ref, far[2].val, far[0]))
        for d, v, c, p, stated in caps:
            if c.side != p.fp.side and not p.drilled and stated:
                add("W", "HR-1 side", "%s sits on the other side of %s: two vias lie in its loop" % (c.ref, ref))
            behind = v and v > 1.1e-7 and any(0 < w < v and e < d for e, w, *_ in caps)     # a smaller one sits at the pin
            most = 2.0 if v and v <= 1.1e-6 and not behind else 5.0 if v and v <= 1.1e-5 else 12.0
            if stated and d > most:
                add("W", "HR-1 distance", "%s (%s) is %.1f mm from %s.%s, keep it under %g mm" % (c.ref, c.val, d, ref, pin, most))
    for f, p, d in bare_supply_pins(board):
        near_ = "the nearest capacitor on %s is %.1f mm away" % (p.net, d) if d < 1e9 else "%s has no capacitor" % p.net
        add("W", "HR-1 no capacitor", "%s.%s (%s): %s" % (f.ref, p.number, str(value(p.node, "pinfunction", "supply")), near_))
    for f, d, mm in buck_loops(board):
        if mm > 6:
            add("W", "HR-4 switching loop", "%s: input capacitor %s, ground, diode %s, switch pin: %.1f mm between the pads, keep it under 6 mm"
                % (f.ref, d[0].ref, d[1].ref, mm))
    # HR-3 crystals
    for f in placed:
        if not is_crystal(f):
            continue
        nets = {p.net for p in f.pads if p.net and not GND.match(p.net)}
        for n in sorted(nets):
            mine = [p for p in f.pads if p.net == n]
            for g in placed:
                if g is f or not re.match(r"^(U|IC)\d", g.ref):
                    continue
                ds = [pad_gap(a, b) for a in mine for b in g.pads if b.net == n]
                if ds and min(ds) > 6:
                    add("W", "HR-3 crystal", "%s is %.1f mm from %s on %s, keep it under 6 mm" % (f.ref, min(ds), g.ref, n))
    # HR-2 fast nets
    rats = ratsnest(board, skip=pour_nets(board) | {n for n in {p.net for f in placed for p in f.pads} if GND.match(n)})
    for c in cfg.get("class", []):
        limit = c.get("length_max_mm")
        names = c.get("nets", []) + [n for p in c.get("pairs", []) for n in p]
        for net, edges in rats.items():
            if any(_glob(g, net) for g in names):
                total = sum(e[2] for e in edges)
                if limit and total > limit:
                    add("W", "HR-2 length", "%s: %.1f mm already in a straight line, limit %g mm" % (net, total, limit))
    total = sum(e[2] for es in rats.values() for e in es)
    n, by_net = crossings(rats)
    longest = sorted(((sum(e[2] for e in es), net) for net, es in rats.items()), reverse=True)[:6]
    area = _area(outline)
    used = sum(_area(y) for f, ps in zip(placed, pieces) if f.side == "F" for y in ps)
    used_b = sum(_area(y) for f, ps in zip(placed, pieces) if f.side == "B" for y in ps)
    merit = {"ratsnest_mm": round(total, 1), "crossings": n, "fill_top_pct": round(100 * used / area) if area else 0,
             "fill_bottom_pct": round(100 * used_b / area) if area else 0,
             "longest": ["%s %.0f mm" % (net, d) for d, net in longest],
             "most_crossed": ["%s x%d" % kv for kv in sorted(by_net.items(), key=lambda kv: -kv[1])[:5]]}
    return out, merit, rats


def fast(cfg):
    """Test for the nets of classes with a frequency, a length limit or pairs."""
    names = [n for c in (cfg or {}).get("class", []) if c.get("frequency_mhz") or c.get("length_max_mm") or c.get("pairs")
             for n in c.get("nets", []) + [m for p in c.get("pairs", []) for m in p]]
    return lambda net: any(_glob(g, net) for g in names)


def turns(board, cfg=None, least=0.9):
    """Parts with many pins that would sit better turned: [(ref, rotation, percent saved)].

    Small parts next to them are left out of the count: they move along. Fast nets count four times.
    """
    out, is_fast = [], fast(cfg)
    placed = [f for f in board.fps if not off_board(board, f)]
    skip = pour_nets(board)
    for f in placed:
        if f.locked or len(f.pads) < 6 or is_connector(f):
            continue
        links = defaultdict(list)
        for g in placed:
            if g is f or (len(g.pads) <= 4 and math.dist((g.x, g.y), (f.x, f.y)) < 10 and not is_connector(g)):
                continue
            for p in g.pads:
                if p.net and p.net not in skip and not GND.match(p.net):
                    links[p.net].append(p.at)
        mine = [p for p in f.pads if p.net in links]
        sizes = {n: len(v) for n, v in links.items()}
        mine = [p for p in mine if sizes[p.net] <= 4]
        if len(mine) < 2:
            continue
        rot, cost = f.rot, {}
        for d in (0, 90, 180, 270):
            f.move(rot=(rot + d) % 360)
            best = defaultdict(lambda: 1e9)
            for p in mine:
                best[p.net] = min(best[p.net], min(math.dist(next(q.at for q in f.pads if q.number == p.number), t) for t in links[p.net]))
            cost[(rot + d) % 360] = sum(v * (4 if is_fast(n) else 1) for n, v in best.items())
        f.move(rot=rot)
        r = min(cost, key=cost.get)
        if cost[r] < cost[rot] * least and cost[rot] - cost[r] > 4:
            out.append((f.ref, int(r), round(100 - 100 * cost[r] / cost[rot])))
    return out


def _glob(pattern, name):
    rx = "".join(".*" if c == "*" else "." if c == "?" else re.escape(c) for c in pattern)
    return re.fullmatch(rx, name) is not None or re.fullmatch(rx, name.lstrip("/")) is not None


def _area(p):
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(p, p[1:] + p[:1]))) / 2


__all__ = ["check", "near", "ratsnest", "decoupling", "rotate"]
