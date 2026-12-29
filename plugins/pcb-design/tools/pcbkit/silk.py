# SPDX-License-Identifier: AGPL-3.0-only
"""Puts the reference texts where they can be read: beside their part, off pads, parts and other texts."""
from .board import Q, rotate
from .place import edge_gap, off_board
from .sexpr import find, find_all, num, value

GAP = 0.15


def _hit(a, b, gap=0.0):
    return a[0] < b[2] + gap and b[0] < a[2] + gap and a[1] < b[3] + gap and b[1] < a[3] + gap


def _bounds(pts, grow=0.0):
    return min(p[0] for p in pts) - grow, min(p[1] for p in pts) - grow, max(p[0] for p in pts) + grow, max(p[1] for p in pts) + grow


def _text_box(x, y, text, size, upright):
    w, h = len(text) * size * 0.93, size * 1.1
    if upright:
        w, h = h, w
    return x - w / 2, y - h / 2, x + w / 2, y + h / 2


def _drawn(f, layer):
    """Boxes of the silkscreen lines of a footprint."""
    for g in f.node:
        if isinstance(g, list) and str(g[0]).startswith("fp_") and g[0] != "fp_text" and str(value(g, "layer", "")) == layer:
            pts = [find(g, k) for k in ("start", "end", "center")]
            pts = [(float(p[1]), float(p[2])) for p in pts if p]
            if find(g, "pts"):
                pts += [(float(p[1]), float(p[2])) for p in find_all(find(g, "pts"), "xy")]
            out = []
            for x, y in pts:
                dx, dy = rotate(x, y, f.rot)
                out.append((f.x + dx, f.y + dy))
            if out:
                yield _bounds(out, 0.08)


def tidy(board, size=1.0, smallest=0.8):
    """Moves every reference; hides those without room. Returns (moved, hidden references)."""
    outline = board.outline
    placed = [f for f in board.fps if not off_board(board, f)]
    hidden, moved = [], 0
    for side in "FB":
        layer = side + ".SilkS"
        walls = []
        for f in placed:
            pads = [(p.at[0] - p.box[0] - GAP, p.at[1] - p.box[1] - GAP, p.at[0] + p.box[0] + GAP, p.at[1] + p.box[1] + GAP)
                    for p in f.pads if p.copper in ("*", side) or p.drilled]
            walls += pads
            if f.side == side:
                walls.append(_bounds(f.courtyard(), -0.1))
                walls += [(b[0] - 0.08, b[1] - 0.08, b[2] + 0.08, b[3] + 0.08) for b in _drawn(f, layer)]
        for t in find_all(board.root, "gr_text"):
            if str(value(t, "layer", "")).split(" ")[0] == layer:
                at, s = find(t, "at"), float(find(find(find(t, "effects"), "font"), "size")[1])
                for i, row in enumerate(str(t[1]).split("\n")):
                    walls.append(_text_box(float(at[1]), float(at[2]) + i * s * 1.6, row, s, len(at) > 3 and float(at[3]) % 180 == 90))
        # the fewest choices first: parts with many near neighbours
        todo = [f for f in placed if f.side == side]
        near = {id(f): sum(abs(f.x - g.x) + abs(f.y - g.y) < 5 for g in todo) for f in todo}
        for f in sorted(todo, key=lambda f: (-near[id(f)], f.ref)):
            prop = next((p for p in find_all(f.node, "property") if str(p[1]) == "Reference"), None)
            if prop is None or not f.ref:
                continue
            spot = None
            x0, y0, x1, y1 = _bounds(f.courtyard())
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            s = size
            while spot is None and s >= smallest - 1e-9:
                w, h = len(f.ref) * s * 0.93 / 2, s * 1.1 / 2
                flat = [(cx, y0 - h), (cx, y1 + h), (x0 + w, y0 - h), (x1 - w, y0 - h), (x0 + w, y1 + h), (x1 - w, y1 + h),
                        (x1 + w + 0.1, cy), (x0 - w - 0.1, cy), (x1 + w + 0.1, y0 + h), (x1 + w + 0.1, y1 - h), (x0 - w - 0.1, y0 + h), (x0 - w - 0.1, y1 - h)]
                tall = [(x0 - h, cy), (x1 + h, cy), (x0 - h, y0 + w), (x0 - h, y1 - w), (x1 + h, y0 + w), (x1 + h, y1 - w)]
                for pts, up in ((flat, False), (tall, True)):
                    for x, y in pts:
                        box = _text_box(x, y, f.ref, s, up)
                        corners = [(box[0], box[1]), (box[2], box[1]), (box[2], box[3]), (box[0], box[3])]
                        if edge_gap(outline, corners) > 0.2 and not any(_hit(box, w_) for w_ in walls):
                            spot = (x, y, up, s, box)
                            break
                    if spot:
                        break
                s -= 0.1
            prop[:] = [c for c in prop if not (isinstance(c, list) and c[0] == "hide")]
            if spot is None:
                prop.insert(4, ["hide", "yes"])
                hidden.append(f.ref)
                continue
            x, y, up, s, box = spot
            lx, ly = rotate(x - f.x, y - f.y, -f.rot)
            find(prop, "at")[1:] = [num(round(lx, 4)), num(round(ly, 4)), 90 if up else 0]
            next(c for c in prop if isinstance(c, list) and c[0] == "layer")[1] = Q(layer)
            e = find(prop, "effects")
            e[1:] = [["font", ["size", num(s), num(s)], ["thickness", num(round(max(0.1, s * 0.15), 3))]]] + ([["justify", "mirror"]] if side == "B" else [])
            walls.append((box[0] - 0.1, box[1], box[2] + 0.1, box[3]))
            moved += 1
    return moved, hidden
