# SPDX-License-Identifier: AGPL-3.0-only
"""KiCad S-expressions as nested lists. Quoted atoms are `Q`, bare atoms plain `str`."""
import re

_TOKEN = re.compile(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)', re.S)
_UNESCAPE = {"n": "\n", "r": "\r", "t": "\t", '"': '"', "\\": "\\"}


class Q(str):
    """An atom that is written in quotes."""


def parse(text):
    """Parses one expression and returns it as a nested list."""
    stack, root = [], None
    for m in _TOKEN.finditer(text):
        quoted, paren, bare = m.group(1), m.group(2), m.group(3)
        if paren == "(":
            node = []
            if stack:
                stack[-1].append(node)
            stack.append(node)
        elif paren == ")":
            if not stack:
                raise ValueError("unbalanced ')' at offset %d" % m.start())
            node = stack.pop()
            if not stack:
                root = node
                break
        else:
            if not stack:
                raise ValueError("atom outside a list at offset %d" % m.start())
            if quoted is None:
                stack[-1].append(bare)
            else:
                stack[-1].append(Q(re.sub(r"\\(.)", lambda e: _UNESCAPE.get(e.group(1), e.group(1)), quoted)))
    if stack or root is None:
        raise ValueError("unbalanced '('")
    return root


def _atom(a):
    if isinstance(a, Q):
        return '"%s"' % a.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n")
    if isinstance(a, bool):
        return "yes" if a else "no"
    if isinstance(a, float):
        return num(a)
    return str(a)


def num(v):
    """A millimetre value the way KiCad writes it (at most 6 decimals, no trailing zeros)."""
    s = "%.6f" % v
    s = s.rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def dump(node, depth=0):
    """Writes a node in KiCad's own layout: atoms on the first line, child lists indented."""
    tab = "\t" * depth
    if not any(isinstance(c, list) for c in node):
        return "%s(%s)" % (tab, " ".join(_atom(c) for c in node))
    head, i = [], 0
    while i < len(node) and not isinstance(node[i], list):
        head.append(_atom(node[i]))
        i += 1
    lines = ["%s(%s" % (tab, " ".join(head))]
    if head and head[0] == "pts":
        lines.append("%s\t%s" % (tab, " ".join(dump(c) for c in node[i:])))
    else:
        for c in node[i:]:
            lines.append(dump(c, depth + 1) if isinstance(c, list) else "%s\t%s" % (tab, _atom(c)))
    lines.append(tab + ")")
    return "\n".join(lines)


def find(node, key):
    """First child list whose head is `key`, or None."""
    for c in node:
        if isinstance(c, list) and c and c[0] == key:
            return c
    return None


def find_all(node, key):
    return [c for c in node if isinstance(c, list) and c and c[0] == key]


def value(node, key, default=None):
    """Second element of the child `key`."""
    c = find(node, key)
    return c[1] if c is not None and len(c) > 1 else default


def set_value(node, key, *vals):
    """Replaces the arguments of child `key`, or appends the child."""
    c = find(node, key)
    if c is None:
        c = [key]
        node.append(c)
    c[1:] = list(vals)
    return c


def flag(node, key):
    """True for `(key yes)` and for the old bare atom `key`."""
    c = find(node, key)
    if c is not None:
        return len(c) < 2 or c[1] == "yes"
    return key in [a for a in node if not isinstance(a, list)]


def props(node):
    """Property name -> value of a symbol or footprint."""
    return {str(p[1]): str(p[2]) for p in find_all(node, "property") if len(p) > 2}
