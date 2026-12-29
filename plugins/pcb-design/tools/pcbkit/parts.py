# SPDX-License-Identifier: AGPL-3.0-only
"""The parts file: one TOML table per chosen part. Checks prices, stock, status and cost per board."""
import datetime
import tomllib
from collections import Counter
from pathlib import Path

MAX_AGE = 30            # days a price or stock figure stays believable
RISKY = ("nrnd", "eol", "obsolete", "last time buy", "discontinued")


def load(path):
    parts = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    bad = [k for k, v in parts.items() if not isinstance(v, dict)]
    if bad:
        raise ValueError("%s: %s should be tables, one per part" % (path, ", ".join(bad)))
    return parts


def quantities(parts, rows):
    """How often each part of the file is on one board: from BOM rows by MPN, else from its own `qty`.

    None: drawn, but not fitted anywhere."""
    if rows is None:
        return {k: int(v.get("qty", 1)) for k, v in parts.items()}
    used, drawn = Counter(), set()
    for r in rows:
        drawn |= {r["mpn"], r["lcsc"]} - {"", None}
        if not r["dnp"]:
            used[r["mpn"] or r["lcsc"]] += len(r["refs"])
    out = {}
    for k, v in parts.items():
        ids = v.get("mpn"), v.get("lcsc")
        out[k] = used.get(ids[0], 0) or used.get(ids[1], 0) or (None if drawn & set(ids) else 0)
    return out


def check(parts, boards=1, rows=None, today=None, setup_extended=0.0):
    """Returns (findings [(level, code, text)], cost per board, number of extended lines).

    price is for one piece at the planned quantity, all in one currency; cost leaves out parts without one."""
    today = today or datetime.date.today()
    out, cost, extended = [], 0.0, 0
    lists = {k: [] for k in ("no-mpn", "no-price", "old-price", "stock", "status", "no-alternative", "no-reason", "unused")}
    for key, n in quantities(parts, rows).items():
        p = parts[key]
        if n is None:
            continue
        if rows is not None and not n:
            lists["unused"].append(key)
            continue
        if not p.get("mpn") and not p.get("lcsc"):
            lists["no-mpn"].append(key)
        if p.get("price") is None:
            lists["no-price"].append(key)
        else:
            cost += n * float(p["price"])
            seen = p.get("checked")
            seen = datetime.date.fromisoformat(seen) if isinstance(seen, str) else seen
            if seen is None or (today - seen).days > MAX_AGE:
                lists["old-price"].append("%s (%s)" % (key, seen or "no date"))
        need = n * boards
        if p.get("stock") is not None and int(p["stock"]) < need * 3:
            lists["stock"].append("%s: %d in stock, %d needed" % (key, int(p["stock"]), need))
        if any(w in str(p.get("status", "")).lower() for w in RISKY):
            lists["status"].append("%s is %s" % (key, p["status"]))
        if p.get("symbol") and not p["symbol"].startswith(("Connector", "Switch:", "Device:", "Mechanical")):
            if not p.get("alt"):
                lists["no-alternative"].append(key)
            if not p.get("why"):
                lists["no-reason"].append(key)
        extended += str(p.get("class", "")).lower() == "extended"
    texts = {
        "no-mpn": ("E", "nothing to order by: %s"),
        "status": ("E", "do not design in: %s"),
        "stock": ("W", "less than three times the need in stock: %s"),
        "no-price": ("W", "look up price and stock: %s"),
        "old-price": ("W", "price or stock older than %d days: %%s" % MAX_AGE),
        "no-alternative": ("W", "no second choice noted (alt = ...): %s"),
        "no-reason": ("W", "no reason noted (why = ...): %s"),
        "unused": ("W", "in the parts file but not in the schematic: %s"),
    }
    for code, (level, text) in texts.items():
        if lists[code]:
            out.append((level, code, text % ", ".join(lists[code])))
    return out, cost + extended * setup_extended / max(1, boards), extended
