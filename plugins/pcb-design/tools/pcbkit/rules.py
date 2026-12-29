# SPDX-License-Identifier: AGPL-3.0-only
"""One list of net classes -> KiCad's net classes, KiCad's custom rules, and ferroute's rules file."""
import copy
import json
import re
from pathlib import Path

from . import calc
from .board import Board, BoardError, fab_of, stackup_of


def _round_up(w, step=0.01):
    n = round(w / step, 6)
    return round((int(n) + (n != int(n))) * step, 3)


def real_names(cfg, nets):
    """The board file with its net names as KiCad writes them ("USB_D+" -> "/USB_D+"), and names that match nothing."""
    from .place import _glob
    cfg, lost = copy.deepcopy(cfg), []

    def expand(names):
        out = []
        for g in names:
            hits = [n for n in nets if _glob(g, n)] or [n for n in nets if _glob("*/" + g.lstrip("/"), n)]
            if not hits:
                lost.append(g)
            out += [n for n in (hits or [g]) if n not in out]
        return out
    for c in cfg.get("class", []):
        if c.get("nets"):
            c["nets"] = expand(c["nets"])
        if c.get("pairs"):
            c["pairs"] = [expand(p) for p in c["pairs"]]
    for key in ("match", "loop"):
        for m in cfg.get(key, []):
            for k in ("nets", "out", "back"):
                if isinstance(m.get(k), list):
                    m[k] = expand(m[k])
    return cfg, lost


def _pair_name(net):
    """/USB_D+ -> USB_D, /PCIE_TX_P -> PCIE_TX"""
    return re.sub(r"(_[PN]|[+-]|(?<=\d)[PN])$", "", net.split("/")[-1])


def resolve(cfg):
    """Net classes with every width, gap and via filled in, and how each came about."""
    fab, st = fab_of(cfg), stackup_of(cfg)
    kind0, h, er = st["dielectric"][0]
    cu = st["copper"][0] * 1000
    base = {"track": max(cfg.get("track", 0.2), fab["track"]), "clearance": max(cfg.get("clearance", 0.2 if fab["space"] <= 0.2 else fab["space"]), fab["space"]),
            "via": max(cfg.get("via", 0.6), fab["via"]), "drill": max(cfg.get("drill", 0.3), fab["drill"])}
    out = [dict(base, name="Default", nets=[], why=[])]
    for c in cfg.get("class", []):
        r = dict(base, **{k: v for k, v in c.items() if k in ("track", "clearance", "via", "drill")})
        r.update(name=c["name"], nets=list(c.get("nets", [])) + [n for p in c.get("pairs", []) for n in p], why=[], src=c)
        why = r["why"]
        if c.get("current_a"):
            inner = c.get("layers") and all(l.startswith("In") for l in c["layers"])
            t = calc.track(current=c["current_a"], rise=c.get("rise_c", 10), copper_um=st["copper"][1 if inner else 0] * 1000,
                           layer="inner" if inner else "outer")
            w = _round_up(t["width_mm"])
            if w > r["track"]:
                r["track"] = w
            why.append("%g A at +%g K needs %.2f mm" % (c["current_a"], c.get("rise_c", 10), w))
            v = calc.via(current=c["current_a"], drill=r["drill"])
            why.append("%d vias of %.2f mm per layer change" % (v["vias_needed"], r["drill"]))
        if c.get("z0_ohm"):
            z = _solve(target=c["z0_ohm"], type="cpwg" if c.get("coplanar_gap") else "microstrip", h=h, er=er, t=cu, gap=c.get("coplanar_gap"))
            r["track"] = round(z, 3)
            why.append("%g ohm over %.3f mm of er %.2f" % (c["z0_ohm"], h, er))
        if c.get("zdiff_ohm"):
            gap = c.get("gap", max(fab["space"], 0.15))
            r["gap"], r["track"] = gap, round(_solve(target=c["zdiff_ohm"], type="diff-microstrip", h=h, er=er, t=cu, gap=gap), 3)
            why.append("%g ohm differential, gap %.3f mm, over %.3f mm of er %.2f" % (c["zdiff_ohm"], gap, h, er))
        elif c.get("gap"):
            r["gap"] = c["gap"]
        if c.get("voltage"):
            s = calc.spacing(v=c["voltage"])
            r["clearance"] = max(r["clearance"], s["b4_mm"])
            why.append("%g V needs %.2f mm under solder mask, %.2f mm bare" % (c["voltage"], s["b4_mm"], s["b2_mm"]))
        if out and r["track"] < out[0]["track"] - 1e-9 and not any(c.get(k) for k in ("zdiff_ohm", "z0_ohm", "pairs", "gap")):
            why.append("WARNING: narrower than Default (%.2f mm); state current_a or leave out track" % out[0]["track"])
        if r["track"] < fab["track"] - 1e-9:
            raise BoardError("class %s comes out at %.3f mm, below the fab's %.3f mm: choose a thicker dielectric, a wider gap or another fab"
                             % (c["name"], r["track"], fab["track"]))
        if (c.get("zdiff_ohm") or c.get("z0_ohm")) and r["track"] > 1.0:
            why.append("WARNING: %.2f mm is wide; a stack-up with the plane closer to the surface makes this practical" % r["track"])
        out.append(r)
    return out, fab, st


def _solve(target, type, h, er, t, gap=None):
    kw = {"type": type, "target": target, "h": h, "er": er, "t": t}
    if gap is not None:
        kw["gap"] = gap
    return calc.impedance(**kw)["width_mm"]


def kicad_pro(path, classes, fab, cfg):
    path = Path(path)
    data = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {"meta": {"filename": path.name, "version": 3}}
    rules = data.setdefault("board", {}).setdefault("design_settings", {}).setdefault("rules", {})
    rules.update({"min_track_width": fab["track"], "min_clearance": fab["space"], "min_via_diameter": fab["via"],
                  "min_through_hole_diameter": float(cfg.get("min_drill", min(fab["drill"], 0.3))), "min_via_annular_width": fab["annular"], "min_copper_edge_clearance": fab["edge"],
                  "min_hole_to_hole": fab["hole_to_hole"], "min_hole_clearance": fab["hole_clearance"],
                  "min_text_height": fab["silk_height"] * 0.8, "min_text_thickness": 0.08, "solder_mask_to_copper_clearance": 0.0, "min_resolved_spokes": int(cfg.get("min_spokes", 2))})
    net = data.setdefault("net_settings", {})
    net["meta"] = {"version": 4}
    net["classes"], patterns = [], []
    for i, c in enumerate(classes):
        net["classes"].append({"name": c["name"], "priority": 2147483647 if i == 0 else i - 1, "clearance": c["clearance"],
                               "track_width": c["track"], "via_diameter": c["via"], "via_drill": c["drill"],
                               "diff_pair_width": c["track"], "diff_pair_gap": c.get("gap", c["clearance"]),
                               "microvia_diameter": 0.3, "microvia_drill": 0.1})
        patterns += [{"netclass": c["name"], "pattern": n} for n in c["nets"]]
    net["netclass_patterns"] = patterns
    net["netclass_assignments"] = None
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def kicad_dru(classes):
    rows = ["(version 1)", "# written by pcb.py rules from the board file; edit that file, not this one"]

    def rule(name, cls, *constraints, cond=None):
        rows.append('(rule "%s"\n\t(condition "%s")\n\t%s)' % (name, cond or "A.hasNetclass('%s')" % cls, "\n\t".join(constraints)))
    for c in classes[1:]:
        s, n = c["src"], c["name"]
        if s.get("length_max_mm"):
            rule(n + " length", n, "(constraint length (max %gmm))" % s["length_max_mm"])
        if s.get("max_vias") is not None:
            rule(n + " vias", n, "(constraint via_count (max %d))" % s["max_vias"])
        if s.get("pairs"):
            rule(n + " pair", n, "(constraint diff_pair_gap (min %gmm) (opt %gmm))" % (min(c["gap"], c["clearance"]) if "gap" in c else c["clearance"], c.get("gap", c["clearance"])),
                 cond="A.hasNetclass('%s') && A.inDiffPair('*')" % n)
            for p in s["pairs"] if s.get("skew_mm") else []:        # one rule per pair: KiCad compares all nets of a rule
                rule("%s skew %s" % (n, _pair_name(p[0])), n, "(constraint skew (max %gmm))" % s["skew_mm"],
                     cond=" || ".join("A.NetName == '%s'" % net for net in p))
    return "\n".join(rows) + "\n"


def _toml(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return repr(v)
    if isinstance(v, str):
        return json.dumps(v)
    return "[" + ", ".join(_toml(x) for x in v) + "]"


def ferroute_toml(cfg, classes, st):
    rows = ["# written by pcb.py rules from the board file; edit that file, not this one"]

    def table(head, d):
        rows.append("\n[%s]" % head)
        rows.extend("%s = %s" % (k, _toml(v)) for k, v in d.items() if v is not None)
    inner = st["dielectric"][1][1] if len(st["dielectric"]) > 1 else None
    table("stackup", {"copper_um": st["copper"][0] * 1000, "outer_dielectric_mm": st["dielectric"][0][1], "epsilon_r": st["dielectric"][0][2],
                      "inner_dielectric_mm": inner})
    if cfg.get("routing"):
        table("routing", cfg["routing"])
    for c in classes[1:]:
        s = c["src"]
        net = {"max_current_a": s.get("current_a"), "frequency_mhz": s.get("frequency_mhz"), "impedance_ohm": s.get("z0_ohm"),
               "length_max_mm": s.get("length_max_mm"), "max_vias": s.get("max_vias"), "layers": s.get("layers"), "priority": s.get("priority")}
        if c["nets"] and any(v is not None for v in net.values()):
            table("[net]", dict({"nets": c["nets"]}, **net))
        for p in s.get("pairs", []):
            table("[pair]", {"nets": p, "gap_mm": c.get("gap"), "width_mm": c["track"], "zdiff_ohm": None if c.get("gap") else s.get("zdiff_ohm"),
                             "skew_mm": s.get("skew_mm"), "max_uncoupled_mm": s.get("max_uncoupled_mm"), "uncoupled": s.get("uncoupled")})
    for m in cfg.get("match", []):
        table("[match]", m)
    for l in cfg.get("loop", []):
        table("[loop]", l)
    return "\n".join(rows) + "\n"


def write(cfg, base):
    """Writes BASE.kicad_pro, BASE.kicad_dru and BASE.rules.toml; returns the lines to report."""
    base = Path(base)
    lost = []
    if base.with_suffix(".kicad_pcb").exists():
        cfg, lost = real_names(cfg, sorted({p.net for f in Board(base.with_suffix(".kicad_pcb")).fps for p in f.pads if p.net}))
    classes, fab, st = resolve(cfg)
    kicad_pro(base.with_suffix(".kicad_pro"), classes, fab, cfg)
    base.with_suffix(".kicad_dru").write_text(kicad_dru(classes), encoding="utf-8")
    base.with_suffix(".rules.toml").write_text(ferroute_toml(cfg, classes, st), encoding="utf-8")
    out = ["fab: %s; %d layers; %.3f mm to the first plane" % (fab.get("note", "own table"), len(st["copper"]), st["dielectric"][0][1])]
    for c in classes:
        out.append("%-10s track %.3f clearance %.2f via %.2f/%.2f%s  %s%s" % (
            c["name"], c["track"], c["clearance"], c["via"], c["drill"], " gap %.3f" % c["gap"] if "gap" in c else "",
            " ".join(c["nets"][:8]), "  [" + "; ".join(c["why"]) + "]" if c["why"] else ""))
    if lost:
        out.append("WARNING: no such net: " + ", ".join(lost))
    return out
