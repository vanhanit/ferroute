# SPDX-License-Identifier: AGPL-3.0-only
"""Command dispatch. Every command prints little: verdict first, then what to fix."""
import argparse
import runpy
import signal
import sys
from pathlib import Path

from . import kicad, symbol

HELP = """pcb.py commands (coordinates: schematic in 1.27 mm steps, board in mm)

  find sym|fp WORDS...             search KiCad's libraries (and the project's own)
  sym LIB:NAME [--rot R]           pins of a symbol with their offsets from its origin
  fp LIB:NAME                      pads, size and courtyard of a footprint
  run SCRIPT.py                    run a drawing script that imports pcbkit
  sch check FILE.kicad_sch         ERC, netlist, readability
  sch view FILE.kicad_sch          PNG per sheet [--zoom x,y,w,h] [--dpi N] [-o STEM]
  parts design/parts.toml [--sch FILE.kicad_sch] [--boards N] [--feeder FEE]
                                   prices, stock, status and cost per board of the chosen parts
  bom FILE.kicad_sch               parts list by line, and hints to make it cheaper

  board sync HW/NAME               schematic + NAME.board.toml -> NAME.kicad_pcb (keeps placement and tracks)
  board rules HW/NAME              net classes of NAME.board.toml -> .kicad_pro, .kicad_dru, .rules.toml
  board view HW/NAME [--rats] [--layers L,..] [--zoom x,y,w,h] [--bottom] [--3d]   PNG
  board pads HW/NAME [REF ...]     every pad with its net, place and size, for hand-laid traces
  board silk HW/NAME               moves the printed references beside their parts, off pads and other texts
  place apply|dump|check HW/NAME   placement file NAME.place <-> board; house rules, ratsnest, crossings
                                   (check --all prints every finding, also with route check)
  place put HW/NAME C6@U1.24 R3 ...  puts each part, in this order, on the best free spot beside the pin
                                   it serves (or beside its nets), and notes it in NAME.place
  place near HW/NAME C6@U1.24      lists the best free spots for one part, changes nothing
                                   [--gap mm] [--reach mm] [--side B] for both
  route pre HW/NAME                clears routed copper (not with --keep), lays the critical traces of
                                   NAME.routes, locks them, and checks them at once
  route auto HW/NAME [ferroute options...]   routes the rest with ferroute, in place
  route stitch HW/NAME [GND [5]]   ties the pours of a net together with a via every so many mm
  route nets HW/NAME [NET ...]     length by layer, widths and vias of each net
  route check HW/NAME              KiCad DRC, ferroute check, supply paths, fast nets, corners
  release HW/NAME [--house jlcpcb] gerbers, drills, placement, BOM, PDF, STEP into HW/release, if the DRC passes

  calc TOPIC ...                   track, via, impedance, crystal, buck, ... (calc --help)
"""


def _sym(args):
    ap = argparse.ArgumentParser(prog="pcb.py sym")
    ap.add_argument("id")
    ap.add_argument("--rot", type=int, default=0)
    ap.add_argument("--mirror", choices=["x", "y"])
    a = ap.parse_args(args)
    s = kicad.load_symbol(a.id, ".")
    m = symbol.matrix(a.rot, a.mirror)
    from .sexpr import props
    pr = props(s)
    print("%s  %s" % (a.id, pr.get("Description", "")))
    print("footprint: %s   datasheet: %s" % (pr.get("Footprint") or "-", pr.get("Datasheet") or "-"))
    sides = {(-1, 0): "left", (1, 0): "right", (0, -1): "top", (0, 1): "bottom"}
    for u in range(1, symbol.unit_count(s) + 1):
        b = symbol.box_on_sheet(m, 0, 0, [v / 1.27 for v in symbol.body_box(s, u)])
        print("unit %d body x %g..%g y %g..%g (steps, y down)" % (u, b[0], b[2], b[1], b[3]))
        rows = {}
        for p in symbol.lib_pins(s):
            if p.unit in (0, u):
                x, y = symbol.place(m, 0, 0, p.x / 1.27, p.y / 1.27)
                rows.setdefault(sides[symbol.outward(m, p.angle)], []).append((y, x, p))
        for side in ("left", "right", "top", "bottom"):
            if side in rows:
                key = (lambda r: (r[0], r[1])) if side in ("left", "right") else (lambda r: (r[1], r[0]))
                print("  %s: %s" % (side, "  ".join("%s=%s(%g,%g)%s" % (
                    p.number, p.name, round(x, 2), round(y, 2), "" if p.kind in ("passive", "bidirectional") else ":" + p.kind)
                    for y, x, p in sorted(rows[side], key=key))))
    return 0


def _find(args):
    if len(args) < 2 or args[0] not in ("sym", "fp"):
        print("usage: find sym|fp WORDS...", file=sys.stderr)
        return 2
    hits, n = kicad.search(args[0], " ".join(args[1:]), ".")
    print("\n".join(hits) or "nothing found")
    if n > len(hits):
        print("... %d of %d shown, add a word" % (len(hits), n))
    return 0 if hits else 1


def _sch(args):
    ap = argparse.ArgumentParser(prog="pcb.py sch")
    ap.add_argument("action", choices=["check", "view"])
    ap.add_argument("file", type=Path)
    ap.add_argument("--zoom", help="x,y,w,h in grid steps")
    ap.add_argument("--dpi", type=int)
    ap.add_argument("-o", "--out")
    ap.add_argument("--no-nets", action="store_true")
    a = ap.parse_args(args)
    if a.action == "check":
        from . import schcheck
        return schcheck.report(a.file, show_nets=not a.no_nets)
    from . import view
    zoom = [float(v) for v in a.zoom.split(",")] if a.zoom else None
    for f in view.schematic(a.file, a.out, a.dpi, zoom):
        print(f)
    return 0


def _paths(name):
    """HW/NAME (with or without a suffix) -> the project's files and its board configuration."""
    import tomllib
    base = Path(name)
    if base.suffix.startswith(".kicad"):
        base = base.with_suffix("")
    cfg_file = Path("%s.board.toml" % base)
    cfg = tomllib.loads(cfg_file.read_text(encoding="utf-8")) if cfg_file.exists() else {}
    return base, cfg


def _findings(rows, every=False):
    from collections import defaultdict
    groups = defaultdict(list)
    for sev, rule, text in rows:
        groups[(sev, rule)].append(text)
    for (sev, rule), texts in sorted(groups.items()):
        print("%s %s%s" % ({"E": "ERROR", "W": "WARNING"}[sev], rule, " x%d" % len(texts) if len(texts) > 1 else ""))
        for t in texts if every else texts[:8]:
            print("   " + t)
        if len(texts) > 8 and not every:
            print("   ... %d more, shown with --all" % (len(texts) - 8))
    return sum(r[0] == "E" for r in rows), sum(r[0] == "W" for r in rows)


def _board(args):
    ap = argparse.ArgumentParser(prog="pcb.py board")
    ap.add_argument("action", choices=["sync", "rules", "view", "silk", "pads"])
    ap.add_argument("name")
    ap.add_argument("parts", nargs="*")
    ap.add_argument("--rats", action="store_true")
    ap.add_argument("--layers")
    ap.add_argument("--zoom", help="x,y,w,h in mm from the board corner")
    ap.add_argument("--dpi", type=int)
    ap.add_argument("--bottom", action="store_true")
    ap.add_argument("--3d", dest="three", action="store_true")
    ap.add_argument("-o", "--out")
    a = ap.parse_args(args)
    base, cfg = _paths(a.name)
    from . import board, place, rules, view
    pcb = base.with_suffix(".kicad_pcb")
    if a.action in ("sync", "rules"):
        if not cfg:
            raise ValueError("%s.board.toml is missing: it holds the outline, stack-up and net classes" % base)
        lines = board.sync(base.with_suffix(".kicad_sch"), pcb, cfg) if a.action == "sync" else []
        print("\n".join(lines + rules.write(cfg, base)))
        return 0
    if a.action == "pads":
        b = board.Board(pcb)
        ox, oy = b.origin
        for f in [b.part(r) for r in a.parts] if a.parts else b.fps:
            print("%s %s at %g,%g rot %g %s" % (f.ref, f.val, round(f.x - ox, 2), round(f.y - oy, 2), f.rot, f.side))
            print("  " + "  ".join("%s %s(%g,%g)%gx%g" % (p.number, "nc" if p.net.startswith("unconnected-") else p.net or "-", round(p.at[0] - ox, 2), round(p.at[1] - oy, 2), 2 * round(p.box[0], 3), 2 * round(p.box[1], 3)) for p in f.pads))
        return 0
    if a.action == "silk":
        from . import silk
        b = board.Board(pcb)
        moved, hidden = silk.tidy(b)
        b.save()
        print("placed %d references" % moved + (", hid %d without room: %s" % (len(hidden), " ".join(hidden)) if hidden else ""))
        return 0
    if a.three:
        print(view.render3d(pcb, a.out, "bottom" if a.bottom else "top"))
        return 0
    rats = None
    if a.rats:
        b = board.Board(pcb)
        rats = place.ratsnest(b, skip=place.pour_nets(b))
    side = "B" if a.bottom else "F"
    layers = a.layers or ",".join(side + s for s in (".Mask", ".Cu", ".Fab", ".CrtYd", ".SilkS")) + ",Edge.Cuts"
    zoom = tuple(float(v) for v in a.zoom.split(",")) if a.zoom else None
    print(view.board(pcb, a.out, layers, a.dpi, rats, zoom, a.bottom))
    return 0


def _place(args):
    ap = argparse.ArgumentParser(prog="pcb.py place")
    ap.add_argument("action", choices=["apply", "dump", "check", "near", "put"])
    ap.add_argument("name")
    ap.add_argument("parts", nargs="*", metavar="REF[@REF.PIN]")
    ap.add_argument("--gap", type=float, default=0.25)
    ap.add_argument("--reach", type=float, default=12)
    ap.add_argument("--side", choices=["F", "B"])
    ap.add_argument("--all", action="store_true", help="every finding, not the first eight of a kind")
    a = ap.parse_args(args)
    base, cfg = _paths(a.name)
    from . import board, place
    pcb, txt = base.with_suffix(".kicad_pcb"), Path("%s.place" % base)
    b = board.Board(pcb)
    if a.action == "dump":
        txt.write_text(board.dump_place(b), encoding="utf-8")
        print("wrote %s" % txt)
        return 0
    if a.action in ("near", "put"):
        if not a.parts:
            raise ValueError("which part? place %s HW/NAME C5@U1.24" % a.action)
        failed = 0
        for item in a.parts:
            ref, _, target = item.partition("@")
            spots = place.near(b, ref, target or None, a.gap, a.reach, a.side, a.action == "put")
            if not spots:
                print("%s: no free spot within %g mm: move something, or try --reach, --gap or --side B" % (ref, a.reach))
                failed = 1
                continue
            side = a.side or b.part(ref).side
            lines = ["%-6s %7g %7g %4g%s" % (ref, x, y, rot, " B" if side == "B" else "") for _, x, y, rot in spots]
            if a.action == "near":
                print("\n".join("%s   # links %.1f" % (l, s[0]) for l, s in zip(lines, spots)))
                continue
            old = txt.read_text(encoding="utf-8").splitlines() if txt.exists() else []
            rows = [l for l in old if l.split("#")[0].split()[:1] != [ref]]
            txt.write_text("\n".join(rows + lines[:1]) + "\n", encoding="utf-8")
            board.apply_place(b, board.read_place(lines[0]))
            print("%s   # links %.1f" % (lines[0], spots[0][0]))
        if a.action == "put":
            b.save()
        return failed
    if a.action == "apply":
        spots = board.read_place(txt.read_text(encoding="utf-8"))
        board.apply_place(b, spots)
        b.save()
        print("placed %d parts" % len(spots))
    rows, merit, _ = place.check(b, cfg)
    e, w = _findings(rows, a.all)
    print("ratsnest %(ratsnest_mm)s mm, %(crossings)d crossings, top %(fill_top_pct)d %% full, bottom %(fill_bottom_pct)d %%" % merit)
    print("longest: " + ", ".join(merit["longest"]))
    if merit["most_crossed"]:
        print("most crossed: " + ", ".join(merit["most_crossed"]))
    for ref, rot, saved in place.turns(b, cfg):
        print("HINT %s turned to %d: links to the other parts %d %% shorter (fast nets count four times)" % (ref, rot, saved))
    print("RESULT: %s (%d errors, %d warnings)" % ("FAIL" if e else "OK", e, w))
    return 1 if e else 0


def _route(args):
    if len(args) < 2 or args[0] not in ("pre", "auto", "stitch", "nets", "check"):
        raise ValueError("usage: route pre|auto|stitch|nets|check HW/NAME [ferroute options]")
    action, name, extra = args[0], args[1], args[2:]
    base, cfg = _paths(name)
    from . import board, routed
    pcb, rules_file = base.with_suffix(".kicad_pcb"), Path("%s.rules.toml" % base)
    if action == "pre":
        b = board.Board(pcb)
        if "--keep" not in extra:
            b.root = [x for x in b.root if not (isinstance(x, list) and x[0] in ("segment", "arc", "via") and not board.flag(x, "locked"))]
        fab = board.fab_of(cfg)
        n, nets = board.apply_routes(b, Path("%s.routes" % base).read_text(encoding="utf-8"), fab)
        rows, vias = routed.drops(b, nets, cfg, fab) if nets else ([], 0)
        b.save()
        rows += routed.clashes(b, max(cfg.get("clearance", 0.15), board.fab_of(cfg)["space"])) + routed.supply_paths(b)
        e, w = _findings(rows)
        print("laid and locked %d tracks and vias, and %d vias beside pads; RESULT: %s" % (n, vias, "FAIL" if e else "OK"))
        return 1 if e else 0
    if action == "nets":
        print("\n".join(routed.net_table(board.Board(pcb), extra)) or "no tracks")
        return 0
    if action == "stitch":
        routed.drc(pcb)                                 # fills the pours, vias go where they overlap
        b = board.Board(pcb)
        net, pitch = extra[0] if extra else "GND", float(extra[1]) if len(extra) > 1 else 5.0
        print("%d stitching vias on %s" % (routed.stitch(b, net, pitch, cfg, board.fab_of(cfg)), net))
        b.save()
        return 0
    if action == "auto":
        out = pcb.with_name(pcb.stem + ".routed.kicad_pcb")
        cmd = ["route", str(pcb), "-o", str(out), "--allow-incomplete", "-q"] + (["--rules", str(rules_file)] if rules_file.exists() else []) + extra
        p = routed.ferroute(cmd)
        if not out.exists():
            print((p.stderr or p.stdout).strip()[-1500:], file=sys.stderr)
            return 1
        out.replace(pcb)
        for junk in (out.with_suffix(".kicad_pro"), out.with_suffix(".kicad_dru")):
            junk.unlink(missing_ok=True)
        noise = ("sidecar", "via_count", "rule dropped", "has no fill", "rule area inside")
        lines = [l for l in (p.stdout + p.stderr).splitlines() if l.strip() and not any(t in l for t in noise)]
        print("\n".join(l.replace(out.name, pcb.name)[:220] for l in lines[:40]))
        return 0
    b = board.Board(pcb)
    result = routed.drc(pcb)
    lines, errors = routed.drc_lines(result, b.origin, each=10 ** 6 if "--all" in extra else 5)
    print("KICAD DRC: %d errors, %d other, %d unconnected, %d parity" % (errors, len(result[0]) + len(result[1]) + len(result[2]) - errors, len(result[1]), len(result[2])))
    print("\n".join(lines))
    b = board.Board(pcb)
    rows = routed.supply_paths(b) + routed.fast_nets(b, cfg)
    bends = routed.corners(b)
    if bends:
        ox, oy = b.origin
        rows.append(("W", "HR-8 corners", "%d corners of 90 degrees or sharper: %s" % (len(bends), "  ".join("(%.2f,%.2f) %s" % (p[0] - ox, p[1] - oy, layer) for p, layer in [c[:2] for c in bends[:6]]))))
    print("HOUSE RULES")
    _, w = _findings(rows, "--all" in extra)
    try:
        _, text = routed.ferroute_check(pcb, rules_file if rules_file.exists() else None)
        told, twice = [], 0
        for l in text.splitlines():
            if l.startswith("quality:"):
                ends = [m for m in text.splitlines() if m.startswith("  loose-end: ")]
                told += ["  - traces that end in nothing: " + m.split(": ", 1)[1] for m in ends]
                break                                   # the other counts say little on their own
            if l.strip().startswith(("- [drc]", "- [unrouted]")):
                twice += 1                              # KiCad has reported these already
            else:
                if told and told[-1].endswith("):") and not l.startswith(" "):
                    told.pop()                          # a heading with nothing left below it
                told.append(l[:200])
        print("FERROUTE CHECK\n" + "\n".join(told[:60]))
        if twice:
            print("  (%d more on clearances and open connections, as in KiCad's list above)" % twice)
        checked = True
    except kicad.KicadError as e:
        print("FERROUTE CHECK not run: %s" % e)
        checked = False
    verdict = "FAIL" if errors else "OK" if checked else "INCOMPLETE, return paths, crosstalk and loops are not checked"
    print("RESULT: %s (KiCad errors %d, house rule warnings %d)" % (verdict, errors, w))
    return 1 if errors else 0 if checked else 2


def _bom(args):
    from . import release
    rows = release.bom_rows(Path(args[0]))
    for r in rows:
        print("%2d x %-14s %-28s %-22s %-10s %s%s" % (len(r["refs"]), r["value"][:14], r["footprint"].split(":")[-1][:28], r["mpn"], r["lcsc"], " ".join(r["refs"][:12]), "  DNP" if r["dnp"] else ""))
    print("%d parts on %d lines" % (sum(len(r["refs"]) for r in rows), len(rows)))
    for h in release.bom_hints(rows):
        print("HINT " + h)
    return 0


def _parts(args):
    ap = argparse.ArgumentParser(prog="pcb.py parts")
    ap.add_argument("file")
    ap.add_argument("--boards", type=int, default=1, help="how many boards are planned")
    ap.add_argument("--sch", help="take the quantities from this schematic")
    ap.add_argument("--feeder", type=float, default=0.0, help="the assembler's fee per extended part line")
    a = ap.parse_args(args)
    from . import parts, release
    rows = release.bom_rows(Path(a.sch)) if a.sch else None
    chosen = parts.load(a.file)
    found, cost, extended = parts.check(chosen, a.boards, rows, setup_extended=a.feeder)
    e, w = _findings(found)
    unknown = sum(not p.get("class") for p in chosen.values())
    print("%d parts chosen, %d of them extended%s; parts with a price: %.2f per board at %d boards" % (
        len(chosen), extended, ", %d without a class" % unknown if unknown else "", cost, a.boards))
    print("RESULT: %s (%d errors, %d warnings)" % ("FAIL" if e else "OK", e, w))
    return 1 if e else 0


def _release(args):
    ap = argparse.ArgumentParser(prog="pcb.py release")
    ap.add_argument("name")
    ap.add_argument("--house", choices=["jlcpcb"])
    ap.add_argument("-o", "--out")
    ap.add_argument("--force", action="store_true", help="write the files although KiCad's DRC finds errors")
    a = ap.parse_args(args)
    base, _ = _paths(a.name)
    from . import board, release, routed
    pcb = base.with_suffix(".kicad_pcb")
    lines, errors = routed.drc_lines(routed.drc(pcb), board.Board(pcb).origin)      # also fills the pours afresh
    if errors:
        print("\n".join(l for l in lines if l.startswith("ERROR")))
        print("RESULT: KiCad finds %d errors%s" % (errors, ", files written all the same" if a.force else
                                                  ", nothing written; repair them, see `route check` (--force writes the files anyway)"))
        if not a.force:
            return 1
    for f in release.release(base.with_suffix(".kicad_pcb"), a.out or base.parent / "release", a.house):
        print("%s  %d kB" % (f, f.stat().st_size // 1024))
    return 0


def _fp(args):
    from .board import Footprint, _embed
    f = Footprint(_embed(args[0], "X", "."))
    c = f.courtyard()
    print("%s  courtyard x %.2f..%.2f y %.2f..%.2f (mm, y down)" % (args[0], min(p[0] for p in c), max(p[0] for p in c), min(p[1] for p in c), max(p[1] for p in c)))
    print("  ".join("%s(%g,%g)%gx%g%s" % (p.number or "-", round(p.lx, 3), round(p.ly, 3), p.w, p.h, "" if p.kind == "smd" else ":" + p.kind) for p in f.pads[:150]))
    return 0


def _run(args):
    script = Path(args[0]).resolve()
    sys.argv = [str(script)] + args[1:]
    sys.path.insert(0, str(script.parent))
    from . import sch
    sch.LAST[0] = 0
    runpy.run_path(str(script), run_name="__main__")
    return sch.LAST[0]


def _calc(args):
    from . import calc
    return calc.main(args, sys.stdout)


COMMANDS = {"sym": _sym, "find": _find, "sch": _sch, "run": _run, "calc": _calc, "fp": _fp, "bom": _bom, "parts": _parts,
            "board": _board, "place": _place, "route": _route, "release": _release}


def main(argv):
    if not argv or argv[0] in ("help", "-h", "--help"):
        print(HELP)
        return 0
    cmd = COMMANDS.get(argv[0])
    if cmd is None:
        print("unknown command %r\n\n%s" % (argv[0], HELP), file=sys.stderr)
        return 2
    if hasattr(signal, "SIGPIPE"):
        signal.signal(signal.SIGPIPE, signal.SIG_DFL)       # `pcb.py ... | head` ends quietly
    try:
        return cmd(argv[1:]) or 0
    except (kicad.KicadError, ValueError, FileNotFoundError) as e:
        print("error: %s" % e, file=sys.stderr)
        return 1
