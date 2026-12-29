# SPDX-License-Identifier: AGPL-3.0-only
"""Bill of materials checks and the files a manufacturer needs."""
import csv
import re
import shutil
import zipfile
from collections import defaultdict
from pathlib import Path

from . import kicad
from .schcheck import _natural, netlist
from .board import Board, _comp_info

PART_KEYS = ("MPN", "LCSC", "SKU", "LCSC Part", "Part Number")


def bom_rows(sch):
    """One row per distinct part: refs, value, footprint, MPN, LCSC, DNP."""
    _, comps = netlist(sch)
    rows = defaultdict(list)
    for ref, c in comps.items():
        i = _comp_info(c)
        if "exclude_from_bom" in i["attrs"]:
            continue
        f = i["fields"]
        rows[(i["value"], i["footprint"], f.get("MPN", ""), f.get("Manufacturer", ""), f.get("LCSC", f.get("LCSC Part", "")), "dnp" in i["attrs"])].append(ref)
    out = [{"refs": sorted(r, key=_natural), "value": k[0], "footprint": k[1], "mpn": k[2], "mfr": k[3], "lcsc": k[4], "dnp": k[5]} for k, r in rows.items()]
    return sorted(out, key=lambda r: _natural(r["refs"][0]))


def bom_hints(rows):
    """Ways to fewer feeders and to parts that can be bought."""
    out = []
    fit = [r for r in rows if not r["dnp"]]
    missing = [r["refs"][0] for r in fit if not r["mpn"] and not r["lcsc"]]
    if missing:
        out.append("no MPN or supplier number: " + " ".join(missing))
    by_value = defaultdict(set)
    for r in fit:
        if re.match(r"^[RCL]\d", r["refs"][0]):
            by_value[(r["refs"][0][0], r["value"].split()[0].lower())].add(r["footprint"].split(":")[-1])
    for (kind, value), fps in by_value.items():
        if len(fps) > 1:
            out.append("%s %s is used in %d packages (%s): one would save a feeder" % (kind, value, len(fps), ", ".join(sorted(fps))))
    single = [r for r in fit if len(r["refs"]) == 1 and r["refs"][0][0] == "R"]
    if len(single) > 4:
        out.append("%d resistor values are used once (%s): merge the uncritical ones" % (len(single), " ".join(r["value"] for r in single[:10])))
    return out


def write_bom(sch, out, house=None):
    rows = [r for r in bom_rows(sch) if not r["dnp"]]
    with open(out, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        if house == "jlcpcb":
            w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
            for r in rows:
                w.writerow([r["value"], ",".join(r["refs"]), r["footprint"].split(":")[-1], r["lcsc"]])
        else:
            w.writerow(["Qty", "References", "Value", "Footprint", "Manufacturer", "MPN", "LCSC"])
            for r in rows:
                w.writerow([len(r["refs"]), " ".join(r["refs"]), r["value"], r["footprint"].split(":")[-1], r["mfr"], r["mpn"], r["lcsc"]])
    return rows


def release(pcb, out, house=None):
    """Gerbers, drills, placement, BOM, drawings and STEP in `out`; returns the written files."""
    pcb = Path(pcb)
    out = Path(out)
    root = pcb.parent
    tmp = root / "_release_tmp"
    if tmp.exists():
        shutil.rmtree(tmp)
    (tmp / "gerber").mkdir(parents=True)
    out.mkdir(parents=True, exist_ok=True)
    try:
        layers = ",".join(Board(pcb).layers + ["F.Paste", "B.Paste", "F.SilkS", "B.SilkS", "F.Mask", "B.Mask", "Edge.Cuts"])
        t = tmp.name
        kicad.run_cli(["pcb", "export", "gerbers", "-o", t + "/gerber/", "-l", layers, "--subtract-soldermask", "--check-zones", pcb.name], cwd=root)
        kicad.run_cli(["pcb", "export", "drill", "-o", t + "/gerber/", "--excellon-separate-th", "--generate-map", "--map-format", "gerberx2", pcb.name], cwd=root)
        kicad.run_cli(["pcb", "export", "pos", "-o", t + "/pos.csv", "--format", "csv", "--units", "mm", "--exclude-dnp", pcb.name], cwd=root)
        name = pcb.stem
        with zipfile.ZipFile(out / (name + "-gerber.zip"), "w", zipfile.ZIP_DEFLATED) as z:
            for f in sorted((tmp / "gerber").iterdir()):
                z.write(f, f.name)
        _pos(tmp / "pos.csv", out / (name + "-placement.csv"), house)
        sch = pcb.with_suffix(".kicad_sch")
        if sch.exists():
            write_bom(sch, out / (name + "-bom.csv"), house)
            kicad.run_cli(["sch", "export", "pdf", "-o", t + "/sch.pdf", sch.name], cwd=root)
            shutil.copy(tmp / "sch.pdf", out / (name + "-schematic.pdf"))
        p = kicad.run_cli(["pcb", "export", "step", "--subst-models", "-f", "-o", t + "/b.step", pcb.name], cwd=root, check=False)
        if (tmp / "b.step").exists():
            shutil.copy(tmp / "b.step", out / (name + ".step"))
        elif p.returncode:
            print("no STEP file: " + (p.stderr or p.stdout).strip()[-200:])
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return sorted(out.iterdir())


def _pos(src, dst, house):
    with open(src, newline="", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    with open(dst, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        if house == "jlcpcb":
            w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
            for r in rows:
                w.writerow([r["Ref"], r["PosX"] + "mm", r["PosY"] + "mm", r["Side"].capitalize(), r["Rot"]])
        else:
            w.writerow(["Ref", "Value", "Package", "X_mm", "Y_mm", "Rotation", "Side"])
            for r in rows:
                w.writerow([r["Ref"], r["Val"], r["Package"], r["PosX"], r["PosY"], r["Rot"], r["Side"]])



