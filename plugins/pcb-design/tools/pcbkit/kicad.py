# SPDX-License-Identifier: AGPL-3.0-only
"""Finds KiCad (native or in Docker), its libraries, and reads symbols and footprints."""
import functools
import glob
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

from . import sexpr
from .sexpr import Q, find_all, value

IMAGE = os.environ.get("PCBKIT_KICAD_IMAGE", "kicad/kicad:10.0.8")
CACHE = Path(os.environ.get("PCBKIT_CACHE", Path.home() / ".cache" / "pcbkit"))


class KicadError(RuntimeError):
    pass


def cli_path():
    """Native `kicad-cli`, or None."""
    env = os.environ.get("KICAD_CLI")
    if env:
        return env
    hit = shutil.which("kicad-cli")
    if hit:
        return hit
    for pattern in ("/Applications/KiCad*/KiCad.app/Contents/MacOS/kicad-cli",
                    "/Applications/KiCad.app/Contents/MacOS/kicad-cli",
                    "C:/Program Files/KiCad/*/bin/kicad-cli.exe"):
        hits = sorted(glob.glob(pattern))
        if hits:
            return hits[-1]
    return None


def run_cli(args, cwd=None, check=True):
    """Runs kicad-cli in `cwd`; paths in `args` must be relative to it."""
    cwd = str(Path(cwd or ".").resolve())
    native = cli_path()
    if native:
        cmd = [native] + args
    elif shutil.which("docker"):
        cmd = ["docker", "run", "--rm", "-v", "%s:%s" % (cwd, cwd), "-w", cwd, "-e", "HOME=/tmp"]
        if hasattr(os, "getuid"):
            cmd += ["-u", "%d:%d" % (os.getuid(), os.getgid())]
        # the image's own library tables live in its user's home: take them along
        cmd += [IMAGE, "sh", "-c", 'cp -r /home/kicad/.config /tmp/ 2>/dev/null; exec kicad-cli "$@"', "sh"] + args
    else:
        raise KicadError("kicad-cli not found: install KiCad 10, set KICAD_CLI, or install Docker")
    p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if check and p.returncode != 0:
        raise KicadError("kicad-cli %s failed (%d): %s" % (
            " ".join(args[:3]), p.returncode, (p.stderr or p.stdout).strip()[-800:]))
    return p


@functools.lru_cache
def share_dir():
    """KiCad's share folder with `symbols/` and `footprints/`."""
    env = os.environ.get("KICAD_SHARE")
    candidates = [env] if env else []
    candidates += ["/usr/share/kicad", "/usr/local/share/kicad"]
    candidates += sorted(glob.glob("/Applications/KiCad*/KiCad.app/Contents/SharedSupport"), reverse=True)
    candidates += ["/Applications/KiCad.app/Contents/SharedSupport"]
    candidates += sorted(glob.glob("C:/Program Files/KiCad/*/share/kicad"), reverse=True)
    for c in candidates:
        if c and Path(c, "symbols").is_dir():
            return Path(c)
    cached = CACHE / ("kicad-" + IMAGE.rsplit(":", 1)[-1])
    if (cached / "footprints").is_dir() and (cached / "symbols").is_dir():
        return cached
    if not shutil.which("docker"):
        raise KicadError("KiCad libraries not found: set KICAD_SHARE to the folder that holds symbols/ and footprints/")
    print("copying KiCad's libraries out of %s (once, about 400 MB)" % IMAGE, file=sys.stderr)
    cached.mkdir(parents=True, exist_ok=True)
    cid = subprocess.run(["docker", "create", IMAGE], capture_output=True, text=True, check=True).stdout.strip()
    try:
        for part in ("symbols", "footprints"):
            subprocess.run(["docker", "cp", "-q", "%s:/usr/share/kicad/%s" % (cid, part), str(cached)], check=True)
    finally:
        subprocess.run(["docker", "rm", cid], capture_output=True)
    return cached


# ---------------------------------------------------------------- libraries

def _project_libs(kind, root):
    """Nickname -> path of the project's own sym-lib-table / fp-lib-table under `root`."""
    out = {}
    table = Path(root or ".") / ("sym-lib-table" if kind == "sym" else "fp-lib-table")
    if table.is_file():
        for lib in find_all(sexpr.parse(table.read_text(encoding="utf-8")), "lib"):
            uri = str(value(lib, "uri", "")).replace("${KIPRJMOD}", str(table.parent))
            out[str(value(lib, "name", ""))] = Path(uri)
    return out


def symbol_lib(nick, root=None):
    own = _project_libs("sym", root).get(nick)
    path = own or share_dir() / "symbols" / (nick + ".kicad_sym")
    if not path.exists():
        raise KicadError("symbol library %r not found (%s)" % (nick, path))
    return path


def _chunk(text, name):
    """The text of the top-level `(symbol "name" ...)` in a library, or None."""
    m = re.search(r'^[\t ]+\(symbol "%s"\s' % re.escape(name), text, re.M)
    if not m:
        return None
    depth, i, in_str = 0, m.start(), False
    while i < len(text):
        c = text[i]
        if in_str:
            if c == "\\":
                i += 1
            elif c == '"':
                in_str = False
        elif c == '"':
            in_str = True
        elif c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                return text[m.start():i + 1]
        i += 1
    return None


@functools.lru_cache
def _lib_text(path):
    return Path(path).read_text(encoding="utf-8")


def load_symbol(lib_id, root=None):
    """The symbol definition as an S-expression with `extends` resolved, named `lib_id`."""
    nick, _, name = lib_id.partition(":")
    path = str(symbol_lib(nick, root))
    chunk = _chunk(_lib_text(path), name)
    if chunk is None:
        raise KicadError("symbol %s not found; try: find sym %s" % (lib_id, name))
    sym = sexpr.parse(chunk)
    parent_name = value(sym, "extends")
    if parent_name:
        parent = load_symbol("%s:%s" % (nick, parent_name), root)
        own = {str(p[1]): p for p in find_all(sym, "property")}
        merged = []
        for c in parent:
            if isinstance(c, list) and c[0] == "property" and str(c[1]) in own:
                merged.append(own.pop(str(c[1])))
            elif isinstance(c, list) and c[0] == "symbol":
                c = list(c)
                c[1] = Q(re.sub(r"^.*(_\d+_\d+)$", lambda m: name + m.group(1), str(c[1])))
                merged.append(c)
            else:
                merged.append(c)
        at = next((i for i, c in enumerate(merged) if isinstance(c, list) and c[0] == "symbol"), len(merged))
        merged[at:at] = list(own.values())
        sym = merged
    sym[1] = Q(lib_id)
    return sym


def footprint_path(lib_id, root=None):
    nick, _, name = lib_id.partition(":")
    own = _project_libs("fp", root).get(nick)
    path = (own or share_dir() / "footprints" / (nick + ".pretty")) / (name + ".kicad_mod")
    if not path.exists():
        raise KicadError("footprint %s not found; try: find fp %s" % (lib_id, name))
    return path


def is_own(kind, lib_id, root=None):
    """Whether the symbol or footprint comes from a library of the project."""
    return lib_id.partition(":")[0] in _project_libs(kind, root)


def load_footprint(lib_id, root=None):
    return sexpr.parse(footprint_path(lib_id, root).read_text(encoding="utf-8"))


def search(kind, pattern, root=None, limit=40):
    """Library ids that match every word of `pattern` (case-insensitive), with descriptions."""
    words = [w.lower() for w in pattern.split()]
    out = []
    if kind == "sym":
        files = [(p.stem, p) for p in sorted((share_dir() / "symbols").glob("*.kicad_sym"))]
        files = list(_project_libs("sym", root).items()) + files
        for nick, path in files:
            text = _lib_text(str(path))
            heads = [(m.start(), m.group(1)) for m in re.finditer(r'^[\t ]{1,2}\(symbol "([^"]+)"', text, re.M)]
            for (start, name), nxt in zip(heads, heads[1:] + [(len(text), "")]):
                desc = re.search(r'"Description" "((?:[^"\\]|\\.)*)"', text[start:nxt[0]])
                line = "%s:%s  %s" % (nick, name, desc.group(1)[:110] if desc else "")
                if all(w in line.lower() for w in words):
                    out.append(line)
    else:
        dirs = [(d.name[:-7], d) for d in sorted((share_dir() / "footprints").glob("*.pretty"))]
        dirs = list(_project_libs("fp", root).items()) + dirs
        for nick, d in dirs:
            for f in sorted(d.glob("*.kicad_mod")):
                line = "%s:%s" % (nick, f.stem)
                if all(w in line.lower() for w in words):
                    out.append(line)
    out.sort(key=len)
    return out[:limit], len(out)
