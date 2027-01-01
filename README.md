# ferroute

**Placement-aware, GPU/multi-core accelerated PCB autorouter for KiCad 10 & 11 — written in Rust, with an exact DRC oracle that gates every result.**

[![CI](https://github.com/vanhanit/ferroute/actions/workflows/ci-release.yml/badge.svg)](https://github.com/vanhanit/ferroute/actions/workflows/ci-release.yml)
[![License: AGPL-3.0-only](https://img.shields.io/badge/license-AGPL--3.0--only-blue)](LICENSE)
[![Commercial licence](https://img.shields.io/badge/commercial-licence%20available-green)](COMMERCIAL.md)

![demo board routed by ferroute](docs/images/demo_2layer.png)

*`testdata/boards/demo_2layer.kicad_pcb` (KiCad 10) routed by `ferroute route --allow-move`
with a length rule on `SCL` (rounded meander): 100 % completion, 6 vias, 0 DRC errors in
ferroute's oracle and in KiCad 10.0.8 `kicad-cli pcb drc`. Yellow arrows show unlocked passives
that were nudged; the hatched area is a keep-out.*

## Why another autorouter?

Existing KiCad autorouting stalls on dense boards: nets are committed greedily one at a
time, rip-up passes cycle without memory, and placement is treated as immutable even
when moving one resistor half a millimetre would open a channel. ferroute combines:

* **Negotiated congestion (PathFinder)** on a multi-layer octilinear lattice: all nets
  compete for resources with present + history costs, followed by LNS rip-up rounds.
* **Placement co-optimisation:** explicitly *unlocked* parts (default `R*`, `C*`, `L*`,
  `FB*`; your globs) are nudged within a bound, each moved coordinate onto an absolute
  placement grid (`--move-grid`; an unmoved coordinate keeps its value), with 90 deg / 180 deg rotations when that helps routing.
  **Locked footprints never move.**
* **Clean geometry:** 0/45/90 deg tracks, straightened and de-kinked; every connection
  enters its pad along an axis through the centre and ends exactly at the centre; no acid
  traps.
* **Correct by construction, verified anyway:** a *lattice separation theorem* plus exact
  integer predicates; the independent DRC oracle refuses to emit anything it flags.
* **Differential pairs:** coupled routing with constant gap and symmetric fans, or one lead
  per pad where no fan fits.
* **Length and delay matching** (`[[match]]`, nested groups, `skew_mm` / `skew_ps`) with
  uniform accordion meanders whose corners are true KiCad arcs.
* **Per-net electrical rules:** current (IPC-2221), impedance, frequency, via limits,
  length; unmet rules are reported, `--strict-rules` fails the run.
* **KiCad custom rules (`.kicad_dru`):** clearance, track width, via, hole, edge, annular
  and diff-pair gap rules, `max` limits, `hole_to_hole`, severities; **places**
  (`insideCourtyard`, `intersectsArea`, `enclosedByArea`, …), `A.Reference`,
  `A.Library_Link` and a zone's `A.Name`, **`disallow`** for tracks, vias, pads and
  footprints, and how pads join pours (`zone_connection`, `thermal_relief_gap`,
  `thermal_spoke_width`, `min_resolved_spokes`). While routing, a condition ferroute does
  not know applies conservatively and is reported; `ferroute check` lists such a rule as
  "not checked" instead of reporting faults that may be none.
* **Net ties** (`net_tie_pad_groups`): each net reaches its own pad of the tie, and nothing
  else may touch the copper between them.
* **Copper pours:** zones are exact obstacles; other-net pours are refilled around the
  routed copper (`--no-refill-zones` to keep them as obstacles); a **ground via beside each layer change
  of a fast net** for its return current (`--no-return-vias` turns it off); a **via of its own for a decoupling capacitor** far from the
  next via to its plane (`--no-capacitor-vias`); **fast nets go round gaps and
  splits in their reference plane** where the way round is short, and **move apart** where they run
  side by side and there is room (`--no-spread` turns it off); dog-bone **plane fan-out**
  vias inside the net's own fill.
* **BGA escape planning** and optional **blind / buried / micro vias** (`--via-types`);
  **via-in-pad** (`--allow-via-in-pad`, filled and capped) and `--micro-in-pad` are opt-in,
  except in exposed pads (a QFN's centre pad boxed in by its pin rows), whose only
  break-out is a via inside them (`--no-via-in-exposed-pads` turns that off).
* **Copper areas for supplies** (`--supply-areas`, opt-in): small pours along the traces of
  supply nets wherever the finished board has room; with `--finish` also on a board that is
  routed already.
* **The board's own minimums as a last resort** (`--board-minimums`, opt-in): nets that stay
  open at the sizes of their net classes may use the smallest traces and vias the board
  allows, only where there is no room for more; the report names them.
* **No loose ends:** no trace or via of a finished run ends in nothing; pieces that lead
  nowhere are taken off or joined to what they missed, also on nets that stay open.
* **Teardrops** (`--teardrops`, KiCad-native) and **DFM checks** (annular ring, aspect
  ratio, minimum drill, NPTH clearance).
* **Deterministic:** `--seed` replays a run bit-for-bit across thread counts and
  CPU/GPU accelerators (no host-libm in decisions).
* **Portable speed:** `rayon` on every CPU, optional `wgpu` GPU clearance kernels;
  accelerators never change results.
* **Interchange:** lossless `.kicad_pcb` editing (KiCad 6-10 dialects), Specctra
  **DSN export / SES import** (`ferroute dsn`), and the KiCad IPC API in pure Rust (live
  KiCad 10 GUI, headless KiCad 11 `kicad-cli api-server`); never the SWIG bindings.

## Examples

All images are produced by the commands shown (`--svg`), seed 1.

| | |
|---|---|
| ![bus match](docs/images/bus_match.png) | ![diff pair](docs/images/diff_pair.png) |
| `bus_match` with `testdata/rules/bus_match.toml --strict-rules`: nested length matching with rounded meanders, 100 %, 0 DRC | `diff_pair` with `testdata/rules/diff_pair.toml --strict-rules`: coupled pair, constant gap |
| ![bga planes](docs/images/bga_planes.png) | ![bga 256](docs/images/bga_256_4l.png) |
| `bga_planes`: BGA fan-out with plane vias, 100 %, 50 vias | synthetic `bga_256_4l` (`gen --suite dense`) with `--via-types through,blind,micro`: 99.5 %, 0 DRC errors (339 of 431 vias are blind/micro: HDI fabrication) |

Read the design in [`docs/ARCHITECTURE_RFC.md`](docs/ARCHITECTURE_RFC.md).

## Claude skills for whole boards

[`plugins/pcb-design`](plugins/pcb-design) is a Claude Code plugin that takes a board from an idea to production files:
requirements, parts, a readable schematic, placement by house rules, critical traces by plan, the rest by ferroute, and a
check by KiCad's ERC and DRC after every step.

```
/plugin install pcb-design --marketplace vanhanit/ferroute
```

## Install (release archives)

| Archive | GPU | Notes |
|---|---|---|
| `ferroute-<tag>-x86_64-unknown-linux-gnu-gpu.tar.gz`, `…aarch64-unknown-linux-gnu-gpu.tar.gz` | yes | glibc >= 2.28; loads `libvulkan` at run time |
| `ferroute-<tag>-x86_64-pc-windows-gnu.zip` | yes | DX12 / Vulkan loaded at run time |
| `ferroute-<tag>-{x86_64,aarch64}-unknown-linux-musl.tar.gz` | no | fully static, portable fallback (a static binary cannot load Vulkan) |
| `ferroute-<tag>-{x86_64,aarch64}-apple-darwin.tar.gz` | no | CPU only: Metal linking needs the Apple SDK, which the Linux cross build does not have (build from source with `--features gpu` on a Mac) |

GPU builds need no GPU to run: `--accel auto` (the default) falls back to the CPU when no
adapter is found. `ferroute info` shows whether GPU support is built in and which adapter was found.

## Quick start

```bash
# Build (Rust toolchain is pinned in rust-toolchain.toml)
cargo build --release -p ferroute-cli          # add --features gpu for wgpu acceleration

# Route a board, letting passives move up to 1.5 mm
./target/release/ferroute route board.kicad_pcb -o board.routed.kicad_pcb \
    --allow-move --max-move 1.5mm --seed 42 --report report.json --svg routed.svg

# Check any board with the exact DRC oracle
./target/release/ferroute drc board.routed.kicad_pcb --fail-on-violation
```

`route` exits with status **3** (and prints `INCOMPLETE: … open: <nets>`) when any connection
is left unrouted; the partial board is still written. `--allow-incomplete` restores exit 0.
`--seeds 4` (seeds SEED..SEED+3) or `--seeds 1,2,7` routes once per seed in parallel and keeps
the best result (complete, fewer open connections, fewer DRC issues, lower wire+via cost,
lowest seed); `--threads` is the total budget and the result does not depend on it.

`--time-limit 60s` stops every optional stage when the time is up. Searches stop a little earlier:
the last tenth of the limit (at most two minutes) is for joining what the cut pours take apart.
Differential pairs, which come first, take a quarter of the time at most.
The current step still finishes, then the pours are refilled and the result is checked, so
expect some more seconds on a large board.

Ctrl-C and `kill` (so also `timeout 30m ferroute route …`) do the same: the run stops and
writes the best board so far. A second one quits at once and writes nothing. Give `timeout` no
short `--kill-after`. Progress is printed on stderr as the run goes on; `--quiet` turns it off.

Every connection that stays open comes with its reason (`open: …` lines, `open_reasons` in the
report): the nets whose traces are in the way, no room between pads, locked copper and rules,
room that would cut a pour in two, or no time left.

Finish a board that is nearly done:

```bash
ferroute route board.kicad_pcb -o out.kicad_pcb --finish
```

`--finish` works on the open connections only. It first routes them round the existing copper;
where that fails, it takes up the traces that cross a small window round the gap and routes
them again together with the open connection. Locked copper, parts, differential pairs and
length-matched nets stay as they are, a net keeps every trace that did not have to move, and
the old copper stays unless more connections are complete in the end.

Re-route from scratch, or only some nets (existing copper is otherwise kept as-is):

```bash
ferroute route board.kicad_pcb -o out.kicad_pcb --ripup-all                       # every unlocked track/arc/via
ferroute route board.kicad_pcb -o out.kicad_pcb --ripup-nets 'USB_*' --ripup-nets GND   # net globs, repeatable / comma separated
```

Rip-up deletes only *unlocked* existing tracks, arcs and vias of the selected nets; locked
copper, pours, pads, footprints and no-net copper are never touched, and unknown patterns
are reported as warnings. The ripped copper is gone from the output file, and completion is
reported against the ripped board. Nets that own a copper pour (a zone on any layer) keep
their copper by default, so stitching vias and support tracks keep the pour connected; they
are listed as "kept: owns a copper pour". `--ripup-pour-nets` (or
`[routing] ripup_pour_nets = true`) rips them too, after which pour connectivity may depend
on the router's plane fan-out. Also available as `[routing] ripup = "all"` /
`ripup = ["USB_*"]` in `--rules` (the flags win) and on `ferroute ipc route`.

The routing core is chosen with `--core topo|lattice` or `[routing] core = "lattice"` in
`--rules` (the flag wins; default `topo`). `--core lattice` is faster (the topological core
also runs the lattice and keeps whichever is better); `ferroute bench --core lattice`
benchmarks it. See [`docs/TOPO.md`](docs/TOPO.md).

Or with nothing but Docker and make:

```bash
make dev-image && make build && make e2e && make kicad10-drc
```

### Live KiCad

```bash
# KiCad 10 GUI (enable Preferences → Plugins → "Enable KiCad API")
ferroute ipc probe                 # version + capability negotiation
ferroute ipc route --allow-move    # save → route → reload the open board

# KiCad 11 headless (nightlies)
kicad-cli api-server --socket /tmp/k/api.sock board.kicad_pcb &
ferroute ipc probe --socket ipc:///tmp/k/api.sock --json
ferroute ipc export-svg --socket ipc:///tmp/k/api.sock --out plots/
```

> **KiCad 10 file bridge:** `ipc route` saves the open board, routes the file and reloads
> it. KiCad's undo history is lost, and any edit you make in KiCad while routing runs is
> discarded. A `*.ferroute-bak` backup is written next to the board. Native undoable IPC
> commits are planned (M3).

### Per-net electrical rules

```toml
# rules.toml — ferroute route board.kicad_pcb -o out.kicad_pcb --rules rules.toml
[stackup]
copper_um = 35
outer_dielectric_mm = 0.2
epsilon_r = 4.3

[[net]]                       # IPC-2221: width derived from current (never narrower than class)
nets = ["VBUS", "+5V"]
max_current_a = 2.0

[[net]]                       # impedance → IPC-2141 width; high-speed cost policy
nets = ["USB_D?"]
frequency_mhz = 480
impedance_ohm = 45
match_group = "usb"
skew_max_mm = 0.15
max_vias = 2

[[match]]                     # nested length matching: each pair, then all pairs + CLK
name = "pair0"                # (pair1 defined alike; `groups` globs reference other matches)
nets = ["D0_P", "D0_N"]
skew_mm = 0.1
[[match]]
name = "bus"
groups = ["pair*"]
nets = ["CLK"]
skew_mm = 0.5
```

A `[[match]]` with `by = "delay"` equalises propagation delay instead of length (inner layers
are slower, vias add barrel delay): give its spread as `skew_ps` (not `skew_mm`); optional
`[stackup] board_thickness_mm` (default 1.6) sets the via barrel length.

A `[[loop]]` keeps a signal and its return trace side by side, so they enclose little area and
pick up little noise: `nets = ["SHUNT+", "SHUNT-"]`. `weight` (default 0.5) is what a trace pays
per mm of distance to the other, as a multiple of its length; `ferroute check` reports the
area and warns above `max_area_mm2`.

A shunt's sense lines are such a pair, not a differential pair: `[[pair]] kind = "kelvin"`
(with `max_loop_mm2`) says so, and pairs named like one (`SNS_P`/`SNS_N`, `SENSE+`/`SENSE-`)
are taken for one by themselves.

With `[routing] via_in_pad = true`, a via inside a pad costs three ordinary vias; change that
with `via_in_pad_cost`.

Selectors are `nets` / `classes` globs. Later rules override only the fields they set.
Every net/reference pattern list (rules `nets`/`classes`, `--ripup-nets`, `[routing] ripup`,
`--movable`, `--exclude`) supports `*`, `?` and negation: a leading `!` excludes. A name matches
iff it matches at least one positive pattern (none given = `*`) and no `!` pattern, e.g.
`["!USB_*"]` = everything but USB_*, `["SPI_*", "I2C_*", "!SPI_CS*"]`; `\!` is a literal `!`.
Nets below `length_min_mm` or outside their group's skew are length-tuned with accordion
meanders (rounded corners as true arcs, uniform, verified by the DRC oracle). Rules that are still not met
are reported, and `--strict-rules` turns them into exit code 2.
See [`testdata/rules/`](testdata/rules) and RFC §4.7.

### Checking a board without routing it

`ferroute check` only reads the board, whoever routed it, and lists what an experienced
layout engineer would question:

```bash
ferroute check board.kicad_pcb --rules rules.toml --svg findings.svg --json findings.json
ferroute check board.kicad_pcb --fail-on warning      # exit status 1, for CI
```

| Group | What |
|---|---|
| **error** | A rule is broken: DRC, `.kicad_dru`, track width for the current, length, skew, via limits |
| **warning** | Likely a problem: open connections; a fast net without a reference plane or across a plane split, without a way for the return current at a layer change, or with 10 % crosstalk or more; a supply pin whose net has no capacitor; pair gap drift; a `[[loop]]` over its `max_area_mm2`; a pair more than 10 % off its `zdiff_ohm`, a net more than 10 % off its `impedance_ohm`; too few vias for the current of a pour |
| **note** | Worth a look: the same on nets that are fast only by their name; gaps where the board forbids pours; crosstalk from 5 %; capacitors more than 3 mm from their pin or 1.5 mm from the via to their plane; USB pairs more than 10 % off 90 Ω, Ethernet, HDMI and LVDS pairs off 100 Ω; DFM |

Nets count as fast when they have a frequency (≥ 50 MHz) or impedance rule, belong to a
differential pair or a length-match group, or are named like a clock, RMII, Ethernet or USB
signal. Pair impedance comes from a 2-D field solver (without solder mask, which
lowers it by a few per cent); the other electrical estimates are first-order formulas that find
and rank problems. What is a ground or a supply follows from the pins' types in the schematic
first and from the net's name second, and a flooded supply area counts as a reference plane
only on layers that pours of ground and supplies cover for at least half the board. The
`quality:` line counts slivers, via jogs, loose ends and the like; places are listed below it (all of
them in `quality_places` with `--json`). Refill the zones in KiCad first: the stored fills are measured.

### Command overview

| Command | Purpose |
|---|---|
| `ferroute route IN -o OUT` | Nudge (opt-in) → route → LNS → DRC gate → write KiCad file (+ JSON report, SVG) |
| `ferroute check BOARD` | Judge a board you routed yourself: DRC, net rules and electrical best practice (see [Checking a board](#checking-a-board-without-routing-it)) |
| `ferroute drc BOARD` | Exact DRC: clearance/shorts, edge, holes, keep-outs, courtyards, sizes, connectivity |
| `ferroute render BOARD -o SVG` | Deterministic SVG with DRC markers and ratsnest |
| `ferroute gen --suite ci -o DIR` | Seeded synthetic benchmark boards (.kicad_pcb + .kicad_pro) |
| `ferroute bench --baseline bench/baseline.json` | Score boards (DRC, completion, wirelength, vias, displacement, runtime) and gate regressions |
| `ferroute dsn export/import-ses` | Specctra DSN export / SES import |
| `ferroute ipc probe/route/export-svg` | KiCad IPC API integration |
| `ferroute info` | Compute backends (CPU threads, GPU adapter) |

Useful `route` flags: `--allow-move`, `--movable 'R*,C*,J5'`, `--exclude 'C1*'`,
`--max-move 2mm`, `--move-grid 0.1mm`, `--no-rotate`, `--pitch 0.4mm`, `--finer 2`, `--layers F.Cu,B.Cu`,
`--accel auto|cpu|gpu|none`, `--iterations 50`, `--lns-rounds 2`, `--seed N`,
`--rules rules.toml`, `--strict-rules`, `--via-types through,blind,micro`,
`--core topo|lattice` (routing core: topological rubber-band routing, the default, or the
negotiated-congestion lattice alone; topo completes the nets it leaves open with the
lattice and never ends at a higher weighted quality cost than a lattice run, which it also makes; boards of more than
200 connections run that lattice pipeline alone, with topological window re-routes; also
`[routing] core = "lattice"` in `--rules`, the flag wins),
`--allow-via-in-pad`, `--no-via-in-exposed-pads` (also `[routing] via_in_exposed_pads = false`),
`--no-via-in-test-pads` (test pads take unfilled vias by default; also `[routing] via_in_test_pads = false`),
`--no-neck-down` (a trace too wide to pass between the neighbours of a fine-pitch pin may start narrower
there, for 2 mm at most, at no less than half its width, 0.1 mm and the board's minimum; never where a
current or an impedance sets the width; also `[routing] neck_down = false`),
`--board-minimums` (nets still open at the sizes of their classes get another try at the
least track width and via size of the board setup and its custom rules, never below what a
current or an impedance asks for, and not for differential pairs; afterwards each piece gets its full
size back where it fits; also `[routing] board_minimums = true`),
`--teardrops`, `--no-refill-zones`,
`--no-return-vias`, `--no-capacitor-vias`, `--no-spread`, `--no-shorten` (on boards with more than 200
connections, nets that went a long way round others get shorter ways and fewer vias at the end; with
`--finish` only on request, by `--shorten`, since it moves traces you had).

**Curves.** `--curves [MAX_MM]` (or `[routing] curves_mm = 5` in the rules file) turns the 45° and
90° bends of new traces into arcs, as the last step. Each curve is as wide as there is room for, up
to `MAX_MM` (5 mm by default); where there is none the bend stays. The two halves of a pair turn
round one centre, traces still leave pads straight, and pours are cut back round the curves.

## Benchmarks

Measured on a 4-thread Intel Xeon @ 2.1 GHz (CPU backend, `--threads` default), seed 1,
release build. "DRC" is ferroute's oracle (every row is clean; the gate would drop any
violating result). Runtime is wall-clock for the whole pipeline.

`ferroute bench --suite ci --baseline bench/baseline.json` (gate: **PASS**):

| board | layers | mode | completion | vias | wirelength (mm) | time (ms) | DRC |
|---|---|---|---|---|---|---|---|
| ci-s2-small | 2 | nudge | 100 % | 5 | 166.5 | 481 | clean |
| ci-s2-medium | 2 | nudge | 100 % | 15 | 349.3 | 702 | clean |
| ci-s4-medium | 4 | nudge | 100 % | 11 | 418.3 | 1302 | clean |
| demo_2layer | 2 | nudge / fixed | 100 % / 100 % | 6 / 8 | 321.7 / 339.7 | 745 / 444 | clean |
| bus_match | 2 | nudge / fixed | 100 % / 100 % | 3 / 2 | 181.7 / 195.1 | 273 / 198 | clean |
| diff_pair | 2 | nudge / fixed | 100 % / 100 % | 1 / 1 | 109.6 / 109.6 | 43 / 37 | clean |
| bga_planes | 4 | nudge / fixed | 100 % / 100 % | 50 / 50 | 399.3 / 399.3 | 613 / 697 | clean |
| pour_gnd, pour_block, legacy_v9 | 2 | nudge / fixed | 100 % | 0 | 18.2 | < 50 | clean |

`ferroute bench --suite dense` (through-hole vias only, default settings; no gate):

| board | layers | mode | completion | vias | wirelength (mm) | time (s) | DRC |
|---|---|---|---|---|---|---|---|
| qfn_dense_2l | 2 | nudge | 100 % | 34 | 567.8 | 8.8 | clean |
| mixed_8l | 8 | fixed | 100 % | 375 | 5170.6 | 160.5 | clean |
| bga_256_4l | 4 | fixed | 92.5 % | 388 | 1493.0 | 33.4 | clean |
| bga_484_6l | 6 | nudge | 94.2 % | 593 | 1346.4 | 270.5 | clean |

With `--via-types through,blind,micro`, `bga_256_4l` reaches 99.5 % (369/371) in 8 s.
Incomplete connections are reported, never forced: the router prefers an unrouted net to a
violation.

**KiCad 10.0.8 `kicad-cli pcb drc`** (docker `kicad/kicad:10.0.8`, with each board's
`.kicad_pro`, severity error) on routed outputs of `demo_2layer` (nudging), `bus_match`,
`diff_pair`, `bga_planes`, `pour_gnd` and `bga_256_4l` (blind/micro): **0 violations** on
all six; the only unconnected items are the 2 connections `bga_256_4l` reports as unrouted.

CI re-runs the `ci` suite on every PR and fails on any DRC regression, completion drop or
quality regression beyond tolerance (`crates/ferroute-engine/src/score.rs`).

**Versus Freerouting 2.5.0** (same machine, fixed placement, Freerouting 20 passes with
neck-down/fan-out off, hole clearance and pours-as-obstacles set so it honours each board's
rules; method in [`docs/FREEROUTING.md`](docs/FREEROUTING.md); DRC by our oracle; wall times
include Freerouting's JVM/container start and were measured on a shared, loaded machine):

| board | router | completion | DRC errors | vias | wirelength (mm) |
|---|---|---:|---:|---:|---:|
| demo_2layer | ferroute | 100 % | 0 | 8 | 339.7 |
| demo_2layer | Freerouting | 100 % | 0 | 4 | 370.2 |
| bus_match | ferroute | 100 % | 0 | 2 | 195.1 |
| bus_match | Freerouting | 100 % | 0 | 0 | 221.2 |
| qfn_dense_2l | ferroute | 99.3 % | 0 | 56 | 583.4 |
| qfn_dense_2l | Freerouting | 95.7 % | 0 | 31 | 559.9 |
| bga_256_4l | ferroute | 90.6 % | 0 | 373 | 1281.6 |
| bga_256_4l | Freerouting | 62.3 % | 0 | 0 | 1131.0 |

With its default settings Freerouting completes more of the dense boards (100 % / 93.8 %)
but with 95 / 979 DRC errors (narrowed traces, hole clearance, shorts through pours).

## Guarantees and their tests

| Guarantee | How it is enforced |
|---|---|
| No DRC violation introduced | exact oracle as final gate; proptest over hundreds of random dense boards; KiCad 10 `kicad-cli pcb drc` CI lane |
| Locked parts never move; nudges stay in bounds | `BoardEdit::check_invariants` (also re-checked by the KiCad writer); nudger proptests |
| Same seed ⇒ same output | 1/3/4-thread equality tests; frozen PRNG golden values; IEEE-only math in decisions |
| Accelerators never change results | legality tables identical with/without the field |
| Untouched KiCad content is preserved | lossless S-expression edits; byte-identity tests |

## Project status

Pre-1.0. Working end to end: KiCad 10 files in/out, multi-layer routing with
through/blind/buried/micro vias, nudging with rotations, differential pairs, length/delay
matching, `.kicad_dru` rules, copper-pour refill, BGA escape, DSN/SES interchange, IPC
probe and a live file bridge. Known gaps: dense BGAs with through vias only are still
below 100 % (see the dense table), pairs across layers, native undoable IPC commits,
GPU path search (GPU is used for clearance fields only), crosstalk rules and
region-window exact optimisation. See the task board in [`CLAUDE.md`](CLAUDE.md) and the
roadmap in the RFC.

## Contributing

Conventional Commits, `make lint test` green, invariants respected — see
[`CONTRIBUTING.md`](CONTRIBUTING.md). Security issues: [`SECURITY.md`](SECURITY.md).

## Licence

ferroute is **dual-licensed**: [GNU AGPL-3.0-only](LICENSE) for open-source use
(including the network-use clause, §13), or a **commercial licence** for proprietary or
closed-source use — see [`COMMERCIAL.md`](COMMERCIAL.md) and [`NOTICE`](NOTICE).
Boards you route with ferroute are yours; the licence applies to the software.

KiCad is a trademark of the KiCad project; ferroute is an independent project.
