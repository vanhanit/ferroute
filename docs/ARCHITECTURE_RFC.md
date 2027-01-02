# RFC-0001 — ferroute architecture

| | |
|---|---|
| **Status** | Accepted (v0.1 vertical slice implemented) |
| **Date** | 2026-11-19 |
| **Scope** | Research synthesis, algorithms, invariants, compute tiers, KiCad 10/11 integration |
| **Supersedes** | — |

ferroute is an open-source (AGPL-3.0-only) PCB auto-router and placement-aware optimiser
for KiCad, written in Rust, that scales from a laptop CPU to a GPU. This RFC records the
research behind it, the decisions taken, the invariants that make its output trustworthy,
and the roadmap. Facts about third-party projects were verified on the date above (sources
at the end); everything marked **[implemented]** exists in this repository with tests.

---

## 1. Problem statement

KiCad users who reach for an autorouter today typically:

1. export Specctra DSN, run Freerouting (Java), import SES, and then fix DRC errors by hand;
2. or route manually with KiCad's interactive push-and-shove router.

On dense boards the batch path stalls at 90–98 % completion, cycles through rip-up passes,
and never touches placement — even when moving one 0603 resistor by half a millimetre
would open a channel. ferroute's goals, in priority order:

1. **Never emit a DRC violation** (exact, independent verification of every result).
2. **Higher completion on dense boards** via negotiated congestion instead of greedy
   sequential rip-up, plus *placement co-optimisation* of explicitly unlocked parts.
3. **Determinism** — every run is a pure function of (board, config, seed), across thread
   counts, accelerators and platforms.
4. **Portable speed** — multi-core everywhere, GPU where available, nothing required.
5. **Clean KiCad integration** — KiCad 10 today (files + live IPC), KiCad 11 headless IPC
   tomorrow, never the deprecated SWIG `pcbnew` bindings.

---

## 2. Prior art

### 2.1 Open-source routers for KiCad

| Project | Approach | Strengths | Why it stalls / limits |
|---|---|---|---|
| **Freerouting** (Java, v1.9.x) | Specctra DSN/SES; gridless shape-based maze routing with push-and-shove, sequential net order, iterative rip-up passes, post-route optimiser | Mature, gridless, handles arbitrary angles, KiCad plugin via PCM, public API in beta | Nets routed one at a time; rip-up has no global *history* cost, so passes oscillate on congested regions; placement immutable; DSN round-trip loses KiCad-specific rules (custom rules, some keep-out semantics); largely single-threaded |
| **OrthoRoute** (Python/CUDA) | GPU-accelerated **PathFinder** on a pre-laid *Manhattan lattice* with blind/buried vias | Demonstrates that negotiated congestion + GPU scales to enormous backplanes and BGA escape | Author explicitly scopes it narrowly (SMD-focused, orthogonal lattice, via-heavy); not a general-purpose router; board-adaptive parameters needed to stop congestion growing per iteration |
| **KiCadRoutingTools** (Python + Rust A*) | Rust A* with PyO3 bindings, orientation-aware A* with Dubins-length heuristic for differential pairs, KiCad 9/10 | Good diff-pair features, fast Rust core | Sequential A* per net; no negotiation; no placement changes |
| **KiCad PNS** (built-in) | Interactive push-and-shove, walk-around, length tuning | Excellent *interactive* quality | Not a batch autorouter |
| **TopoR-style topological routers** (commercial) | Any-angle "rubber-band" sketches (cf. SURF, Dai/Dayan/Staepelaere 1991), topology first, geometry later | Short, smooth, few vias | Topological planning is hard to make exact against arbitrary DRC; closed-source |

**Diagnosis — why existing KiCad routers stall on dense boards**

* **Greedy sequential commitment.** Early nets grab contested resources; later nets fail;
  rip-up of individual nets without a memory of *chronic* congestion produces cycles.
  PathFinder's history term exists precisely to break such cycles.
* **Rigid representations.** Coarse grids miss off-grid pins; gridless push-and-shove is
  inherently serial. ferroute uses an exact *lattice + exact pin stubs* model whose
  correctness is a theorem (§5.3), and keeps gridless refinement as a later, separately
  verified pass.
* **Immutable placement.** Real designers nudge passives. No open router does.
* **Verification outside the loop.** Errors surface after re-import into KiCad. ferroute
  embeds an exact DRC oracle and refuses to emit anything it flags.

### 2.2 VLSI / FPGA routing and placement

| Work | Idea | Adopted? |
|---|---|---|
| **PathFinder** (McMurchie & Ebeling, FPGA'95) | Negotiated congestion: cost = (base + history) × present-congestion; all nets rerouted each iteration with growing present factor | **Yes — core of the router** [implemented] |
| **NCTU-GR 2.0** (Liu et al., TCAD'13) | Congestion-aware global routing with history-based cost scheduling, bounded-length maze routing, parallelism | Cost scheduling ideas; bounded search windows **[implemented: region-bounded A* with margin growth]** |
| **CUGR / CUGR 2.0** (Liu et al., DAC'20 / DAC'23) | 3-D pattern routing + multi-level maze routing, DAG-based pattern routing | Planned: pattern-route first pass on coarse grid (M3) |
| **TritonRoute / TritonRoute-WXL** (Kahng et al., ICCAD'18, TCAD'21) | Detailed routing with search-and-repair, DRC-driven rip-up of *regions*, parallel via region partitioning | Region-based repair → our LNS windows (M2); deterministic region batching **[implemented: batch independence]** |
| **RippleFPGA** (Pui et al., ICCAD'16) | Placement with routability-driven cell inflation & legalisation | Congestion-driven inflation for nudger (M3) |
| **ePlace / RePlAce** (Lu et al., TODAES'15; Cheng et al., TCAD'19) | Electrostatics-based analytic placement: density as charge, Nesterov gradient steps, FFT Poisson solve | Planned analytic nudger for large boards (M4); v0.1 uses annealing (small movable sets) |
| **DREAMPlace** (Lin et al., DAC'19) | Placement as deep-learning training on GPU | GPU placement model for M4 |
| **GAMER** (Lin & Wong, ICCAD'21) | GPU maze routing via alternating horizontal/vertical sweeps, O(log n) per sweep | Planned GPU A* replacement for batches (M3) |
| **FastGR / InstantGR** (TCAD'23 / ICCAD'24) | CPU–GPU task graphs; batches of nets with non-overlapping resources routed simultaneously | **Yes — our deterministic independent batches** [implemented] |
| **RUDY** (Spindler & Johannes, DATE'07) | Rectangular uniform wire density congestion estimate | **Yes — nudger congestion term** [implemented] |

### 2.3 Robotics & motion planning

| Technique | Use in ferroute | Status |
|---|---|---|
| **A\*** with octile heuristic | Lattice search (admissible heuristic to the nearest target) | [implemented] |
| **Theta\*** / Lazy Theta\* (Nash et al., AAAI'07/'10) | Any-angle post-smoothing of lattice paths, verified by the oracle | M2 |
| **Dubins / Reeds–Shepp curves** | Orientation-constrained diff-pair centre-lines (cf. KiCadRoutingTools); 45°-octilinear arc smoothing | M2 |
| **RRT\*** (Karaman & Frazzoli, IJRR'11) | Rejected for main routing (non-deterministic sampling density, poor in narrow passages); possible for escape of awkward pins | Deferred |
| **Signed-distance fields** | GPU/CPU clearance fields that *prune* exact checks (§6) | [implemented] |

### 2.4 Combinatorial optimisation

| Technique | Use | Status |
|---|---|---|
| **Large Neighbourhood Search** (Shaw, CP'98) | Destroy/repair: re-nudge parts around failed nets with up-weighted HPWL, re-route, keep best | [implemented, v0.1 global window] |
| **Simulated annealing**, multi-start | Nudger: seeded chains in parallel, best chain wins deterministically | [implemented] |
| **Parallel tempering** (Swendsen–Wang '86; Earl & Deem '05) | Replica exchange between nudger chains | M3 |
| **Tabu search** (Glover '89) | Forbid recently reverted moves in nudger | M3 |
| **Beam search** | Net-ordering portfolio for multi-start routing rollouts | M3 |

### 2.5 Formal methods (Bend-style law checking)

The Bend language's appeal is *laws checked by the runtime*. ferroute's equivalent is a
catalogue of named invariants (§5), each enforced by (a) exact integer predicates,
(b) property-based tests (`proptest`) and (c) a deterministic DRC gate in CI that also runs
KiCad's own `kicad-cli pcb drc` as an external oracle.

---

## 3. Architecture

```
          ┌────────────── transports ──────────────┐
          │ .kicad_pcb file  │ KiCad IPC (NNG/pb)  │   ferroute-kicad / ferroute-ipc
          └────────┬─────────┴─────────┬───────────┘
                   ▼                   ▼
             ferroute-board  (transport-agnostic model, exact nm geometry)
                   │
      ┌────────────┼──────────────────────────────────┐
      ▼            ▼                                  ▼
 ferroute-place  ferroute-router ──uses──► ferroute-gpu (accelerated fields)
 (nudger, SA)    (PathFinder lattice)
      └────────────┬──────────────────────────────────┘
                   ▼
             ferroute-engine  (pipeline, LNS, synthetic suite, scoring)
                   │
                   ▼
             ferroute-drc  (exact oracle — final gate)  ──► ferroute-render (SVG)
                   │
                   ▼
             ferroute-cli  (`ferroute route|drc|render|gen|bench|ipc|info`)
```

| Crate | Responsibility | Owner tier |
|---|---|---|
| `ferroute-geom` | i64 nm geometry, exact predicates, units, frozen PRNG, deterministic math | Lead |
| `ferroute-board` | Board model, rules, edits + edit invariants, builder | Lead |
| `ferroute-drc` | Exact DRC oracle, connectivity, bucket grid | Lead |
| `ferroute-router` | Legality, reservation plan, pin access, A\*, negotiation, emission, DRC gate | Lead |
| `ferroute-place` | Movability policy, legality, multi-start annealing | Lead |
| `ferroute-engine` | Pipeline + LNS, synthetic generator, scoring/baselines | Lead |
| `ferroute-kicad` | Lossless S-expression reader/writer, KiCad 6–10 dialects, `.kicad_pro` rules | Sub-agent (contract by lead) |
| `ferroute-ipc` | Pure-Rust NNG REQ0 over IPC, hand-written protobufs, capability negotiation, headless server | Sub-agent |
| `ferroute-gpu` | `ClearanceBackend` trait, rayon CPU backend, wgpu WGSL backend with error bounds | Sub-agent |
| `ferroute-render` | Deterministic SVG renderer | Sub-agent |
| `ferroute-cli` | Command-line interface | Lead |

**ADR-1 — Rust.** Memory safety, `rayon` work stealing, zero-cost FFI, single static
binaries (musl), first-class `wgpu`. `unsafe_code = "forbid"` workspace-wide.

**ADR-2 — Integer nanometres.** KiCad's internal unit is the nanometre; using it avoids
conversion error. Decimal strings are parsed exactly (no `f64` for coordinates).

**ADR-3 — Lattice routing with a separation theorem** (instead of gridless shove) for the
global/detailed phase; gridless smoothing later as a separately verified pass.

**ADR-4 — Pure-Rust IPC.** The `nng` crate is unmaintained (last release 2021) and needs a
C toolchain; the SP-over-IPC framing is ~200 lines, verified against real NNG (`pynng`)
and KiCad's official generated protobufs (`kicad-python`/`kipy`) in tests.

**ADR-5 — Hand-written protobuf structs** (`prost` derives) for the subset we use, pinned
by wire-byte tests; avoids vendoring GPL-3.0-or-later `.proto` files and a `protoc`
build dependency. A drift check against upstream protos is part of the KiCad 11 lane.

**ADR-6 — Accelerators propose, the exact oracle disposes** (§6).

**ADR-7 — Own PRNG and deterministic math** (xoshiro256\*\* + SplitMix64; Taylor `exp`) so
seeds replay across dependency upgrades and platforms.

---

## 4. Algorithms (v0.1)

### 4.1 Routing lattice and legality
* Pitch `p` defaults to `w₀ + c₀` (default-class width + clearance), the tightest pitch at
  which adjacent default-class tracks are legal.
* Per net class, every lattice node, every forward edge (E, SE, S, SW) and every via site
  gets a state: `BLOCKED`, `FREE`, or `only(net)` — computed with **exact** predicates
  against fixed obstacles: pads, pre-existing copper, drilled holes (hole clearance and
  hole-to-hole), board edge (edge clearance, containment), keep-outs (containment and
  boundary contact). Policy: no via-in-pad, except as opted in (#18) and in an exposed
  pad (`Board::is_exposed_pad`: an SMD pad of a net at least four times the area of every
  other pad of its footprint, with that footprint's pads on all four sides). Its axes run
  into the pin rows, so a via inside it is its only break-out. That via is a repair: only
  the window re-route of an open connection at the pad offers it
  (`RouterConfig::exposed_via_pad`), accepted only if more connections complete. On by
  default; `--no-via-in-exposed-pads` or `[routing] via_in_exposed_pads = false` turns it
  off.
* Optional accelerator field (§6) prunes sites provably far from all obstacles.
* **Lattice choice** (`choose_lattice`): the origin is aligned *per axis* so the most pad
  centres share a lattice row/column, which gives straight on-axis approaches. The pitch
  is then grown automatically (+15 % in 0.05 mm steps) whenever that removes break-out
  kinks without losing completion. The pitch never drops below `w₀ + c₀`.
* **Finer lattices** (`RouterConfig::finer`, `--finer N`): N steps per pitch, for the room between
  two lines. Prices and search windows that count steps are scaled with it, so a via costs as
  many millimetres as before, and the coupled pairs keep their own lattice.

### 4.2 Pin access — on-axis pad entry, ending at the pad centre
Every connection ends exactly at the pad centre and crosses the pad edge on an axis
through the centre:

* **Entry directions:** rectangular, oval and round-rect pads are entered/left
  perpendicular to a side through its midpoint (short or long side, following pad
  rotation); circular pads (incl. through-hole pads) along any 0°/45°/90° line through
  the centre. Non-octilinear pad rotations fall back to the 8 octilinear directions.
* **Stub shape:** centre → break-out point `m` on the entry axis at or beyond the pad edge
  (may be off the lattice) → optional single 0°/45°/90° leg pointing *away* from the pad
  to a lattice node. Only this last approach leaves the lattice.
* **Exactness:** each stub segment is checked against fixed obstacles exactly. The part of
  the stub inside the pad copper (exact erosion test) needs no reservation; the outside
  part keeps other nets' tracks off the nodes that are too close to it and, of each lattice
  step that comes too close between two nodes that do not, off the nearer one
  (`ring::guard`). Nodes where only a via would be too close are kept free of vias alone. A
  blanket margin of half a diagonal, as used before, made the pins of a 0.5 mm row exclude
  each other. A search also pays for the node it starts from, or two nets whose stubs exclude
  each other would never make way. Stub-vs-stub conflicts between nets are precomputed exactly and
  negotiated like any other resource (present cost, history, rip-up).
* **No pad crossing:** lattice nodes inside pad copper are blocked, so routes never cut
  across a pad.
* **No small kinks:** a break-out whose outward leg is shorter than one pitch pays a
  `kink` penalty. The penalty is divided by `pres_fac`, so it shapes the first,
  uncongested iterations and gives way when space really forces a short leg. A\*
  endpoints carry their arrival heading, so turns into and out of a stub (and at vias:
  `via_turn`) are priced like any other bend. Vias therefore sit in line with straight
  runs.
* **Direct links:** nearby same-net pads (≤ 2.54 mm) whose entry axes face each other get
  one straight centre-to-centre track when it is exactly legal. The lattice is not used.

### 4.3 Negotiated congestion (PathFinder)
* Nets are ordered by terminal HPWL (seeded SplitMix64 tie-break).
* Each net is a Steiner tree grown by repeated multi-source/multi-target A\* (sources = tree,
  targets = unconnected islands; pads already joined by existing copper form one island).
* Step cost: `len · (1 + h(v)) · (1 + pres_fac · cong(v)) + bend`, via cost similarly;
  acute turns forbidden. `pres_fac` grows geometrically, history `h` accumulates on
  overused sites.
* A search is led by what the way to the *nearest* target costs at least, with a box round each target
  (`search::boxes`); one box round all of them says little where a net has several pads left.
* Only conflicting or incomplete nets are re-routed in later iterations; failed nets get
  wider search windows (×3) up to the whole board.
* After negotiation, any residual conflict is resolved by dropping the lowest-priority
  conflicting nets (completion < 100 %, never a violation).

### 4.3a Swaps (`negotiate::swap`)
On a board without room for everything PathFinder stalls: at 90 % of the nets in conflict the
present factor has outgrown the history, and what then gives way takes many connections along.
When the whole board is routed for the first time under a time limit (`Swaps::Timed`), ejection
chains go on from the legal routing (rip-up and re-route with the growing prices of the breakout
method). Such a negotiation ends at half of its time, or the swaps would find none left; the pair
stage before it takes a quarter of the time at most:

* An open net adds one connection, through other nets at a fixed price. Those lose only the
  connections in its way and look for a way over free nodes. The move stays if no more
  connections are open than before (those of critical nets count 1000 times); equal moves
  stay too and lead on to other routings.
* Nodes that nets fought about get dearer, whether the move stayed or not.
* It ends after 15 moves per open net without a gain, or after half of the time that is left.
* Eight moves are tried side by side on copies of one state; those that stay are the first in
  order whose surroundings are apart. The result does not depend on the threads (INV-DET-1).
* Most of the effort went into nets that turn out to have no way. A flood backwards from the
  goals over free nodes (`search::boxed_in`, at most 3000 nodes) settles most of them, without
  changing any result.

What the swaps leave open goes straight to the windows. The stages that stand between the two
without a time limit are left out: other ways to negotiate, the whole board once more with its worst
nets first, and the re-routes of whole neighbourhoods, which come later, once nothing is open. They
take minutes on a big board and close few connections (`docs/HANDROUTED.md`). A board of at most 100
connections has the time for them and ends better with them, so it is swapped only where less is
left than three times what the negotiation took. Runs without a time limit have no swaps, and
neither do later passes and re-routes of some nets, but for one: under a time limit, what the cut
pours open on a board of more than 100 connections is routed once and swapped (`Swaps::Always`), in
half of the time left. Before, that could take all of it in other ways to negotiate, with no
windows after it. Large boards with pours always get these cut before their first windows then.

### 4.3b Lattice-preserving smoothing
After negotiation, each route (in priority order, two passes) is straightened: a
sub-path between two of its nodes is replaced by a straight or two-segment octilinear
lattice connection (one 45° run + one 0°/90° run) when that connection is legal and
strictly cheaper (length + bend penalties). Endpoints, Steiner junctions and via sites
stay pinned. The smoothed route is re-reserved and kept only if it creates no conflict,
so INV-ROUTE-1 is preserved and every vertex stays on the lattice.

### 4.3c Junctions without acid traps (INV-ROUTE-3)
Same-net copper may only meet at ≥ 90° outside pad/via copper. For a Steiner attach
point, `router::junction` computes the directions of the copper already incident there
(`incident`). From that it derives the departures that would form an acute angle or run
back over existing copper (`forbidden_departures`). The search's start endpoints carry
that mask. Smoothing and stub selection reject candidates for which `has_acute_or_overlap`
holds. A net's own *used* stubs become dynamic keep-outs for the rest of its tree, so a
route never runs back along its own break-out. The oracle check
`ferroute_drc::quality::acute_angles` must be empty on every proptest board.

### 4.3d Pours that will be cut (`router::uncut`, `engine::rounds`)
The first routing sees the pours as they were drawn. On layers full of traces little is left of
them, so as long as most of the board is still to be routed, a net with a pour on a layer that other
nets' traces avoid counts on that one alone, and every net on the largest piece only. Pours on the
other layers are filled at the end and join what they reach. Once the pours are cut, pads left without
theirs are stitched to it in rounds, which may rip up the traces that wall the pour off. A round that
gains nothing is gone on from once, since the next one starts from other copper; after a worse one
no more traces are ripped up; the state with the fewest open connections counts.

### 4.4 Deterministic parallelism
Consecutive nets (in priority order) whose *footprint regions* — search window ∪ old route,
inflated by the largest reach of a ring — are pairwise disjoint form a batch; members
are searched in parallel against the batch-start snapshot and committed in order. Since
members cannot read or write each other's cells, the result equals sequential routing
(INV-DET-1, tested across 1/3/4-thread pools).

### 4.5 Placement co-optimisation (nudger)
* **Policy:** KiCad-locked footprints are `Locked` (never moved). Others are `Fixed` unless
  they match user globs (default `R*,C*,L*,FB*`) and touch no pre-existing copper; movable
  parts get a displacement radius (default 2 mm) and optional 90° rotations.
* **Cost:** `w_wire·Σ weight·HPWL + w_cong·Σ RUDY-overflow² + w_disp·Σ|Δ|`.
* **Hard constraints (exact):** displacement/rotation bounds; courtyard inside the board,
  not intersecting other courtyards on the same side or footprint keep-outs; moved pads
  clear of all other copper and the edge.
* **Placement grid (INV-PLACE-3):** each anchor coordinate a translation moves lands on
  an absolute multiple of the placement grid (`--move-grid`, default 0.1 mm); a
  coordinate it does not move keeps its original, possibly off-grid, value, so a part
  nudged along a row of pins stays in line with them.
* **Search:** seeded multi-start annealing (parallel chains, deterministic winner), window
  shrinking with temperature; then routing; then LNS rounds that up-weight failed nets.

### 4.6 Emission and gate
Lattice paths become straight track runs (merged collinear steps), through vias and stubs.
The edit is applied to a copy of the board and the full DRC oracle runs; any net involved
in an introduced violation would be removed (`drc_gate_rips`, expected 0 and asserted 0
in property tests over thousands of random boards).

### 4.7 Electrical rules (INV-RULE-1)
Per-net constraints (`ferroute_board::constraints::NetConstraints`) are stored in exact
integer units (mA, Hz, mΩ, nm). They come from a TOML rules file (`--rules`, net/class
globs, applied in order, unknown keys rejected). The values are converted once, at that
edge.

* **Width:** the required width is the widest of the net-class width, the IPC-2221
  current width (`I = k·ΔT^0.44·A^0.725`, internal-layer `k` on multilayer boards), the
  Hammerstad–Jensen (1980) microstrip width with Hammerstad–Bekkadal thickness correction
  for outer layers and the field solver's stripline width for inner layers, at the layer's
  real place between its neighbours (when the inner dielectrics are known), both solved by
  integer bisection to a target impedance; only layers the net may use count. Differential
  pairs use the same solver (`electrical::field`, boundary elements;
  `diff_pair_geometry`: width or gap fixed, the other solved), and
  `delay_ps_per_mm` gives √εeff/c for delay matching. IPC-2152 is deliberately not
  implemented (proprietary charts). Results are rounded *up* to 10 µm, computed only with
  `detmath` (IEEE-portable `exp/ln/pow`). `resolve` moves a
  wider-than-class net into a derived class before routing. Traces are never narrowed, except for
  a short start at a pad whose neighbours leave no room for the full width (`neck_width`).
  On request (`--board-minimums`, engine `least`) the nets still open after the first window
  stage get the least sizes that the board, its custom rules and their current allow
  (`constraints::least_sizes`) for the window searches after it. The finishing stage gives every piece of their
  copper its class size back where the oracle finds room, and the result names the rest.
* **Cost policy (router::search::net_costs):** high-speed nets (≥ 50 MHz or
  impedance-controlled) pay vias ×3, 90° bends ×4 (two 45° bends are cheaper) and
  via-turns ×2. Via-limited nets pay `1 + 4/(1 + max_vias)` more per via.
* **Checks (ferroute_drc::rules):** width vs. requirement, routed length window,
  length-matching skew within a group, and via count. Unmet rules are reported in the
  CLI/JSON report and fail with `--strict-rules`. They are never hidden.
* **Match groups (nesting):** `ferroute_board::constraints::match_groups` yields explicit
  `[[match]]` groups (members = net/class globs ∪ members of referenced groups, resolved to a
  fixpoint) plus legacy per-net `match_group`s; `match_targets` raises short members
  monotonically until every group, inner pairs and outer buses alike, meets its skew.
* **Delay matching (`MatchBy::Delay`, task #19):** a group may equalise propagation delay
  (`net_delays_fs`: Σ length × `layer_delay_ps_per_mm` — microstrip on outer, stripline on
  inner layers — plus via barrels `board_thickness × span × √εr / c`, integer fs, one rounding
  per net) with `skew_max` in fs (`skew_ps` in rules). `match_delay_targets` raises in delay
  space; the tuner converts extra delay to length per chosen run and iterates length and delay
  groups to a joint fixpoint. The DRC reports `IssueKind::SkewDelay` in ps.
* **Length tuning (router::tune, router::meander):** after routing, nets below
  `length_min`, and nets more than `skew_max` shorter than their group's longest member,
  are lengthened towards `length_min` or `longest − skew_max/2`, capped by `length_max`.
  The tuner replaces a routed axis-aligned or 45° run (longest first) by a centred
  accordion with uniform bumps whose every corner is a quarter-circle arc (r = s/2). Parallel legs are one spacing
  apart (`w + max(clearance, 2w)`). It prefers the *lowest* amplitude that meets the
  whole need on the run (1–3 spacings), and uses taller bumps only for partial gains on
  short runs. Each candidate is accepted only if the exact oracle reports no new
  violation, connectivity and acid-trap counts do not get worse, and the bumps keep the
  net's clearance to its own other copper. Widths never change. Whatever cannot be
  tuned stays reported.
  When both halves of a differential pair are short, they are lengthened together first
  (`router::pairmeander`): the halves follow one rounded square wave a pair pitch apart, so
  both gain the same length and the gap stays constant. Where a net stays short, the pass is
  repeated with other orders of nets, sides and bump heights, and the best result is kept.
* Next (M2): differential pairs (coupled routing, constant gap, symmetric tuning).

### 4.8 Topological core (`--core topo`, task #25)

The default routing core of the CLI, bench and IPC route (`--core topo`, `[routing] core
= "topo"`; the library's `RouterConfig::default()` stays the lattice it builds on). It
decides **topology first and geometry second** (`ferroute_router::topo`).
It is inspired by the rubber-band sketches of SURF (Dai, Dayan, Staepelaere 1991). Every
wire is octilinear, and legality stays the oracle's exact predicates.

* **Exact octagons** (`ferroute_geom::oct::Oct`). Each 8-DOP has integer constants. The
  diagonal supports are grown by `⌈r·√2⌉` (exact isqrt), so the open interior contains
  everything closer than the clearance. The corners are integer points on the boundary or
  ≤ 1 nm outside it, which makes them legal bend points.
* **Channel graph** (`topo::tri`). Each copper layer gets a Delaunay triangulation
  (crate `spade`, exact `robust` predicates on integer-valued f64, deterministic
  `bulk_load_stable` of sorted vertices). Its vertices are:
  * obstacle octagon corners;
  * pad break-outs (where each entry axis leaves the pad's octagon);
  * escape ends, half a track width past the escape track's octagon;
  * attach terminals on the fixed copper of a net's island, half a track width clear of
    that copper: the straight continuation of every free track end, and T-feet square to
    octilinear tracks;
  * candidate via sites: dog-bone points next to pads, plus circumcentres and incentres of
    roomy triangles, kept where an exact via check passes on a layer.

  An edge between different obstacles is a *channel*. Its gap is the distance between the
  two cores. Edges that cross a third core, leave the board or run into a keep-out or a
  foreign fill are closed (or open to the fill's net only). An unused via site is only a
  point and limits nothing. A used one holds a via.
* **Planar sketch** (`topo::sketch`). A wire is an ordered list of channel crossings, and
  every channel keeps its wires in order. Inside a triangle every wire is a chord of the
  boundary cycle, and two chords cross exactly when their endpoints interleave, which is
  purely combinatorial. The search is A\* over `(layer, edge, slot)` states plus vertex
  and via states. Costs:
  * Euclidean length through *taut* slot points: the point of the wire's free slot
    nearest the line to the goal;
  * channel and via-site overflow with present cost and history (PathFinder, INV-COST-1);
  * room taken beside wire ends and vias;
  * vias by kind (`ViaModel` factors).

  **Negotiated planarity:** a search may cross wires of other nets at a price that grows
  with how often their net was ripped up. Those nets are then ripped up and re-queued, and
  the route is searched again without crossings. Committed sketches are therefore always
  planar (INV-TOPO-2).

  A via site holds one net, and plane drops pay for occupied sites like vias do. When
  negotiation stops with a site still shared, a legalisation pass keeps each site for its
  first net (the smallest id) and re-sketches the other nets with those sites closed.

  Negotiation stops at `max_iterations`, after six iterations without progress, or when
  overflow after five iterations is still above 90 % of the first iteration's. Dense ball
  grids keep thousands of wires of overflow while the present cost grows a hundredfold.
  There the stop hands what the sketch has to legalisation, realisation, the later rounds
  and the lattice. All three stop rules are iteration counts, so the result stays
  deterministic.
* **Rubber-band realisation** (`topo::realize`, `topo::vis`).
  * Vias are placed first, exactly checked. Connections of one net that share a site
    share its via.
  * Every used break-out reserves its stub (one pitch beyond the pad edge) for its net.
  * Wires are realised outermost first. Each is the cheapest octilinear path over the
    clearance-grown octagon corners of its sleeve's obstacles and of realised copper. The
    search is a lazy visibility A\*:
    * legs are 1- or 2-segment octilinear;
    * tangent pruning;
    * no turn sharper than 90°;
    * no self-overlap or sub-width jog;
    * no avoidable bend next to a pad;
    * perpendicular T-attaches into the net's earlier tree only.
  * The path stays inside its topology. It may not cross a sleeve side between two real
    obstacles, and it crosses each channel inside its own *spoke slot*, which keeps the
    room of the wires ordered on either side.
  * A headed end (a pad break-out) adds vertices on its break-out ray: where its no-turn
    zone ends, and where the ray meets an octilinear line through the other end. A wire can
    then turn towards a via just beside its pad without an obstacle corner to turn at.
  * A drop to a via that other connections of its net already reach may T-attach to their
    wires instead of running alongside them. If such a wire is given up, every connection
    attached to it is given up too, so no copper is left dangling.
  * Same-net copper the wire does not join keeps the net's own clearance where it runs
    alongside, so no sliver forms. Overlap is allowed only at an anchor: pad and via
    anchors admit the segments next to the wire's ends, and an anchor on a track admits
    only its stub.
  * A wire that fails inside its sleeve plus one ring of faces is retried once in the
    sleeve plus three rings without spoke slots. A further 5 mm window try was dropped:
    on `bga_256_4l` it took 16.7 of the 31 s of round-1 realisation and saved 4 of 440
    wires, and on the ci boards and fixtures it changed no copper.
  * Consecutive wires with disjoint regions run as parallel batches, committed in order
    (INV-DET-1).
  * Gauss–Seidel relaxation re-realises every unpinned wire against all others and keeps
    the cheaper result.
* **Rounds.** A wire that cannot be realised leaves its connection open. The next round
  rebuilds the space and the channel graph with all realised copper fixed, so channel gaps
  are exact, and re-sketches only the open nets (three rounds by default). Partial copper
  is kept, and later wires join it at free pad break-outs or at its attach terminals.
* **Everything else is reused.**
  * Differential pairs are routed first as fixed copper. The diff-pair machinery (fans,
    offsets, via pairs, skew meanders, verification) is unchanged. Only the centre-line
    search is replaced by the gridless visibility search
    (`diffpair::CentreSearch::Gridless`, lattice search as a fallback).
    Where no fan fits, `diffpair::leadin` lets the trunk end anywhere near the pads and
    gives every pad its own lead; a pass whose lead-in pair splits a pour or
    blocks other nets goes on without them.
  * Direct links and area-array escapes come from the shared pre-stage. An escaped ball
    starts at its escape end.
  * Plane nets drop into their own fill through dog-bone via sites (islands link to one
    another only when they cannot reach the plane; the lattice also lets pads up to 5 mm
    apart share a via where nets keep fighting for the room, `plane::together`).
  * Blind, buried and micro vias follow `ViaModel`, and via-in-pad terminals sit at the
    pad centre.
  * The guarded gridless post-passes (`polish`) clean the result.
* **Fallback and best-of.** A net the core leaves incomplete loses its topological copper
  and is routed whole by the lattice on top of the rest. Pad axes already used are passed
  as `taken_dirs`, and a lattice route never joins topological copper of its own net.
  A pure lattice pass then runs as well (`TopoConfig::best_of`, on by default for direct
  router calls; the engine's guard below turns it off). The better result wins by, in
  order:
  * missing connections;
  * hard rule violations (a length beyond `length_max`, a via count beyond `max_vias`);
  * the quality cost `RouteStats::quality_cost_um`, the measure the engine ranks its
    candidates by: wire length plus 4 mm per via and 2 mm per sliver, right angle, via
    jog and near-pad bend.

  One router call is therefore never less complete than the lattice on the same input,
  never worse on those rules and, equal on both, never costlier. The topological rounds
  and the lattice pass are independent and run concurrently (`rayon::join`).
* **Pipeline guard.** The engine's later passes (nudge/LNS rounds, window re-routes, the
  escape best-of, pour repair) start from different results with each core and can still
  end worse than a lattice-only pipeline. On `bga_484_6l` the topological pipeline alone
  ended 17 % longer at equal completion. With `--core topo`, `ferroute_engine::run`
  therefore runs topo's own pipeline and the lattice pipeline concurrently. Topo's own
  pipeline has the per-call best-of off: kept lattice copper would steer it down the
  lattice's own trajectory (on `mixed_8l` both pipelines then ended identical, while
  topo's own copper completes the board 18 % shorter with a third fewer vias). The guard
  keeps the topological result only if it is clean and either completes more connections
  with no more rule issues and at most 10 % more copper, or is no worse on any count of the flip
  rule, and strictly better on at least one. The counts are open connections, per-net rule issues, wirelength, vias, and each
  of slivers, right angles, via jogs, near-pad bends, s-jogs and self-overlaps (a
  sub-width step counts once, as an s-jog, not also as the overlap of its legs). A clean
  topological result that loses is first steered toward the lattice's counts by LNS
  re-routes and, on the same placement, by grafting the lattice's copper onto
  neighbourhoods its re-routes cannot improve; the result goes through the same guard
  ([`docs/TOPO.md`](TOPO.md#best-of)). Where that loses on a small board, a second
  topological pipeline from a derived seed gets the same guard and refinements, then a
  third from that seed with vias at half the price. Next the first candidate takes the
  lattice's copper in grafts widened by the nets it collides with. Last, on a shared
  placement, comes a partition crossover. Any set of differing nets that is closed under
  clearance conflicts between the two candidates may take the lattice's copper, and the
  cheapest mix that beats the lattice is kept (`lns::cross_toward`). The refinements go on past a tie with
  the lattice under the strict rule. In both pipelines, a window re-route of an open connection that no lattice order
  completes gets one topological re-route (`TopoConfig::windows`, twice the window budget):
  gridless channels close connections no lattice row reaches (`bga_256_4l` 16 → 1 open).
  Only boards of at most 200 connections run topo's own pipeline. On the larger dense boards
  it never won the guard, so they run the lattice pipeline alone, with its topological
  windows (`guards`, a maintainers' decision). Their results are the same, and the dense
  suite takes 30.4 min instead of 89.6 min.

  Where all of that still loses, a trade goes to topo when its weighted quality cost
  (length + 4 mm per via + 2 mm per sliver, right angle, via jog and near-pad bend) is
  strictly lower, with no more open connections or rule issues (`cost_wins`, a
  maintainers' decision; ci seeds 1–9: 170 → 179 of 189 records). At equal completion
  `--core topo` thus never ends at a higher weighted cost than `--core lattice`; with more
  completion it may use up to 10 % more copper. Its cost is runtime: up
  to 7× the lattice's on the ci records at seed 1.

**Invariants.**
* INV-TOPO-1: every topological segment and via is exactly legal against everything placed
  before it (the oracle's rules, custom rules included), so the gate never rips.
* INV-TOPO-2: the sketch is planar. Checked by `Sketch::crossings` and the
  `sketch_stays_planar_*` test.
* The proptest `topo_never_introduces_violations` asserts:
  * no introduced violation;
  * no acid trap;
  * octilinear segments;
  * completion ≥ the lattice's;
  * at equal completion, a quality cost ≤ the lattice's.

**Status.** The default (`docs/TOPO.md` compares it with the lattice on the benchmark
suites). It flipped once it beat the lattice on every record under the flip rule:
* completion not lower;
* DRC clean;
* wirelength not longer;
* vias within +5 %;
* quality counts no worse.

Runtime also stays within the bench gate. Topo is better on six records (the small
fixtures' wirelength, −39.5 %) and returns the lattice result on the rest. On
`bga_256_4l` topo's own pipeline completes more (97.0 % vs 95.7 %) but with 5.9 % more
copper, which the rule does not accept. `--core lattice` stays available as the faster
option.

---

## 5. Invariants (the "law book")

| ID | Invariant | Enforcement |
|---|---|---|
| **INV-GEOM-1** | All predicate inputs satisfy \|coord\|, radius ≤ 2³⁰ nm, so i128/u128 arithmetic is exact | `Board::validate`, overflow proptest |
| **INV-DRC-1** | DRC decisions are exact and shapes are convex *supersets* of true copper ⇒ clean report implies clean design | Exact predicates; proptests vs float away from the boundary; bucketed == brute force |
| **INV-DRC-2** | Our oracle agrees with KiCad's | CI lane runs `kicad-cli pcb drc` (KiCad 10.0.8) on every routed fixture |
| **INV-ROUTE-1** | *Lattice separation theorem* (below): no base node of one net in a ring of another ⇒ inter-net clearance holds | `debug_assert` + `routing_never_introduces_violations` proptest (400 dense boards in stress mode) |
| **INV-EDIT-1** | Edits are additive (existing copper goes only on request: `--ripup-*`, `--finish`) and only move `Movable` footprints within bounds | `BoardEdit::check_invariants`, re-checked by the KiCad writer |
| **INV-PLACE-1** | Locked/Fixed footprints never move; hard constraints always hold | Nudger proptest |
| **INV-PLACE-3** | Each moved coordinate lands on the absolute placement grid; an unmoved one keeps its value | `moved_coordinates_land_on_the_placement_grid` |
| **INV-ROUTE-2** | Every connection terminates at the pad centre, enters along a pad axis (side midpoint) or 0/45/90° line for circular pads, and every segment is 0°/45°/90°. Only where a connection has no way otherwise may it cross the pad edge beside the middle of a side and turn to the centre inside the pad, and only where the centre cannot be reached at all may it end off it inside the pad | `tracks_terminate_at_pad_centres_and_stay_octilinear`, `a_pad_that_cannot_be_left_in_the_middle_is_left_beside_it`, `a_trace_ends_off_the_centre_where_the_centre_is_too_near_other_copper` |
| **INV-CONN-1** | Connectivity is monotone: a run never disconnects pads that were connected | Additive edits + connectivity analysis |
| **INV-COST-1** | PathFinder costs are non-negative; `pres_fac` and history are monotone non-decreasing | Construction (all factors ≥ 1, multipliers > 1) |
| **INV-ACCEL-1** | Accelerators never change results | Legality tables equal with/without accelerator (test); routed edit equal for CPU-field vs exact |
| **INV-DET-1** | Parallel result == sequential result | Thread-pool tests (router, nudger) |
| **INV-DET-2** | PRNG stream frozen per seed | Golden-value test |
| **INV-DET-3** | No host-`libm` transcendental in solver decisions | `detmath` (IEEE-only: `exp`, `ln`, `pow`, `hypot`, `atan`, `atan2`, `acos`, `sin_cos`, `sin_cos_deg`), clippy `disallowed-methods` (`clippy.toml`; tests may compare against std) |
| **INV-IO-1** | The writer alters only what the edit specifies; untouched subtrees are byte-identical; same inputs ⇒ byte-identical output | `ferroute-kicad` edit tests |
| **INV-TOPO-1** | Topological copper is exactly legal against everything placed before it | `topo::space` (oracle rules) + `topo_never_introduces_violations` proptest |
| **INV-TOPO-2** | The topological sketch is planar: same-layer wires of different nets never cross | Combinatorial chord test; `sketch_stays_planar_under_commits_and_rip_ups` |

### 5.3 Lattice separation theorem (INV-ROUTE-1)
A net's *base* is the set of lattice nodes its copper is on: those of its tracks, and those
of its vias on each layer they pass. Its *rings* are the nodes it keeps other nets off, one
set for tracks and one for vias (`ferroute_router::ring`).
**Rule:** no base node of one net may lie in another net's ring for that kind of copper.

*Lemma.* Two pieces of copper centre-line (nodes, orthogonal steps, diagonal steps) that do
not intersect come closest at a node of one of them, and there either at a node of the other
or at the middle of a diagonal step of the other.

*Proof.* The distance between two disjoint segments is attained at an end of one of them, and
the ends of steps are nodes. The foot of the perpendicular from a node to the line of an
orthogonal step has lattice coordinates, so within the step it is one of its ends. On the
line of a diagonal step, feet are half a diagonal apart, so within the step it is an end or
the middle. ∎

*Claim.* Let two nets have to keep the distance `D` between kinds of copper `e` and `f`. The
rule guarantees that if (a) both hold the nodes closer than `D` to their nodes and to the
middles of their diagonal steps, or (b) one of them does and also takes, of every lattice step
that comes closer than `D` to a node of its own between two nodes that do not, the nearer end.

*Proof.* (a) By the lemma the closest approach involves a node of one net and a node or a
middle of the other, which the rule keeps `D` apart. (b) The same where the node belongs to
the other net; where it is the holder's own, a step of the other net closer than `D` has an
end in the holder's ring. Two steps that intersect away from nodes are the two diagonals of
one cell, and each has its ends beside the other's middle, which is always in the ring. ∎

Nets of equal width use (a), which refuses nothing that the clearance allows
(`plan::tests::rings_are_safe_and_waste_nothing` checks both directions against exact
distances). The reservation plan (`ferroute_router::plan`) gives (b) to the fatter class of an
unequal pair, so thin nets do not spread out for its sake. Vias have no steps, so one ring of
either net does. Hole-to-hole spacing is counted between all vias, also those of one net.

Where rules keep a group of net classes farther from another group than from its own members
(1.5 mm between USB and all else), `D` for that pair would widen the rings against everyone.
Such groups (at most four) get a second set of rings each, reserved by both sides and
compared only between them; the ordinary rings then need only the clearances that are left.
These larger rings are plain Chebyshev balls of radius `ρ`, with the two *side nodes* of a
diagonal step counted as base nodes too: every point of a centre-line then lies in a cell
whose corners are base nodes, and two such cells are at least as far apart as their nearest
corners, `(ρ + 1)·p`. Fixed obstacles are handled by
exact legality, stubs by their reservation radius, and the oracle checks everything again.

---

## 6. Compute tiers

| Tier | Backend | Used for | Status |
|---|---|---|---|
| 1 — GPU | `wgpu` 30 (Vulkan / Metal / DX12 / GL), WGSL compute; CUDA via `cudarc` evaluated, deferred (wgpu covers NVIDIA without a vendor SDK) | Obstacle distance fields; later GAMER-style sweeps, multi-start rollouts | Field kernel implemented, validated by `naga`; runs under lavapipe in CI |
| 2 — CPU | `rayon` work stealing, cache-friendly row chunks | Legality, A\* batches, annealing chains, DRC | [implemented] |
| 0 — Exact | Integer predicates | Every decision | [implemented] |

**Rule (ADR-6).** An accelerator returns an approximate field with a *proved* error bound
(`64·E·2⁻²⁴ + 1 nm` for the f32 GPU kernel, `max(cutoff, r)·2⁻²⁴ + 1 nm` for the CPU field).
A site is skipped only if `field > threshold + bound`; otherwise the exact predicate
decides. Therefore results are bit-identical with and without acceleration.

---

## 7. KiCad integration

### 7.1 Facts (verified in KiCad sources, Nov 2026)
* **KiCad 10.0.8** (2026-10-29) writes board file version **20260206**. Since **20251028**
  nets are referenced *by name* (`(net "GND")`) and there is no net table; older files use
  numeric codes. Layer ids changed in KiCad 9 (F.Cu=0, B.Cu=2, In1=4, …).
* Pad `(at x y a)`: position relative to the footprint, unrotated frame; **angle absolute**.
  Text angles absolute. Rules live in `.kicad_pro` (`net_settings`, `design_settings.rules`).
* **IPC API:** KiCad's server is an **NNG REP0** socket on `ipc:///tmp/kicad/api.sock`
  (Windows: `%TEMP%\kicad\api.sock` as a named pipe); messages are `kiapi.common.ApiRequest`
  / `ApiResponse` protobufs with `google.protobuf.Any` payloads; plugins get
  `KICAD_API_SOCKET` / `KICAD_API_TOKEN`.
* **KiCad 9/10:** IPC only with a running GUI; no plotting/export over IPC.
* **KiCad 11 (master / 10.99 nightlies):** `kicad-cli api-server [--socket PATH] [FILE]`
  (headless); `OpenDocument`, `CloseDocument`, `CloseAllDocuments`, `CreateDocument`;
  job export `kiapi.board.jobs.RunBoardJobExport{Svg,Pdf,Gerbers,Drill,…}` returning
  `RunJobResponse`; async tasks (`tasks.proto`).
* SWIG `pcbnew` bindings are deprecated; KiCad developers warn that Python plugins not
  ported to IPC may stop working in KiCad 11. ferroute never uses them.

### 7.2 Design
* **Transport abstraction.** Domain crates see only `Board` and `BoardEdit`. Transports:
  file (`ferroute-kicad`), live IPC (`ferroute-ipc`), headless IPC (same client + spawned
  `kicad-cli api-server`).
* **Capability negotiation.** `GetVersion` → generation (`KiCad9`, `KiCad10`,
  `KiCad11Plus` for ≥ 10.99), then *feature probes* (deliberately invalid `OpenDocument`
  and `RunBoardJobExportSvg`; `AS_UNHANDLED`/`AS_UNIMPLEMENTED` ⇒ absent). Version alone
  is never trusted.
* **KiCad 10 live mode (v0.1):** "file bridge" — `SaveDocument` → route file →
  `RevertDocument` (reload). **Caveat:** the reload discards KiCad's undo history and any
  edit made in the GUI while routing runs. `ferroute ipc route` prints this warning every
  time, and the in-place write keeps a `*.ferroute-bak` backup. **M3:** native
  `BeginCommit` / `CreateItems` / `EndCommit` so the result is a single undoable commit.
* **KiCad 11 mode:** headless server for CI; IPC SVG/Gerber export for visual diffs.
* **Batch / CI:** `.kicad_pcb` in, `.kicad_pcb` out, `kicad-cli pcb drc` as external
  oracle; Specctra DSN/SES interop planned (M3) for Freerouting comparisons.

### 7.3 CI lanes
* **KiCad 10.x (required):** routes every fixture with the static musl binary inside
  `kicad/kicad:10.0.8`, runs `kicad-cli pcb drc` (errors and unconnected items fail),
  exports SVG + Gerbers to prove KiCad loads the output.
* **KiCad 11 preview (non-blocking, nightly):** installs KiCad nightly, starts
  `api-server`, runs `ferroute ipc probe` and `ferroute ipc export-svg`.

---

## 8. Quality gates & benchmarks

Every change is scored on (a) DRC pass rate, (b) completion, (c) wirelength, (d) vias,
(e) displacement, (f) runtime, over the seeded synthetic suite and the fixtures
(`ferroute bench`), and compared with the committed `bench/baseline.json`
(tolerances: completion may not drop; wirelength +3 %; vias +5 % + 2; displacement
+15 %; runtime ×5). SVG renders of every benchmark board are uploaded as CI artefacts.

v0.1 baseline (2-/4-layer synthetic boards up to 55×40 mm, plus fixtures): 100 %
completion and zero violations on every board; 3–210 ms per board on one CI-class core
set. These boards are deliberately modest; the M2/M3 milestones add dense BGA and
4–8-layer stress suites.

### 8.1 Release & build policy
* Releases are cut from `main` by git-cliff only for `feat`, `fix` and `perf` (or
  breaking) commits. `scripts/bump_version.sh` updates the workspace and internal
  dependency versions. Pushes that touch only docs, Markdown or CI files skip the release
  workflow (`paths-ignore`).
* Every release binary is cross-compiled in one Linux container (Docker `cross` stage,
  cargo-zigbuild + zig; Windows via the GNU target) by `scripts/dist.sh`, also available
  as `make dist`. Native macOS/Windows runners only *run* tests, macOS in its own workflow that
  releases do not wait for.
* `scripts/check_toolchain.sh` keeps `rust-toolchain.toml`, the Docker base image and the
  workspace `rust-version` aligned. It runs in `make lint` and the CI `fmt` job.
* The KiCad 10 lane routes fixtures with `testdata/rules/<board>.toml` (if present) under
  `--strict-rules`.

---

## 9. Roadmap

| Milestone | Content |
|---|---|
| **M1 (this)** | Exact geometry + DRC oracle, lattice PathFinder with separation theorem, deterministic batches, nudger + LNS, KiCad 10 file I/O, IPC probe/live bridge, KiCad 11 headless/export client, accelerated fields, CI lanes, benchmarks |
| **M2** | Gridless post-optimisation (Theta\*-style any-angle shortcutting, 45° smoothing, track hugging) verified by the oracle; per-layer preferred directions; diff pairs (Dubins-aware) and length matching; fine-pitch/BGA escape; region-based LNS windows |
| **M3** | GPU A\* batches (GAMER-style sweeps) and multi-start routing rollouts; pattern-routing pre-pass (CUGR-style); native IPC commits; DSN/SES interop; parallel tempering / tabu in the nudger |
| **M4** | ePlace-style electrostatic analytic nudging for large boards; congestion-driven inflation (RippleFPGA-style); blind/buried/micro vias |

**Goal:** route as well as (or better than) an expert human. Priorities after the M1/M2
work done so far (task numbers refer to the CLAUDE.md task board):
1. *Correctness gaps*: KiCad custom rules (`.kicad_dru`, #15) and copper-pour awareness
   (#16) — a router that misses a rule the designer set is not expert-grade.
2. *Search quality*: multi-agent path finding ideas — Priority-Based Search and
   MAPF-LNS2 neighbourhoods for coordinated rip-up and re-route (#17); push-and-shove
   moves (#24); exact ILP solutions in small congested windows (#23).
3. *Electrical fidelity*: differential pairs (#3); delay- rather than length-based matching
   (#19); IPC-2152 and better impedance models (#20); crosstalk and 3W rules (#21);
   teardrops and DFM checks (#22); opt-in via-in-pad (#18).
4. *Next core* (M3): topological, rubber-band routing on an octilinear visibility/escape
   graph (#25). Topology (which side of each obstacle) is decided first and geometry
   second, which removes lattice artefacts at the source instead of repairing them
   afterwards. Implemented as `--core topo` (§4.8), the default since it beat the lattice on every
   benchmark record. The next steps are listed in `docs/TOPO.md`.

---

## 10. Licensing & supply chain

* AGPL-3.0-only with commercial dual licensing (see `COMMERCIAL.md`); contributors grant
  relicensing rights (see `CONTRIBUTING.md`).
* `cargo-deny` allows only AGPL-compatible licences (MIT, Apache-2.0 (± LLVM exception),
  BSD-2/3, ISC, Zlib, MPL-2.0, LGPL, GPL-3.0, AGPL-3.0, plus Unicode-3.0, BSL-1.0, CC0-1.0);
  everything else (GPL-2.0-only, CC-BY-NC, SSPL, BUSL, proprietary) fails CI.
* `cargo-audit` + `cargo-deny` advisories, Dependabot, pinned container digests, committed
  `Cargo.lock`, toolchain pinned via `rust-toolchain.toml` (Rust 1.100.0).

---

## 11. Sub-agent delegation model

The lead owns geometry, model, invariants, DRC, routing, placement, orchestration and
review. Well-scoped, contract-first work is delegated to cheaper models with strict
interfaces and acceptance tests written by the lead; every delegated crate is reviewed and
must pass `fmt`, `clippy -D warnings` and its tests before merge. v0.1 delegations:
DevOps/CI scaffolding, KiCad reader/writer, IPC client, GPU backend, SVG renderer.

---

## References

* L. McMurchie, C. Ebeling. *PathFinder: A Negotiation-Based Performance-Driven Router for FPGAs.* FPGA 1995.
* W.-H. Liu, W.-C. Kao, Y.-L. Li, K.-Y. Chao. *NCTU-GR 2.0: Multithreaded Collision-Aware Global Routing With Bounded-Length Maze Routing.* IEEE TCAD 2013.
* J. Liu, C.-W. Pui, F. Wang, E. F. Y. Young. *CUGR: Detailed-Routability-Driven 3D Global Routing with Probabilistic Resource Model.* DAC 2020.
* A. B. Kahng, L. Wang, B. Xu. *TritonRoute: An Initial Detailed Router for Advanced VLSI Technologies.* ICCAD 2018; *TritonRoute: The Open-Source Detailed Router.* IEEE TCAD 2021.
* C.-W. Pui, G. Chen, W.-K. Chow, et al. *RippleFPGA: A Routability-Driven Placement for Large-Scale Heterogeneous FPGAs.* ICCAD 2016.
* J. Lu, P. Chen, C.-C. Chang, et al. *ePlace: Electrostatics-Based Placement Using Fast Fourier Transform and Nesterov's Method.* ACM TODAES 2015.
* C.-K. Cheng, A. B. Kahng, I. Kang, L. Wang. *RePlAce: Advancing Solution Quality and Routability Validation in Global Placement.* IEEE TCAD 2019.
* Y. Lin, S. Dhar, W. Li, et al. *DREAMPlace: Deep Learning Toolkit-Enabled GPU Acceleration for Modern VLSI Placement.* DAC 2019.
* S. Lin, M. D. F. Wong. *GAMER: GPU Accelerated Maze Routing.* ICCAD 2021 (journal version IEEE TCAD).
* FastGR (IEEE TCAD 2023) and InstantGR (ICCAD 2024): GPU-parallel global routing with resource-disjoint net batches.
* P. Spindler, F. M. Johannes. *Fast and Accurate Routing Demand Estimation for Efficient Routability-driven Placement.* DATE 2007 (RUDY).
* A. Nash, K. Daniel, S. Koenig, A. Felner. *Theta\*: Any-Angle Path Planning on Grids.* AAAI 2007.
* S. Karaman, E. Frazzoli. *Sampling-based Algorithms for Optimal Motion Planning.* IJRR 2011.
* L. E. Dubins (1957); J. A. Reeds, L. A. Shepp (1990) — shortest curvature-bounded paths.
* P. Shaw. *Using Constraint Programming and Local Search Methods to Solve Vehicle Routing Problems.* CP 1998 (LNS).
* R. H. Swendsen, J.-S. Wang (1986); D. J. Earl, M. W. Deem (2005) — parallel tempering.
* F. Glover. *Tabu Search — Part I.* ORSA J. Computing 1989.
* F. Glover. *Ejection Chains, Reference Structures and Alternating Path Methods for Traveling
  Salesman Problems.* Discrete Applied Mathematics 1996 — swaps (§4.3a).
* P. Morris. *The Breakout Method for Escaping from Local Minima.* AAAI 1993 — swaps.
* W. A. Dees, P. G. Karger. *Automated Rip-up and Reroute Techniques.* DAC 1982.
* W. W.-M. Dai, T. Dayan, D. Staepelaere. *Topological Routing in SURF.* DAC 1991.
* D. Blackman, S. Vigna. *Scrambled Linear Pseudorandom Number Generators.* ACM TOMS 2021 (xoshiro256\*\*).
* KiCad IPC API developer docs — <https://dev-docs.kicad.org/en/apis-and-binding/ipc-api/>
* KiCad CLI (`api-server`) docs — <https://docs.kicad.org/master/en/cli/cli.html>
* KiCad sources: `api/proto/**`, `common/api/api_server.cpp`, `kicad/cli/command_api_server.cpp`, `pcbnew/pcb_io/kicad_sexpr/*` — <https://gitlab.com/kicad/code/kicad>
* J. Evans. *Bringing a new API to KiCad.* FOSDEM 2025.
* Freerouting — <https://github.com/freerouting/freerouting>
* OrthoRoute — <https://github.com/bbenchoff/OrthoRoute>, <https://bbenchoff.github.io/pages/OrthoRoute.html>
* KiCadRoutingTools — <https://github.com/atomic14/KiCadRoutingTools>
* GAMER — <https://ieeexplore.ieee.org/document/9643563/>; InstantGR — <https://qqq1357962.github.io/pdf/instantgr.pdf>; FastGR — <https://www.cse.cuhk.edu.hk/~byu/papers/J86-TCAD2023-FastGR.pdf>
