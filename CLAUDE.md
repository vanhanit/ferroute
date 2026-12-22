# CLAUDE.md — ferroute

Operating manual for every Claude session (lead or sub-agent) working on this repository.
Read it fully before changing code. The design rationale lives in
[`docs/ARCHITECTURE_RFC.md`](docs/ARCHITECTURE_RFC.md) — keep both in sync.

## Mission

ferroute is an open-source (AGPL-3.0-only, commercial dual licence), GPU- and multi-core
accelerated **PCB auto-router and placement-aware optimiser for KiCad 10 and 11**,
written in Rust. Priorities, in order:

1. **Never emit a DRC violation** — the exact oracle (`ferroute-drc`) gates every result.
2. Higher completion on dense boards: PathFinder negotiated congestion + nudging of
   explicitly *unlocked* parts. **Locked parts never move.**
3. **Determinism** — output is a pure function of (board, config, `--seed`).
4. Portable speed: CPU (`rayon`) everywhere, GPU (`wgpu`) when present, never required.
5. Clean KiCad integration via files and the IPC API. **Never use the SWIG `pcbnew`
   bindings.**

**North star:** route a board as well as — or better than — an expert human, fast and
provably correct. Every design or review decision is judged against "would an expert
layout engineer accept this result without touching it?"

## Operating model (tiered sub-agents)

* **Lead (Opus-class):** research synthesis, maths, core data structures, invariants, DRC,
  routing/placement algorithms, GPU/parallel architecture, review, architectural decisions.
* **Workers (Sonnet/Haiku-class):** well-scoped deterministic tasks — parsers, IPC glue,
  CLI plumbing, test suites, generators, Docker/Makefile/CI, docs.
* **Default to delegation:** implementation goes to the cheapest capable worker model
  (Haiku for mechanical edits, Sonnet for crate-level features). The lead keeps maths,
  invariants and core data structures, writes the contract and acceptance tests, and
  *verifies the output* (diff review, tests, oracle/KiCad DRC, rendered result) instead of
  writing the code itself. Workers on disjoint crates run in parallel.
* **Token economy (always):** pick the cheapest option that will do the job right.
  1. The lead decides *what* to do and *how* (design, contract, acceptance criteria) —
     briefly; no exploratory reading beyond what the decision needs.
  2. Then decides *whether* to delegate and *to whom*: trivial or mechanical edits the lead
     does inline (cheaper than briefing anyone); scoped work goes to the cheapest capable
     worker (Haiku → Sonnet); only maths/invariants/architecture stay with the lead.
  3. Prompts are short and self-contained: files allowed, API contract, acceptance
     criteria, exact finish commands. Workers report concisely (files, tests, results) —
     no file dumps.
  4. Use targeted reads (`grep -n`, line ranges) instead of whole files; filter command
     output (`| grep`, `| tail`); run disjoint workers in parallel (worktrees when they
     share a crate); don't re-run green checks without a change in between.
  5. The lead always verifies the result against what was ordered (diff review, tests,
     oracle/KiCad DRC, rendered output) and fixes or re-delegates gaps before committing.
* **Autonomy:** the lead works continuously through the task board in priority order —
  decide, delegate, verify, merge, push — without waiting for approval between steps.
  Ask the user only for genuinely blocking decisions (credentials, irreversible external
  actions, conflicting requirements).
* **Merging worker results:** apply the worktree diff with `git apply --3way`, resolve conflicts, verify, then commit each feature with an explicit pathspec (`git commit -m … -- <paths>`) so nothing else that is staged slips into the wrong commit.
* **Delegation rules:** the lead writes the interface contract (types + signatures), the
  acceptance tests or criteria, and the list of files the worker may touch. Workers never
  edit crates they do not own, never edit the root `Cargo.toml` (add crate-local deps and
  report them), never commit, and must finish with `cargo fmt -p <crate> -- --check`,
  `cargo clippy -p <crate> --all-targets -- -D warnings`, and `cargo test -p <crate>`
  green. The lead reviews every delegated change before it is committed.

## Repository map

| Path | What |
|---|---|
| `crates/ferroute-geom` | i64-nanometre geometry, **exact** i128 predicates, `units` (exact mm↔nm), `rng` (frozen xoshiro256\*\*), `detmath` (IEEE-only exp/hypot) |
| `crates/ferroute-board` | Board model (`Board`, `BoardEdit`, `Mobility`, rules), `constraints` (per-net electrical rules → widths), `netrules` (rules file), `text::glob`, `builder` for tests/synthetic boards |
| `crates/ferroute-drc` | DRC oracle: clearance/short, edge, holes, keep-outs, courtyards, sizes, connectivity; `quality` (acid traps), `rules` (width/length/skew/via constraints) |
| `crates/ferroute-router` | Lattice PathFinder: `legality`, `plan` (separation theorem), `access`, `search` (A\*), `negotiate`, `emit`; `meander` + `tune` (length tuning) |
| `crates/ferroute-place` | Movability policy + multi-start annealing nudger |
| `crates/ferroute-engine` | Pipeline (nudge → route → LNS → gate), `synth` boards, `score` baselines, criterion bench |
| `crates/ferroute-kicad` | Lossless `.kicad_pcb` S-expr reader/writer (KiCad 6–10 dialects), `.kicad_pro` rules |
| `crates/ferroute-dsn` | Specctra DSN export / Freerouting SES import (transport crate) |
| `crates/ferroute-ipc` | Pure-Rust NNG REQ0 over IPC, hand-written KiCad protobufs, capability negotiation, headless server |
| `crates/ferroute-gpu` | `ClearanceBackend`: rayon CPU + wgpu WGSL GPU (feature `gpu`) with proven error bounds |
| `crates/ferroute-render` | Deterministic SVG renderer (visual diffs) |
| `crates/ferroute-cli` | `ferroute` binary: `route`, `drc`, `render`, `gen`, `bench`, `ipc {probe,route,export-svg}`, `info` |
| `testdata/boards` | KiCad 10 and KiCad 9 fixtures (+ `.kicad_pro`) |
| `testdata/rules` | Per-net electrical rules for fixtures (`<board>.toml`, used by e2e/CI with `--strict-rules`) |
| `bench/baseline.json` | Committed benchmark baseline (regression gate) |
| `docs/` | RFC, images |

## Build & test

Host needs only `make` + `docker` (everything runs in the dev container):

```bash
make help          # list targets
make build         # cargo build (workspace)
make test          # nextest + doctests
make lint          # rustfmt --check + clippy -D warnings
make audit         # cargo-deny (licences/bans/sources/advisories) + cargo-audit
make e2e           # route testdata boards (CORE=lattice for the lattice core), run our DRC
make kicad10-drc   # run KiCad 10.0.8 kicad-cli DRC on routed outputs
make drc-bench     # benchmark suite vs bench/baseline.json
make test-gpu      # GPU path on lavapipe (Vulkan software adapter)
make sonar         # local SonarQube scan (docker compose profile "sonar")
```

Native shortcuts (toolchain pinned by `rust-toolchain.toml`, Rust 1.100.0):
`cargo test --workspace --release`, `cargo clippy --workspace --all-targets -- -D warnings`,
`cargo run --release -p ferroute-cli -- route testdata/boards/demo_2layer.kicad_pcb -o out/demo.kicad_pcb --allow-move --svg out/demo.svg`.
Update the benchmark baseline only on purpose:
`ferroute bench --suite ci --baseline bench/baseline.json --update-baseline` (explain why in the commit).

## Invariant checklist (must hold for every change)

- [ ] **INV-GEOM-1** coordinates/radii ≤ 2³⁰ nm; legality uses only exact predicates (no float decisions).
- [ ] **INV-DRC-1** shapes are convex *supersets* of true copper; oracle is exact and deterministic.
- [ ] **INV-DRC-2** routed fixtures pass KiCad 10 `kicad-cli pcb drc` (CI lane).
- [ ] **INV-ROUTE-1** no base node of one net inside another net's ring; `routing_never_introduces_violations` proptest green; `drc_gate_rips == 0`.
- [ ] **INV-EDIT-1** edits are additive except an explicit user rip-up of unlocked existing tracks/vias/arcs (`--ripup-all` / `--ripup-nets`; `RemovedItems::check_invariants`); only `Movable` footprints move, within bounds (`BoardEdit::check_invariants`).
- [ ] **INV-PLACE-1** locked/fixed parts never move; nudged parts satisfy every hard constraint.
- [ ] **INV-PLACE-3** each coordinate a translation moves lands on the absolute placement grid (`PlaceConfig::grid`, `--move-grid`); a coordinate it does not move keeps its original value (`ferroute_place::lands_on_grid`).
- [ ] **INV-ROUTE-2** every routed connection ends exactly at the pad centre, crosses the pad edge on an axis through the centre (side midpoint for rectangular pads, any 0/45/90° line for circular pads), and every segment is 0°/45°/90°.
- [ ] **INV-ROUTE-3** no acid traps: same-net copper never meets at < 90° outside pad/via copper (`ferroute_drc::quality::acute_angles` is empty), and no overlapping same-net copper.
- [ ] **INV-RULE-1** traces are never narrower than their net's rule width (net class, current-derived or impedance-derived, whichever is widest); per-net clearance, via size and via limits are always honoured.
- [ ] **INV-CONN-1** connectivity never decreases.
- [ ] **INV-COST-1** PathFinder costs non-negative; present factor and history monotone.
- [ ] **INV-ACCEL-1** accelerators never change results (legality tables equal with/without).
- [ ] **INV-DET-1/2/3** parallel == sequential; PRNG stream frozen; no host-libm transcendental in decisions (use `ferroute_geom::detmath`; clippy `disallowed-methods` enforces it).
- [ ] **INV-IO-1** KiCad writer touches only edited nodes; same input ⇒ byte-identical output.
- [ ] **INV-TOPO-1/2** (`--core topo`, the default) topological copper is exactly legal against everything placed before it; the sketch stays planar (`topo_never_introduces_violations`, `sketch_stays_planar_*` green).

## Routing quality standard ("as if a professional spent hours on it")

Completion and DRC come first; within that, every result must look hand-tuned:

* **Straight traces, 0°/45°/90° only.** Prefer long straight runs; avoid stair-steps and
  small kinks (outward break-out legs shorter than one lattice pitch are penalised and
  used only where space forces them).
* **Pads:** enter and leave along an axis through the pad centre — perpendicular to a side
  through its midpoint for rectangular/oval pads, any 0/45/90° line for circular pads,
  vias and holes — and end exactly at the centre. Only this final approach may leave the
  lattice. Nearby same-net pads facing each other get one straight direct link.
* **Vias** sit in line with straight traces (no bend right at a via); minimise via count.
* **Meanders** (length tuning) always have **rounded corners** (true KiCad arcs), uniform
  amplitude and constant leg spacing — never square or mitred bumps.
* **No acid traps** (acute same-net junctions) and no overlapping copper — branches leave
  existing copper at ≥ 90°.
* **Never narrow a trace** or change any per-net rule ad hoc. Widths/clearances/vias come
  from the net's rules only.
* **Electrical best practice:** honour per-net constraints — maximum current (derive the
  minimum width; IPC-2221 today, IPC-2152 curve fits planned — task #20), frequency / high-speed (fewer vias, 45° not 90° bends, short
  stubs, continuous reference plane), controlled impedance (width from the stack-up),
  length limits and length/skew matching groups (diff pairs: equal length, constant gap,
  symmetric routing), maximum via count. Where a rule cannot be met, report it — never
  silently violate it.
* Lock semantics: locked footprints never move; nudged parts land on the placement grid.

## Engineering practices (mandatory)

* **Test first.** For every feature or bug fix write the failing unit/property test
  first (red), implement the minimum to pass (green), then refactor. Bugs found by
  property tests keep their seed in the committed `proptest-regressions/` files.
* **Coverage:** aim for ≥ 85 % line coverage per crate (`make coverage`,
  `cargo llvm-cov --workspace --summary-only`); every public function and every
  invariant has a behaviour-focused test. Stress the router proptests before pushing
  router changes: `FERROUTE_PROP_CASES=1000 cargo test -p ferroute-router --release routing_never`.
* **Dependency injection:** inject I/O sinks (`&mut dyn Write`), transports (`Transport`),
  accelerators (`ClearanceBackend`), seeds/RNGs and environment lookups instead of
  reaching for globals, stdout, the filesystem or the clock inside logic. Keep side
  effects at the edges (CLI `main`, transports).
* **DRY & cohesion:** shared math lives in `ferroute-geom` (e.g. `Dir8::from_vector`,
  `Point::is_octilinear`), board semantics in `ferroute-board`; never copy a helper —
  move it to the right crate. Keep related code together (one module per concept, e.g.
  `router::junction`, `router::direct`).
* **Separation of concerns:** geometry facts (e.g. a stub's shape) are computed where the
  geometry lives (`router::access`); cost policy lives in `router::search`; negotiation
  orchestrates. Domain crates never depend on transports.
* Small, pure, deterministic functions; explicit types over tuples (clippy
  `type_complexity` is an error); no hidden global state.
* **Verify before pushing:** `cargo fmt --all -- --check`, clippy `-D warnings`, the
  workspace tests, `ferroute bench --suite ci --baseline bench/baseline.json` (fixtures run
  in nudging *and* fixed-placement mode), and KiCad 10 DRC on routed fixtures
  (`make e2e kicad10-drc`). Never claim CI is green without reading the check results.

## Release & build policy

* Only `feat`, `fix`, `perf` (or breaking) commits cut a release (SemVer via
  `scripts/bump_version.sh` + git-cliff). `docs`, `ci`, `test`, `build`, `chore`,
  `refactor`, `style` never version anything, and pushes that only touch docs, Markdown
  or CI files do not run the release workflow at all.
* **Cross-compile in a Linux container:** all release binaries are built by
  `scripts/dist.sh` inside the Docker `cross` stage (`make dist`, cargo-zigbuild; Windows
  via the GNU target). Native macOS/Windows runners are used only to *run* tests. Locally,
  check other targets with `cargo check --workspace --lib --bins --target <triple>`.

## Conventions

* **Commits:** atomic Conventional Commits (`feat(router): …`, `fix(drc): …`, `perf`, `refactor`, `test`, `docs`, `ci`, `build`, `chore`), enforced by commitlint; releases are cut automatically from `main` by git-cliff (SemVer).
* Every source file starts with `// SPDX-License-Identifier: AGPL-3.0-only`.
* `unsafe_code` is forbidden workspace-wide. Clippy runs with `-D warnings`.
* Units: nanometres (`i64`) internally; parse/format KiCad mm strings only via `ferroute_geom::units`.
* Stochastic code takes an explicit seed and uses `ferroute_geom::rng::Rng`; never `rand`/`thread_rng`, never iterate hash maps for decisions.
* New dependencies: latest stable from crates.io, AGPL-compatible licence (`cargo deny check licenses`), justify in the commit body.
* Domain crates (`board`, `drc`, `router`, `place`, `engine`) must not depend on transports (`kicad`, `ipc`).

## Task board (next steps)

| # | Task | Owner | Notes |
|---|---|---|---|
| 1 | Gridless post-optimiser: extend `router::straighten` (octilinear 1–2-segment chain shortcuts exist) to fine-pitch fan-outs (U1-style jogs) and via repositioning | Lead + worker | M2 |
| 2 | Per-layer preferred directions + via minimisation pass | Lead | M2 |
| 3 | Differential pairs: ✅ coupled routing (`router::diffpair`, `router::pairgeom`; constant gap, symmetric fans, `[[pair]]`/zdiff/`.kicad_dru` gaps, PairGap/PairUncoupled checks, fallback reported). ✅ multi-pad ends (`router::pairsec` sections between side-by-side pad pairs), symmetric via pairs (`router::pairvia`), skew meanders (`router::pairskew`), per-pair report (`RouteStats::pair_reports`). ✅ strict `max_uncoupled`: a pair over its limit is ripped and reported failed (`[[pair]] uncoupled = "route"` keeps it; field board: all 7 pairs exceed, 8–31 mm). Tried (field audit 2.2): trunk taps — leftover pads end on a 90° T onto the coupled trunk (`access::trunk_taps`, `Stub.tap`, own-net trunk keep-out); unit fixture 26.9 → 3.3 mm branch, but net negative on the field board (pairs kept, seed 1): 44 open → 66 (keep-out alone 55, taps alone 61; taps only ≥ 2 mm from the trunk's pads, ≤ 8/net, no keep-out: 49), for D± 32 → 26 mm and UPLINK_TD 20 → 17 mm uncoupled; not merged. The pair nets (tier 0, routed first) then claim corridors next to the PHY pin field. Geometric floor of a branch on that board: UPLINK_TD 6.4/5.1 mm, PASSTHROUGH TX/RX via H1 17–21 mm, so a 3 mm limit needs fly-by anyway. ✅ Fly-by chains: a node's pads may be staggered along the route by ≤ 1 mm (`pairgeom::MAX_STAGGER`, the trailing pad's lead runs longer), and chains run between the nodes on the two largest parts (driver, receiver/connector) through every node in projection order (`pairsec::orders`). Not done: T-nodes (both sections on the same side of a node, e.g. vertical 0603 terminations) cannot stay coupled on one layer — the planar order next to the node is P_in P_out N_out N_in — so they need a via pair or stay extras (stubs). Next: measure on the field board; then (field audit 2.2) stub jobs share the trunk's via budget with equal P/N via counts, reject candidates where P and N cross, ✅ pair reports describe the finished board (`diffpair::final_reports`: coupled/uncoupled length, skew as the DRC measures it, vias; re-measured by the router on its result and by the engine after tuning, rip-ups and re-stitches; a ripped pair reads "not routed on the final board" — this exposed stage skews that the ordinary router's stubs undo, e.g. 21 mm on the blocked-stub fixture), ✅ that skew is fixed after routing: every pair is an implicit skew match group (`constraints::match_groups`, `diffpair:<name>`), so the engine's length tuner meanders the short half and the DRC reports what remains; meanders on a coupled half had always been refused because arc copper was covered by chord capsules padded ~1.6 µm on every side, so a foot arc at exactly the pair gap failed clearance — `Arc::cover` is now tangent-polygon pieces exact on the outer side at octilinear ends (superset proptest), and sliver checks ignore its ≤ 4 nm rounding edges (blocked-stub fixture 21.4 mm → within 0.1 mm), ✅ skew meanders only once the uncoupled limit holds (a pair over a strict `max_uncoupled` is ripped later, so `equalise` spends no meander on it; `uncoupled = "route"` still fixes the skew); polarity swap, fan-out without the short horizontal step between the two 45° segments at the connector | Lead + worker | M2 |
| 4 | Region-window LNS (rip-up + nudge around failures). Tried: corridor neighbourhoods (nets on the failed/detoured connection's solo ideal path) for failed connections and a detour pass (`Accept::Shorter`) — net negative on the field board (−1 connection, detour re-routes split pours ⇒ 7× runtime) and did not fix H1 pin 7's 60 mm GND detour or R20; not merged. Next: give short plane drops and starved pins priority inside negotiation (not after it), pour-continuity-aware acceptance, nudge unlocked passives | Lead | M2 |
| 5 | Specctra DSN/SES: ✅ `ferroute-dsn` (`write_dsn` at `(resolution um 1)` — the only resolution Freerouting 2.5 round-trips; sizes round up, pours as `plane`; `read_ses` → additive `BoardEdit`; `ferroute dsn export` / `import-ses`). ✅ Freerouting comparison: `scripts/freerouting_compare.sh` (Freerouting 2.5.0 jar from Maven Central, Java 25 via docker `eclipse-temurin:25`, never vendored), results in `docs/FREEROUTING.md`. Next: export pours as obstacles for other nets, hole clearance, enforce net-class min width in DSN so Freerouting cannot narrow traces | Worker | |
| 6 | Native IPC commits (`BeginCommit`/`CreateItems`/`EndCommit`) for live mode | Worker | needs KiCad 10 GUI test rig |
| 7 | GPU A\* batches (GAMER-style sweeps): ✅ stage 1 CPU reference (`router::batch`, opt-in `--batch <N>`: fixed batches against a frozen snapshot minus the net's own route, u32 fixed-point costs, four-direction wavefront sweeps == Dijkstra (proptest), pruned by an octile bound, deterministic backtrace; off by default, off-mode byte-identical). CPU 3–20× slower, more vias; bga_256_4l 95.7 → 99.2 % at size 8. Next: stage 2 WGSL kernel with the same per-line schedule (u64 distances need emulation or a u32 saturation proof), window-local occupancy overlay instead of per-net full-grid copies, reuse `search.rs` congestion sums, 1000-case batched stress run | Lead + worker | M3 |
| 8 | ✅ Dense suite (`ferroute bench --suite dense`: bga_256_4l, bga_484_6l, qfn_dense_2l, mixed_8l). Findings drive #27–#29 | Worker | done |
| 9 | ✅ Proto drift check (`scripts/check_proto_drift.sh`, `crates/ferroute-ipc/proto.lock`, nightly `proto-drift` job; KiCad 11 files pinned to `master`, refresh with `--update` after review) | Worker | done |
| 10 | Copper pour awareness, blind/buried/micro vias | Lead | M4 |
| 11 | ✅ Stack-up read from `.kicad_pcb` (per-dielectric thickness/εr, sub-layers, board thickness) | Worker | done |
| 12 | Fine-pitch escape: congestion-aware pin-access ordering for QFN/QFP/BGA | Lead | M2 |
| 15 | `.kicad_dru` custom rules: parse the KiCad DRC rule language (clearance, track_width, via_diameter, hole_size, hole_clearance, edge_clearance, annular_width, diff_pair_gap, length, skew; NetClass/NetName/Type/layer conditions); unsupported conditions apply conservatively and are reported, never ignored | Worker | P1 — correctness gap |
| 15b | `.kicad_dru` follow-ups: ✅ `max` limits (width, via diameter, drills, annular), `hole_to_hole`, pad annular rings / hole sizes, severities (warning reported, ignore/exclusion suppressed). Next: router uses `effective_hole_to_hole()`/`hole_to_hole_for` and honours `max_limit_for_net`; pair-specific clearance in the router plan (today a pair rule raises both nets' clearance against everything); `diff_pair_gap` checks, time-unit length rules (✅ `skew` max sets the pair skew limit); length-rule severities. ✅ `A.inDiffPair('pattern')` (KiCad base-name semantics, `custom::dp_base_name`), and a `skew` rule forms one `dru:<rule>` match group over every net it definitely selects, as KiCad checks it (passport: uplink RD/TD pairs tuned to equal length) | Lead + worker | from #15 |
| 16 | Copper pours: ✅ phase A (zones, fill connectivity, exact obstacles) and ✅ phase B (refill after routing via `ferroute_drc::refill`, `i_overlay` booleans, circumscribed obstacles ⇒ fill ⊆ legal fill; KiCad-clean with and without KiCad's own refill; INV-CONN-1 guard falls back to obstacle mode if a refill would split a pour net). ✅ phase C: generative fill (`ferroute_drc::fill`, default `--fill generate`; base = outline − cut-outs ∩ board ⊖ edge − no-pour areas, negatives = other-net copper/holes/zones by priority, relief gaps + four spokes kept only when they land in fill, min-thickness opening, starved pads isolated, islands, KiCad-safe thinning): removed copper heals by construction; field board within 0.5 % of KiCad's own filler per layer, KiCad DRC clean; `--fill refill` (subtractive + `Board::vacated` regrowth) kept as fallback. Reading KiCad's filler as a behavioural spec only (GPL: never port code). ✅ starved reliefs are repaired in copper, as KiCad sees them (fills never isolate a pad; engine: manual spoke along a relief axis, else the walling ordinary nets are re-routed around the spoke corridors, else the old isolation with a KiCad-visible note; `min_resolved_spokes` from the project). Next: a router cost that keeps spoke corridors of pour-net pads free (field board: 3 pads still fall back to isolation, walled by pour or critical nets); incremental tile-based refill (only tiles whose negatives changed) so the router can query the live pour; min-thickness opening after the spokes; routes may end on same-net fill (via-to-plane fan-out); high-speed nets avoid crossing reference-plane splits; footprint-embedded zones; arcs in fills flattened conservatively; refill may grow fills back for moved same-net pads. ✅ KiCad refill compatibility: KiCad reads an arc's `mid` as its angular halfway point (a mid 8° off cut the refilled pour 1.8 µm too close), so meander radii are multiples of 169 nm and mids use the 119-120-169 triple; pour-net tails that run on from a plane via into the via's own fill island are trimmed (KiCad reported them dangling); `--layers` restricts signals only, nets keep their own pour layers for plane drops; ✅ re-stitch rounds also take every non-critical pour net with open pads (islands cut off from the start; passport 97.4 → 98.6 %). Next: stitching vias for pad-less pour islands (KiCad zone-to-zone unconnected items) | Lead + worker | P1 |
| 17 | ✅ `router::lns` (MAPF-LNS-style neighbourhoods, Pareto acceptance; boards with ≤ 100 connections get 5× the rounds and patience, `LnsConfig::budget`: ci seeds 1–9 returned copper −0.6 %, fewer vias and defects; dense boards unchanged; TOPO.md). Next: larger/second-order neighbourhoods for coupled cases like the demo U1 V-kink (#26) | Lead + worker | P2 |
| 18 | ✅ Via-in-pad opt-in (`--allow-via-in-pad`, `[routing] via_in_pad`): pad-centre via terminals, relocation, KiCad 10 `(capping yes) (filling yes)`, cost warning. ✅ Exposed pads (maintainers' decision): `Board::is_exposed_pad` (an SMD pad ≥ 4× every other pad of its footprint, pins on all four sides) gets a via by default, but only as the window re-route of its open connection (`RouterConfig::exposed_via_pad`, accepted only with more connections complete; `--no-via-in-exposed-pads`, `[routing] via_in_exposed_pads = false`): bga_256_4l and bga_484_6l 1 → 0 open (+3.2 mm, +2.3 mm), ci and qfn_dense_2l/mixed_8l byte-identical. ✅ Test pads (`Board::is_test_pad`: single-pad TP*/test-point footprints) take vias by default, never counted as via-in-pad, written uncapped and unfilled (`--no-via-in-test-pads`, `[routing] via_in_test_pads`) | Worker | done |
| 19 | ✅ delay matching (`[[match]] by = "delay"`, `skew_ps`, via barrels). Open: infeasible length+delay mixes ping-pong before being reverted — detect early | Lead | P2 |
| 20 | Electrical models: ✅ `board::electrical` — IPC-2152 power-law fit (`current_model = "ipc2152"`/`"max"`, default ipc2221), Kirschning–Jansen coupled microstrip (opt-in `coupled_model = "kj"` on `[[pair]]`, default IPC-2141A), narrow-strip and offset stripline, CPW (± ground), solder-mask heuristic; validation tables vs Wheeler, Pozar, Cohn (exact AGM), A&S | Lead | done |
| 20b | Electrical-model follow-ups: verify the IPC-2152 fit coefficients (from a secondary source, treat ±15 %) and the Kirschning–Jansen coefficients (typed from memory; −6.8 % vs an IPC-2141A-derived reference) against primary sources (IPC-2152 charts, KiCad `pcb_calculator`, Wadell tables), then consider making KJ the default; coupled-stripline thickness | Lead | from #20 |
| 21 | Crosstalk rules: parallel-run-length limits and 3W spacing for sensitive/high-speed nets, reported and enforced by the router cost policy | Lead + worker | P3 |
| 22 | ✅ Teardrops (opt-in, KiCad-native) and DFM checks (annular ring, aspect ratio, min drill, NPTH clearance). Next: solder-mask slivers, copper balance | Worker | done |
| 23 | Exact window optimisation: small congested regions solved exactly (ILP via HiGHS / `good_lp`, MIT) and spliced back under oracle verification | Lead | P3 |
| 24 | Push-and-shove local moves (KiCad PNS-style walkaround/shove). Tried: octilinear segment drag (neighbours stretch along their lines, no added bend; recursive, pairs/length-ruled nets rigid, exact legality, summed-key acceptance) for shortcuts blocked by other nets' new copper (`straighten`) and for jogging vias (`vias`): within 0.1 % on ci seed 1 + fixtures (each alone −1.6/−2.4 mm weighted, both +2.9 mm), demo U1 via jogs unchanged; most blocked shortcuts cross the other net (no drag frees a crossing); not merged (TOPO.md). Then tried inside topo realisation (`TopoConfig::shove`: a wire with no room realised with other connections' wires lifted, the ≤ 4 it conflicts with re-realised in their own sleeves, all or nothing): 1–3 wires shoved per run but no fewer fallback nets, the displaced wires come back with jogs (+4 vias, +2 via jogs, +4 s-jogs, weighted +24.6 mm on 24 records); not merged (TOPO.md). Next, if at all: price displaced wires as purchasable channel capacity inside the sketch negotiation | Lead + worker | P3 |
| 25 | ✅ Topological core (done — maintainers' decision: topo is returned on 184 of 189 ci records over seeds 1–9 and is ahead of the lattice on every count in total; the 5 others are ties with the lattice's own copper, left to push-and-shove #24/#26): **default** `--core topo` (`router::topo`, RFC §4.8; `--core lattice` = the faster lattice alone; the library's `RouterConfig::default()` stays the lattice). It has exact octagons (`geom::oct`), a per-layer Delaunay channel graph (`spade`), a planar sketch with negotiated channels, via sites and planarity (convergence stop), rubber-band realisation (break-out ray vertices, shared-via T-attach, spoke slots, sleeve walls, parallel disjoint batches, relaxation) and rounds over realised copper. Pairs (gridless centre-line), planes, via kinds, via-in-pad and escapes are covered. Nets it cannot finish go wholly to the lattice. Guard: `ferroute_engine::run` runs topo's own pipeline (per-call `TopoConfig::best_of` off — kept lattice copper steered it down the lattice's trajectory; the per-call best-of stays on for direct router calls) and the lattice pipeline concurrently, and keeps topo only if it is no worse on every flip-rule count (open connections, rule issues, wirelength, vias, each defect) and better on one (`tests/core_guard.rs`), or (maintainers' decision) if it completes more connections with no more rule issues and ≤ 10 % more copper (engine `COMPLETION_COPPER_PCT`). ✅ Maintainers' decision: where every refinement below loses, a trade goes to the cheapest topological candidate with a strictly lower weighted quality cost and no more open connections/rule issues (engine `cost_wins`; ci seeds 1–9 topo returned 170 → 179 of 189, +1.8 mm, −8 vias, −5 via jogs, +9 s-jogs, weighted cost −34.2 mm; seed 1 unchanged; losing refinements offered too: 179 → 182, −6.0 mm, −2 vias, no total count worse; last, topo routes the lattice's nudged placement so grafts/crossover can mix them (`on_lattice_placement`): 182 → 184, −12.3 mm weighted cost, +7 % runtime; the 5 left are ties with the lattice's own copper). So at equal completion `--core topo` never ends at a higher weighted cost than `--core lattice`. Flipped on the bench: ci 21/21 records no longer and no more vias (−1.1 % overall, six small-fixture records −39.5 %, demo_2layer-fixed −1.7 %), 48-route quality counts equal except 2 fewer s-jogs (diff_pair); dense: all four boards return the lattice pipeline's result (bga_256_4l topo's own pipeline leaves 2 vs the lattice's 1 open with 9.3 % more copper; bga_484_6l topo 2 vs 1 open; mixed_8l topo 2.3 % longer with 14 % fewer vias but more right angles, s-jogs and self-overlaps; qfn_dense_2l topo 4.5 % shorter but more self-overlaps); runtime ≤ 7× the lattice's on ci at seed 1 (3.2× before the second topo pipeline, 5.5× before the third), 1.7–7.3× dense (dense table refreshed 2026-12-10; gate 5× the baseline); baseline updated; KiCad 10 DRC clean on 24 boards. Next: make topo's own copper win more records (s-jogs after straight via runs, right angles/near-pad bends at break-outs, self-overlap steps; it loses the guard on demo_dru-fixed by one s-jog). Wires leave pads by their sketched break-out: pad-axis walls (no wrap round the own pad), a last retry from another free break-out of the pad (no wrap round its pads, bounded by the sketch's channel-midpoint length + 25 % + 2 mm), and relaxation without spoke slots once every connection of the round is copper (or for a wire with a sub-width step); ci seeds 1–9: guard keeps 80 → 98 of 189 (bga_planes now wins), topo's own right angles 86 → 62, near-pad bends 122 → 82, vias 1599 → 1564, wirelength −0.3 %, returned copper −0.55 % at equal vias and counts; a dejog filter against sub-width folds was tried and not merged (TOPO.md). qfn_dense_2l: topo's own copper is 4.7 % shorter with 14.5 % lower quality cost and fewer of every count but self-overlaps (37 vs 26; a sub-width step at a break-out now slides clear of the pad, near-pad bends 36 → 5); the overlaps were forced (nudged resistors 0.05 mm off the QFN rows, every shape that fits costs two counts — TOPO.md). ✅ Where the best nudged placement leaves a two-pad net's in-line pads offset by less than a track pitch, a placement nudged with such breaks charged (`PlaceConfig::keep_lines`, `ferroute_place::broken_lines`) competes as one more candidate: the qfn_dense_2l result is 557.1 → 546.8 mm with right angles 18 → 0, near-pad bends 33 → 6 and self-overlaps 26 → 8 (+4 via jogs, +3 s-jogs); ci and the other dense boards are unchanged. ✅ Maintainers' decisions: a sub-width step already counted as an s-jog no longer also counts as a self-overlap (`topology::audit`; alone, topo's own qfn_dense_2l copper wins the guard at 532.0 vs 546.8 mm; ci seeds 1–9 guard keeps 164 → 167, −1.1 mm, −2 vias), and the placement grid is per axis (INV-PLACE-3: a move along one axis snaps only that axis): qfn_dense_2l returns 532.2 mm (lattice, kept-lines placement; s-jogs 38 → 24), ci seeds 1–9 +0.12 % copper, −27 vias, −13 via jogs, guard keeps 167 → 164. ✅ On boards with > 200 connections the topological pipeline ranks its nudge candidates by lattice routes and routes only the winner topologically (engine `ranks_by_lattice`): bga_256_4l 782 → 436 s, bga_484_6l 4826 → 3023 s, returned copper identical. The same charge in every nudge cost bga_256_4l and mixed_8l their nudged placements (TOPO.md). T-feet keep a trace width from segment ends (mixed_8l topo self-overlaps 57 → 33); break-outs never point into the gap toward the part's own other-net pad (ci topo-own −0.3 % length, −6 vias, right angles 12 → 9, via jogs 60 → 53, s-jogs 57 → 47, +8 self-overlaps; bus_match GND tree now longer); an s-jog search price was tried and not merged (TOPO.md). Relaxation may end a branch at a free side of a pad its tree already reaches instead of a T onto the tree's wire (`bus_match` R1–R2 GND now one straight track; ci seeds 1–9 topo-own right angles 62 → 53, −10 mm, guard keeps unchanged); re-linking leaf links of the sketch tree was tried and not merged (TOPO.md). Topo's copper gets the lattice's LNS neighbourhood re-routes (each net wholly by the lattice, Pareto acceptance), and LNS re-audits the s-jog/self-overlap/self-loop counts it returns (both cores): ci seeds 1–9 topo-own −0.9 % length (now 0.8 % shorter than the lattice in total, 7 % fewer vias), right angles 53 → 29, via jogs 424 → 369, guard keeps 98 → 100 (`bus_match-fixed` wins on 4 seeds; `copper_logo-fixed` loses 4 to an s-jog the old, stale count missed: the engine's window re-route of a net topo left open makes it); counting s-jogs in LNS acceptance, cost-based acceptance and other sketch net orders were tried and not merged (TOPO.md). With the larger small-board LNS budget (#17) both pipelines improve and the guard keeps 98 (the lattice gains as much). ✅ A clean topo result that loses is refined once before the guard gives up on it: its pass's candidate gets LNS re-routes toward the lattice pipeline's counts (`lns::improve_toward`, accepted when the excess over the lattice's counts is a Pareto improvement, so spare vias pay for length), is finished again and re-guarded (engine `refine_toward`, twice the LNS budget, extra neighbourhoods around each via, s-jog and self-overlap: ci seeds 1–9 guard keeps 98 → 121, `copper_logo-fixed` wins on 3 seeds; returned copper −60.3 mm, −15 vias, −4 right angles, −12 near-pad bends, −10 s-jogs, −7 via jogs, none worse; ci bench seed 1 +17 %; dense records unchanged at +3–14 % runtime). Running the lattice pipeline first and refining every pass toward it gave the same wins at 1.56× the time (TOPO.md). ✅ Where that does not win on the same placement of a small board (≤ `LnsConfig::small_board` connections), a second refinement from the same candidate may graft the lattice candidate's copper onto neighbourhoods its re-routes cannot improve (`lns::graft`, same acceptance and oracle gate): ci seeds 1–9 guard keeps 121 → 130, returned copper −6.5 mm, −1 via, −3 via jogs, −6 near-pad bends, −4 s-jogs, −4 self-overlaps, none worse, +10 % CPU; grafting inside the first refinement or before re-routing, graft-only or chained second refinements, a smaller second budget and a via-price steer toward spare counts were tried and not merged (TOPO.md). ✅ Where none of that wins on a small board, a second topological pipeline from a derived seed (engine `reseed`: another placement, net order and LNS stream) gets the same guard and refinements: ci seeds 1–9 guard keeps 130 → 142, returned copper −23.3 mm, −10 vias, −9 via jogs, −8 s-jogs, none worse, +35 % CPU; late-acceptance and adaptive-LNS acceptance, constrained via minimisation, path relinking of the two results and coupled-pair grafts were tried and not merged (TOPO.md). ✅ Refinements go on past a tie with the lattice under the strict rule, and last a grafts-only refinement widens each refused graft by the nets the lattice's copper collides with (`lns::graft_toward`, ejection chain, ≤ 3 steps/12 nets): guard keeps 142 → 157, returned copper −29.4 mm, −2 vias, −5 via jogs, −4 s-jogs, none worse on any record, +8 % CPU. ✅ Where both pipelines lose, a third from the second's seed with vias at half the price (engine `reprice`, a cost-diverse portfolio member: it trades vias for length the other way): guard keeps 157 → 164, returned copper −13.3 mm, −2 vias, −11 s-jogs, −6 self-overlaps, none worse on any record (`bus_match-fixed` 195.1 → 194.6 mm, the old tie), +26 % CPU on the ci bench at seed 1, up to 7× the lattice's runtime per record. Remaining losses are mostly trades. ✅ Last, on a shared placement, a partition crossover (after GPX) mixes the topological and lattice candidates net by net, any set of nets closed under clearance conflicts, and keeps the cheapest mix that wins under the strict rule (`lns::cross_toward`, engine `Refinement::Cross`): ci seeds 1–9 guard keeps 164 → 170, returned copper −3.1 mm, −2 vias, −1 right angle, −1 via jog, −1 near-pad bend, −1 s-jog, −2 self-overlaps, none worse; whole parts only kept 169, crossing the later candidates too gained nothing (TOPO.md). ✅ Under `--core topo` a window re-route of an open connection that no lattice order completes gets one topological re-route (`TopoConfig::windows`, set by the engine guard in both pipelines; `lns::replan_topo`: one round, nets of > 16 pads stay fixed unless the connection is theirs): at twice the window budget (`TOPO_WINDOW_BUDGET`; the 40-window cap bound, not the patience) and none for an open connection of a large net (16 ground windows of ~107 s each on bga_484_6l); window candidates that already lose connections or add a failed net are refused before their polish (exact, bga_256_4l −8 %, bga_484_6l −14 % runtime; crossover of the orders' copper measured and not merged): bga_256_4l 16 → 1 open (+17.1 % copper; the last, a QFN exposed pad, needs via-in-pad: ✅ closed by the exposed-pad window repair, #18), bga_484_6l 2 → 1 (+2.3 %), ci records byte-identical, dense suite 48.2 → 89.6 min (✅ maintainers' decisions: boards of more than 200 connections run the lattice pipeline alone, engine `guards`, since topo's own pipeline never won there; with the exposed-pad repair of #18 all four dense boards are 100 % complete, KiCad-clean, suite 89.6 → 30.4 min); re-routing every net of the window closed two more on bga_256_4l but took 4× the time per call and did not finish bga_484_6l in 1.5 h (TOPO.md). Layer changes run straight through their vias: `straighten` never adds a via jog once the routing is complete (while connections are open the freed space comes first: the rule cost `bga_484_6l` 99.7 → 98.3 %, found by bisection and fixed) and admits a step that stays inside the via's copper (both cores), and realisation prefers the straight-through path unless it costs more than a via jog's 2 mm (ci seeds 2–9: topo-own via jogs 475 → 374 against the lattice's 372, s-jogs 392 → 452, guard keeps 69 → 71; lattice via jogs 408 → 372, −0.24 % length). Also: sketch topology (via detours where a straight link exists; N9 V-detour on ci-s2-small), engine trajectory (per call topo leaves 8–64 fewer connections open, but candidates swing 14–67 failed nets by seed; ✅ candidates with ≤ 3 open nets that lose only on them are ranked after their window re-routes — ci-s2-medium topo 434 → 340 mm on seeds 1/4/8, returned copper −0.23 %, guard keeps 98; next: compare over several seeds), via sites that slide along their first wire's last leg (a leg in line with its stub may share the pad centre — halves demo_2layer misses — and 90° bends priced like via jogs were tried and not merged: the extra realised copper has via jogs at fixed sketch-site vias, TOPO.md), dense runtime (negotiation 40–170 s per call; tried an overload stop — not merged, needs cheaper iterations; ✅ per-search memo of segment legality, candidate vertices and face chords, byte-identical: bga_256_4l realisation −42 %, negotiation −6 %, topo's own phases now ~30 % of a call; searching wires ahead of their turn in parallel was byte-identical but not faster — TOPO.md), realisation in tight channels, pairs as fat sketch wires | Lead | done |
| 14 | Routing-quality residuals: demo has ≤ 1 sliver and ≤ 1 right angle per mode (diagonal–diagonal corner next to a T junction near (108.5, 126.5) with nudging); ci-s2-medium has 3 right angles and ci-s4-medium 2 slivers, where chamfers are illegal and need a local re-route; near-pad bends > 0 on synth boards; tighten the `fixture_quality` bounds to 0 | Lead + worker | commits a8e4162/5244ce8 landed with swapped scopes (a8e4162 also holds the router chamfer, stub and straighten work) |
| 26 | Via-jog residuals after `router::vias`: layer changes whose far anchors are fixed on both sides; demo U1 right side (V-kink before a long diagonal whose parallel neighbour blocks the shift — needs coordinated multi-chain moves, see #24) and a via beside the U1 top-right pad that cannot sit on the pad axis without crowding its own pad | Lead + worker | bounds in `fixture_quality.rs` |
| 27 | ✅ Via-to-plane fan-out (`router::plane`, dog-bone vias inside the net's own fill; bga_256_4l fixed 60.4 % → 75.5 %, VCC complete; GND deep balls need #29) | Lead + worker | done |
| 28 | Speed: ✅ round 1 (byte-identical, ~2×: A* scratch reuse + 4-ary heap + memoised congestion, shared legality across order/LNS rounds, parallel LNS orders, shared post-pass indices, nudger prefilter + incremental cost). Tried: indexed decrease-key heap (byte-identical, no measurable gain, `Rec` 20→24 B — not merged; stale pops are not the bottleneck). ✅ round 2: the oracle, not A*, dominated pour boards (one `drc::check` 42.7 s on a 4-layer board with board-wide fills: `geom::polyindex` exact edge index → 2.2 s; full rip-up re-route 118 → 22 min, byte-identical; thermal check parallel). Next: re-profile (router stage timings at `ferroute_router=debug`, re-stitch split at engine info); incremental oracle for post-passes (each runs ≥ 1 full check); Next: profile `astar_in` first (perf or counters; suspects `sum_occ_fast`, legality/occupancy lookups), cache-friendly legality/occupancy layout, incremental legality across LNS neighbourhoods; dense negotiation is serial | Lead + worker | P1 |
| 29 | BGA escape: ✅ iteration 2 (`router::escape`: outer-ring escapes with 45° departure stubs, nested fan-out stagger, via kinds per `ViaModel`, own-net keep-out; engine best-of escape vs plain pass: both run, the better by missing connections then `RouteStats::quality_cost_um` wins, ties and split refills go to plain). dense bench bga_256_4l 89.2 → 92.5 %. Next: inner rings lower completion today (`escape_rings`); CLI bga_256_4l escape pass reaches 94.3 % but its refill splits GND/VCC (#31); pad wraps +1–2 on some seeds | Lead + worker | P1 |
| 30 | ✅ Blind / buried / micro vias (opt-in `--via-types`, `[routing] via_types`; span-specific legality/reservation, KiCad 10 via kinds, microvia sizes, per-span DRC/DFM, HDI cost note; bga_256_4l 75.5 % → 97.8 %, KiCad DRC clean). Next: `micro_in_pad` (parsed, not yet used by the router); span search ~2.9× slower than through-only; let #29 escapes choose via kinds | Lead + worker | done |
| 31 | Pour continuity: ✅ `drc::refill::pour_splits` (split detection + cutter set), `router::pour` (soft pour-layer / avoid-region costs), engine repair loop (≤ 3 extra passes, best split-free wins, else obstacle mode), refill opening with bevel joins (matches KiCad's refill). bga_484_6l fixed 57.5 → 98.1 %. Field board, full rip-up incl. pour-net copper (now the default; `--keep-pour-net-copper` keeps it): first pass 94.5 % with split pours, after repairs 96.6 % (KiCad clean, pours ≈ KiCad's filler, H1 pin 7 GND drop 3.8 mm); ~14 min because of the repair passes; `--allow-move` is worse (95.1 %, 96 parts moved) — the pre-route nudger misjudges congestion once pour nets are ripped. Re-creating ~300 plane drops without splitting pours is the weak spot. Next: via-pitch neck term (bga_256_4l dog-bones at 1.0 mm pitch wall off pours, still falls back at 90.6 %); nudging mode gains nothing yet; repair costs ~28 % runtime on bga_484_6l | Lead + worker | P1 |
| 32 | Field audit (0.19.0 "fast and ethernet", 4-layer, local only): ✅ hard via limits (INV-RULE-1: per-job budget = `max_vias` − the net's vias incl. pair trunk, over-budget paths retried without vias, direct links/escapes capped, post-emit backstop); ✅ deadlines (`--time-limit`, `--seed-timeout`, `timed_out`), seed spans, loop caps (tune, pad-wrap walk, no-gain re-stitch rounds), one best-so-far key for every pass choice; ✅ critical-net protection (re-stitch, LNS Pareto, portfolio rank, `open_by_tier`, exit 4); ✅ dead-end copper trim, per-net topology repair; ✅ footprint rule areas in board coordinates; ✅ layer-aware current width; ✅ DFM NPTH from board/`.kicad_dru`; ✅ outer pours are not planes. ✅ spoke corridors priced while routing; ✅ high-speed connections longer than 2 × span + 3 mm are not accepted (`negotiate::is_detour`). Seed 1 at 4 threads, v0.20.0 → now, pairs kept (`uncoupled = "route"`): 86.7 → 86.0 % (42 → 44 open), via-limit issues 9 → 0, no wandering clocks (32.768kHz was 98.6 mm on one layer, now an honest open), 670 → 129 s, KiCad 10 (zones refilled): starved thermals 3 → 2 (both named in ferroute's notes), unconnected 39 → 41. With the strict default all 7 pairs exceed `max_uncoupled` and are left unrouted: 78.1 %, exit 4. Tried: letting the relief re-route move pour-net fan-out (+3.3V at U2.20) — no gain, reverted. Next: 2.2 fly-by pair sections (#3; trunk taps tried, net negative) — the main lever for the strict policy; 2.3 bend cost for tier-0/1 nets (tried: critical nets priced like high-speed nets — vias ×3, 90° bends ×4, via turns ×2 — on the lattice and, per net, in topo realisation, which used one global bend price; the test boards have no right angle on a critical net to remove, so it only moved trajectories: demo_2layer/bus_match/diff_pair seeds 1–9 weighted +45.5 mm, −7 vias, −9 s-jogs, +6 via jogs, +4 near-pad bends; not merged — re-measure on the field board, where the audit saw it); 2.4 U2 escape congestion (#12), seed diversity (seeds 1 and 4 were identical), `[dfm] npth_clearance_mm` honoured by the router, per-layer current widths, `[[pair]] width_mm` overriding the class width (amend INV-RULE-1), via-budget proptest property, KiCad 10 DRC of the field output | Lead + worker | P0/P1 |
| 13 | Coverage ≥ 85 % per crate: ✅ ipc 96 %, render 93 %, kicad 90 %, dsn 87 %, cli 91 % (IPC mock server tests). Next: re-measure router/engine/drc/board/place/geom | Worker | `make coverage` |
| 33 | ✅ INV-DET-3 audit: `detmath` gained `sin_cos`, `sin_cos_deg` (reduced exactly in degrees), `sin`, `cos` and `acos` (IEEE `+ − × ÷ √` only); `geom::Point::rotated`, `kicad::util` arc flattening and `kicad::copper` use them, `place::norm_ceil` is exact (integer square root; `hypot(..).ceil()` was one short near 10⁸ nm); clippy `disallowed-methods` (`clippy.toml`) rejects the host-libm `f64`/`f32` transcendentals workspace-wide (tests may compare against std) | Lead | done |

## Environment notes for cloud sessions

* GitHub web downloads, Debian mirrors and Launchpad may be blocked from sandboxes; crates.io,
  npm, PyPI, Docker Hub (rate-limited) and gitlab.com usually work. KiCad sources/protos:
  `https://gitlab.com/api/v4/projects/kicad%2Fcode%2Fkicad/repository/files/<path>/raw?ref=10.0`.
* The KiCad 10 container `kicad/kicad:10.0.8` provides `kicad-cli` for DRC/export checks. When Docker Hub rate-limits (429), pull it through Google's public mirror: `docker pull mirror.gcr.io/kicad/kicad:10.0.8 && docker tag mirror.gcr.io/kicad/kicad:10.0.8 kicad/kicad:10.0.8`.
* KiCad 10 live mode is a *file bridge* (save → route → reload): it loses undo history and
  GUI edits made during routing. Keep the warning (`FILE_BRIDGE_WARNING`) until task #6 lands.
* Toolchain pins must agree (`scripts/check_toolchain.sh`): bump `rust-toolchain.toml`, the
  Dockerfile `FROM rust:` tag (with digest) and `rust-version` together.
