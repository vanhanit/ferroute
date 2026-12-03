# Topological core vs lattice core

`ferroute route --core topo` routes with the topological (rubber-band) core described in
[RFC §4.8](ARCHITECTURE_RFC.md#48-topological-core---core-topo-task-25). The default stays
`--core lattice` until the topological core beats the lattice on every benchmark record:

- completion is not lower;
- DRC is clean;
- wirelength is not longer;
- vias are within +5 %;
- the quality counts are no worse.

## How to reproduce

```bash
cargo build --release -p ferroute-cli
ferroute bench --suite ci --core lattice --out out/bench-lattice
ferroute bench --suite ci --core topo    --out out/bench-topo
```

The `ci` suite is the three synthetic boards plus every fixture in `testdata/boards`. Each
fixture runs twice, with nudging and in fixed placement (`-fixed`).

## Results

`ferroute bench --suite ci` (seed 1), with both cores on the same inputs. Each fixture runs
with nudging and in fixed placement (`-fixed`). Every record is 100 % complete and
DRC-clean with either core:

| board | completion lattice / topo | DRC | wirelength lattice → topo (mm) | vias lattice → topo | runtime lattice → topo (s) |
|---|---|---|---|---|---|
| ci-s2-medium | 100 % / 100 % | clean | 347.2 → 373.7 (+7.6 %) | 15 → 11 | 1.1 → 1.3 |
| ci-s2-small | 100 % / 100 % | clean | 166.3 → 184.2 (+10.7 %) | 5 → 0 | 0.7 → 0.4 |
| ci-s4-medium | 100 % / 100 % | clean | 414.2 → 452.9 (+9.3 %) | 11 → 16 | 2.0 → 1.2 |
| bga_planes | 100 % / 100 % | clean | 398.8 → 451.2 (+13.1 %) | 50 → 50 | 3.6 → 4.4 |
| bga_planes-fixed | 100 % / 100 % | clean | 398.8 → 451.2 (+13.1 %) | 50 → 50 | 1.9 → 4.5 |
| bus_match | 100 % / 100 % | clean | 181.7 → 194.6 (+7.1 %) | 3 → 2 | 0.5 → 0.2 |
| bus_match-fixed | 100 % / 100 % | clean | 195.1 → 194.6 (−0.2 %) | 2 → 2 | 0.3 → 0.1 |
| copper_logo | 100 % / 100 % | clean | 317.5 → 322.6 (+1.6 %) | 6 → 7 | 1.2 → 1.5 |
| copper_logo-fixed | 100 % / 100 % | clean | 349.4 → 355.8 (+1.8 %) | 7 → 7 | 0.8 → 0.7 |
| demo_2layer | 100 % / 100 % | clean | 321.7 → 330.1 (+2.6 %) | 6 → 7 | 0.9 → 0.7 |
| demo_2layer-fixed | 100 % / 100 % | clean | 339.4 → 348.1 (+2.6 %) | 8 → 6 | 0.6 → 0.4 |
| demo_dru | 100 % / 100 % | clean | 314.8 → 307.2 (−2.4 %) | 6 → 9 | 1.7 → 0.7 |
| demo_dru-fixed | 100 % / 100 % | clean | 354.7 → 347.5 (−2.0 %) | 7 → 7 | 0.9 → 0.4 |
| diff_pair | 100 % / 100 % | clean | 109.6 → 109.6 (+0.0 %) | 1 → 1 | 0.0 → 0.0 |
| diff_pair-fixed | 100 % / 100 % | clean | 109.6 → 109.6 (+0.0 %) | 1 → 1 | 0.0 → 0.0 |
| legacy_v9_numeric | 100 % / 100 % | clean | 18.2 → 18.5 (+1.4 %) | 0 → 0 | 0.0 → 0.0 |
| legacy_v9_numeric-fixed | 100 % / 100 % | clean | 18.2 → 18.5 (+1.4 %) | 0 → 0 | 0.0 → 0.0 |
| pour_block | 100 % / 100 % | clean | 18.2 → 18.5 (+1.4 %) | 0 → 0 | 0.0 → 0.0 |
| pour_block-fixed | 100 % / 100 % | clean | 18.2 → 18.5 (+1.4 %) | 0 → 0 | 0.0 → 0.0 |
| pour_gnd | 100 % / 100 % | clean | 18.2 → 18.5 (+1.4 %) | 0 → 0 | 0.0 → 0.0 |
| pour_gnd-fixed | 100 % / 100 % | clean | 18.2 → 18.5 (+1.4 %) | 0 → 0 | 0.0 → 0.0 |

Topo is not longer on 5 of 21 records and uses no more vias on 17 of 21.

On `bga_planes` both cores give every plane ball its own dog-bone via (50 vias each). The
topological signal wires are 13 % longer there.

### Dense suite

`ferroute bench --suite dense` (seed 1, nudging), with both cores. Every record is
DRC-clean with either core:

| board | completion lattice / topo | DRC | wirelength lattice → topo (mm) | vias lattice → topo | runtime lattice → topo (s) |
|---|---|---|---|---|---|
| bga_256_4l | 95.7 % / 97.3 % | clean | 1351.1 → 1693.4 (+25.3 %) | 392 → 437 | 80.7 → 913.1 |
| bga_484_6l | 99.7 % / 99.7 % | clean | 1445.1 → 1445.1 (+0.0 %) | 611 → 611 | 794.2 → 2916.5 |
| mixed_8l | 100 % / 100 % | clean | 5161.9 → 5419.6 (+5.0 %) | 377 → 407 | 83.0 → 162.7 |
| qfn_dense_2l | 100 % / 100 % | clean | 567.7 → 531.1 (−6.4 %) | 34 → 34 | 4.9 → 5.1 |

The whole suite takes 16.0 min with the lattice and 66.6 min with topo.

- **Topo wins:**
  - On `bga_256_4l`, topo routes six more connections (361 instead of 355 of 371).
  - On `qfn_dense_2l`, its wires are 6.4 % shorter with the same via count.
- **Topo loses:**
  - On `bga_256_4l`, its copper is 25 % longer and it uses 45 more vias. Part of this is
    the six extra connections. The engine also moved no parts with topo, against 123 with
    the lattice.
  - On `mixed_8l`, it is 5 % longer and uses 30 more vias.
- **`bga_484_6l`** ends with exactly the lattice's result (completion, wirelength and
  vias) after 3.7× the runtime.
- **Pipeline effect.** Before the negotiation stall-limit fix (stall limit 3),
  `bga_484_6l` ended at 99.1 % with topo against 99.7 % with the lattice. Best-of holds per
  router call. The engine's later passes start from a different first result and can
  finish lower.
- **Runtime.** Topo is 2–11× slower on the BGA and mixed boards.

### KiCad 10 DRC

`kicad-cli pcb drc` (KiCad 10.0.8, error severity) reports no violation and no unconnected
item on 39 topo-routed boards:
- every fixture in fixed placement, with its `testdata/rules` file and `--strict-rules`;
- every fixture with nudging;
- the 21 records of the ci bench (`--write-boards`), each checked with its fixture's
  project rules.

The required `kicad10` CI lane routes every fixture with both cores and checks both
(`make e2e kicad10-drc CORE=topo` locally).

## Where the topological core stands

- **Sound.** The core introduces no DRC violation and no acid trap on any benchmark board
  or in the `topo_never_introduces_violations` property test. One router call is never
  less complete than the lattice on the same input (best-of). The engine's later passes
  (nudge/LNS rounds, the escape best-of, pour repair) start from that result, so the
  pipeline's final completion can still differ from a lattice-only run. Best-of also
  counts hard rule violations (beyond `length_max` or `max_vias`), so every ruled fixture
  routes under `--strict-rules` with topo, as it does with the lattice. The output is
  deterministic and independent of the thread count.
- **Not yet better.** The topological core uses no more vias than the lattice on most
  records (0 instead of 5 on `ci-s2-small`, 11 instead of 15 on `ci-s2-medium`). It is
  shorter on `demo_dru`, `demo_dru-fixed`, `bus_match-fixed` and `qfn_dense_2l`, but longer
  on most other boards (up to +13 % on ci, +25 % on `bga_256_4l`). It is also 2–11× slower
  on the dense BGA and mixed boards. The default therefore stays `lattice` (the flip rule
  is in the opening paragraph).
- **Typical outcome of a round.** On the ci boards, about 55–70 % of the sketched
  connections are realised in the first round, and further rounds recover part of the
  rest. Nets still open after three
  rounds are routed whole by the lattice.

## Next steps (task #25)

- **Realisation success in tight channels.** Some sketched wires cannot be realised as
  octilinear geometry inside their channel slots: the octilinear path needs more room
  than the Delaunay gap model predicts. They are retried in later rounds around the
  realised copper; whatever still fails is routed by the lattice, net by net. A
  gap model that accounts for 45° crossings would reduce these misses.
- **Attach to existing copper.** Islands joined by the board's existing copper are
  reached only through free pad break-outs; T-attaches onto that copper would shorten
  such connections.
- **Pairs as fat sketch wires.** Coupled pairs are routed before the sketch, with the
  gridless centre-line, as fixed copper. Sketching them as one fat wire (room
  `2w + g + c`) would let the negotiation trade space between pairs and single nets.
- **Runtime on dense boards.** Profile the rounds on `bga_256_4l` and `bga_484_6l`
  (`--log ferroute_router::topo=debug` prints `graph_ms`, `negotiate_ms` and `realise_ms`
  per round) and cut the work that does not reach the final result.
