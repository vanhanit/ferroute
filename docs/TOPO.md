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
| ci-s2-medium | 100 % / 100 % | clean | 347.2 → 347.2 (+0.0 %) | 15 → 15 | 0.9 → 2.4 |
| ci-s2-small | 100 % / 100 % | clean | 166.3 → 166.3 (+0.0 %) | 5 → 5 | 0.6 → 1.4 |
| ci-s4-medium | 100 % / 100 % | clean | 414.2 → 414.2 (+0.0 %) | 11 → 11 | 1.6 → 4.4 |
| bga_planes | 100 % / 100 % | clean | 398.8 → 386.7 (−3.0 %) | 50 → 52 | 2.8 → 3.6 |
| bga_planes-fixed | 100 % / 100 % | clean | 398.8 → 386.7 (−3.0 %) | 50 → 52 | 1.5 → 3.5 |
| bus_match | 100 % / 100 % | clean | 181.5 → 181.5 (+0.0 %) | 3 → 3 | 0.4 → 0.6 |
| bus_match-fixed | 100 % / 100 % | clean | 195.1 → 195.1 (+0.0 %) | 2 → 2 | 0.2 → 0.3 |
| copper_logo | 100 % / 100 % | clean | 317.5 → 317.5 (+0.0 %) | 6 → 6 | 1.1 → 2.8 |
| copper_logo-fixed | 100 % / 100 % | clean | 341.3 → 341.3 (+0.0 %) | 7 → 7 | 0.6 → 1.7 |
| demo_2layer | 100 % / 100 % | clean | 313.8 → 313.8 (+0.0 %) | 5 → 5 | 1.2 → 3.2 |
| demo_2layer-fixed | 100 % / 100 % | clean | 339.4 → 341.8 (+0.7 %) | 8 → 6 | 0.4 → 1.2 |
| demo_dru | 100 % / 100 % | clean | 314.8 → 314.8 (+0.0 %) | 6 → 6 | 1.3 → 3.2 |
| demo_dru-fixed | 100 % / 100 % | clean | 351.2 → 348.5 (−0.8 %) | 7 → 6 | 0.8 → 1.8 |
| diff_pair | 100 % / 100 % | clean | 109.6 → 109.6 (+0.0 %) | 1 → 1 | 0.0 → 0.1 |
| diff_pair-fixed | 100 % / 100 % | clean | 109.6 → 109.6 (+0.0 %) | 1 → 1 | 0.1 → 0.1 |
| legacy_v9_numeric | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |
| legacy_v9_numeric-fixed | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |
| pour_block | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |
| pour_block-fixed | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |
| pour_gnd | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |
| pour_gnd-fixed | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |

Topo is not longer on 20 of 21 records and uses no more vias on 19 of 21. Over the whole
suite it is 1.5 % shorter (4408.6 → 4341.0 mm) with one more via (177 → 178). It takes
30.3 s against 13.5 s, because every router call also runs the pure lattice pass for the
best-of.

- **Shorter:**
  - the three small fixtures in both modes (−39.5 %): their existing track ends free,
    and the wire joins it there instead of running back to its pad;
  - `bga_planes` in both modes (−3.0 %, two more vias);
  - `demo_dru-fixed` (−0.8 %, one via less).
- **Longer:** `demo_2layer-fixed` (+0.7 %, but two vias less).
- **Equal:** on the other records the best-of keeps the pure lattice result, because
  topo's own copper had a higher quality cost.

### Best-of

One topo router call also routes the board with the lattice alone and keeps the better of
the two results, compared in this order:
1. fewer missing connections;
2. fewer hard rule violations (beyond `length_max` or `max_vias`);
3. a lower `RouteStats::quality_cost_um`: wirelength in µm + 4 mm per via + 2 mm per
   defect (slivers, right angles, via jogs and near-pad bends). This is the same score
   the engine uses to compare its candidates.

So one topo call is never worse than the lattice by that score, and the
`topo_never_introduces_violations` property test asserts it. The engine's later passes
(nudge and LNS rounds, the escape best-of, pour repair) start from that result, so the
pipeline's final result can still differ from a lattice-only run. The escape best-of
always runs both passes and keeps the escape pass only if it is strictly better by
(missing connections, quality cost).

### Quality counts

`ferroute route --seed 1` on the three ci boards and every fixture (with its
`testdata/rules` file), each with nudging and in fixed placement (48 routes, 24 per
core). The table gives the totals of the router's quality counts. The self-overlap totals
leave out the 83 overlaps per route that the three small fixtures already have in their
input copper (498 per core).

| count | lattice | topo |
|---|---|---|
| wirelength (mm) | 5544.2 | 5488.6 |
| vias | 209 | 204 |
| slivers | 10 | 8 |
| right-angle bends | 1 | 3 |
| via jogs | 62 | 63 |
| near-pad bends | 12 | 15 |
| s-jogs | 63 | 62 |
| self-overlaps | 15 | 23 |
| quality cost (mm) | 6550.3 | 6482.8 |

Topo's own copper was kept on 13 of the 24 routes; the pure lattice result won the
best-of on the other 11. Topo is shorter, uses fewer vias and leaves fewer slivers and
s-jogs. The remaining excess is small:
- **Right angles and near-pad bends** on `ci-s2-small-fixed` (1 via instead of 7, so the
  quality cost still favours topo) and `demo_2layer-fixed`.
- **Self-overlaps** on `ci-s2-small-fixed` and `bga_planes`: sub-width steps between
  parallel runs of one net.
- **Via jogs:** via sites that do not sit on the line of the trace that reaches them.

Recent changes behind these numbers:
- **Break-out rays.** The visibility search adds a vertex where a pad's break-out leg
  ends, plus the points where the break-out ray meets an octilinear line through the
  other end. A wire can leave a pad straight and turn once, instead of zig-zagging to a
  corner vertex.
- **Shared via attach.** A connection that ends at a point (a plane drop's via) may
  T-attach to a wire of its own net already ending there. If that wire is ripped up, the
  attached connections go with it.
- **Same-net clearance.** Topological wires keep their own net's clearance from copper
  they do not join (slivers 36 → 7).

### Dense suite

`ferroute bench --suite dense` (seed 1, nudging), with both cores, one after the other on
the same 4-core container. Every record is DRC-clean with either core:

| board | completion lattice / topo | DRC | wirelength lattice → topo (mm) | vias lattice → topo | runtime lattice → topo (s) |
|---|---|---|---|---|---|
| bga_256_4l | 95.7 % / 97.0 % | clean | 1351.1 → 1430.4 (+5.9 %) | 392 → 407 | 117.5 → 537.2 |
| bga_484_6l | 99.7 % / 99.7 % | clean | 1445.1 → 1694.3 (+17.2 %) | 611 → 617 | 1086.5 → 2403.4 |
| mixed_8l | 100 % / 100 % | clean | 5161.9 → 5161.9 (+0.0 %) | 377 → 377 | 100.9 → 356.9 |
| qfn_dense_2l | 100 % / 100 % | clean | 557.1 → 531.1 (−4.7 %) | 34 → 34 | 7.5 → 16.0 |

The whole suite takes 21.9 min with the lattice and 55.2 min with topo (2.5×). Against
the previous topo run (before the quality-aware best-of, the escape ranking, the
negotiation convergence stop and the dropped window retry), `bga_256_4l` went from +25.3 %
to +5.9 % wirelength and from 913 s to 537 s, and `mixed_8l` from +5.0 % to equal.

- **Topo wins:**
  - On `bga_256_4l`, topo routes five more connections (360 instead of 355 of 371) and
    moves the same 123 parts. Its copper is 5.9 % longer with 15 more vias, partly for the
    five extra connections.
  - On `qfn_dense_2l`, its wires are 4.7 % shorter with the same via count.
- **Topo loses:**
  - On `bga_484_6l`, completion is equal (GND and one signal net open with either core),
    but the copper is 17.2 % longer. The engine kept the unmoved placement with topo
    (0 parts moved, against 117 with the lattice). Best-of holds per router call, but the
    engine's nudge rounds and its final comparison against the unmoved placement start from
    different results with each core, and here they end on a worse candidate.
  - On `mixed_8l`, the best-of keeps the lattice result, so topo only adds runtime (3.5×).
- **Runtime.** Topo is 2.1–4.6× slower per board. Every topo router call also runs the
  pure lattice pass for the best-of, so it can never be faster than the lattice.

### KiCad 10 DRC

`kicad-cli pcb drc` (KiCad 10.0.8, error severity) reports no violation and no unconnected
item on 24 boards routed with the current topological core: the three ci boards and every
fixture, each in fixed placement and with nudging, each with its `testdata/rules` file and
`--strict-rules`. An earlier version of the core was also checked on the 21 records of the
ci bench (`--write-boards`), with the same result.

The required `kicad10` CI lane routes every fixture with both cores and checks both
(`make e2e kicad10-drc CORE=topo` locally).

## Where the topological core stands

- **Sound.** The core introduces no DRC violation and no acid trap on any benchmark board
  or in the `topo_never_introduces_violations` property test. KiCad 10 agrees on every
  topo-routed fixture. One router call is never less complete than the lattice on the same
  input, never worse on hard rules (`length_max`, `max_vias`) and, equal on both, never
  costlier by the quality cost (best-of). Every ruled fixture routes under
  `--strict-rules` with topo, as it does with the lattice. The output is deterministic and
  independent of the thread count.
- **Better on ci, not yet on dense boards.**
  - On the ci suite topo is 1.5 % shorter overall, not longer on 20 of 21 records and uses
    no more vias on 19 of 21. Over 48 routes its quality cost is 1 % lower, with fewer
    vias, slivers and s-jogs. It still has two more right angles, three more near-pad
    bends, one more via jog and eight more self-overlaps, and `demo_2layer-fixed` is
    0.7 % longer (with two vias less).
  - On the dense suite it wins completion on `bga_256_4l` and length on `qfn_dense_2l`,
    but loses 17 % length on `bga_484_6l` through the engine's placement choice. It is
    2.1–4.6× slower.

  The flip rule in the opening paragraph is therefore not met, and the default stays
  `lattice`.
- **Typical outcome of a round.** On the ci boards, about 55–70 % of the sketched
  connections are realised in the first round, and further rounds recover part of the
  rest. Nets still open after three rounds are routed whole by the lattice. On
  `bga_256_4l` the first round realises a fifth to two fifths of its sketch. Most misses are
  wires that do not fit their channel (next steps).

## Next steps (task #25)

- **Engine trajectory with topo.** On `bga_484_6l` the topo pipeline ends 17 % longer than
  the lattice pipeline at equal completion, because it keeps the unmoved placement. The
  traces (`--log ferroute_engine=debug,ferroute_router::topo=debug`) show:
  - each topo router call leaves 8–64 fewer connections open than the lattice pass on the
    same placement, at an 8–49 % higher quality cost;
  - the engine's candidates are very sensitive to the seed. The lattice's own nudge rounds
    leave 14, 51 and 67 nets failed, and the window re-routes on the winner close most of
    them: 14 failed nets ended at 2 open connections, and in the topo pipeline 23 ended at
    2 and 29 at 11.

  A one-seed dense comparison is therefore mostly noise in the engine's choices. Next:
  rank candidates by what the window re-routes leave (or run them on the best few), and
  compare cores over several seeds.
- **Runtime on dense boards.** The topo share of a router call is mostly sketch
  negotiation: 40–170 s per call on `bga_484_6l`, about 8 s per iteration. Tried and not
  merged: stopping negotiation from the fifth iteration when overflow exceeds ten wire
  widths per wire. It separated the boards cleanly (ci and fixtures stay ≤ 1.2 per wire,
  dense BGAs 45–150) and left every small board byte-identical. But on `bga_484_6l` round 2
  then negotiated more (the first call's total was unchanged), that call left 32 more
  connections open, and the pipeline ended at 96.7 % instead of 99.7 %. The time has to
  come from cheaper iterations (sketch search effort, incremental overflow), not from
  fewer.
- **Sketch topology.** Negotiated planarity sometimes sends a net through two vias where a
  straight link on one layer exists (`bus_match` GND), and the best-of then keeps the
  lattice. Cheaper crossings for nets whose detour would cost vias, or a via-aware
  rip-up order, would let topo keep its own copper more often.
- **Realisation success in tight channels.** Some sketched wires cannot be realised as
  octilinear geometry inside their channel slots: the octilinear path needs more room
  than the Delaunay gap model predicts. They are retried in later rounds around the
  realised copper. Whatever still fails is routed by the lattice, net by net. A gap model
  that accounts for 45° crossings would reduce these misses.
- **Via sites in line with their traces.** Sketch via sites are triangle incentres and
  corners. A site on the line of the trace that reaches it, or on a pad axis for fan-outs,
  would remove the remaining extra via jogs.
- **Self-overlaps.** The extra ones are sub-width steps between two parallel runs of one
  net (`ci-s2-small-fixed`, `bga_planes`).
- **Pairs as fat sketch wires.** Coupled pairs are routed before the sketch, with the
  gridless centre-line, as fixed copper. Sketching them as one fat wire (room
  `2w + g + c`) would let the negotiation trade space between pairs and single nets.
