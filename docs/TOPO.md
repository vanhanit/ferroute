# Topological core vs lattice core

`ferroute route` routes with the topological (rubber-band) core described in
[RFC §4.8](ARCHITECTURE_RFC.md#48-topological-core---core-topo-task-25) by default
(`--core topo`). `--core lattice` routes with the lattice alone and is faster.

The default stays topo only while the topological core beats the lattice on every
benchmark record. That is the flip rule, unchanged since the core was opt-in:

- completion is not lower;
- DRC is clean;
- wirelength is not longer;
- vias are within +5 %;
- the quality counts are no worse.

One exception, by the maintainers' decision: a record topo completes further may use up to
10 % more copper, with no more per-net rule issues (vias and defects may then grow).

The plan for task #25 adds two conditions: runtime within the bench gate (5× the lattice,
or the lattice + 2 s), and the result better in aggregate.

Topo meets the rule by construction plus measurement. The engine runs the topological
pipeline (topo's own copper in every router call) and the whole lattice pipeline side by
side, and keeps topo's result only where it is no worse on every count above and better
on one, or completes more within the copper cap (see [Best-of](#best-of)). A losing topological result is first re-routed toward
the lattice's counts and checked again. The two pipelines run concurrently, which keeps
the runtime within the gate.

## How to reproduce

```bash
cargo build --release -p ferroute-cli
ferroute bench --suite ci --core lattice --out out/bench-lattice
ferroute bench --suite ci                --out out/bench-topo     # --core topo
ferroute bench --suite dense --core lattice --out out/dense-lattice
ferroute bench --suite dense             --out out/dense-topo
```

The `ci` suite is the three synthetic boards plus every fixture in `testdata/boards`. Each
fixture runs twice, with nudging and in fixed placement (`-fixed`).

## Results

`ferroute bench --suite ci` (seed 1), with both cores on the same inputs. Every record is
100 % complete and DRC-clean with either core:

| board | completion lattice / topo | DRC | wirelength lattice → topo (mm) | vias lattice → topo | runtime lattice → topo (s) |
|---|---|---|---|---|---|
| ci-s2-medium | 100 % / 100 % | clean | 347.2 → 347.2 (+0.0 %) | 15 → 15 | 0.8 → 0.8 |
| ci-s2-small | 100 % / 100 % | clean | 166.3 → 166.3 (+0.0 %) | 5 → 5 | 0.4 → 0.5 |
| ci-s4-medium | 100 % / 100 % | clean | 414.1 → 414.1 (+0.0 %) | 11 → 11 | 1.3 → 1.3 |
| bga_planes | 100 % / 100 % | clean | 398.8 → 398.8 (+0.0 %) | 50 → 50 | 2.3 → 2.4 |
| bga_planes-fixed | 100 % / 100 % | clean | 398.8 → 398.8 (+0.0 %) | 50 → 50 | 1.3 → 1.3 |
| bus_match | 100 % / 100 % | clean | 185.3 → 185.3 (+0.0 %) | 3 → 3 | 0.3 → 0.4 |
| bus_match-fixed | 100 % / 100 % | clean | 195.1 → 195.1 (+0.0 %) | 2 → 2 | 0.2 → 0.2 |
| copper_logo | 100 % / 100 % | clean | 317.5 → 317.5 (+0.0 %) | 6 → 6 | 0.8 → 1.1 |
| copper_logo-fixed | 100 % / 100 % | clean | 340.7 → 340.7 (+0.0 %) | 7 → 7 | 0.5 → 0.8 |
| demo_2layer | 100 % / 100 % | clean | 321.7 → 321.7 (+0.0 %) | 6 → 6 | 0.6 → 1.4 |
| demo_2layer-fixed | 100 % / 100 % | clean | 339.4 → 333.6 (−1.7 %) | 8 → 8 | 0.4 → 0.7 |
| demo_dru | 100 % / 100 % | clean | 314.8 → 314.8 (+0.0 %) | 6 → 6 | 0.8 → 1.1 |
| demo_dru-fixed | 100 % / 100 % | clean | 350.3 → 350.3 (+0.0 %) | 8 → 8 | 0.4 → 0.7 |
| diff_pair | 100 % / 100 % | clean | 109.6 → 109.6 (+0.0 %) | 1 → 1 | 0.0 → 0.0 |
| diff_pair-fixed | 100 % / 100 % | clean | 109.6 → 109.6 (+0.0 %) | 1 → 1 | 0.0 → 0.0 |
| legacy_v9_numeric | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |
| legacy_v9_numeric-fixed | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |
| pour_block | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |
| pour_block-fixed | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |
| pour_gnd | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |
| pour_gnd-fixed | 100 % / 100 % | clean | 18.2 → 11.0 (−39.5 %) | 0 → 0 | 0.0 → 0.0 |

No record is longer or uses more vias. Over the suite topo is 1.1 % shorter
(4418.7 → 4369.6 mm) with the same 179 vias, and takes 12.9 s against 10.3 s (at most 2.3×
on any record).

- **Shorter:** the three small fixtures in both modes (−39.5 %). Their existing track ends
  free, and the topological wire joins it there instead of running back to its pad. And
  `demo_2layer-fixed` (−1.7 %, the same 8 vias, three via jogs instead of five and no
  self-overlap).
- **Fewer s-jogs:** `diff_pair` in both modes: the same copper and vias, 2 s-jogs instead
  of 3.
- **Equal:** every other record keeps the lattice result. Topo's own copper was shorter on
  `bga_planes` in both modes (−3.0 %, but two more vias and two self-overlaps),
  `demo_dru-fixed` (−0.2 % and two vias fewer, but one more s-jog), `demo_2layer` (−1.3 %,
  but two more vias, a right angle and three more via jogs) and `demo_dru` (−1.3 % and four
  via jogs fewer, but one more via, two slivers and a near-pad bend). None of these is
  better on every count, so the guard keeps the lattice result.

### Best-of

Two comparisons exist. `ferroute route` and `ferroute bench` use the second:

- **Per router call** (`TopoConfig::best_of`, on by default for direct calls of
  `ferroute_router::route`): the topological call also routes the same input with the
  lattice alone (concurrently, under `rayon::join`) and keeps the better result, compared
  in this order:
  1. fewer missing connections;
  2. fewer hard rule violations (beyond `length_max` or `max_vias`);
  3. a lower `RouteStats::quality_cost_um`: wirelength in µm + 4 mm per via + 2 mm per
     defect (slivers, right angles, via jogs and near-pad bends).

  The `topo_never_introduces_violations` property test asserts it.
- **Per pipeline** (`ferroute_engine::run`): the nudge rounds, window re-routes and pour
  repairs start from different results with each core and can end worse. The engine
  therefore runs topo's own pipeline and the lattice pipeline side by side, and keeps the
  topological result only if it is clean, no worse on any count of the flip rule (open
  connections, per-net rule issues, wirelength, vias, and each of slivers, right angles,
  via jogs, near-pad bends, s-jogs and self-overlaps), and strictly better on at least
  one — or, by the maintainers' decision (completion before length, within reason), if it
  is clean, completes more connections, has no more per-net rule issues and uses at most
  10 % more copper (`COMPLETION_COPPER_PCT`; vias and defects may then grow). Where every
  refinement below still loses, a trade goes to topo by the maintainers' decision
  (`cost_wins`): the cheapest clean topological candidate with no more open connections
  and rule issues wins if its weighted quality cost (length + 4 mm per via + 2 mm per
  sliver, right angle, via jog and near-pad bend) is strictly lower than the lattice's.

  The per-call best-of is off inside that topological pipeline. Kept lattice copper
  steers it down the lattice's own trajectory: on `mixed_8l` every call kept the lattice
  result and both pipelines ended identical, while topo's own pipeline completes the
  board with 4224.2 mm and 250 vias (lattice 5161.9 mm, 377 vias; the placements differ,
  see the [dense suite](#dense-suite)). It also halves the
  work: no router call routes twice.

  A clean topological result that loses is refined before the guard gives up on it
  (`refine_toward`). Its pass's chosen candidate, kept from before the finishing stage
  (length tuning, refill and re-stitch, oracle), gets LNS re-routes toward the lattice
  pipeline's counts (`lns::improve_toward`). A re-route is accepted when it passes the
  oracle gate with no more missing connections or acute angles and its excess over the
  lattice's counts is a Pareto improvement: no count exceeds the lattice's by more, and
  one by less. A count within the lattice's may grow up to the lattice's, so vias topo has
  to spare pay for length it lacks. Once the candidate is within the lattice's counts —
  a tie the guard does not keep — the rounds go on under the strict rule: no count
  higher, one lower. The candidate is then finished again the way its pass
  finished it, and the result goes through the same guard. If that does not win and both
  pipelines routed the same placement, the same candidate is refined a second time with
  the lattice pipeline's candidate as a donor: a neighbourhood whose re-routes are all
  refused may take the lattice's copper for its nets instead (`lns::graft`, under the same
  acceptance and the oracle gate). The result mixes both routings. On a small board (at
  most `LnsConfig::small_board` connections) where none of that wins, a second
  topological pipeline runs from another seed (`splitmix64(seed ^ 0xD1CE)`: another
  nudged placement, net order and LNS stream) and gets the same guard and the same
  refinements ([second pipeline](#next-steps-task-25)). Last, on the same placement, the
  first candidate is refined with grafts only, each widened by the nets the lattice's
  copper collides with (`lns::graft_toward`).

  `ferroute-engine/tests/core_guard.rs` checks the guard on `ci-s2-small` in fixed
  placement, where the topological pipeline alone ends longer, and the refinement on
  `ci-s2-small` with nudging at seeds 2, 3 and 5, where it turns a loss into a win (at
  seed 3 by a re-route around one of topo's vias), and at seed 8, where only the second
  refinement with the lattice's copper wins. `ferroute-cli/tests/fixture_quality.rs`
  checks the second pipeline on `bus_match` (placement fixed) at seed 2, the strict
  rounds past a tie on `bus_match` with nudging at seed 1, and the widened grafts on
  `demo_2layer` (placement fixed) at seed 3.

### Quality counts

`ferroute route --seed 1` on the three ci boards and every fixture (with its
`testdata/rules` file), each with nudging and in fixed placement (48 routes, 24 per
core). The table gives the totals of the router's quality counts. The self-overlap totals
leave out the 83 overlaps per route that the three small fixtures already have in their
input copper (498 per core).

| count | lattice | topo |
|---|---|---|
| wirelength (mm) | 5535.9 | 5492.7 |
| vias | 209 | 209 |
| slivers | 9 | 9 |
| right-angle bends | 1 | 1 |
| via jogs | 54 | 54 |
| near-pad bends | 12 | 12 |
| s-jogs | 65 | 63 |
| self-overlaps | 15 | 15 |

Every other count is equal route by route. Topo is shorter on the six small-fixture routes
and has one s-jog fewer on both `diff_pair` routes. Before layer changes ran straight
through their vias (below), both cores had 62 via jogs, 10 slivers and 63 / 61 s-jogs, at
5544.2 / 5501.0 mm.
Before the pipeline guard, topo's own copper won 13 of the 24 routes. It totalled 5488.6 mm
with 204 vias, 8 slivers and 62 s-jogs (all better), but also 3 right angles, 63 via jogs,
15 near-pad bends and 23 self-overlaps (all worse). The guard gives those routes back to
the lattice wherever any count was worse.

### Dense suite

`ferroute bench --suite dense` (seed 1, nudging) at the head of 9 December 2026, with both
cores one after the other on the same 4-core container, while a 1000-case stress test
ran beside them (runtimes are inflated accordingly). The topo column was measured again
on 10 December, with window re-routes that fall back on the topological core
([below](#window-re-routes-with-the-topological-core)) at twice the window budget, with no
stress test beside it.
Every record is DRC-clean with either core:

| board | completion lattice / topo | DRC | wirelength lattice → topo (mm) | vias lattice → topo | runtime lattice → topo (s) |
|---|---|---|---|---|---|
| bga_256_4l | 95.7 % / 99.7 % | clean | 1350.8 → 1581.6 (+17.1 %) | 392 → 422 | 103.3 → 758.2 |
| bga_484_6l | 99.7 % / 99.8 % | clean | 1445.0 → 1478.2 (+2.3 %) | 611 → 619 | 1041.6 → 4331.6 |
| mixed_8l | 100 % / 100 % | clean | 4133.4 → 4133.4 (+0.0 %) | 295 → 295 | 104.5 → 274.4 |
| qfn_dense_2l | 100 % / 100 % | clean | 557.1 → 557.1 (+0.0 %) | 34 → 34 | 7.1 → 12.2 |

The whole suite takes 20.9 min with the lattice and 89.6 min with topo (1.7–7.3× per
board; 48.2 min before the topological windows, 56.8 min with them at the single budget).
Every dense record returns the lattice pipeline's result; on both BGA boards its window
re-routes now close connections with the topological core (`bga_256_4l` 16 → 1 open,
`bga_484_6l` 2 → 1; 16 → 10 at the single budget). The guard compared these two
pipeline results, lattice / topo's own (`--log ferroute_engine=debug`, the `core guard`
line):

| board | open connections | wirelength (mm) | vias | slivers | right angles | via jogs | near-pad bends | s-jogs | self-overlaps |
|---|---|---|---|---|---|---|---|---|---|
| bga_256_4l | 1 / 2 | 1581.6 / 1729.0 | 422 / 449 | 34 / 33 | 4 / 2 | 222 / 197 | 13 / 6 | 45 / 22 | 7 / 8 |
| bga_484_6l | 1 / 2 | 1478.2 / 1484.2 | 619 / 639 | 33 / 29 | 1 / 4 | 214 / 223 | 29 / 33 | 19 / 28 | 0 / 7 |
| mixed_8l | 0 / 0 | 4133.4 / 4227.2 | 295 / 253 | 17 / 2 | 17 / 30 | 181 / 131 | 9 / 15 | 85 / 136 | 20 / 41 |
| qfn_dense_2l | 0 / 0 | 557.1 / 532.0 | 34 / 34 | 4 / 4 | 18 / 0 | 19 / 17 | 33 / 5 | 35 / 37 | 26 / 37 |

After the count-once and per-axis grid decisions
([below](#where-the-topological-core-stands)), measured on 11 December in a container that
runs unchanged records 1.4–1.7× slower, beside a stress test:

| board | open connections | wirelength (mm) | vias | slivers | right angles | via jogs | near-pad bends | s-jogs | self-overlaps | runtime (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| bga_256_4l | 1 / 2 | 1581.6 / 1729.0 | 422 / 449 | 34 / 33 | 4 / 2 | 222 / 197 | 13 / 6 | 45 / 22 | 5 / 5 | 819.6 |
| bga_484_6l | 1 / 2 | 1478.2 / 1484.2 | 619 / 639 | 33 / 29 | 1 / 4 | 214 / 223 | 29 / 33 | 19 / 28 | 0 / 3 | 4826.3 |
| mixed_8l | 0 / 0 | 4131.4 / 4209.5 | 276 / 249 | 20 / 2 | 10 / 11 | 176 / 126 | 14 / 16 | 81 / 156 | 7 / 23 | 152.8 |
| qfn_dense_2l | 0 / 0 | 532.2 / 541.0 | 34 / 34 | 6 / 0 | 1 / 0 | 23 / 33 | 5 / 13 | 24 / 19 | 6 / 14 | 29.5 |

The BGA boards return the same copper (their parts sit on the grid; only the overlap
count changes). `mixed_8l` returns 2.0 mm less copper with 19 fewer vias, and
`qfn_dense_2l` 532.2 mm (546.8 mm with the kept-lines placement alone, 557.1 mm before
it); all four still return the lattice pipeline's result.

**Merged: placements of a large board are ranked by lattice routes.** A stage profile of
`bga_256_4l` (both pipelines run side by side, 783 s wall) showed the topological
pipeline at 772 s, 523 s of them in nine topological router calls that only rank nudge
candidates (nudge rounds, kept lines, un-nudged); the lattice pipeline took 377 s, 289 s
of them window re-routes. On a board with more than 200 connections
(`PROXY_RANK_CONNECTIONS`: every ci record has at most 92, `qfn_dense_2l` 138) the
topological pipeline now ranks those candidates by lattice routes and routes only the
winner topologically, before its window re-routes:

| board | wall time (s) | returned copper | topo's own pipeline (open / mm / vias) |
|---|---|---|---|
| bga_256_4l | 782 → 436 (−44 %) | same | 2 / 1729.0 / 449 → 3 / 1580.0 / 437 |
| bga_484_6l | 4826 → 3023 (−37 %) | same | 2 / 1484.2 / 639 → 2 / 1506.3 / 619 |
| mixed_8l | 153 → 151 | same | 0 / 4209.5 / 249 → 0 / 4222.4 / 252 |

(Each pair beside the same stress test.) On a quiet machine afterwards: `bga_256_4l` 345 s,
`bga_484_6l` 2235 s. A stage profile of `bga_256_4l` now shows both pipelines at about
300 s, three quarters of the lattice pipeline's in window re-routes (219 s; topo's 151 s,
plus 96 s for its one topological route).

Tried and not merged: speculative window re-routes. Until a window is accepted the
state does not change, so the windows the sequential search would try next are known;
they were tried in parallel batches, the first accepted one in sequence winning (byte-
identical across thread counts, attempts counted the same). With batches of the thread
count `bga_256_4l` took 395 s instead of 345 s (the rest of a batch after an accepted
window is wasted, and both pipelines already share the cores); with batches growing
1, 2, 4 while windows are refused, 335 s, but `bga_484_6l` 2557 s instead of 2235 s.

Tried and not merged: skipping repeated windows. After every accepted window the search
forgets which windows it tried, and on `bga_256_4l` those repeats are most of the window
time: the lattice pipeline's 155 windows take 229 s, 95 of them repeats (162 s) that win
24 of its 64 accepted windows. The topological fallback takes two thirds of the time
(153 s), and wins 16 windows, 15 of them at the smallest growth step, so restricting it
to the larger windows would lose them. Topo's pipeline: 116 windows, 60 repeats (83 s),
15 of 51 wins. An exact skip (a refused window's re-routes depend on every net's copper
but the nets it rips, and acceptance only gets stricter, so a repeat is skipped while
only copper it rips has changed, still charged to the budget) is byte-identical and
saves nothing: an accepted window's nets are never a subset of an earlier one's. Rules
that change the result keep too many repeats or lose wins. Repeating only after an
accepted window shared a net keeps 70 of the lattice pipeline's 95 repeats and 21 of its
24 wins, saving 50 s. In topo's pipeline it saves 15 s, and the two pipelines run
concurrently. Repeating only after an accepted window's copper box met the window's
saves 7 s: the copper of a BGA's nets spans the array.

Tried and not merged: running a window's topological fallback beside its lattice orders
(its result counts only where they are all refused). Byte-identical, but 357 s against
351–360 s: both pipelines' windows run at the same time and already fill the 4 cores,
so only less work shortens the run. Where that work goes (`bga_256_4l`, 181 topological
window re-routes, 240 s, 34 accepted): the sketch negotiation takes 97 s, realisation
45 s, the channel graph 26 s, and setup, polish and the lattice fallback the rest. Every
one of these calls hands some nets to the lattice fallback, and 27 of the 34 accepted
come from a partial sketch completed by that fallback, so neither part can be dropped.
Acceptance is 15–20 % at every negotiation length (2 to 22 iterations), so capping the
iterations for windows only trades wins for time.

- On `bga_256_4l` the lattice pipeline now completes one connection more than topo's
  own (1 open against 2, 370 of 371), with 9.3 % less copper and 27 fewer vias, so the
  completion rule does not apply and the guard keeps it. Topo routes the un-nudged
  placement; the lattice routes the nudged one, with 123 parts moved. At the single
  window budget topo's own pipeline was 2 open against 10, at +21.1 %, beyond the 10 %
  cap; before the topological windows 6 against 16, at +20.9 %.
  On one and the same nudged placement (`ferroute route --allow-move --seed 1`, which ends
  on another placement than the bench) both pipelines leave only the exposed pad open.
  Topo's own copper is 7.8 % shorter (1566.2 against 1699.4 mm), with 20 fewer vias
  (409 against 429) and a lower quality cost. It loses on via jogs (216 against 176),
  near-pad bends (18 against 2), s-jogs (32 against 16), right angles (2 against 0) and
  self-overlaps (2 against 1). The near-pad bends are wires that leave a BGA ball and bend
  within a ball pitch to reach an 0402 resistor nudged next to the array.
- On `bga_484_6l` topo's own pipeline leaves 2 connections open (7 at the single window
  budget, 14 before the topological windows) against the lattice's 1, with 0.4 % more
  copper.
- On `qfn_dense_2l` topo's own pipeline is 4.5 % shorter (532.0 mm) with the same 34
  vias. It has fewer right angles (0 against 18), via jogs (17 against 19) and near-pad
  bends (5 against 33). It has two more s-jogs (37 against 35) and more self-overlaps
  (37 against 26), so the guard keeps the lattice result. See
  [Where it stands](#where-the-topological-core-stands) for why.
- On `mixed_8l` both complete. Topo's own copper is 2.3 % longer (4227.2 mm) with 14 %
  fewer vias (253 against 295), fewer slivers (2 against 17) and fewer via jogs (131
  against 181). It has more right angles (30 against 17), near-pad bends (15 against 9),
  s-jogs (136 against 85) and self-overlaps (41 against 20). Since candidates are ranked
  after their window re-routes ([Next steps](#next-steps-task-25), engine trajectory), the
  lattice pipeline keeps its nudged placement (371 parts moved). Before that it fell
  back to the un-nudged one, at 5161.9 mm with 377 vias.

  An earlier comparison on one and the same nudged placement (one fixed-placement router
  call per core, `--ripup-all`):

  | core | wirelength (mm) | vias | slivers | right angles | via jogs | near-pad bends | s-jogs | self-overlaps |
  |---|---|---|---|---|---|---|---|---|
  | lattice | 3951.3 | 298 | 18 | 18 | 193 | 17 | 84 | 23 |
  | topo | 4070.3 | 242 | 1 | 20 | 189 | 16 | 128 | 33 |

- Against the previous table, which predates the straightening fix and the ranking change:
  - `bga_256_4l` and `bga_484_6l` return the same copper as before, within 0.3 mm.
  - `mixed_8l` is 19.9 % shorter, with 82 vias fewer.
  - `qfn_dense_2l` is unchanged.

  Most of topo's extra s-jogs are bumps around protruding pads of other nets' passives
  (47 against 5): the rubber band hugs each pad's inflated octagon and steps back to its
  line, where the lattice runs past at a pitch's distance.

#### Large boards and exposed pads (maintainers' decisions)

Two decisions closed the last dense gaps.

- **Large boards run the lattice pipeline alone.** On boards of more than 200
  connections, topo's own pipeline never won the guard. They now run the lattice
  pipeline alone, with its topological windows (engine `guards`).
- **Exposed pads take a via, as a repair.** An exposed pad is an SMD pad of a net at least
  four times the area of every other pad of its footprint, with pads of that footprint on
  all four sides (`Board::is_exposed_pad`). Such a pad gets a via inside it, but only as
  the window re-route of its open connection (`RouterConfig::exposed_via_pad`). Even a
  window holding only the pad's own net is re-routed. The re-route is accepted only if
  more connections complete.

  Offering that via in every pass was tried first. It kept one connection open on both
  BGA boards (a signal net instead of GND) with 7.3 % and 2.5 % more copper.

`ferroute bench --suite dense` (seed 1, nudging), 11 December, nothing running beside it:

| board | open | wirelength (mm) | vias | runtime (s) |
|---|---|---|---|---|
| bga_256_4l | 1 → 0 | 1581.6 → 1584.8 | 422 → 423 | 436 → 288 |
| bga_484_6l | 1 → 0 | 1478.2 → 1480.5 | 619 → 619 | 3023 → 1433 |
| mixed_8l | 0 → 0 | 4131.4 (same) | 276 (same) | 153 → 72 |
| qfn_dense_2l | 0 → 0 | 532.2 (same) | 34 (same) | 30 → 28 |

The suite takes 30.4 min instead of 89.6 min, and every board is complete and DRC-clean.
The 21 ci records are byte-identical (bench gate PASS): none has an exposed pad left open.

KiCad 10 DRC (`kicad-cli pcb drc`) on both BGA boards routed by `ferroute route` with fixed
placement finds no violations. Each board holds one capped via in its exposed pad.

On bga_484_6l, KiCad first reported two GND balls unconnected that the oracle counted as
connected. A dog-bone via between two GND balls touched the second ball without overlapping
it. KiCad joins copper only where it overlaps, but the oracle also counted exact contact.
The oracle now requires overlap (`connectivity::CONTACT_TOLERANCE = 0`), so the router
routes those balls. KiCad then reports 0 unconnected, at a cost of 6.0 mm more copper. The
ci records and the four dense records in the table above are unchanged (dense suite re-run
after the fix).

#### Window re-routes with the topological core

The window re-routes of open connections (`router::window`: rip the nets crossing a
window around the open connection, re-route them with the failed net first) used only the
lattice. Under `--core topo`, a window that no lattice order completes now gets one more
re-route by the topological core (`TopoConfig::windows`, `lns::replan_topo`): one
topological round, the lattice for whatever it leaves, the same acceptance (more
connections complete, none lost by a critical net, clean oracle gate). Gridless channels
pass where no lattice row fits. The engine's core guard turns it on in both of its
pipelines at twice the window budget (`TOPO_WINDOW_BUDGET`, both pipelines); an open
connection of a net with more than 16 pads gets no topological window. `--core lattice` and
the router's own default stay lattice-only (ci records byte-identical).

- Random boards (`topo::tests::random_board`, a weak 4-iteration lattice start, then the
  windows): on 2 layers (24 pads, seeds 0–19) the topological windows leave every
  connection complete where the lattice windows leave 2–14 open (one tie at 0); on
  1 layer (24 and 34 pads, seeds 0–29) they leave fewer open on 56 of 60 boards, as many
  on two, and one or two more on two (an earlier greedy acceptance blocks later windows).
  Measured with three topological rounds per window (the merged version runs one).
- `bga_256_4l`, lattice pipeline alone (16 open, 1350.8 mm, 392 vias, 103 s):

  | windows | open | wirelength (mm) | vias | runtime (s) | topological calls |
  |---|---|---|---|---|---|
  | every net of the window re-routed, 3 rounds | 8 | 1447.0 | 400 | 287 | 40, about 4–5 s each |
  | every net, 1 round | 8 | 1449.7 | 406 | 244 | 40, 164 s |
  | nets of > 16 pads kept, 3 rounds | 10 | 1428.0 | 416 | 155 | 42, 70 s |
  | nets of > 16 pads kept, 1 round (merged) | 10 | 1428.0 | 416 | 128 | 42, 45 s |

  A window re-routes every net its copper crosses. On a BGA that includes GND with ~190
  connections, whose whole re-route costs most of a topological call (negotiation 3.7–5.5 s
  and realisation 1.7–4 s of a call, the channel graph 0.1 s). Nets of more than 16 pads
  therefore stay fixed unless the open connection is theirs (`TOPO_WINDOW_MAX_PADS`).
  This closes two connections fewer, and costs a quarter of the time per call. With every
  net re-routed, `bga_484_6l` did not finish within 1.5 h.
- ✅ Sideways windows (`LnsConfig::window_sideways`, 8). A window that connects the failed
  net but opens another connection was refused, although the new one may be easier to
  close. Local search for satisfiability (WalkSAT) keeps such equal moves. Now, when no
  window gains any more, the search goes on from the latest refused result with as many
  connections open, never twice with the same ones open, and stops after 8 such moves
  without a gain. Only a result with fewer open connections is returned, so nothing gets
  worse, and boards without open connections do not run it. Random boards on one layer
  (`random_board`, 8 lattice iterations, open connections in total):

  | boards | windows | gaining only | sideways too | window time |
  |---|---|---|---|---|
  | 14 parts, seeds 0–19 | topological | 34 | 29 (3 boards better, none worse) | +30 % |
  | 24 parts, seeds 0–5 | lattice | 75 | 67 (3 better, none worse) | +48 % |

  Ten times the window budget instead closed 4 on the second set, not 8, at +65 % time.
  4, 8 and 16 moves gave the same results on 14 and 18 parts. ci records are unchanged.
- Window budget (the same lattice pipeline with topological windows; runtimes measured
  next to another job, compare within the table only):

  | `window_rounds` / `window_patience` | open | wirelength (mm) | vias | runtime (s) |
  |---|---|---|---|---|
  | 40 / 8 (default) | 10 | 1428.0 | 416 | 213 |
  | 40 / 16 | 10 | 1428.0 | 416 | 207 |
  | 80 / 8 (merged: `TOPO_WINDOW_BUDGET` = 2) | 1 | 1581.6 | 422 | 414 |
  | 80 / 16 | 1 | 1581.6 | 422 | 380 |
  | 160 / 32 | 1 | 1581.6 | 422 | 383 |
  | 40 / 8, a refused window retried with every net of the window | 6 | 1496.9 | 403 | 679 |

  The cap of 40 windows binds, not the patience: with 80, 64 windows are accepted and
  91 refused before the open connections run out of windows that help. Not merged: the
  two-tier retry (closes 4 instead of 9, costs 1.6× the time of the doubled budget).
- Where the window time goes (both BGA boards, whole engine, window decisions logged): on
  `bga_256_4l` 116 windows are accepted (264 s) and 157 refused (676 s); on `bga_484_6l`
  129 accepted (2222 s) and 138 refused (4466 s), times measured beside a stress job.
  - Net 1 alone, a ground net, took 16 refused windows of about 107 s each on
    `bga_484_6l`, with one accepted. Each re-routed the whole net topologically.
    **Merged:** an open connection of a net with more than 16 pads gets no topological
    window re-route. Both boards' results are identical, and window time falls 6688 →
    3707 s on `bga_484_6l` (runtime 7788 → 4938 s, both beside the same job).
  - **Not merged: the budget doubled only for the lattice pipeline.** The topological
    pipeline's extra windows never changed a returned dense result (`bga_256_4l` 2 open
    either way; `bga_484_6l` 7 → 2, still behind the lattice's 1). The results are
    identical, but the runtime falls only 12 % (`bga_484_6l` 4482 against 5112 s), because
    the lattice pipeline's own windows carry the cost.
  - **Not merged: refusals that stand across acceptances.** A refused window was tried
    again only once an accepted window moved one of its nets or copper in its reach, instead
    of retrying every refusal after each acceptance. It gave 155 instead of 157 refused
    windows on `bga_256_4l` and 137 instead of 138 on `bga_484_6l`: the repeated
    refusals (106 and 94) come from separate calls, not from retries inside one.
- Inside a window (`bga_256_4l`, whole engine, 941 lattice candidates over 268 windows,
  two orders each): building the window's tables takes 0.09 s per window; per candidate,
  negotiation takes 0.30 s, and polish plus the router's DRC gate 0.22 s. The oracle check
  of the acceptance itself takes 9 ms.
  - **Merged: losing candidates are refused before their polish.** Before polishing, a
    candidate is checked against what the acceptance needs: no lost connection or critical
    connection (connectivity alone), and no extra failed net (`lns::can_accept`, through
    `route_prepared_if`). The polish changes neither, so the check is exact. Results are
    identical (21 ci records, both BGA boards); `bga_256_4l` takes 686 s instead of
    737–758 s, `bga_484_6l` 3715 s instead of 4332 s.
  - **Not merged: crossover between the orders.** Where no order is accepted, each net's
    copper is taken from one of the orders, the copper sets that clear each other (exact
    hull predicates) are packed, and the mix that routes the most nets is kept.
    Measured on the 190 refused lattice windows of `bga_256_4l`: in 34 windows the mix
    routes one more net than the better order, but only in 3 does it route every net of
    the window. In the other 31 the window's open net, or another, stays open, so the
    acceptance would still refuse. That is too little for the finishing path a mixed
    candidate needs (its own polish, stats and gate).
- **The last open connection of `bga_256_4l` could not be routed under the rules of the
  time** (since closed by the exposed-pad via repair, [above](#large-boards-and-exposed-pads-maintainers-decisions)).
  Both pipelines leave GND to U4's exposed pad (a QFN beside the BGA) open. The pad may only
  be left along an axis through its centre (INV-ROUTE-2), which runs into the pin rows
  on every side, and via-in-pad is opt-in (`--allow-via-in-pad`). A 45° exit through
  the pad's corner (a hand-routing habit, but outside INV-ROUTE-2) does not fit either:
  the 2.2 mm pad's diagonal passes 0.088 mm from the corner pins, where a track needs
  half its width plus 0.2 mm. So 99.7 % is the
  ceiling for both cores here, and topo can win the record only on equal completion,
  under strict dominance.

### KiCad 10 DRC

`kicad-cli pcb drc` (KiCad 10.0.8, error severity) reports no violation and no unconnected
item on 24 boards routed with the default core and the pipeline guard: the three ci boards
and every fixture, each in fixed placement and with nudging, each with its `testdata/rules`
file and `--strict-rules`. Earlier versions of the topological core alone were checked on
the same 24 boards and on the 21 ci bench records, with the same result.

The required `kicad10` CI lane routes every fixture with both cores (the default and
`--core lattice`) and checks both (`make e2e kicad10-drc`, `CORE=lattice` for the
lattice).

## Where the topological core stands

- **Sound.** The core introduces no DRC violation and no acid trap on any benchmark board
  or in the `topo_never_introduces_violations` property test (1000-case stress run green).
  KiCad 10 agrees on every routed fixture. The output is deterministic and independent of
  the thread count.
- **Default, and never worse.** With the two best-of levels, `--core topo` is no worse
  than `--core lattice` on any count of any ci record or of `mixed_8l` and
  `qfn_dense_2l`. It is better on six: the small-fixture records, 39.5 % shorter. On both
  BGA boards it completes more (16 → 1 and 2 → 1 open) with 17.1 % and 2.3 % more copper,
  the completion-first trade the maintainers decided. Its runtime on the ci records at seed 1 is up
  to 7× the lattice's (`demo_2layer`, with the third pipeline; 3.2× before the second
  pipeline, 5.5× before the third). On the dense suite it is 1.7–7.3× (the lattice
  measured under load; `bga_256_4l` 758 s against 103 s), and it completes more on both
  BGA boards through the topological windows.
- **Better on every count in total.** The topological pipeline's candidates, summed
  over the 189 records of ci seeds 1–9, against the lattice pipeline's:

  | count | topo | lattice |
  |---|---|---|
  | copper | 38623.1 mm | 39393.7 mm (−1.96 %) |
  | vias | 1552 | 1590 |
  | slivers | 34 | 45 |
  | right angles | 7 | 20 |
  | via jogs | 323 | 372 |
  | near-pad bends | 58 | 85 |
  | s-jogs | 375 | 428 |
  | self-overlaps | 4509 | 4535 |

  Each candidate is counted as the guard returns it (after its refinement, crossover,
  weighted choice or routing on the lattice's placement), else as the first candidate.
  Refined and crossed candidates hold some of the lattice's copper. With every decision
  below, topo is returned on 184 of the 189 records; the 5 others are ties, where a
  refinement ends with the lattice's own copper.

  Before those decisions the guard kept 170 of the 189 records. Of the 19 it loses:
  - 14 lose on two or more counts at once, and are trades under strict dominance;
  - 4 lose on length alone;
  - 1 loses on via jogs alone.

  18 of the 19 are better than the lattice on some other count (length, vias or a defect
  count). Only one is worse wherever the two differ: 2.1 mm longer with 2 more via jogs.
  6 of the 19 have the lower weighted quality cost. Winning them under strict dominance
  means improving the worse count without giving up the better one.

  **Weighted cost decides trades (decided).** The maintainers chose the weighted cost for
  these trades. The strict chain runs first and unchanged; only then does the cheapest
  candidate seen (either pipeline's first result, the reseeded and repriced pipelines,
  the closure and crossover results) win if `cost_wins`. Over ci seeds 1–9 topo is
  returned on 170 → 179 of 189 records (9 by weighted cost, none at seed 1, so the ci
  bench baseline is unchanged). The returned copper changes by +1.8 mm, −8 vias,
  +2 slivers, +1 right angle, −5 via jogs, +9 s-jogs, +2 self-overlaps: 34.2 mm less
  weighted cost. S-jogs and self-overlaps are not in that cost, so they may grow.

  Refinements that lose under the strict rule (each pipeline's re-route and graft
  refinements) are offered too: topo returned 179 → 182, and the returned copper changes
  by −6.0 mm, −2 vias, −3 slivers, −1 right angle, −2 via jogs, −2 s-jogs and
  −2 self-overlaps (−26.0 mm weighted cost). In 5 of the 7 remaining losses some refinement
  ties the lattice exactly (the graft or closure ends with the lattice's own copper), so
  neither core found a better routing there. Tried and not merged: a weighted fallback
  inside the partition crossover (the cheapest mix by weighted cost where no mix wins
  under the strict rule) left all 189 records unchanged. A fourth pipeline with vias at
  twice the price (under the weighted rule) won no more records; two records it already
  won got cheaper (−6.8 mm, −2 vias) for 24 % more runtime over seeds 1–9.

  **Topo on the lattice's placement, last.** On a nudged small board where every
  candidate still loses, the topological core routes the lattice pipeline's own nudged
  placement (engine `on_lattice_placement`). Sharing a placement lets the graft and
  crossover refinements mix both routings. A strict win at this stage is kept only if it
  costs no more than the cheapest weighted candidate. Over ci seeds 1–9: topo returned
  182 → 184 (both real losses, seed 4 `ci-s2-medium` and seed 5 `demo_2layer`, now
  win), returned copper −8.3 mm, +1 via, −3 via jogs, −1 near-pad bend, +2 s-jogs,
  −2 self-overlaps (−12.3 mm weighted cost), +7 % runtime. Taking every strict win at
  this stage instead also won 184 but cost 13.3 mm more weighted cost. The 5 remaining
  losses are ties: a refinement ends with the lattice's own copper. Tried and not
  merged: the refinement's re-routes (twice the LNS budget, neighbourhoods around each
  via and defect) on the lattice's own result for those records found no strict
  improvement on any of them, so the lattice pipeline's LNS had already converged there.
- **Completion against copper (decided).** On `bga_256_4l` topo's own pipeline
  completed more connections with much more copper (eight more and 21.1 % more copper at
  the single window budget; four more and 23.9 % more when the cap was decided). The
  maintainers chose completion before length within a cap: a more complete topological
  result wins the guard with no more rule issues and at most 10 % more copper.
  `bga_256_4l` still returns the lattice pipeline's result (with the doubled window
  budget it leaves 1 open against topo's own 2); no ci record changes today (elsewhere both
  cores complete the same, or the lattice completes more). Trades at
  equal completion go by weighted cost once the strict refinements lose (below). Before the straightening fix (see
  below), `bga_256_4l` had 8 open connections against the lattice's 12. Topo's own
  copper was 1619.0 mm against the lattice's 1396.5 mm, 15.9 % more; the cap allowed
  1536.2 mm. Topo routes the un-nudged placement (its nudged candidates leave 26–32 nets
  open), and the lattice routes the nudged one (123 parts moved). The refinement's
  re-routes reached 1602.1 mm. After the fix it is 6 open against 16, at +20.9 %.

  Tried and not merged: a refinement for a more complete candidate that holds its
  failed-net count and aims at the capped wirelength, with twice the refinement budget.
  It reaches 1586.5 mm, still 50 mm over the cap, with nothing won. The rest of the gap
  comes from the placement, which re-routes cannot close.

  Two placement experiments were tried and not merged (after the straightening fix,
  where topo leaves 6 connections open against 16):
  - Topo on the lattice's placement: the lattice's final nudged board was written and
    routed again from scratch with placement fixed (`ferroute route --ripup-all`). There
    topo leaves 12 connections open against the lattice's 10, with 1298.4 against
    1262.4 mm. The measurement does not carry over to the bench: the command reads the
    board's `.kicad_pro` and its own defaults. On the original, un-nudged board the same
    command leaves 3 connections open with the lattice and 17 with topo, while in the
    bench topo leads there. Routed in-process instead (the engine runs topo's own
    pipeline, placement fixed, on the lattice pipeline's final board), topo leaves 16
    connections open at 1432.7 mm with 396 vias, against the lattice's 16 at 1350.8 mm
    with 392. The lattice's placement suits the lattice: topo gains no completion
    there, and its copper is 6.1 % longer.
  - A gentler nudge for topo's own pipeline (the placement's displacement weight raised).
    At 4× every candidate still moves all 123 parts, and the un-nudged one wins as before.
    At 16× the first candidate moves nothing (16 nets open before windows), and the later
    rounds move 67–68 parts and leave 25–29 nets open. In the bench, topo's completion on
    this board collapses as soon as parts move.
- **Topo's own copper still loses often.** Most records keep the lattice result: topo's
  own copper is shorter or uses fewer vias, but has a few more via jogs, right angles,
  near-pad bends or self-overlaps. Removing those is the way to more records where topo
  wins outright (next steps). Over ci seeds 1–9 topo's own copper is now 0.2 % shorter
  than the lattice's in total (39368.4 against 39433.0 mm) with 8 % fewer vias (1503
  against 1633), fewer slivers, via jogs and near-pad bends, but more right angles
  (24 against 17) and s-jogs (453 against 419). On the nudged ci boards it trades the
  other way from the lattice: 4–7 fewer vias for 2–8 % more copper, which the guard,
  needing no worse on every count, never accepts (sketch detours, next steps).
- **`qfn_dense_2l`: two maintainer decisions settled what the rules left open.** The
  nudger used to move the 32 resistors onto the 0.1 mm placement grid on both axes, which
  left them 0.05 mm off the QFN pad axes, which sit at .25 and .75 mm. INV-ROUTE-2 puts
  both pad-edge crossings on the pad axes, so each of these connections needed a jog
  between its pads. The pads are 0.565 mm apart and the neighbouring nets 0.5 mm away. In
  that room, every octilinear shape that absorbs an offset narrower than the trace cost
  at least two defect counts:

  | shape | used by | defect counts |
  |---|---|---|
  | straight 45° step | topo, 31 nets | one s-jog and one self-overlap (its two legs overlap) |
  | V | lattice, at nearly all of its 18 right angles | two s-jogs and a right angle |
  | trapezoid | neither | two s-jogs and about 0.1 mm of copper |

  Neither result was no worse on every count. The maintainers decided:
  - **Count once** (`router::topology::audit`): a sub-width step already counted as an
    s-jog is no longer also a self-overlap (the oracle's `quality` report already counted
    it once). Alone, this lets topo's own copper win the guard: 532.0 against 546.8 mm,
    34 vias each, counts `[4, 0, 17, 5, 37, 6]` against `[4, 0, 23, 6, 38, 7]` (slivers,
    right angles, via jogs, near-pad bends, s-jogs, self-overlaps). Over ci seeds 1–9 the
    guard keeps 164 → 167 records; returned copper −1.1 mm, −2 vias, −2 right angles,
    −2 via jogs, −2 s-jogs (5 records better, 2 trades: `bus_match` at seed 1 +3.9 mm for
    one s-jog fewer and one via jog more).
  - **Per-axis grid** (INV-PLACE-3): a move along one axis snaps only that axis; the
    other keeps its original, possibly off-grid, value (`ferroute_place::lands_on_grid`).
    With both decisions the lattice pipeline's kept-lines placement (below) wins its
    pipeline and beats topo's own copper there (541.0 mm, more via jogs and near-pad
    bends): returned copper 546.8 → 532.2 mm at 34 vias, counts `[6, 1, 23, 5, 24, 6]`
    (s-jogs 38 → 24, 2 more slivers, one right angle). The nudger still breaks some lines
    by moving parts across their run, so the kept-lines candidate stays. Over ci seeds
    1–9 only the three synthetic boards change (the fixtures' parts are on the grid):
    +0.12 % copper, −27 vias, −13 via jogs, −4 near-pad bends, +4 s-jogs, +1 right angle;
    the guard keeps 167 → 164. The grid rule leaves boards whose parts all sit on the
    grid (`bga_256_4l`, `bga_484_6l`) unchanged.

  History: before the decisions, topo's step was shorter and had no right angle, and the
  lattice's mix had fewer overlaps. The three ways to let topo win were a self-overlap
  metric that does not count a step the s-jog count already counts (now merged), a
  placement rule that keeps facing pads aligned (the per-axis grid and the kept-lines
  candidate), and a flip rule that weighs the counts together (not taken).

  **Merged: a placement that keeps such lines competes.** A two-pad net whose pads are
  in line in the input breaks its line if a move leaves them offset across their run by
  more than nothing and less than one track pitch. Where the best nudged placement breaks
  any line (`ferroute_place::broken_lines`), the engine nudges once more with a 4 mm wire
  charge per broken line (`PlaceConfig::keep_lines`), routes that placement, and ranks it
  against the others like any candidate, in both pipelines.
  - On `qfn_dense_2l` the lattice pipeline takes it: 557.1 → 546.8 mm, right angles 18 → 0,
    near-pad bends 33 → 6, self-overlaps 26 → 8, quality cost −10.7 %; via jogs 19 → 23,
    s-jogs 35 → 38. Runtime 12 → 20 s.
  - Topo's own pipeline keeps its earlier placement (the kept-lines placement leaves a
    connection open there); its 532.0 mm lost the guard until the count-once decision.
  - ci seeds 1–9 and `mixed_8l` are unchanged: no line breaks there. On `bga_256_4l` the
    candidate is tried and refused (31 nets open before the windows), and the result is
    unchanged.

  Tried first and not merged: the same charge in every nudge. A two-pad net whose pads
  are offset across their run by more than nothing and less than one track pitch is
  charged 4 mm of wire (`ferroute-place`), so the 32 resistors stay in line with their
  pins.
  - On `qfn_dense_2l` the returned copper improves: 557.1 → 546.8 mm, right angles
    18 → 0, near-pad bends 33 → 6, self-overlaps 26 → 8, quality cost −10.7 %. Via jogs
    rise 19 → 23 and s-jogs 35 → 38. Topo's own copper then ends level with the
    lattice's (545.7 against 546.8 mm) and loses by one or two of each count.
  - Over ci seeds 1–9 it improves every defect count, at 0.11 % more copper.
  - But the dense boards lose their nudged placements. `mixed_8l` returns the un-nudged
    one (5165.4 mm against 4133.4 mm), and `bga_256_4l` leaves 2 connections open
    instead of 1, at 1740.5 mm with no part moved.
  - Charging only nets whose pads are in line in the input keeps the `qfn_dense_2l` gain
    and leaves ci seeds 1–9 unchanged. Still, `bga_256_4l` returns the same worse result,
    and `mixed_8l` ends at 4154.2 mm with 19 more vias.

  The nudged placements of the dense boards are chaotic under any change to the cost,
  hence the extra candidate instead. Restoring the broken lines of the best placement
  alone (moving those parts back) gives back the un-nudged placement on `qfn_dense_2l`,
  where every nudged resistor broke its line. A grid rule per axis would keep the line
  without a cost term: a part moved along its run keeps its off-grid coordinate across
  the run. The maintainers took that rule (above).
- **Typical outcome of a round.** On the ci boards, about 55–70 % of the sketched
  connections are realised in the first round, and further rounds recover part of the
  rest. Nets still open after three rounds are routed whole by the lattice. On
  `bga_256_4l` the first round realises a fifth to two fifths of its sketch. Most misses
  are wires that do not fit their channel.

## Next steps (task #25)

The default is flipped. What follows makes topo's own copper win more records outright,
and makes it cheaper.

- **Neighbourhood re-routes (LNS).** Topo's copper now gets the same coordinated
  re-routes as the lattice's (`lns::improve`, after the lattice fallback): a few nets
  around a detour or defect are ripped up and re-routed by the lattice, each net wholly,
  and the result is kept only if no LNS figure gets worse and the oracle gate passes.
  LNS also re-audits the s-jog, self-overlap and self-loop counts of the copper it
  returns (both cores; before, they described the copper LNS started from). Over ci
  seeds 1–9 topo's own copper got 0.9 % shorter (39746.5 → 39385.1 mm), with 1564 → 1527
  vias, 53 → 29 right angles, 424 → 369 via jogs, 82 → 70 near-pad bends and 35 → 32
  slivers. The guard keeps topo on 100 of the 189 records instead of 98:
  `bus_match-fixed` on four seeds (194.6 against the lattice's 195.1 mm; LNS re-routes the
  GND tree without the via hop beside R3), `ci-s4-medium` and `demo_dru-fixed` on one each.
  It loses `copper_logo-fixed` on four seeds, where nothing changed but the count: topo's
  router call leaves one net open there, the engine's window re-route closes it with an
  s-jog, and the old count never saw it (realisation, below). The default-seed ci bench
  is unchanged, and so
  are the dense records measured (`qfn_dense_2l`, `mixed_8l`, `bga_256_4l`; `bga_484_6l`
  was not re-run). The pass costs 6.9 → 8.2 s on `qfn_dense_2l` and 107 → 122 s on
  `mixed_8l`; `bga_256_4l` took 521 and 515 s. Tried and not merged:
  - counting s-jogs, self-overlaps and self-loops in the LNS acceptance. For both cores
    the guard kept 99 records and the lattice pipeline got 62 mm longer, with more right
    angles and via jogs; the lattice's corridor repair (`lns_repairs_a_badly_ordered_corridor`)
    needs two s-jogs to pass a keep-out gap off its pads' axis. For topo's LNS alone it
    kept 100 records, but topo's copper ended 133 mm longer with 9 more vias and 5 more
    right angles;
  - accepting a re-route when the weighted quality cost (length + 4 mm per via + 2 mm
    per defect) falls, so that topo can spend its spare vias on length. Measured before
    the count refresh, the guard kept 100 records against 102 with the Pareto rule: topo's
    copper had 36 fewer vias and 31 mm less length, but more near-pad bends (81 against
    70) and slivers (35 against 32), and single records gained a right angle;
  - other sketch net orders (before LNS, against 98 records). Longest nets first kept 73
    records, nets with more islands first 91, and choosing the better of the three orders
    per record would keep 99. The
    order changes `bus_match` a lot (fixed: 216.3 mm today, 199.5 mm longest first,
    195.2 mm with more islands first), but not the totals.
- **A larger LNS budget on small boards (both cores).** Boards with at most 100
  connections get five times the LNS rounds and patience (60 neighbourhoods, stop after
  15 in a row without a gain; `LnsConfig::budget`). Every neighbourhood costs a
  whole-board legality build and oracle check, which is cheap on a small board; larger
  boards keep 12 rounds and a patience of 3, so the dense suite is unchanged
  (`qfn_dense_2l`, 138 connections, gives the same result). Over ci seeds 1–9 the
  returned copper got 0.6 % shorter (39047.1 → 38799.9 mm), with 1644 → 1631 vias,
  54 → 45 slivers, 22 → 16 right angles, 407 → 377 via jogs, 96 → 83 near-pad bends and
  402 → 399 s-jogs. Both pipelines gain: the lattice's 0.7 % (39702.4 → 39433.0 mm,
  right angles 24 → 17, via jogs 415 → 380), topo's own 0.04 % with 24 fewer vias,
  5 fewer right angles and 33 fewer via jogs. Because the lattice gains as much, the
  guard keeps topo on 98 records instead of 100. On the default-seed ci bench,
  `ci-s2-medium` went from 347.2 mm and 15 vias to 339.0 mm and 12, `demo_2layer` from
  321.7 to 311.5 mm and `demo_dru-fixed` from 350.3 mm and 8 vias to 339.2 mm and 7. The ci
  records take up to 3× as long (`ci-s2-medium` 2.7 → 6.8 s; the baseline was updated),
  the router's test suite 1.8× (823 → 1497 s) and the 1000-case `topo_never` stress run
  2.6× (1259 → 3253 s; green). Tried and not merged:
  - the same budget on every board: on `bga_256_4l` completion fell from 96.8 to 96.2 %
    (515 → 670 s), and `qfn_dense_2l` took 8.2 → 29.4 s and `mixed_8l` 122 → 330 s for
    at most 0.2 % less copper;
  - the larger budget for topo's LNS only: the guard kept 104 records (105 at 30 failures
    and 120 rounds), but the returned copper got only 0.15 % shorter;
  - three times the budget instead of five: about 70 % of the gain (returned copper
    38872.9 mm) for about 70 % of the time.
- **Refinement toward the lattice's counts.** A clean topological result that loses
  the guard gets LNS re-routes toward the lattice pipeline's counts, and is then finished
  again and re-checked (see [Best-of](#best-of)). The refinement has twice the LNS rounds
  and patience of the pipeline's own LNS (`REFINE_BUDGET`). Besides the pipeline LNS's
  neighbourhoods (around detours, quality defects and failed nets) it re-routes around
  each via and each s-jog and self-overlap (`topology::defect_spots`). Those are counts
  topo often has more of. Over ci seeds 1–9 the guard keeps topo on 121 of the 189
  records instead of 98, and loses none it kept: `ci-s2-small` on six seeds,
  `ci-s2-medium` and `demo_dru-fixed` on five each, `copper_logo-fixed` on three,
  `ci-s4-medium` on two, and `bus_match` and `demo_dru` on one each. They are close
  calls that topo's spare counts pay for. On `demo_dru-fixed` (seed 2) topo's own
  result was 349.1 mm with 6 vias against the lattice's 341.5 mm with 7. The refinement
  spends the spare via and ends at 338.6 mm with 7 vias and 4 via jogs instead of 5. On
  `copper_logo-fixed`, which lost on all nine seeds, a re-route around topo's s-jogs
  ends at 332.3 mm with no s-jog, against the lattice's 340.4 mm. The returned copper
  over the nine seeds:

  | count | before | own budget | twice the budget | and via/defect neighbourhoods |
  |---|---|---|---|---|
  | records the guard keeps topo | 98 | 109 | 114 | 121 |
  | wirelength (mm) | 38710.2 | 38691.6 | 38685.4 | 38649.9 |
  | vias | 1622 | 1618 | 1609 | 1607 |
  | slivers | 42 | 42 | 41 | 41 |
  | right angles | 18 | 17 | 17 | 14 |
  | via jogs | 376 | 372 | 370 | 369 |
  | near-pad bends | 85 | 80 | 77 | 73 |
  | s-jogs | 406 | 401 | 396 | 396 |
  | self-overlaps (with the inputs') | 4570 | 4566 | 4560 | 4555 |

  Three and five times the budget (without the new neighbourhoods) win the same records
  as twice: the rounds run out of untried neighbourhoods, not of budget. Neighbourhoods
  of up to six nets instead of four (at three times the budget) win 15 records, not the
  same ones. With the via and defect neighbourhoods, one record that twice the budget
  won (`ci-s2-medium`, seed 7) is lost again: the rounds visit other neighbourhoods.

  On the default-seed ci bench `ci-s4-medium` went from 410.9 mm and 11 vias to 410.4 mm
  and 11, and with the via and defect neighbourhoods to 410.7 mm and 10 (the baseline was
  updated each time). With `ferroute route`'s defaults, `ci-s2-medium` with nudging went from
  338.1 mm and 14 vias to 336.9 mm and 10, and `ci-s2-small` in fixed placement from
  193.82 to 193.77 mm. The outputs of `--core lattice` are byte-identical on every
  fixture and ci board in both modes. The refinement runs only where topo loses, and the
  pipelines still run side by side. With the pipeline's own budget the ci bench at seed 1
  took 45.2 → 51.0 s (`copper_logo-fixed`, where the refinement finds nothing that wins,
  2.0 → 3.3 s). Twice the budget costs no more, within noise (115.0 against 115.7 s, run
  side by side on a loaded machine), and the via and defect neighbourhoods 4 % (63.4 →
  66.0 s, side by side). On the dense suite the refinement runs on every
  board, because topo loses all four, and wins none. Topo's own results and the records
  are unchanged. With the pipeline's own budget it costs 6 % on `qfn_dense_2l`
  (9.3 → 9.9 s) and `mixed_8l` (151.0 → 160.2 s) and 3 % on `bga_256_4l`
  (426.6 → 438.3 s). Twice the budget adds 1.5 % on `mixed_8l` and nothing measurable on
  `bga_256_4l` (673.7 against 673.5 s). The via and defect neighbourhoods add 4.6 % on
  `qfn_dense_2l` and 6.5 % on `mixed_8l`, and nothing measurable on `bga_256_4l` (751.6
  against 776.5 s; all side by side on a loaded machine). `bga_484_6l` was not re-run.

  Tried and not merged: running the lattice pipeline first and refining every pass's
  candidate toward it before the passes are compared. It turned the same 11 records into
  wins with the same returned copper, but the two pipelines no longer ran side by side,
  and the ci bench at seed 1 took 70.5 s instead of 45.2 s.
- **Grafting the lattice's copper.** Where the refinement does not win and both pipelines
  routed the same placement, the candidate is refined a second time from the start, with
  the lattice pipeline's candidate as a donor (`lns::graft`). A neighbourhood whose
  re-routes are all refused takes the lattice's copper for its nets if that is closer to
  the lattice's counts and passes the oracle gate. Over ci seeds 1–9 the guard keeps topo
  on 130 records instead of 121 and loses none it kept: `copper_logo-fixed` on five more
  seeds (now eight of nine), and `ci-s4-medium` (seed 2), `copper_logo` (5),
  `ci-s2-medium` (7) and `ci-s2-small` (8). Most are close: on `copper_logo-fixed` the
  result is the lattice's copper with a few of topo's nets, 0.3–0.4 mm shorter at equal
  counts (1.5 mm and a via jog and an s-jog fewer at seed 7). Three are real hybrids:
  `ci-s2-medium` at seed 7 ends 2.6 mm shorter than the lattice with two near-pad
  bends, two s-jogs and two self-overlaps fewer; `ci-s4-medium` at seed 2 has four
  near-pad bends, an s-jog and two self-overlaps fewer; `ci-s2-small` at seed 8 has a
  via and two via jogs fewer. The returned copper over the nine seeds went from
  38649.9 to 38643.4 mm, with one via, three via jogs, six near-pad bends, four s-jogs
  and four self-overlaps fewer, and no count higher. It costs 10 % CPU over the nine
  seeds (the second refinement runs on every record topo still loses on the same
  placement). The ci bench at seed 1, run back to back under load, took 79.7 → 93.5 s
  (`copper_logo-fixed` 4.7 → 7.9 s, now a win). It runs only on boards the LNS counts as small (at most 100 connections,
  `LnsConfig::small_board`; every ci record is): on `qfn_dense_2l` (138 connections) it
  cost half the record's runtime again (26.9 → 40.6 s) and won nothing. On `mixed_8l` and
  `bga_256_4l` the two pipelines route different placements, so it never ran (results and
  runtimes unchanged). The outputs of `--core lattice` are byte-identical on every
  fixture and ci board in both modes, and so are the lattice sides of all 189 guard
  records.

  Tried and not merged, over the same nine seeds:
  - grafting inside the first refinement (after each refused re-route): 130 records,
    but the returned copper got 15.9 mm longer. A graft accepted early locks a
    neighbourhood the re-routes would have shortened (`copper_logo-fixed` ended at
    340 mm instead of 332 mm);
  - grafting before re-routing (each neighbourhood first tries the lattice's copper):
    128 records, 14.9 mm longer;
  - a second refinement that only grafts (no re-routes): 128 records at no measurable
    cost, but only 2.6 mm shorter and no count lower; starting it from the first
    refinement's result: 126 records;
  - the second refinement started from the first one's result, with re-routes and
    grafts: 128 records, 6.6 mm shorter, but fewer count gains (one via jog and
    four near-pad bends fewer instead of three and six, no via fewer);
  - the pipeline's own LNS budget instead of twice that for the second refinement:
    126 records, 1.2 mm shorter, 1.7 % less CPU;
  - after the second refinement's rounds, a sweep grafting the lattice's copper net by
    net (a neighbourhood's other nets can make its graft fail): 131 records, 0.7 mm, a
    right angle and a self-overlap better than 130;
  - steering the lattice re-routes' via price toward the count topo has to spare (twice
    the price where topo has more vias and is no longer, half where it is longer with no
    more vias): 119 records, 20.6 mm longer;
  - where the two pipelines nudged to different placements (12 of the lost records), a
    third pipeline routing the lattice's placement with the topological core, refined
    and grafted like the others: its own copper was 3–36 mm longer than the lattice's on
    all twelve, and three won after the refinements, together 1.5 mm and two via jogs
    better, for a whole extra pipeline run. The other 30 nudged records topo loses end
    either on the same placement in both pipelines, where the graft already runs, or
    with the lattice's placement un-nudged.
- **A second topological pipeline (algorithm portfolio).** Topo's own result swings with
  the seed. Where the guard and both refinements lose on a small board, the engine runs topo's
  pipeline once more from a derived seed and keeps it if it wins, as it stands or after
  the same two refinements (`reseed`, `refine`). Over ci seeds 1–9 the guard keeps topo
  on 142 records instead of 130 and loses none it kept: 4 win as they stand and 8 after
  a refinement (`demo_2layer` seeds 4, 7, 9, `demo_2layer-fixed` 4, `demo_dru-fixed` 1,
  `bus_match` 2, 6, `bus_match-fixed` 2, 5, `copper_logo` 2, `ci-s4-medium` 5, 8). The
  returned copper is 23.3 mm shorter with 10 vias, 2 slivers, 3 right angles, 9 via
  jogs, 2 near-pad bends, 8 s-jogs and 4 self-overlaps fewer, no count higher. It costs
  35 % CPU over the nine seeds (run side by side with the old binary): the extra
  pipeline runs on each small record topo still loses (59 of 189). The ci bench at
  seed 1 on an idle machine took 62.2 → 90.0 s (`ci-s2-medium` 6.9 → 13.0 s,
  `demo_dru-fixed` 5.5 → 11.1 s, now a win). Dense boards (more
  than 100 connections) never run it, and `--core lattice` is unchanged. Tried before
  settling on it: running the second pipeline on every record and keeping the better of
  two winners — the same 142 records and returned copper for 56 % CPU (measured under
  load); two more refinements of the first pipeline's candidate with salted LNS seeds
  instead — 133 records, 5 mm shorter, 42 % CPU; a third pipeline from another derived
  seed where the second also loses — 149 records, but the returned copper only 9.0 mm
  shorter with a sliver, two via jogs, two s-jogs and two self-overlaps fewer, for 28 %
  more CPU again (the records it wins were already close).
- **Past a tie, and grafts widened by their conflicts.** Two of the remaining losses
  were ties: the refinement stopped as soon as topo's candidate was within the lattice's
  counts, which the guard does not keep, and a graft of the lattice's copper for a
  neighbourhood was refused whenever that copper ran where topo has other nets' copper
  (on `bus_match-fixed` topo's D1_P and D1_N take B.Cu with two vias and wall off GND,
  6.5 mm longer; every neighbourhood holding GND lacked D1_N). Now the refinements go on
  past a tie under the strict rule (`lns::improve_toward`), and a last refinement on the
  same placement, after both pipelines lost, grafts only: a refused graft is widened by
  the nets whose copper the lattice's copper comes within clearance of (exact hull
  predicates), up to three times and twelve nets (`lns::graft_toward`, an ejection
  chain). Over ci seeds 1–9 the guard keeps 157 records instead of 142 and loses none;
  36 records changed, none worse on any count. The returned copper is 29.4 mm shorter
  with 2 vias, 2 slivers, a right angle, 5 via jogs and 4 s-jogs fewer, no count higher,
  for about 8 % more CPU (the ci bench at seed 1: 91.0 → 99.5 s). Most of the new wins are close (the lattice's copper with a
  few of topo's nets, 0.1–1.1 mm shorter at equal counts); `bus_match` with nudging at
  seed 1 is 181.1 mm against 185.3 mm with a via jog fewer. The lattice sides of all
  189 records are unchanged, and the dense boards never run either step. Tried: the
  widened grafts inside the second refinement instead of last — 157 records, but the
  returned copper 10.8 mm longer with 3 more s-jogs (an early, close win pre-empts the
  second pipeline's better one: `demo_2layer` at seed 4 314.7 mm instead of 303.1 mm);
  `bus_match-fixed` still ends in a tie (the widened graft reaches the lattice's copper,
  and nothing beats it).
- **A third pipeline with cheaper vias.** Most remaining losses are trades: topo's
  copper detours round another net's wire where the lattice changes layer, so it has
  fewer vias but more length. A third seed was tried earlier and won little, because
  another seed explores the same trade-off. Diversity in the cost function does better.
  Where both topological pipelines lose on a small board, a third runs from the second's
  seed with the via price halved (engine `reprice`, `REPRICE_VIAS`). It gets the same
  guard and refinement, and runs before the widened grafts.

  Over ci seeds 1–9 the guard keeps 164 records instead of 157. Seven records change and
  none is worse on any count. The returned copper is 13.3 mm shorter, with 2 vias, 2
  slivers, a right angle, a via jog, a near-pad bend, 11 s-jogs and 6 self-overlaps
  fewer. `bus_match-fixed`, a tie until now, wins on seeds 1, 3 and 9 (194.6 against
  195.1 mm).

  It costs 26 % more CPU on the ci bench at seed 1 (192 → 242 s user time). Records
  where it runs take up to 7× the lattice's runtime (`demo_2layer`: 4.8 s for the
  lattice, 33.2 s for topo). All timings were measured under load.

  Tried and not merged: the via price doubled instead (one record more than without a
  third pipeline), and both as third and fourth pipelines (one record more than half
  price alone, for another pipeline's time).
- **Partition crossover, last.** Where every refinement loses and both candidates share
  a placement, the first topological candidate is crossed with the lattice's (engine
  `Refinement::Cross`, `lns::cross_toward`). This is the partition crossover of genetic
  algorithms (Whitley's GPX for the travelling salesman).

  How it works:
  - A net whose copper differs may take the lattice's copper if every net that copper
    comes within clearance of does too, and every net whose lattice copper comes within
    clearance of the net's topological copper. Nets linked this way form parts.
  - Within a part of at most 12 nets, every set closed under that rule is a legal choice.
    A larger part is taken whole or not at all.
  - Every count but connectivity belongs to one net, so a mix's figures are the sum of
    each net's change, measured once per net. Dominated choices are dropped, and up to
    2²⁰ mixes are enumerated.
  - The cheapest mix that beats the lattice under the strict rule is measured whole,
    gated by the oracle and finished again.

  Results over ci seeds 1–9, all from 16 crossovers on fixed or shared placements:
  - The guard keeps 164 → 170 records.
  - The returned copper is 3.1 mm shorter, with 2 vias fewer, and a right angle, a via
    jog, a near-pad bend, an s-jog and 2 self-overlaps fewer. No record is worse on any
    count.
  - Taking only whole parts kept 169 records, 6.5 mm shorter with the same vias. On
    `ci-s4-medium` at seed 5 it took 5.1 mm, where the finer mix takes 2 vias.
  - The step runs only where the record was lost. It costs a few measurements and one
    finishing pass, within the run-to-run noise of the ci bench.

  Most crossovers have one to three parts: the copper that differs sits in one congested
  region. On `demo_2layer-fixed` at seed 2, all eight differing nets are one part, so
  there is nothing to mix.

  Tried and not merged: also crossing the widened-graft result and the second and third
  pipelines' candidates. That gave the same 169 records.
- **Tried and not merged: topological LNS re-routes.** LNS neighbourhoods are re-routed
  only by the lattice, or grafted. As in the windows, a neighbourhood that no lattice
  order improves got one topological re-route (`lns::replan_topo`, same acceptance),
  wherever the guard turns on topological windows. Measured over ci seeds 1–9, against
  164 records kept, 38623.9 mm and 1562 vias in the returned copper:

  | variant | records kept | copper | vias | slivers | via jogs | near-pad bends | s-jogs | CPU |
  |---|---|---|---|---|---|---|---|---|
  | every LNS call | 167 | −87.8 mm | −19 | −9 | −18 | −15 | **+27** | 2.8× |
  | refinements only (`Accept::Toward`) | 171 | −22.5 mm | −1 | −5 | **+6** | −7 | −4 | 1.66× |
  | every call, ≤ 8 per call, no added s-jog | 164 | −58.0 mm | −3 | −7 | −8 | −9 | +1 | 1.87× |

  - **Every LNS call** makes the copper shorter and removes vias, but its s-jogs grow:
    the LNS acceptance does not count them. Every accepted re-route also resets the
    patience, so the LNS runs longer.
  - **Refinements only** keeps 7 more records. 16 of the changed records are worse on
    some count, each of them a trade.
  - **Capped**, with re-routes refused when they add an s-jog: the s-jogs stay level,
    but the gains shrink and no extra record is kept. 49 changed records are worse on
    some count.

  Neither clears the bar the merged refinements met: no record worse on any count, for a
  modest CPU cost.
- **Tried and not merged: pulling routed copper taut.** The idea comes from rubber-band
  routing (Dai, SURF): keep a route's topology and pull its geometry taut.

  **How it worked.**
  - **Runs.** Each single-layer run of routed copper between anchors was the unit. Anchors
    are pads, vias, junctions and tracks with a T on them.
  - **Search.** Each run was searched again gridless (`topo::vis` over the
    clearance-grown octagon corners of the obstacles near it), against everything else
    (`topo::space`, exact).
  - **Fixed ends.** The end directions stay: pad stubs and the direction into a via or
    junction are kept.
  - **Acceptance.** A run was replaced only if the new path is shorter with no more bends,
    and adds none of these locally:
    - a self-overlap;
    - an avoidable pad bend (own pads grown by the near-pad zone);
    - an s-jog;
    - a bend at a via.

    The whole pass was kept only if no count got worse.

  **Results.**
  - **Slack.** On `demo_2layer` and the ci medium boards the routed runs are 13–16 %
    longer than straight octilinear lines between their ends.
  - **Per call.** The pass recovers only 0.05–0.5 % per router call. The rest is forced
    by obstacles, and `straighten`'s shortcuts already take the free slack.
  - **In every polish**, on ci seed 1: the returned copper is 2.8 mm shorter (−0.07 %),
    but with 3 more vias, a right angle and 3 via jogs more (other trajectories), and
    11 % more runtime.
  - **On the final result only.** Not sound: the result's pours are already refilled
    around its copper.
- **Where the s-jogs are.** Survey: every fixture and ci board was routed with fixed
  placement, 37 s-jogs in all.
  - **Position.** 36 of them lie within 3 mm of a pad, 23 within 1.5 mm, and only one
    lies within 3 mm of a via.
  - **Cause.** In the samples checked, two in-line pads are offset by 0.15–0.5 mm, less
    than a track pitch. Each pad is entered along its axis (INV-ROUTE-2), and a 0/45/90°
    path can bridge that offset only with a 45° step shorter than the s-jog limit, so the
    jog is forced.
  - **Lattice origin.** It already puts the most pad centres on rows
    (`choose_lattice`).

  So the remaining s-jogs come from the placement (`PlaceConfig::keep_lines` in nudging
  mode), not from the router.
- **Other theories tried and not merged** (ci seeds 1–9, against 130 records, 38643.4 mm,
  1606 vias in the returned copper):
  - constrained via minimisation (Hadlock/Pinter-style layer reassignment: a via is
    deleted by moving one side's copper to its other layer, geometry and length kept):
    on ci seed 1 none of about 24 000 candidates passed — 13 700 collide with other-net
    copper on the target layer, 5 800 strand a one-layer SMD pad, 3 800 vias have copper
    on one layer only (plane drops); on `demo_2layer` one of about 3 200. Both cores
    already change layer only where they must;
  - late-acceptance hill climbing (Burke and Bykov) in the LNS: a re-route is accepted
    when its scalar cost (wirelength + 4 mm per via + 2 mm per defect) is at most the
    current cost or the cost ten rounds back, and the best Pareto result is returned.
    102 records, the returned copper 93 mm longer with 28 more vias and more via jogs,
    s-jogs and self-overlaps; topo's own copper had 65 fewer vias but more of the other
    counts; 1.9× the CPU. Sideways moves lead the re-routes to states the Pareto rule of
    the guard cannot leave;
  - adaptive LNS (Ropke and Pisinger: roulette over the neighbourhood kinds, weights
    rewarded on acceptance): 129 records, 19 mm longer, 5 vias fewer, more right angles,
    via jogs and s-jogs; the lattice's own copper 7 mm longer; 10 % CPU. With five kinds
    and short runs the weights learn nothing the round-robin misses;
  - path relinking between the two pipelines' results on the same placement (the
    guard's winner takes the loser's copper neighbourhood by neighbourhood, grafts only,
    every count no worse and one better): 31 records improve (26 topo, 5 lattice), the
    returned copper 10.5 mm shorter with a near-pad bend and two s-jogs fewer, at no
    measurable CPU — too small a gain for another guard stage;
  - grafting whole coupled pairs (today a coupled pair keeps its copper in re-routes and
    grafts): never fires on ci. `diff_pair` always keeps topo, and the bench routes
    `bus_match` without pairs; its 6.5 mm loss in fixed placement is a plain GND net
    that topo's other copper blocks. Re-routing whole coupled pairs was tried too: a
    neighbourhood holding one net of a pair takes its partner, and a re-route counts
    only if the pair stays coupled. At ci seeds 1, 3 and 9 the returned copper is
    unchanged. At seed 1 `USB_D+/USB_D-` was re-routed 24 times, coupled every time,
    but no re-route was accepted.
- **Defects of topo's own copper.** On the ci boards topo's copper is often shorter or uses
  fewer vias but loses the guard on one or two counts:
  - via jogs: sketch via sites are triangle incentres and corners; a site on the line of
    the trace that reaches it, or on a pad axis for fan-outs, would fix the rest (see the
    straight-through entry below). Tried and not merged: dog-bone sites only along a
    pad's entry directions (a rectangular pad loses its four diagonal sites, which it can
    reach only with a 90° turn or a hairpin back past the pad). Over ci seeds 1–9 topo's
    own copper got 0.9 % shorter (39874.5 → 39517.0 mm, shorter than the lattice's), with
    25 fewer right angles and 19 fewer via jogs, but 36 more vias, 17 more near-pad bends
    (the other layer's wire bends right beside an axis via) and 29 more s-jogs. The guard
    kept topo on 76 records instead of 80, and the returned copper got 0.1 % longer.
    Ranking the diagonal sites after the axis ones instead gave 33 more near-pad bends and
    78 records. Joining a net's islands in Prim order (nearest terminal pair instead of
    nearest bounding box) was also worse: +0.3 % length and 33 more vias on seeds 2–9.
    Dog-bone sites ignore the hole clearance: they sit the via's radius plus the clearance
    from the pad, and are legalised with no net, so where the hole clearance exceeds the
    clearance plus the annular ring (`qfn_dense_2l`, the BGA boards; never on ci) the via
    hole is too close to the pad and every dog-bone is dropped. Topo's plane drops then
    reach triangle-centre sites with a bend beside the via (R1–R4 on `qfn_dense_2l`,
    where the lattice drops straight out along the pad axis). Tried and not merged:
    dog-bones that keep the hole clearance. On `qfn_dense_2l` topo's own copper gets
    shorter with far fewer via jogs (541.0 mm, via jogs 33, s-jogs 19, self-overlaps 14;
    with every dog-bone moved out: 529.5 mm, 16, 18, 7; with only the axis ones: 514.1 mm
    and 32 vias instead of 34, 6, 15, 2, against the lattice's 532.2 mm, 23, 24, 6), but
    it still loses the guard on right angles or near-pad bends, so the returned copper is
    unchanged. On `bga_256_4l` (fixed placement) topo's first round realises 345 of 372
    sketched connections instead of 170 of 319, but signal vias at the new sites beside
    the outer balls wall off the inner planes: pour splits start the repair loop, the run
    takes 7–10 min instead of 4, and both pipelines lose connections (topo's own 2–4 open
    instead of 1; the lattice's, whose windows use the topological fallback, 1–2 instead
    of 1, with 0.5–1.3 % more copper). Ranking the moved dog-bones after the triangle
    centres, or using them only for plane drops (no layer change), still lost on
    `bga_256_4l` (2 or 3 open, 9–11 min). The fix needs pour-aware via sites first (the
    via-pitch neck term of task #31);
  - right angles and near-pad bends at tight break-outs (a sub-width step at a
    break-out now slides clear of the pad: on `qfn_dense_2l` topo's near-pad bends fell
    from 36 to 5). Tried and not merged: a higher 90° bend price in the visibility
    search. At four times today's price, topo's own right angles on ci seeds 1–9 fell from
    53 to 32 and s-jogs by 21, but near-pad bends rose by 35 and the copper by 95 mm; the
    guard kept the same 98 records. At twice the price it kept 97;
  - self-overlaps: sub-width steps between two parallel runs of one net (on
    `qfn_dense_2l` these are forced, see above). Part of them come from the shared dejog
    pass, which admits segments down to half a trace width: it turns an s-jog into a
    sub-width step, which the audit then counts as a self-overlap (both cores). Refusing
    such shortcuts trades them back for s-jogs and right angles (see the break-out entry
    below); the chamfer pass makes the same shape when it cuts a right angle next to a
    ball's diagonal approach;
  - s-jogs: bumps around other nets' protruding pads (`mixed_8l`, above). Tried and not
    merged: an s-jog price in the visibility search (a leg shorter than `2(w + c)` between
    turns of opposite sense). On the ci bench topo's own copper got more s-jogs (57 → 61),
    right angles (12 → 15) and near-pad bends (13 → 16). The bumps are probably better
    straightened after realisation than priced during the search. On `demo_dru-fixed` topo
    loses the guard by one s-jog, and both of its s-jogs are forced by pad geometry: a
    dog-leg across a 1.095 mm offset between facing pads (any dog-leg under about
    1.13 mm counts), and a +3V3 diagonal from U1 that lies 0.12 mm off the line leaving
    the SOIC pad its minimum straight approach (INV-ROUTE-2 forbids absorbing the offset
    inside the pad, so the trace steps sideways mid-run). `demo_2layer-fixed` loses seeds
    2 and 5 the same way: +3V3 leaves C1-1 downwards and must shift 1.275 mm east onto a
    diagonal that keeps its clearance to a neighbouring wire. The shift is shorter than
    `2(w + c)` = 1.6 mm, so it costs an s-jog, a right angle or a near-pad bend whatever
    its shape.

  Done: a T-foot (a wire's perpendicular drop onto its own net's earlier copper) may not
  land within a trace width of either end of the segment it drops onto, because its
  copper would then lie over the piece that continues from that end. On the controlled
  `mixed_8l` run above, topo's self-overlaps fell from 57 to 33. On the ci bench, topo's
  own copper has four fewer self-overlaps and two fewer right angles (12 against 14), at
  0.5 % more wirelength and three more via jogs (60 against 57). The records the guard
  returns are unchanged.

  Done: a pad's break-out terminal is offered only in directions where a trace can run
  one pitch (`w + c`) straight out, clear of every other-net pad of the same part. A pad
  with no such direction keeps them all. Before, the sketch started `bus_match` GND
  connections from the side of a resistor pad that faces the part's other pad: the wire
  turned in the 0.69 mm gap and wrapped round its own pad, which cost two right angles.
  Topo's own copper on the ci bench:

  | count | before | after | lattice |
  |---|---|---|---|
  | wirelength (mm) | 4466.1 | 4451.7 | 4408.3 |
  | vias | 183 | 177 | 177 |
  | slivers | 2 | 5 | 7 |
  | right angles | 12 | 9 | 0 |
  | via jogs | 60 | 53 | 42 |
  | near-pad bends | 13 | 14 | 9 |
  | s-jogs | 57 | 47 | 47 |
  | self-overlaps (incl. 498 in the input) | 509 | 517 | 511 |

  Most of the gain is on the nudged ci boards (`ci-s2-small` 195.2 → 171.3 mm,
  `ci-s2-medium` 372.8 → 355.7, `ci-s4-medium` 447.5 → 430.2). `bus_match` got longer
  (208.3 → 220.3 mm): its GND wire from R4 to R3 has to get past D1_P's wire, now by
  leaving R4 southward and running under the part. The tree the sketch builds is the
  issue there. The records the guard returns are unchanged. On `mixed_8l` (one
  placement) nothing changed, and on `qfn_dense_2l` topo is 0.3 % longer with equal
  counts.

  Done: layer changes run straight through their vias. Three things bent them:
  - The shared `straighten` pass took a shortcut with one bend fewer that arrives at a
    via diagonally while the other layer leaves it straight on. A shortcut may now never
    make a via at its chain's end jog (both cores), once the routing is complete.

    While connections are still open, the space a shortcut frees comes first. The rule
    held back copper the window re-routes needed: `bga_484_6l` fell from 99.7 % to 98.3 %
    (its nudged candidates left 49–68 nets open, so the un-nudged placement won). The
    dense suite had not been re-run on that board. A bisection over the commits since the
    last dense run found the rule. Now it applies only to router calls that leave
    nothing open (`straighten::Opts::via_lines`). `bga_484_6l` is back at 99.7 %
    (1445.0 mm, 611 vias). On ci seeds 1–9 the lattice side is unchanged and one returned
    record improved (−1.7 mm, a via, two via jogs and two s-jogs fewer).
  - Realisation: a wire whose via already has the other layer's wire realised is searched
    twice. One search leaves (or arrives) straight through the via for `via_jog_reach + 1`;
    the other is unconstrained. The straight path wins unless it costs more than the 2 mm
    the engine's quality charges per via jog. Relaxation compares with the same price.
  - `straighten` refused a leg shorter than its minimum (two widths, half a width when
    de-jogging) even when the leg runs from a via centre and its copper stays inside the
    via. Such a leg is no kink, and it lets a trace run straight up a pad axis that
    misses the via centre by 0.1 mm instead of turning 90° just past the via
    (`ci-s2-medium` GND with the lattice).

  On ci seeds 2–9 (168 records):

  | count | topo before | topo after | lattice before | lattice after |
  |---|---|---|---|---|
  | wirelength (mm) | 35244.8 | 35412.1 | 35374.4 | 35284.0 |
  | vias | 1448 | 1425 | 1461 | 1469 |
  | slivers | 33 | 29 | 61 | 48 |
  | right angles | 71 | 75 | 25 | 24 |
  | via jogs | 475 | 374 | 408 | 372 |
  | near-pad bends | 108 | 107 | 85 | 87 |
  | s-jogs | 392 | 452 | 365 | 378 |
  | self-overlaps | 4081 | 4099 | 4065 | 4069 |
  | records the guard keeps topo | 69 | 71 | | |

  Topo's own via-jog gap to the lattice fell from 67 to 2, but its s-jogs rose: a straight
  run of `via_jog_reach` out of a via followed by a small offset makes one. Tried and not
  merged: pricing s-jogs (a piece shorter than `2(w + c)` between opposite turns) in the
  same comparison gave 33 fewer s-jogs but 37 more via jogs, 13 more right angles and
  three fewer guard wins. The `straighten` filter alone moved topo's own copper little
  (via jogs 475 → 447, wirelength +0.03 %).

  On the ci bench (seed 1) `demo_2layer-fixed` now returns topo's copper (339.4 →
  333.6 mm, three via jogs instead of five). The lattice's own trajectory moved on four
  records: `bus_match` 181.5 → 185.3 mm, `demo_2layer` 313.8 → 321.7 mm with 6 vias
  instead of 5, `demo_dru-fixed` one via more and 0.9 mm shorter, `copper_logo-fixed`
  0.6 mm shorter. The gate passes; the baseline is unchanged.

  Done: wires leave their pads by the break-out the sketch gave them. Three changes to
  realisation:
  - **Pad-axis walls.** Most of topo's right angles were U-turns at break-outs: the wire
    left the sleeve beside its own pad (walls are missing at free sites and at the wire's
    own ends) and wrapped round to another side. A pad's other entry axes are now walls
    for two pitches past their break-outs (`wires_do_not_wrap_around_their_own_pads`).
  - **A last retry by another break-out.** A wire that fails in its sleeve and in the
    wider window is tried once more without those walls, from any free break-out of the
    same pad (one no other sketched wire ends at). The result must stay near the sketch:
    no wrap round its own pads (`quality::wrap_hit`), and no longer than the polyline
    through the midpoints of the channels it crosses, plus a quarter and 2 mm (also when
    such a wire is relaxed). Unbounded, the retry realised a 66 mm detour for a 23 mm
    `demo_2layer` sketch and cost the record. On `bga_planes` the retry gives S20 its
    F.Cu wire instead of a via pair (52 → 50 vias).
  - **Relaxation without spoke slots once everything is copper.** The level-1 spoke slots
    hold room for a channel's other wires. When every connection of the round is
    realised, they only bend wires around room nobody needs: on `bga_planes` two sub-width
    steps (self-overlaps). While some connection failed they keep the room its next-round
    wires need. Relaxing without them then cost `demo_2layer` and `copper_logo` their
    guard wins (72 records alone), so only a wire with a step narrower than the track
    drops them.

  On ci seeds 1–9 (189 records; the lattice is unchanged: 39702.4 mm, 1648 vias):

  | count | topo own before | walls only | topo own after |
  |---|---|---|---|
  | wirelength (mm) | 39874.5 | 39490.9 | 39756.9 |
  | vias | 1599 | 1611 | 1564 |
  | slivers | 34 | 36 | 36 |
  | right angles | 86 | 51 | 62 |
  | via jogs | 414 | 421 | 424 |
  | near-pad bends | 122 | 109 | 82 |
  | s-jogs | 504 | 507 | 505 |
  | self-overlaps | 4618 | 4619 | 4567 |
  | records the guard keeps topo | 80 | 80 | 98 |
  | returned wirelength (mm) | 39259.4 | 39259.4 | 39041.7 |

  The 18 new wins are `bga_planes` (both modes, every seed): 386.4 mm against 398.8 with
  50 vias each and equal counts. No record was lost; the returned copper is 0.55 %
  shorter with the same vias and defect counts. Tried and not merged: a `dejog` filter
  that refuses a shortcut whose pieces overlap each other (a sub-width step between
  parallel runs). Topo's own copper lost 24 self-overlaps and gained 21 s-jogs; the
  lattice lost 34 and gained 42 s-jogs, 7 right angles and 10 mm. The guard kept the same
  records.
  - **A branch may join its tree at a free side of a pad.** The sketch joins a
    connection to its net's tree with a T onto a wire whenever a crossed channel slot lies
    beside one, at no extra price. Realised, that T can be worse than ending at a pad the
    tree already reaches. On `bus_match` the GND branch from R2 ran between R1's two pads
    onto the header's wire, ending in a right angle, where a straight 5 mm track into
    R1-2's free lower side was open. Relaxation now offers such a wire the free
    break-outs, on its layer, of the pads its tree's wires end at, once every connection
    of the round is copper (`engine/tests/topo_tree.rs`). On ci seeds 1–9 topo's own copper
    got 10.4 mm shorter (39746.5 mm), with 9 fewer right angles (53), one sliver and one
    self-overlap fewer, one more s-jog and equal vias, via jogs and near-pad bends. The
    guard keeps the same 98 records, so the returned copper is unchanged. Offered in the
    first pass too, it changed the ends the other wires were planned around:
    `demo_2layer` lost its guard win (2 more vias, 4 more via jogs) and `copper_logo` got
    5.6 mm longer. Tried and not merged: offering them on the level-2 and level-3 retries
    as well. On ci seeds 1–9 that gave 16 fewer s-jogs, 6 fewer vias and 4 fewer via
    jogs, but 83 mm more copper and 3 more right angles and near-pad bends. The guard kept
    the same records.
- **Sketch detours.** On the three nudged ci boards topo's own copper is 7–17 % longer
  than the lattice's, also when both route the placement that topo's pipeline ends with
  (`ci-s2-small` 195.2 against 167.1 mm, `ci-s2-medium` 372.8 against 347.2,
  `ci-s4-medium` 447.5 against 414.2). The extra length sits in a few nets that go round
  another net's wire on one layer where the lattice changes layer. For example, net N9 on
  `ci-s2-small` (R1, R5, R10, R12) takes 25 mm more copper than the lattice's N9 and no
  vias against two: another net's wire from R6 to R11 lies across the line from R1 to R5,
  so the sketch goes round that wire's end at R11, between R11's two pads. The sketch
  prices a detour by the straight-line distance between its channel crossings, and by
  that measure the detour costs about as much as two vias (3.6 mm each); realised, it is
  longer. Tried and not merged: scaling the sketch's via price by 0.5–0.875 moved the ci
  totals of topo's own copper by under 1 %, with no consistent direction. At 0.25, N9
  changes layer, but `ci-s2-small` then has 9 vias and is still 3.6 % longer than the
  lattice. Pricing sketch steps by their octilinear length instead of the straight
  line was not better either: on the ci bench topo's own copper got 0.3 % longer, with
  16 more vias and 12 more via jogs, against 12 fewer s-jogs and 3 fewer right angles.
  A higher via price does not help the guard either: at 1.25, 1.5 and 2 times today's
  price it kept topo on 92, 93 and 75 of the 189 records of ci seeds 1–9 instead of 98.
  The nudged `bus_match` (seed 5), `copper_logo` (seed 7) and `demo_dru` (seed 3) gained,
  but the fixed-placement records lost by one s-jog each. Tried and not merged as well: a
  pass that removes a layer hop (two vias of one wire) where the wire fits on one layer
  after realisation. It rarely applied, and on `demo_2layer-fixed` the one-layer wire was
  longer and bent more than the hop.
- **Sketch topology.** Negotiated planarity sometimes sends a net through two vias where a
  straight link on one layer exists (`bus_match` GND), and the best-of then keeps the
  lattice. Cheaper crossings for nets whose detour would cost vias, or a via-aware rip-up
  order, would help. The tree each net grows is fixed by the order its islands join: on
  `copper_logo-fixed` GND reaches J2-2 from C2 along the board's bottom edge, 8.4 mm more
  than the lattice's link. Tried and not merged: after negotiation, re-link each leaf
  link of a net with three or more islands (rip it up and search the cheapest sketch
  link between the two parts it joined). On ci seeds 1, 2, 4, 5, 7 and 8 the guard kept
  topo on 61 records instead of 63. Topo's own copper got 0.5 % longer, with 25 more
  vias, and on `demo_2layer` it went from 333.6 to 370.3 mm: a cheaper sketch link is
  not a shorter realised one.
- **Engine trajectory.** On `bga_484_6l` the topological pipeline alone ends 17 % longer at
  equal completion, and the guard keeps the lattice. The traces
  (`--log ferroute_engine=debug,ferroute_router::topo=debug`) show:
  - each topo router call leaves 8–64 fewer connections open than the lattice pass on the
    same placement, at an 8–49 % higher quality cost;
  - the engine's candidates are very sensitive to the seed. The lattice's own nudge rounds
    leave 14, 51 and 67 nets failed, and the window re-routes on the winner close most of
    them: 14 failed nets ended at 2 open connections, and in the topo pipeline 23 ended at
    2 and 29 at 11.

  Ranking candidates by what the window re-routes leave, and comparing over several
  seeds, would turn topo's per-call completion gain into final results.

  The engine now ranks a nudge candidate that loses only on open nets after its window
  re-routes (`ferroute_engine::ranks_better`): when it has more open nets than its rival
  (at most three) at a lower cost, it gets the re-routes the winner would get anyway, and
  the two are compared on what they leave (`tests/window_rank.rs`). Dense boards, whose
  candidates differ by tens of nets, are ranked as before. On `ci-s2-medium` the topo
  pipeline's nudged candidates left one connection open, which a window re-route closes,
  and the engine fell back to the un-nudged placement at 433.8 mm; it now keeps the nudged
  one at 340.3 mm (seeds 1, 4 and 8: 433.8 / 435.8 / 433.8 → 340.3 / 338.8 / 344.1 mm,
  against the lattice's 339.0 / 345.7 / 333.3). The lattice pipeline gains as well
  (`demo_2layer` seeds 3, 4, 8 and 9: 16–22 mm shorter). Over ci seeds 1–9, 11 of 189
  records change. Topo's own copper is 0.7 % shorter (39368.4 → 39088.2 mm) and the
  lattice pipeline's 0.25 % (39433.0 → 39335.3 mm, 10 fewer vias). The returned copper is
  0.23 % shorter (38799.9 → 38712.2 mm), with 9 fewer vias, 3 fewer slivers and
  self-overlaps each, one fewer via jog, and 2 more right angles and near-pad bends and 7
  more s-jogs (s-jogs are not in the engine's cost). The guard still keeps 98 records:
  `copper_logo` seed 9 now wins (the lattice's candidate changed), `demo_2layer` seed 3
  now loses on one sliver (the lattice pipeline's new result is 18 mm shorter and has
  none). On `ci-s2-medium` seed 4 topo's
  pipeline is now 6.9 mm shorter than the lattice's with 4 fewer vias, but has 4 more
  s-jogs.
- **Runtime on dense boards.** The topo share of a router call is mostly sketch
  negotiation: 40–170 s per call on `bga_484_6l`, about 8 s per iteration. Tried and not
  merged: stopping negotiation from the fifth iteration when overflow exceeds ten wire
  widths per wire. It separated the boards cleanly (ci and fixtures stay ≤ 1.2 per wire,
  dense BGAs 45–150) and left every small board byte-identical. But on `bga_484_6l` round 2
  then negotiated more (the first call's total was unchanged), that call left 32 more
  connections open, and the pipeline ended at 96.7 % instead of 99.7 %. The time has to
  come from cheaper iterations (sketch search effort, incremental overflow), not from
  fewer. Also tried and not merged: a tighter A\* bound for sketch searches, the distance
  to the nearest goal point or crossed tree edge instead of to the goals' bounding box
  (which is zero anywhere inside a tree's box). It cut sketch pops 15–22 % on the ci
  synthetic boards, but on `bga_256_4l` the total stayed level (413.7 M against 407.8 M
  pops), and the returned copper was the same. Dense pops go to congestion, not to a
  weak bound. Topo's own pipeline took another trajectory there (3 open at 1537.5 mm
  and 420 vias, against 2 open at 1729.0 mm and 449). Nor did allocation-free crossing
  checks in the sketch search's slot scan (a hard search only asks whether a chord
  crosses, without collecting the blockers): byte-identical, 777 against 782 s on
  `bga_256_4l`.

  Profile of one router call on `bga_256_4l` (`--threads 1`, six topological rounds):

  - **Sketch negotiation: 53 s.** All of it goes to sketch searches (64 M pops, about
    0.8 µs each). Rebuilding a face's cycle and chords on every expansion took 29 % of
    that time. These are now cached per search, and about half of the expansions hit the
    cache.
  - **Realisation: 54 s.** In round 1, 29 of the 36 s were the sequential level-2/3
    retries (171 of 444 wires). Inside the visibility searches, exact legality took 19 s:
    the same leg was asked again from every heading its source closes with, up to 36
    times per segment. Collecting the nearest candidate vertices of every popped state
    took another 14 s, although they depend on the node alone.

  Both are now memoised per search:

  | phase | before (s) | after (s) |
  |---|---|---|
  | realisation | 54.1 | 31.3 |
  | negotiation | 53.4 | 50.0 |
  | whole call | 287 | 265 |

  The outputs are byte-identical on every fixture and ci board in both modes, and on
  `bga_256_4l` at 1 and 4 threads. Most of the remaining call time is lattice work: the
  lattice pipeline the guard compares against, the lattice fallback for nets topo leaves
  open, LNS and the post-passes. Topo's own phases are now about 30 % of the call.

  Tried and not merged: searching wires ahead of their turn, in parallel, against the
  copper of that moment. At its turn a wire keeps the result unless a later commit or
  kill touched copper it read (its region, ray vertices, stubs and path, grown by the
  legality reach) or copper of its net. The output stayed byte-identical (every fixture
  and ci board in both modes, `bga_256_4l`), but realisation did not get faster on
  `bga_256_4l` at four threads:

  | what was searched ahead | round-1 realisation (s) |
  |---|---|
  | nothing (today) | 19.3 |
  | a batch's level-2/3 retries | no faster: 97 % of the results held, but a batch holds 1.6 wires on average |
  | the next 16 ready wires, with retries | 81.9: most results were invalidated by the commits next to them |
  | only wires of a 32-wire window whose region is clear of every earlier wire's | 20.8 |

  The retries on a ball grid depend on each other spatially, and the speculative work
  takes cores from the lattice pipeline, which runs at the same time.
- **Realisation success in tight channels.** Some sketched wires cannot be realised as
  octilinear geometry inside their channel slots: the octilinear path needs more room
  than the Delaunay gap model predicts. A gap model that accounts for 45° crossings would
  reduce these misses. On ci seed 1 the rounds realise 793 of 949 sketched connections.
  No failing visibility search hits its pop cap, and 82 find no legal stub at either end.
  Searching without the sleeve walls rescues 73 of 293 failed searches, and offering
  the corners of every obstacle in the search window at level 3 rescues 3 of 94, none of
  which follows the sketch. So the vertex set and the walls are not what blocks: the room
  is taken by wires realised before. The misses matter beyond length: on
  `copper_logo-fixed` (seed 3) the first round realises 9 of 17 connections, the lattice
  fallback leaves one net open, and the engine's window re-route that closes it adds the
  s-jog that costs topo the guard on four seeds.

  On the real fixtures part of the misses are not a lack of room but the legality model.
  On `demo_2layer` (fixed placement) the 0.5 mm +3V3 wire from R1-1 to C1-1 failed at every
  level: its last leg, which ends at C1-1's break-out, overlapped the stub of the +3V3
  wire that already leaves the same pad centre downward. That overlap lies inside the
  pad. The leg and its own stub form one straight segment into the centre, which meets the
  other stub at 90°, the case the stub rule already admits. Tried and not merged: judging
  a leg that ends in line with an anchor as extended to it (`meets_square_at_anchor`).
  It halves the misses on `demo_2layer` (9 → 4) and changes only the three real fixtures
  with multi-connection pads. Over ci seeds 1–9 topo's own copper got 15 mm shorter, with
  8 fewer slivers, 6 fewer via jogs and 5 fewer near-pad bends, but 15 more vias and 11
  more right angles, and the guard kept 95 records instead of 98. Nine of those right
  angles are one V-bump on `demo_dru-fixed`: the via sits at a fixed sketch site, and the
  straight-through rule demands a 1.8 mm leg into it, so the wire goes up and comes back
  down. Also pricing a 90° bend like a via jog (2 mm) where realisation compares paths
  removed it (topo's right angles 24 → 14 with both changes), but added 16 via jogs, and
  the guard kept 94. The extra realised copper loses mostly on via jogs at vias that
  cannot leave their sketch sites (`demo_2layer`: 3 → 6). Next: let a via slide along
  its first wire's last leg when it is placed (via positions chosen in realisation, not
  fixed at triangulation sites), then re-measure both changes.
- **Pairs as fat sketch wires.** Coupled pairs are routed before the sketch, with the
  gridless centre-line, as fixed copper. Sketching them as one fat wire (room
  `2w + g + c`) would let the negotiation trade space between pairs and single nets.

## Push-and-shove (task #24): segment drag in the post-passes, not merged

Tried: the octilinear *segment drag* of KiCad's push-and-shove router as a post-pass
operator, so that other nets' new copper no longer pins a shortcut or a via move.

- **Shortcut shove (`straighten`).** When a better shortcut was blocked only by other nets'
  routed copper, each offending segment of the blocking chain moved parallel to itself.
  Its two neighbours stretched or shrank along their own lines, so it gained no bend and
  pad entry axes held. The shove recursed into copper the moved chain then blocked (depth
  ≤ 3, ≤ 8 chains). Coupled pairs and nets with length or skew rules stayed rigid.
  Legality came only from `Statics::admissible`. A shove was kept when the summed
  straighten key of the head and every shoved chain improved, else rolled back.
- **Via shove (`vias`).** For a jogging via that no free position fixed: the best position
  on the board without the other nets' new copper, with the copper that blocked it there
  (the via disk and both rebuilt traces as pushers) dragged aside and re-checked exactly.

Unit tests (a V-detour around another net's bar; a via held off its pad axis by a routed
bar) went red without the operator and green with it. Measured on ci seed 1 and every
fixture, 24 topo records, in both modes:

| variant | wire | vias | via jogs | right angles | near-pad bends | weighted cost |
|---|---|---|---|---|---|---|
| off | 5421.9 mm | 201 | 45 | 1 | 13 | 6349.9 |
| shortcut shove | 5420.3 mm | 201 | 45 | 1 | 13 | 6348.3 |
| via shove | 5415.5 mm | 201 | 47 | 1 | 13 | 6347.5 |
| both | 5412.8 mm | 203 | 47 | 2 | 12 | 6352.8 |

Every difference is within 0.1 %, and the combination is worse. The `demo_2layer` U1
via jogs that #26 targets did not change. Most blocked shortcuts (about 1,900 distinct on
ci seed 1) cross the other net rather than run beside it, and no parallel drag frees a
crossing. Of the drags that were tried, most failed because a neighbour would shrink below
its minimum or reverse direction (minimum of 2 widths: 12 accepted shoves on
`ci-s2-medium`; 1 width: 54; any length: 58, with more vias and right angles), or because
the conflict was on a pad's own leg, which never moves.

The gain left after the post-passes is small. Push-and-shove would have to act while
copper is placed (realisation or a walk-around/shove A\*), where it changes which corridors
stay open, not where it only tidies them. Not merged.

Then tried: push-and-shove inside the topological realisation (`TopoConfig::shove`).
A wire that found no room at sleeve levels 2–3 was realised with the unpinned wires of
other nets' connections in its region lifted. Lifted wires it did not conflict with went
back unchanged: they had been legal, and only its copper was new; the pair test
(`Space::track_conflicts`) is the clearance rule of `track_ok`. The conflicting ones
(≤ 4) were re-realised around it inside their own sleeves, all or nothing. Before the
change, between a third and a half of the failed wires would have realised with the other
connections' wires lifted. The unit test (random boards: wires shoved into place, never
more nets in the fallback, sound) went red without the shove and green with it. On the 24
records it shoved 1–3 wires per run but left no fewer nets to the lattice fallback: the
rescued wire's connection still failed on another wire. The displaced wires came back
with jogs: wire 5421.9 → 5422.5 mm, vias 201 → 205, via jogs 45 → 47, s-jogs 54 → 58,
slivers 3 → 4, weighted cost +24.6 mm. Not merged. Both results point the same way:
negotiation decides the corridors, and a later local shove only trades one wire's room
for another's shape. A shove that pays would have to price the displaced wires inside
the sketch negotiation, as channel capacity that may be bought. That is a change to the
sketch, not to realisation.

