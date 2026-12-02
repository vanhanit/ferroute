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

Fixed placement, seed 1, the synthetic `ci` boards (`ferroute gen --suite ci`), both cores
on the same input. All results are 100 % complete and DRC-clean:

| board | core | wirelength (mm) | vias | near-pad bends | s-jogs | self-overlaps | via jogs |
|---|---|---|---|---|---|---|---|
| ci-s2-small | lattice | 193.5 | 7 | 4 | 1 | 1 | 3 |
| ci-s2-small | topo | 195.4 | 5 | 6 | 4 | 2 | 4 |
| ci-s2-medium | lattice | 421.0 | 10 | 10 | 4 | 1 | 6 |
| ci-s2-medium | topo | 421.0 | 10 | 10 | 4 | 1 | 6 |
| ci-s4-medium | lattice | 520.8 | 16 | 12 | 6 | 0 | 10 |
| ci-s4-medium | topo | 550.4 | 22 | 22 | 11 | 4 | 19 |

On `ci-s2-medium` the topological result was less complete than the pure lattice pass, so
the best-of rule kept the lattice result.

The fixture boards (`testdata/boards`, both placement modes) route 100 % complete and
DRC-clean with `--core topo`. On `bga_planes` every plane ball gets its own dog-bone via,
as with the lattice (50 vias); wirelength there is 451 mm against the lattice's 399 mm.

## Where the topological core stands

- **Sound.** The core introduces no DRC violation and no acid trap, and is never less
  complete than the lattice. This holds on every benchmark board and in the
  `topo_never_introduces_violations` property test. Its output is deterministic and
  independent of the thread count.
- **Not yet better.** Wirelength, vias and the quality counts are close to the lattice on
  two-layer boards but behind it on four layers. The default therefore stays `lattice`
  (the flip rule is in the opening paragraph).
- **Typical outcome of a round.** About 55–70 % of the sketched connections are realised in
  the first round, and further rounds recover part of the rest. Nets still open after three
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
- **KiCad DRC lane.** Add `--core topo` outputs to `make kicad10-drc`.
