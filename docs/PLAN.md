# Plan: electrical quality first, then speed

Order of work for the next experiments. The task board in `CLAUDE.md` stays the record of
status; this file says what is worth trying, why, and how it is judged. Gains are
hypotheses until measured.

## Where we stand

Enforced today: clearances, widths from current and impedance, length, skew and delay
matching, via limits, pair gap and uncoupled length, pour continuity, starved thermals.

Not looked at today, although an expert would check them on every board:

* whether a fast trace has an unbroken reference plane under it, and a ground via beside it
  where it changes layer;
* crosstalk between long parallel traces;
* voltage drop and necks in the power pours (only stitching vias near a part are counted);
* the loop from a decoupling capacitor to its IC pin.

## How an experiment is judged

1. Red test first, then the code. The exact oracle still gates every result.
2. Measured on the ci suite (seeds 1–9), the dense suite and real boards.
3. Merged only if no count gets worse: open connections, then rule issues, then electrical
   issues, then weighted cost. A rule the user has set is a hard limit; a default heuristic
   is only a cost.
4. Losses are written down in `TOPO.md`, as before.

## Track A: electrical quality

| # | Step | Method | Result to look for |
|---|---|---|---|
| A1 | ✅ **Electrical audit** (report only, `ferroute check`) | Exact clipping of each trace against the plane fill next to it; sweep line over parallel traces, coupling ≈ length / (1 + (s/h)²); nearest ground via at each layer change; capacitor distance to each supply pin (loop area: A6) | A list per finding with error, warning and note counts per board. Everything below is judged by it, so it comes first |
| A2 | **Return paths** | ✅ Missing ground vias placed as a set-cover problem (fewest vias that serve every layer change, `router::returnvia`). ✅ Search cost for leaving the reference plane (`router::pour::bare_nodes`; passport RMII + 25 MHz re-route, seeds 1–3: open 7 → 5, uncovered track 42.5 → 37.8 mm, copper −1.7 %). Open: the same price in the topological sketch | Fast nets cross no plane gaps |
| A3 | **Wire spreading** | ✅ `router::spread`: a segment of a fast trace slides sideways with its ends on its neighbours' lines (no bend, via or copper added, order kept), taken if its coupled length ΣK·L falls; sweeps to a fixed point instead of a constraint graph, since coupling has a local gradient and legality is checked exactly per slide. All nets fast, 6 boards: coupled length 231.4 → 212.1 mm (−8 %), every defect count equal. Open: traces without a bend to slide on (most of the rest) need the price in the search | Less crosstalk and more margin at the same length and via count |
| A4 | ✅ **Pair lead-ins** | Where no fan fits, the trunk may start and end anywhere near the pads; each end is priced by a flood from each pad, then every pad gets its own lead. A second round routes failed pairs first | Passport TX/RX: no coupled section → both coupled, one KiCad skew error fewer; but copper 114.7 → 153.0 mm (more quality defects, 145 s instead of 72 s). TD±/RD± still cannot couple (a via and pads block the exits). The uplink pairs couple but wall off the top GND pour, so the engine drops the lead-ins there: same result as before, 139 s instead of 98 s |
| A4b | **Shorter, denser trunks** | Trunks off the 0.175 mm lattice (gridless, or hugging a neighbour), and a trunk cost for crossing a pour's neck | Both uplink pairs side by side in the 0.35 mm pitch channel at U4 without splitting the GND pour; less extra copper on TX/RX ✅ Trunks leave a via's room beside other nets' unrouted pads (`diffpair::doors`, price 4): both uplink pairs now couple at the baseline's 349/352 connections (seeds 1 and 2; before, the coupled result split a pour and was dropped), 330 → 351 mm, 174 → 122 s; KiCad open items 4 → 3, starved reliefs 4 → 6. A 1.3 mm room instead of the derived 1.275 mm gave 350/352 by chance, not kept ✅ Leads meet diagonal trunks in 0/45/90° steps (bug fix; TX/RX self-overlaps 41 → 30, uplink 350/352). TX/RX length is forced by the RJ2–U6 channel and the TX = RX length rule, so no trunk price shortens it. Gridless leads: no gain, not merged ✅ Ghost lines: every pair is first routed alone, then earlier pairs pay for the room the later ones need, so both uplink pairs leave U4 side by side, outward and round the chip as in the hand layout, without vias. Passport, full rip-up, F.Cu/B.Cu: open connections 25 → 11 (seed 1) and 21 → 7 (seed 2), confirmed by KiCad, for about 25 % more copper; the pour repair passes no longer start for a net without a pour (seed 1: 48 → 11 min, same board). A price for pour necks was measured and not built: no pair splits a pour any more, and without any pair only 2 of 11 and 1 of 7 open connections would close, none at a neck |
| A5 | **Power pours** | ✅ Copper areas along supply traces on request (`router::supply`). Narrowest neck between source and load: widest path on the pour's triangulation. Then voltage drop: resistor mesh over fills and vias, conjugate gradients | Necks widened and vias added where current needs them |
| A6 | **Decoupling** | Capacitors assigned to power pins by minimum-cost matching; loop area as a cost in the nudger; short via drops first | Smaller loops, only unlocked parts moved. ✅ Via drops: the audit finds capacitor pads far from the via to their plane, the router gives them one |
| A7 | **Impedance check** | Small 2D field solver for the trace cross-section, compared with the closed formulas in use | Settles the unverified formula coefficients (#20b) ✅ `electrical::field`: boundary elements on the trace alone, with the exact potential of a line charge over a dielectric slab or between planes; 3 ms per solve. Hammerstad–Jensen and Kirschning–Jansen hold (0.6 % and, at `t = 0`, 0.9 %); IPC-2141A, the default for pairs until now, is up to 8 % off on thin dielectrics and 44 % on a two-layer 1.5 mm board. Pairs with `zdiff_ohm` use the solver by default, with the εr of the outer dielectric (it was the board's mean). `ferroute check` reports pairs more than 10 % off their rule, or off 90 Ω (USB) and 100 Ω (Ethernet, HDMI, LVDS) by name; passport: USB 87 Ω, Ethernet 99–104 Ω. Single nets with `impedance_ohm`: inner layers were taken to lie midway between their planes, which made a 50 Ω net of a four-layer board 0.58 mm wide (20 Ω) on every layer; now solved at the real place (0.12 mm), and checked by the audit too |

## Track B: routing completion

| # | Step | Method |
|---|---|---|
| B1 | ✅ **More re-stitch rounds** (measured: passport 5 → 3 open) | The loop runs while it gains, up to 8 rounds instead of 2; ci unchanged |
| B2 | **Learned blockers** | Remember which nets block a failed connection, and rip exactly those together (conflict learning, as in SAT solvers) instead of choosing neighbours by distance ✅ First part: sideways windows go on from re-routes that leave as many connections open, but other ones (TOPO.md: random boards 34 → 29 and 75 → 67 open, never worse). ✅ Second part, in `--finish` and as the first step of ordinary runs: the nets whose traces really block move first, with weights for those that refuse (`router::blockers`). ✅ Third part: windows of several open connections side by side, a second try on half the pitch where the lattice has no way, then with pads left beside the middle of a side and on a quarter of the pitch, and stages that repeat while they close something |
| B3 | **Fine-pitch escape** (#12) | Order and layer of all pins of a part solved at once as a minimum-cost flow, instead of net by net. Measured first: rows of up to 20 pins at 0.4 mm leave without trouble on two layers; on one layer the topological core routes them, the lattice does not. Then with the designer's own fan-out of a 0.4 mm QFN as given copper: more connections stay open than without it, so this is not the bottleneck there (`HANDROUTED.md`) |
| B4 | **Exact small windows** (#23) | The last open connections solved exactly (SAT or ILP) in a small window. It also proves when a window has no solution, so a part must move. Tried with SAT: after a whole run it closes 2 connections of 33 more than an ordinary window stage, for 1000 s of computing time; not merged (`HANDROUTED.md`) |
| B6 | ✅ **Swaps** (`negotiate::swap`, RFC §4.3a) | Ejection chains with breakout prices after a stalled negotiation. Runs with a time limit use them after the first routing, and then go straight to the windows (`HANDROUTED.md`) |
| B7 | ✅ **Exact spacing** (`router::ring`, RFC §5.3) | A net keeps others off exactly the lattice nodes that would come too close, instead of a square block round each of its own. The nine timed cases of the public benchmark boards: 511 → 214 connections open (`HANDROUTED.md`) |
| B8 | ✅ **Finer lattice under a time limit** (`RouterConfig::finer`, `HANDROUTED.md`) | Half the pitch on large boards with at most a million nodes, and the stages round it shortened so that windows still get their turn: five benchmark boards, two seeds, 342 → 280 connections open. Next: the nearest target as a guide in every search (half the nodes visited on discretesim-hwtest), which would let larger boards have it too |
| B5 | **Global prices** | Coarse multi-commodity flow over the whole board; its dual prices seed the congestion history, so negotiation starts with the bottlenecks known |

## Track C: speed

Profile first (C1). The order after that follows what the profile shows.

| # | Step | Method |
|---|---|---|
| C1 | ✅ **Profile** of the passport board and `bga_256_4l` (`perf`) | 63 % of the CPU time was one exact check, `Hull::clearance_violated`, three quarters of it from the length tuner testing every bump against every item. An exact projection reject, plus one box round the bumps: TD/RD re-route 68 → 37 s, output byte-identical. Now flat: length tuning 21 % (full board checks), A\* 13 %, pair stage 13 %, connectivity 11 %, plane gaps 8 %, pour fill 7 %. `bga_256_4l` has no hot spot either: A\* 26 %, `straighten` 17 %, topological rounds 17 %, spatial index 10 % |
| C2 | **Incremental oracle** | Re-check only what a change touches. Tuning and every post-pass run full board checks today. Must equal the full check (property test) ✅ First part: `drc::copper_clash` tests only the new bumps before the tuner's full check (91–98 % of those were refusals): passport 12–15 % faster, byte-identical |
| C3 | **Incremental pour fill** | Recompute only the tiles whose copper changed |
| C4 | **Parallel negotiation** | Nets with disjoint regions routed at once against one snapshot, committed in fixed order. Same output for any thread count |
| C5 | **GPU wavefront** (#7 stage 2) | WGSL kernel for the batch router. Its CPU version is 3–20× slower than A\*, so the GPU must win that back first |
| C6 | **GPU for A3 and A5** | Coupling sums and the resistor mesh are regular, data-parallel work and suit a GPU better than path search does. Results stay advisory: legality remains exact on the CPU |

The cloud container has 4 cores and only a software GPU. It can prove a GPU path correct, not
fast, so C5 and C6 need timing on a machine with a real GPU.

## Order

1. ✅ B1: merged.
2. A1, together with C1 (both only measure).
3. C2: it makes every later experiment cheaper.
4. A2, A3, A4.
5. B2, B3, then B4.
6. A5, A6, A7, then B5, C3, C4.
7. C5 and C6 once a GPU is available.

## Not planned

* Learned routers (reinforcement learning, neural nets): no training data, and hard to keep
  deterministic.
* Full-wave field simulation: too slow inside a router. A7 covers what is needed.
* Ideas already measured as losses: segment-drag push-and-shove, late acceptance and adaptive
  LNS, speculative windows, topological LNS. See `TOPO.md`.
