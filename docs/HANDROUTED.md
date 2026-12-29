# ferroute against hand-routed boards

The demo boards that come with KiCad 10 were routed by hand. Here every trace and via of them is
removed and ferroute routes the whole board again (`route <board> --ripup-all`, seed 1), with the
parts, pours and rules left as they are. The boards are fetched from KiCad's repository
(`demos/`) for the measurement and are not part of this one.

Open connections and errors are those of KiCad's own DRC with refilled pours; "errors" are the
ones the hand-routed board does not have. Run times are for 2 threads on a shared machine.

| Board | Layers | By hand: mm / vias | ferroute: mm / vias | Track | Open | New errors | Time |
|---|---|---|---|---|---|---|---|
| ecc83-pp | 2 | 211.0 / 0 | 163.3 / 0 | −23 % | 0 | 0 | 2 s |
| ecc83-pp_v2 | 2 | 219.1 / 0 | 181.2 / 0 | −17 % | 0 | 0 | 12 s |
| sonde_xilinx | 2 | 637.8 / 3 | 541.8 / 6 | −15 % | 0 | 0 | 70 s |
| complex_hierarchy | 2 | 1264.7 / 0 | 1018.5 / 1 | −19 % | 0 | 0 | 17 s |
| pic_programmer | 2 | 1745.7 / 6 | 1559.7 / 3 | −11 % | 0 | 0 | 144 s |
| interf_u | 2 | 5101.5 / 84 | 4948.7 / 103 | −3 % | 2 of 200 | 0 | 485 s (limit) |
| StickHub | 2 | 743 / 87 | 557.6 / 72 | not comparable | 23 of 226 | 0 | 462 s |
| kit-dev-coldfire-xilinx_5213 | 4 | 9412 / 253 | 8202.5 / 579 | not comparable | 24 of 534 | 0 | 3000 s (limit) |

Track lengths of unfinished boards say little: what is open has no copper yet. On the Coldfire
board the designer also laid 2.6 m of traces across the ground layer; ferroute keeps signals off
it (5 mm there), which costs vias.

Shorter is not the same as better: a hand layout also groups buses, keeps room for changes and
leaves pours whole, which these numbers do not show. ferroute uses the widths of the net
classes; some boards were drawn wider by hand here and there.

## What the comparison found

* **The pin raster** (`router::lean::raster_pitch`). `interf_u` is full of DIP sockets. Between
  two pins there is room for one trace, with 16 µm to spare on either side, so the lattice needs
  a line exactly midway. The pitch derived from the rules (0.654 mm) hits that by chance; 52 of
  200 connections stayed open. A pitch of 0.635 mm hits every gap.
* **Leaning layers** (`router::lean::Lean`). By hand, one layer runs mostly across and the other
  mostly up and down. Without that, long traces in both directions share a layer and wall it
  off. Both ideas are tried only where the first routing leaves connections open.
* **Outer layers marked `power`.** `complex_hierarchy` marks F.Cu as `power`, which KiCad itself
  ignores. ferroute never routed there and left 13 connections open.
* **Teardrops.** A rip-up left the old teardrops behind, as obstacles and as copper that KiCad
  reported as unconnected. They now go with their trace.

* **Many small areas in the rules.** StickHub spent 65 % of its time asking whether a point lies in
  one of its keep-outs. With an index over them and the USB pairs routed side by side, its first
  routing takes 41 instead of 442 s.

* **Plane pins of fine-pitch chips.** 21 of the 24 connections open on the Coldfire board were power
  and ground pins whose few places for a via were taken by signals. What is still in conflict when
  the negotiation ends used to be settled against the plane drops; now the signals give way, since
  they often find another way later. Open connections (seeds 1 and 2, same time limits): Coldfire
  32 and 40 → 26 and 34, StickHub 23 and 37 → 29 and 15.

* **Windows before the pours.** On the boards with four or six layers the window re-routes spent the
  whole time limit on what the routing had left open; only then the pours were cut, which opened
  up to ten more connections with no time left for them. Where more than one in 40 connections is
  open after the routing, the pours are now cut first (engine `windows_wait`). Open connections
  before and after, same time limits: Coldfire seeds 1 and 2: 28 → 17 and 28 → 21, One-Air-Max
  29 → 25, Tiny Tapeout demo 64 → 61, CM5 Minima 41 → 41 (the last three as ferroute counts
  them); boards with little left open come out the same as before.
* **Traces before the tables.** On a board without any trace left, new ones were written at the
  top of the file, before the layers and nets. KiCad 10 files name their nets and read well all
  the same; in older files, which number them, KiCad lost the net of some traces.

* **Fine-pitch pins** (`RouterConfig::neck_down`). The Tiny Tapeout demo asks for 0.245 mm traces with
  0.2 mm clearance at pins 0.4 mm apart, which cannot leave side by side; by hand they start at 0.16
  to 0.18 mm. ferroute's traces may now start narrower too, for 2 mm at most: 66 → 58 connections open
  (two threads, 900 s). Narrow starts only where the full width breaks a clearance at the pin itself,
  not where neighbours crowd each other: 72 (on a busier machine).

* **Checking the hand-routed boards** (`ferroute check`) against KiCad's own DRC, which found four faults:
  ferroute counted a copper ring on every layer, also where the board removes unused ones; it took a pad
  whose corners are fully round for an endless line, or for the whole plane if it was square; it left
  the corners of chamfered pads on; and it did not know `A.Layer == B.Layer` and `diff_pair_uncoupled`
  rules. vme-wren (12 layers) 22,780 → 61 errors, jetson-agx-thor-baseboard (10 layers) 3,649 → 389, of
  which 358 are clearances to pours (KiCad finds 357 clearance errors there).

Six more boards come from the public [autorouter-bench](https://github.com/Koppar-AI/autorouter-bench)
(real open-hardware boards, 2 to 6 layers, with results of other routers); they are fetched at the
commits it names and are not part of this repository either. `ferroute check` on their hand routing,
against KiCad's DRC, found:

* **Reliefs for through-hole pads only** (`connect_pads thru_hole_only`): SMD pads then join the pour
  solidly. They were taken for unconnected: scalenode-cm4 showed 54 open connections, KiCad and now
  ferroute none, and pours were cut away from those pads.
* **Courtyards**: KiCad moves each in by 5 µm before it compares them, so two overlap from 10 µm on,
  and it closes gaps of up to 0.02 mm in the outline. 8 false overlaps on two boards, now none.
* **Starved reliefs** that the project ignores are ignored (11 on discretesim-hwtest).

One-Air-Max shows five more solder-mask bridges than by hand. Its mask is opened along high-current
traces that the full rip-up removes; the ground pour then fills the space under the openings.

## Fewest nets give way

When a negotiation stalls, the nets in conflict that give way are now a greedy vertex cover of
the conflict graph (`router::giveway`), and the first window stages are short so that the pours are
cut again sooner. Seed 1, two threads, limit 1200 s, open connections in KiCad before → after:
video 499 → 87 (KiCad's list ends at 499), Coldfire 17 → 4, CM5 Minima 22 → 18, One-Air-Max 5 → 6,
Tiny Tapeout 48–51 → 47 (seed 2: 51 → 64), mixer 0 → 0, StickHub 16 → 20 (seeds 2 and 3: 20 → 22,
16 → 20), RoyalBlue 45 → 52. The first routing is better on all of them, but on the small boards the
windows after it end worse, so it applies above 300 connections only.

## Public benchmark boards

Six open boards that other autorouters are compared on, fetched for the measurement and never
committed. All their tracks and vias are ripped up (`--ripup-all`); the pours and the boards' own
rules stay. Seed 1, `--time-limit 20m`, two threads, KiCad 10 with refilled zones. Published results
of other routers take the pours off first, so they do not compare directly.

| Board | Connections | Open, v0.53.0 | Open now | New KiCad errors |
|---|---|---|---|---|
| stm32h7-hdmi-sodimm | 567 | 382 | 16 | none |
| scalenode-cm4 | 454 | 80 | 67 | none found (10 left, 22 in the original) |
| seven | 240 | 26 | 10 | none |
| discretesim-hwtest | 582 | 34 | 30 | none |
| xerxes | 314 | 9 | 3 | none |
| rp2350-pico2-bb48 | 269 | 53 | 49 | none |

(For xerxes only open pads count; KiCad also lists its loose locked vias: 49 and 42 items.)

What it took:

* Widths per layer: one board's rules ask for 0.18 mm outside and 0.102 mm inside. One width for all
  layers met neither, and 382 connections stayed open.
* Two pairs of back-to-back capacitors side by side each planned a via midway between them. The gate
  took the whole ground or supply net off for the two holes: 143 connections at once.
* A plated pad drawn on one side is in the way on every layer in KiCad; traces ran over two spacers.
* Below 300 connections, letting the fewest nets give way is one more way to negotiate that competes
  with the others.
* Under a time limit, one search ran to the end of it and the pours cut afterwards took 20
  connections apart. The searches now run in stages, each half of the time left, with the pours cut
  in between. Keeping time for the finishing alone did not help (67 open on rp2350-pico2-bb48).

Tried on rp2350-pico2-bb48 without gain (600 s): tracks of 0.127 mm (62 open), signals allowed on the
ground layer (66), both (62). Its 80-pin chip has pins 0.4 mm apart, and vias must be 0.7 mm wide.

## Tried without gain

* Supply areas laid before the signals (hulls round groups of nearby pads of a supply, as small pours
  the routing may cut): on a six-layer board of 1130 connections 4 instead of 1 stay open, with 15 to 33 %
  more vias and 6 to 10 % more track. Areas laid along the finished traces (`--supply-areas`) cost
  nothing, but shorten nothing either.
* Coupling more of StickHub's USB pairs: from the pads of its 45°-turned hub (2 instead of 1
  pair coupled) and also with a trunk that changes layers through one pair of vias (3 pairs). The
  coupled pairs wall off power and ground on the two layers: 28 connections were open after 693 s
  and after 1570 s, against 23 in 462 s without either.

* A slower rise of the congestion price (×1.1 or ×1.3 per round instead of ×1.6) with the
  leaning layers: over three seeds of `interf_u` the best attempt leaves 2, 16 and 4 connections
  open, against 5, 13 and 2.
* Another pitch alone, without leaning layers (one thread, 170 s limit): 74 connections open
  at 0.635 mm, 62–69 at 0.18–0.32 mm.
* The first negotiation of the Coldfire board stalls at about 130 of 369 nets in conflict from its
  16th round on, most of them at the 0.5 mm pins of two chips. Nets left in conflict after 50 rounds
  with: a search window that doubles for nets that stay stuck: 130; signals allowed on the ground
  plane: 107; a cap on the congestion price: 127; a price that starts again whenever it stalls: 154
  at best, 173 at the end; four times the memory of old conflicts: 126; power traces and vias as
  small as those of signals: 91; a lattice of 0.25 mm, half the pin spacing: 100. No finished board
  got better by allowing signals on the ground plane (30 instead of 26 connections open).
