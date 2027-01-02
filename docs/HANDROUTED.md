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

| Board | Connections | Open, v0.53.0 | Open, v0.59.0 | New KiCad errors |
|---|---|---|---|---|
| stm32h7-hdmi-sodimm | 567 | 382 | 0 | none |
| scalenode-cm4 | 454 | 80 | 54 | none found (10 left, 22 in the original) |
| seven | 240 | 26 | 5 | none |
| discretesim-hwtest | 582 | 34 | 16 | none |
| xerxes | 314 | 9 | 10 | none |
| rp2350-pico2-bb48 | 269 | 53 | 37 | none |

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

## Swaps: more connections under a time limit

Once a negotiation stalls, connections can be swapped one move at a time (ejection chains, RFC
§4.3a). Six random boards with one layer go from 188 to 66 open connections that way. On finished
boards it matters what follows. v0.56 and v0.57 swapped only where less than three times what the
negotiation took was left; now every run with a time limit does, and what stays open goes straight
to the windows. Open connections (ferroute's own count), two threads per run:

| Board | Limit | Seed | v0.57 | Now |
|---|---|---|---|---|
| stm32h7-hdmi-sodimm | 600 s | 1, 2 | 123, 69 | 38, 16 |
| | 1200 s | 1 | 16 | 12 |
| scalenode-cm4 | 600 s | 1, 2 | 90, 101 | 56, 86 |
| | 1200 s | 1 | 69 | 53 |
| xerxes | 600 s | 1 | 47 | 51 |
| discretesim-hwtest | 600 s | 2 | 58 | 56 |
| | 1200 s | 1 | 30 | 31 |
| rp2350-pico2-bb48 | 300 s | 1 | 61 | 55 |
| | 900 s | 1 | 54 | 46 |
| seven | 300 s | 2 | 17 | 22 |
| | 900 s | 1 | 10 | 7 |
| video | 1200 s | 1 | 113 | 131 |
| CM5 Minima | 600 s | 1 | 49 | 17 |
| One-Air-Max | 600 s | 1 | 29 | 6 |
| Coldfire | 600 s | 1 | 14 | 15 |
| StickHub | 600 s | 1, 2 | 22, 18 | 21, 23 |

The last four rows are KiCad's demo boards, which had no part in choosing what comes after the
swaps. KiCad counts 44 → 15 on CM5 Minima, 28 → 5 on One-Air-Max and 14 → 15 on Coldfire.

The six-layer board of 1130 connections (408 open, limit 2400 s) is complete either way, but
sooner and with fewer vias: seed 1 319 vias in 1263 s → 293 in 857 s, seed 3 (with its given vias as
vias) 304 in 1285 s → 277 in 1231 s.

What the steps gave, open connections on the nine cases up to 600 s and `video` at 1200 s:

| Variant | Open |
|---|---|
| Swaps only where time is short (v0.57) | 679 |
| Always swaps, everything else as before | 703 |
| … without other ways to negotiate | 663 |
| … nor the whole board once more, worst nets first | 570 |
| … nor re-routes of neighbourhoods (now) | 511 |
| The same, with swaps for at most as long as the negotiation took | 541 |

* Swaps alone do not help where there is time: the stages after them were made for a routing with
  room, and took 100 to 500 s without closing much. On stm32h7-hdmi-sodimm three rounds of
  neighbourhoods took 330 s and closed nothing; the windows then closed 30 connections in 15 s.
* Small boards end better without swaps where there is time for everything else (the random boards of
  the benchmark on one layer: 5 instead of 3 open), so nothing changes up to 100 connections.
* Without a time limit the same way is faster, but not better: the four dense boards are complete either
  way in 150, 172, 20 and 134 s instead of 182, 236, 38 and 244 s (`bga_256_4l`, `bga_484_6l`,
  `qfn_dense_2l`, `mixed_8l`, parts may move), with 14.3, 1.2, 0.6 and 0.1 % more track. Not used there.

Results under a time limit depend on what the clock cuts off: the same routing left 4 and 9
connections open on xerxes (1200 s, seed 1), and 75 and 93 on discretesim-hwtest (300 s, seed 1).
One run each says little about small differences.

* **No re-routes for matched lengths while a tenth of a large board is open.** They took minutes and
  their copper changed again anyway: scalenode-cm4 (1200 s, seeds 1, 2, 3) 67, 76, 90 → 64, 59, 73
  open, xerxes 3, 9, 6 → 3, 8, 8.

## Exact spacing: room that was there all along

A net on the lattice keeps other nets off the nodes round its own. Until v0.58 that was a square block,
sized by the worst case (diagonals, half a step of margin), so in a row of 0.5 mm pins each pin's way out
shut the ways out of its neighbours, although the clearances leave room for all of them. Now it is
exactly the nodes that would come too close (`router::ring`, RFC §5.3; the proof is in the RFC, and a test
compares every pair of offsets with exact distances). Nothing else about the search changed. Two
threads per run, open connections (ferroute's own count):

| Board | Limit | Seed | v0.58 | Now |
|---|---|---|---|---|
| video | 1200 s | 1 | 131 | 2 |
| stm32h7-hdmi-sodimm | 600 s | 1, 2 | 38, 16 | 0, 0 (after 271 and 293 s) |
| | 1200 s | 1 | 12 | 0 (after 290 s) |
| scalenode-cm4 | 600 s | 1, 2 | 56, 86 | 56, 57 |
| | 1200 s | 1 | 53 | 54 |
| xerxes | 600 s | 1 | 51 | 12 |
| | 1200 s | 1, 2 | 10, 11 | 10, 11 |
| discretesim-hwtest | 600 s | 2 | 56 | 22 |
| | 1200 s | 1 | 31 | 16 |
| rp2350-pico2-bb48 | 300 s | 1 | 55 | 56 |
| | 900 s | 1 | 46 | 44 |
| seven | 300 s | 2 | 22 | 9 |
| | 900 s | 1 | 7 | 5 |
| CM5 Minima | 600 s | 1, 2, 3 | 17, 19, 16 | 20, 15, 13 |
| One-Air-Max | 600 s | 1 | 6 | 3 |
| Coldfire | 600 s | 1 | 15 | 6 |
| StickHub | 600 s | 1, 2 | 21, 23 | 12, 12 |

Runs with a time limit vary with the clock: repeats of the same program gave 56 and 59 open on
scalenode-cm4 (600 s) and 22 and 27 on discretesim-hwtest (600 s).

The last four are KiCad's demo boards, which had no part in the choices. The six-layer board of 1130
connections (408 open) is complete on seeds 1, 2 and 3, with and without its given vias as parts, in
915 to 1662 s on two threads; a four-layer board of 352 connections goes from 5, 7, 4 to 3, 2, 3 open
(600 s). scalenode-cm4 and rp2350-pico2-bb48 gain little, and xerxes nothing with 20 minutes: there
v0.57, which still negotiated in other ways instead of swapping, left 3, 8 and 8 open.

The small test boards, which are complete either way, get a little better without a time limit (`ci`
suite and fixtures, seeds 1 to 5, 115 results each):

| | v0.58 | Now | Lattice alone, v0.58 | Now |
|---|---|---|---|---|
| Track, mm | 23 819 | 23 656 | 24 046 | 23 873 |
| Vias | 928 | 929 | 956 | 938 |
| Weighted cost, mm | 28 221 | 28 058 | 28 658 | 28 267 |
| Slivers, right angles | 18, 15 | 17, 16 | 25, 20 | 33, 25 |
| Bends beside pads | 139 | 157 | 153 | 92 |
| Via jogs | 173 | 153 | 196 | 171 |
| Small sideways steps | 211 | 256 | 242 | 290 |
| Time, s | 1361 | 1595 | 278 | 309 |

The weighted cost is lower on each of the five seeds. There are more small sideways steps, and it takes
17 % longer: the lattice's results are better, so the topological core needs more attempts to beat them.

What came with it:

* **Pairs found by their names stayed together only at first.** Re-routes took their halves for
  ordinary nets and tore coupled pairs apart, also without a time limit.
* **A via costs a pair half as much as another fast net**, since both halves pay.
* **With a time limit, open connections come before matched lengths** on boards of more than 200
  connections: no re-routes for them, and meanders get a sixteenth of the time left at first.

Where a project assigns no net to its classes (scalenode-cm4 has three classes for its pairs, but the
assignments stayed in the schematic), every trace gets the width of the default class, there 0.254 mm;
by hand many are 0.15 mm. `--board-minimums` (900 s) is made for that: rp2350-pico2-bb48 40, 35, 35 → 30,
37, 34 open (seeds 1, 2, 3, v0.57 → now), scalenode-cm4 68 → 48, discretesim-hwtest 38 → 23.

* **Stray ends after the time is up.** The last step has few checks then, and it spent them on ground
  copper: two stubs of an Ethernet pair stayed on CM5 Minima (seed 3). Nets without a pour come first
  now. A last piece of 0.04 mm that KiCad called loose counts as a loose end here, too.

Tried and left out:

* Letting pairs found by their names and other critical nets give way to the last open pads, in a
  window stage of its own at the end. It closes the case it was made for (a pair coupled down the
  middle of a lane), but in ten runs on five boards nothing was gained: xerxes 10, 11 → 10, 11 open,
  the four-layer board 3, 2, 3 → 3, 2, 3, CM5 Minima 20, 15 → 21, 13, scalenode-cm4 56 → 59,
  discretesim-hwtest 22 → 27.
* `--board-minimums` for every net from the first routing on, widened again at the end where there is
  room, instead of only for the nets the windows leave open (900 s, seed 1): discretesim-hwtest 23 → 14
  open, but rp2350-pico2-bb48 30 → 30 with 14 % more track and scalenode-cm4 48 → 49. One seed each,
  so worth another look for boards like the first.
* Making room for meanders by moving the traces beside a net that is too short. On CM5 Minima it took
  190 of the 600 s, no more rules were met (19 against 18 unmet), and 24 connections stayed open.
* Taking a negotiation for stalled from 20 instead of 40 nets in conflict on; a quarter of the time for
  shortening matched nets; counting coupled pairs before open connections when the pairs' lead-ins are
  judged. Each was better on some boards and worse on others.

## Short time limits: where the time went

Four changes for boards with a time limit, found by following the clock through runs of 300 s on one
thread, a quarter of the computing time of the tables above. Open connections, seeds 1 and 2:

| Board | v0.60 | Entries on every layer | Shorter stages | Finer lattice |
|---|---|---|---|---|
| discretesim-hwtest | 38, 28 | 36, 57 | 35, 38 | 6, 11 |
| scalenode-cm4 | –, 80 | –, 89 | 73, 89 | 77, 72 |
| rp2350-pico2-bb48 | 60, 69 | 52, 47 | 45, 44 | 47, 51 |
| xerxes | 10, 10 | 12, 13 | 7, 6 | too big for it |
| seven | 10, 12 | 9, 10 | 10, 8 | 8, 8 |
| stm32h7-hdmi-sodimm | –, 0 | –, 0 | 0, 0 | 0, 0 |

* **Through-hole pads were entered on two or three layers only.** A pad keeps its twelve best
  break-outs, and those of all layers were counted together, so some layers got none: a pin with room
  on the back alone was "no room". Twelve are kept per layer now. This also holds without a time limit.
* **The stitching after the cut of the pours could take all the time.** What the cut opens was routed
  again in every other way to negotiate, for up to 310 s, and no windows came after it. On boards of
  more than 100 connections it is one routing with swaps now, in half of the time left.
* **Coupled pairs take a quarter of the time at most**, not half.
* **The pours are cut before the first windows.** Where less than one in 40 connections was open, the
  windows came first and could use the time up; the cut then opened 15 to 25 ground pads with no time
  left to join them.
* **A lattice with half the pitch** (`--finer 2`, the default for boards of more than 200 connections
  whose lattice has at most a million nodes then). Prices keep their lengths. Traces find the room
  between two lines: the first routing leaves 3 and 8 instead of 15 and 16 nets open on
  discretesim-hwtest, 14 and 16 instead of 25 and 29 on scalenode-cm4. It is the fineness that helps, not how the vias fit: a *wider* pitch matched to the
  distance between two vias changed nothing (40, 41 against 36, 47 open; xerxes 15, 17 against 3, 7).
  Without a time limit the small boards get 1 % cheaper on it in 2.6 times the time (`ci`, lattice alone,
  seeds 1 to 3), so there it stays an option.

KiCad 10 finds no error in these results that is not in the board file already, and the same open
connections.

**What is left on rp2350-pico2-bb48 and scalenode-cm4 is not time**: rp2350 has 48 open after 35 s and
45 after 300 s. Nor are they full: for any rectangle, the nets that must cross its edge can be compared
with the traces that fit between the pads there, and the tightest large one is 40 % used on both, with
the traces as wide as the rules ask. Part of it is the rules. The designer of rp2350 drew three quarters of the
track 0.127 mm wide, where the net class says 0.1778, and used the ground layer for signals (with both,
19 to 32 stay open instead of about 46). On scalenode the classes for 0.15 and 0.18 mm exist, but the
published project assigns no net to them, so everything is 0.254 mm wide. The result now says so when
most of the open nets belong to a class much wider than the board asks for.

## Vias to the planes: pads that share one, and pads that cost their net

The negotiation on rp2350-pico2-bb48 never settles: in round 40, 107 of 130 routes are still in
conflict over 640 places. Six in ten of those places are contested by vias that take a pad of +3.3 V
or GND to its plane, 58 of them only by two such vias of the same net. Every pad got a via of its own
there, and nothing else was allowed.

* **Pads close together may share a via** (`plane::together`: up to six pads, each within 5 mm of
  the next, are one job). Each takes its own way to the plane or joins the copper of its
  neighbour. A via of its own is the better supply, so joining costs as much as another via at first, and
  less the longer nets fight for the room. Without that price every pad that had a neighbour shared: on
  `bga_planes` 13 vias were left of 50 that nobody was fighting over. With it the whole `ci` suite keeps its
  vias, and on rp2350 203 contested places are left of the 640.
* **A pad without a way out cost its whole net**, in two ways. Where one pad of a net had no break-out,
  the net was not routed at all; and a net without copper always grew from its first pad, so if that one
  was shut in, the others were not joined either. Both happen most in the stitching after the pours are cut,
  when the copper of the other nets stands: seven lost 17 connections of its 3.3 V supply to one pad.
  Now only the pad itself stays open, and what is left over grows from another pad. Swaps start from a
  different pad each time. This also holds without a time limit.

300 s, one thread, seeds 1 and 2, on the lattice each board gets by default:

| Board | Before | Shared vias | And no net lost to a pad |
|---|---|---|---|
| rp2350-pico2-bb48 | 47, 51 | 35, 26 | 26, 30 |
| scalenode-cm4 | 77, 72 | 67, 71 | 34, 40 |
| discretesim-hwtest | 12, 8 | 13, 13 | 9, 11 |
| xerxes | 12, 6 | 6, 6 | 7, 12 |
| seven | 8, 7 | 24, 24 | 10, 10 |

discretesim on seeds 3 and 4 went from 13, 13 to 8, 6. The loss on seven is small but the same on
both seeds (which hardly differ there), and xerxes moves by as much from run to run of one program: what
it leaves open is GND where a trace cuts a pour apart. Runs that stop at the clock are not
repeatable to the last connection.

## Pours as they will be, not as they are drawn

The first routing of a board sees its pours as they were drawn. On scalenode-cm4 130 of 454 connections
look made that way, most of them by ground and supply areas on the two outer layers, which the traces
then cut to pieces. What the cut opened had to be found a way afterwards, between finished traces: of the
connections left open after the first routing, 14 to 25 were ground pads that had never been asked about.

* **A net with a plane counts on the plane alone** (`uncut::view`): where it has a pour on a layer that
  traces of other nets avoid, the pours on the other layers join nothing while the board is routed first.
  They are filled at the end and join what they reach. Of every net only the largest piece counts, as
  in the stitching. This applies as long as most of the board is still to be routed; on a board that is
  nearly done, its pours are what they look like, and the pads they join need no vias.
* **The stitching goes on after a round that gains nothing** (`engine::rounds`). Such a round ended it,
  but the first one often opens as much as it closes and the second gains most (67 → 66 → 37 open).
  It goes on from there once, and after a worse round tries again without ripping anything up. The best
  state counts.

300 s, one thread, seeds 1 and 2:

| Board | Before | Now |
|---|---|---|
| rp2350-pico2-bb48 | 26, 30 | 27, 26 |
| scalenode-cm4 | 34, 40 | 17, 27 |
| discretesim-hwtest | 9, 11 | 4, 4 |
| xerxes | 7, 12 | 9, 7 |
| seven | 10, 10 | 6, 6 |
| stm32h7-hdmi-sodimm | 0, 0 | 0, 0 |

On boards without pours on their outer layers nothing changes: `ci` on seeds 1 to 4 and `bga_256_4l` on
seeds 1 and 2 end with the same copper.

**Searches know the nearest target.** A path search was led by the distance to the box round all its
targets, which says little when a net has several pads left to join. Now it is the distance to the nearest
target, with a box round each (`search::boxes`). On discretesim-hwtest a search for several targets visits
a seventh of the nodes, on seven half of them, on rp2350-pico2-bb48, mostly nets with two ends, hardly fewer.
`ci` takes 31 % less computing time (seeds 1 to 4) at 0.1 % less weighted cost.

## Tried on the public benchmark boards without gain

Open connections, seed 1, two threads.

* Windows that see the pours as they really are: cut again after each gain, which counts only if
  fewer connections are open then. discretesim-hwtest 30 → 39 open, scalenode-cm4 64 → 64 (1200 s).
  The stitching after the windows closes most of what they open, so refusing it only costs moves.
* Around the swaps, whose own plateau is about 20–27 open on seven, 66–70 on
  rp2350-pico2-bb48 and 73 on discretesim-hwtest. It stays there whatever they start from (6, 12 or
  50 rounds of negotiation) and with a price of 2 to 100, wider search windows, a lattice of 0.17 to
  0.5 mm, one more layer, moves that only tidy nets, length as a second goal, and traces that hug
  others. Searches with a weighted estimate (×1.4) take more steps and end no better (77 instead of
  73 open).
* A quarter to a half of what stays open on finished boards are pads that need a via to their pour.
  Asking for those vias from the start leaves 27 instead of 44 open after the first routing on seven,
  but the pours are cut again afterwards, into other pieces: finished boards after 300 s end between
  6 better and 8 worse. So does routing every net again after the first cut.
* A planned fan-out of fine-pitch pins. Before building one, rp2350-pico2-bb48 was given the best there
  is: the designer's own traces and vias round the chip (62 pins, 35 vias) as fixed copper, with the
  designer's widths. Seeds 1 and 2 leave 34 and 39 connections open, against 29 and 29 without them, and
  the pins whose vias were given stay open as well. Leaving the pins is not what fails.
* Other price schedules for the negotiation, as FPGA routers use them (present price growing by 1.15 or
  1.3 instead of 1.6 per round, capped at 100 or 1000, twice the history, 150 rounds): 47 to 54 open
  on rp2350-pico2-bb48 against 45. Under every schedule about 105 of the 130 routes stay in conflict
  from the tenth round on, so the prices are not what keeps them there.
* Searches that first look backwards from their targets (perimeter search: 200 or 1000 nodes, whose
  exact cost then guides the search and tells at once when no way leads there). On discretesim-hwtest
  18 % fewer nodes are visited, on rp2350-pico2-bb48 half as many, but the look costs as much as it
  saves (5.6 → 6.8 ms and 1.2 → 1.0 ms per search), and as many connections stay open. What makes the
  searches large is the crowding all along the way, not the one round the targets.
* Searches that also count the via a target on another layer takes: 3 to 8 % fewer nodes, but then a
  layer change anywhere along the way looks as good as one that has a reason. Over eight seeds of `ci` 2 %
  more vias and 0.23 % more weighted cost.
* Repair by large neighbourhoods (after MAPF-LNS2: all nets stay routed, and 1 to 8 of those in
  conflict are routed anew as long as fewer pairs of nets are in conflict then). Eight random boards
  with one layer: 236 open without, 84 with swaps, 207–228 with it, 81–91 with it and then swaps, in
  2 to 4 times the time. On seven the pairs in conflict fall from 72 to 34, and 24 connections are
  still open.
* On seven, before the break-outs were fixed: signals allowed on the ground layer (18 instead of 14
  open after 500 s), the supplies allowed there (14), all nets allowed there (12); half the pitch in
  the second round of windows for every open connection (10 and 10); the topological core alone (47);
  a price for traces that run along a row of pins (25–29 instead of 24 after the first routing).
* A price on a break-out for the traces inside its ring: rp2350-pico2-bb48 60 → 67 open after the
  first routing. The traces pay already.
* One more stitching round without rip-up, no windows until only a fortieth of the board is open, and
  matched lengths as the last stage (1200 s): seeds 1, 2, 3 of xerxes 3, 8, 8 → 9, 8, 13 and of
  discretesim-hwtest 30, 42, 33 → 34, 37, 37.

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
* Another order of the nets in every round of the negotiation (there and back, sweeps from two,
  four or eight sides, at random), for rows of 8 to 20 pins at 0.4 mm whose traces all run side
  by side on one layer. Over eight shifts against the lattice 13, 41 and 61 connections of 12, 16
  and 20 pins stay open after the first routing; the other orders give 12–17, 34–46 and 53–65.
  Four times the rounds leave 0, 6 and 10, the swaps 4, 13 and 19, the topological core none. On
  two layers the lattice has no trouble with such rows.
* Small windows laid out exactly by a SAT solver (`batsat`): each piece of trace in the window is a
  path of lattice steps, and the clauses are the rings, holes, vias, break-outs and bends of the
  router, so a solution is legal. A window has about 11 000 variables and 80 000 clauses on one
  layer, 90 000 and 1.5 million on two. Straight after the first routing it closes 23 of 63 open
  connections of twelve dense two-layer boards, but a whole run closes all of them without it. On
  eight boards with 0.45 mm traces, of which the engine left 38 open, one more stage of ordinary
  windows leaves 33 in half a minute and the same stage with the solver 31, for over 1000 s of
  computing time. On one layer a window without pads seldom has a solution (the traces at its edge
  come in an order that no plane allows), and the solver cannot prove that in 300 000 conflicts.
  What came of it: that stage of ordinary windows was missing on boards of up to 200 connections.
  It now takes turns with the detours (58 random boards: 196 → 161 connections open, none worse).
