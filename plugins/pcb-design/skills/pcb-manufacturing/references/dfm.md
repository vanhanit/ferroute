# Checklist for manufacture and assembly

Numbers are common limits of good standard services; the chosen fab's page wins.

**Board**
- Track/space ≥ 0.15 mm where possible, annular ring ≥ 0.13 mm (0.15 for class 6), drill ≥ 0.3 mm, aspect ratio thickness : drill ≤ 8:1.
  Stock footprints of radio modules and power chips hold 0.2 mm thermal vias (`drill_out_of_range`): copy the footprint to the
  project with fewer 0.3 mm holes, 0.5 mm apart (`board sync` reads it again after each change), or set `min_drill` and pay.
- Copper to edge ≥ 0.3 mm milled, ≥ 0.4-0.5 mm V-cut; holes to edge ≥ 0.5 mm; hole to hole ≥ 0.5 mm.
- Solder mask web between pads ≥ 0.1 mm (0.08 green at some), else one opening; mask expansion 0-0.05 mm.
- Copper on both sides alike (balance), no isolated slivers, no acute corners.
- Slots and cut-outs on `Edge.Cuts` as closed lines; plated slots as oval holes in the footprint. Mark NPTH as such.
- Text ≥ 1 mm high, 0.15 mm line (0.8 mm is the least readable), not on pads. Name, revision, date on the board; polarity,
  pin 1, voltage and connector names where a user plugs in.

**Assembly**
- Distances: small parts ≥ 0.25 mm, better 0.5; to BGA 2-3 mm for rework; to through-hole pins on the solder side 3 mm (wave, selective).
- Fiducials: three, not symmetrical, 1 mm copper with 2 mm mask opening, on each populated side; two local ones for pitch < 0.5 mm. Many
  pooling assemblers add them on the panel rail: ask or read their page.
- Rails of 5 mm if the board has parts within 3-5 mm of two parallel edges, or is smaller than the machine's limit (about 50 mm).
  Panel: V-cut for straight edges, tabs with mouse bites for others; parts ≥ 3 mm from the cut, ceramics parallel to it.
- Tombstones (0402 and below): the same copper at both pads, thermal relief on plane pads, traces of the same width.
- Exposed pads: paste in windows, 50-70 % coverage; vias in them ≤ 0.3 mm or filled. Vias in other pads only filled and capped.
- Vias next to pads: at least 0.1-0.15 mm of mask between, tented.
- Polarised parts in one or two directions; pin 1 marks visible after assembly; reference texts beside the part.
- Heavy or tall parts on one side only (they fall off in the second reflow). Moisture-sensitive parts and maximum reflow temperature noted.
- Connectors and through-hole parts: hole = pin + 0.2-0.3 mm; relief to planes, 4 spokes.

**Test**
- Test point (1-1.5 mm pad) for each rail, ground, reset, debug, one UART; on one side, 2.54 mm apart if a fixture is planned.
- Power up in steps: jumpers or 0 ohm links between regulator and load on a first revision.
- Firmware loading: connector or pads reachable in the case.
