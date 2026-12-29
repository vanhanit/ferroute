# EMC and ESD

Four causes make most failures: broken return paths, cables that carry common-mode noise, switching loops, and
edges faster than needed. All are decided by placement and stack-up, and expensive to fix afterwards.

## Emission
- Whole ground plane next to every signal layer; four layers instead of two is the most effective single measure.
- All connectors on one side of the board, if possible, so that noise current does not flow across it between cables.
  Clocks and switching regulators away from connectors.
- Slow the edges: drive strength, 22-33 ohm at the source, gate or boot resistor at regulators.
- Filters right at the connector, before any trace couples behind them: capacitor to the chassis or ground at the pin,
  bead or common-mode choke in line. Filter input and output traces must not run side by side.
- Fences of ground vias along the board edge, stitching of all ground pours, no floating copper, heat sinks grounded.
- Input filter of a switching regulator: LC with the corner a decade below the switching frequency, damped with bulk ESR;
  its output impedance below the converter's input impedance, else it oscillates.
- Spread spectrum helps with peaks, if the chip offers it.

## Immunity and ESD
- Everything a finger or cable can touch needs a path: connector, buttons, antennas, slots in the case, SD cards, displays.
- TVS at the connector, the trace passes through its pad, then goes to the chip; its ground with two or more vias right to
  the plane. Every mm between TVS and line or ground adds voltage: 1 nH at 30 A/ns is 30 V.
- Series resistor between TVS and chip (22-100 ohm, where the signal allows) takes the rest.
- Reset, enable and interrupt lines: capacitor at the chip, no long high-impedance traces.
- Surge and burst on long cables and supplies: MOV/GDT and TVS in stages with impedance in between; `safety.md` for
  mains.
- Vehicles: load dump, cranking, reverse battery (ISO 7637-2, ISO 16750-2): 40 V parts at 12 V nets as a minimum.

## Shields and chassis
- Cable shields to the case or chassis area at the entry, all round, not over a pigtail or a signal ground trace.
- USB/Ethernet shell: directly or over capacitor || 1 Mohm to ground, as the case demands. Offer both footprints.
- Ethernet: 75 ohm / 1 nF / 2 kV termination of the centre taps to chassis, gap between chassis and ground bridged only by
  high-voltage capacitors.

## Prepare for the test
Unfitted footprints: snubbers, common-mode chokes (bridged with 0 ohm), shield can, extra capacitors at connectors. They
cost nothing and save a board revision.

## Check
`pcb.py route check` prints ferroute's report on missing reference planes, layer changes without return via, crosstalk and
far-off capacitors. Look at each line that names a clock, a pair or a connector signal.
