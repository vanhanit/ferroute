# Layout checklist

**Rules**
- Net classes exist and fit: widths from currents, impedances from the real stack-up, clearances from voltages, fab limits.
- DRC with zones refilled: 0 errors, 0 unconnected; exclusions looked at one by one; schematic parity clean.

**Placement**
- Connectors, holes, display, buttons at the places of the case; mating cables and screw heads have room; heights.
- Groups by function, critical connections shortest, hot parts away from sensors, antennas free.
- HR-1: smallest capacitor at the pin, same side, ground via at its pad.

**Supply**
- Follow each rail from source to farthest load: width, number of vias, capacitor before pin, no bottleneck in pours
  (between vias, at connector pins).
- Switching loop area, switch node size, feedback route, ground of input and output capacitors.
- Exposed pads with vias, copper for heat, sensors apart.

**Signals and return paths**
- For each fast net: length, vias, reference plane whole below it, ground via at layer changes, distance to others.
- Pairs coupled, equally long, no stubs, ESD in line. Matched groups inside their budget.
- Crystal loop; nothing below it.
- Planes on each layer looked at alone: slots, thin necks, islands, traces that cut the ground.

**Analog, RF, isolation**
- Digital returns do not cross the analog part; guard rings; Kelvin connections.
- 50 ohm line geometry, via fences, antenna keep-out on all layers, matching network positions.
- Creepage and clearance, slot, inner layers, screws, text in the barrier.

**Manufacture**
- `pcb-manufacturing/references/dfm.md`: edge distances, mask webs, paste, tombstones, fiducials, polarity marks, text.
- Reference, revision, polarity readable; pin 1 visible; test points reachable.
- Corners (HR-8), acid traps, copper balance.

**Files**
- Gerbers looked at after export, drill table, layer order, BOM and placement agree with the board.
