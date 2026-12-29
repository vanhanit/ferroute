# House rules

They apply to every board. Leave one only with a reason written in `design/status.md`. A project may
add or change rules in its own `design/house-rules.md`.

**HR-1 Bypass capacitors.** Each supply pin gets its own capacitor, right at the pin. The smallest value
stands closest, larger ones behind it. The supply comes in over the largest, then the smaller, and
reaches the pin last. Capacitor and pin are on the same side of the board, joined by a trace, not
through a via; the ground via sits at the capacitor's ground pad.
*Why:* the loop capacitor - pin - ground is an inductance, and the smallest capacitor works at the highest
frequency, where a millimetre counts. *Checked by* `place check` (order, side, distance) and
`route check` (path of the copper). Tell the tool which pin a capacitor serves with `decouples="U1.24"`;
`place check` also names supply pins that have no capacitor within 5 mm.

**HR-2 Fast signals.** Clocks and other fast edges are placed so that source and load are neighbours, and
are routed first, short, on one layer, over an unbroken ground plane. No via if it can be avoided; if
one is needed, a ground via stands beside it. *Checked by* `max_vias`, `length_max_mm` and
`frequency_mhz` of the net class, and by ferroute's report on reference planes.

**HR-3 Crystals.** The crystal stands next to its pins, its load capacitors next to it, with ground
around and nothing fast beside or below it. The capacitors are calculated from the crystal's CL, the
chip's drive is checked against the crystal's ESR (`calc crystal`). *Checked by* `place check` (< 6 mm).

**HR-4 Ground and stack-up.** The stack-up is chosen before placement and fits the design. Every signal
layer has a solid ground plane next to it. No signal crosses a gap in its plane, return currents do not
run through sensitive areas, and pours of the same net are stitched. *Checked by* ferroute's
return-path report and by eye on the plane layers.

**HR-5 Groups.** Parts of one function stand together, ordered so that the most critical connection is
the shortest. The groups then stand and turn so that the connections between them are short, straight
and uncrossed. *Checked by* ratsnest length, crossings, the turning hints and the switching loop of buck converters in
`place check`.

**HR-6 Fixed parts first.** The outline, mounting holes, connectors, buttons, displays, antennas and
heat sinks are placed and locked before anything else. *Checked by* `place check` (connector at the
edge, parts inside the outline).

**HR-7 Pairs and groups with timing.** Differential pairs are placed so that both halves run coupled and
equally long without meanders. Buses with timing (memory, RGMII, parallel cameras) are placed so that
their lengths come out alike, then tuned within the budget of the standard or the datasheet.
*Checked by* `gap`, `skew_mm` and `[[match]]` in KiCad's DRC and in ferroute.

**HR-8 Corners.** No 90° corners, no acute angles, no pointed joints; branches leave at 90°, bends are
45°, or curves if the user prefers them (ask once, note the answer). *Why:* sharp inner corners trap
etchant, and at GHz speeds the wider corner is a discontinuity. *Checked by* `route check`.

**HR-9 Rules before copper.** No trace is drawn before the net classes exist: width from current,
geometry from impedance and the real stack-up, clearance from voltage, vias from the fab's free sizes.
Every net that differs from the default has a class. *Checked by* ERC, DRC and `board rules`.

**HR-10 Component side first.** Traces stay on the component side. When one has to change layers, it is a
slow, low-power one; clocks, pairs, RF and switching nodes stay.
