# Placement

## Order and orientation

1. **Fixed:** what the case or the user decides. Connectors at the edge, overhang as in the footprint's drawing;
   cable forces near holes. Antenna at a corner, its keep-out free on all layers.
2. **Zones:** supply entry near its connector, switching regulators beside it, digital in the middle, analog and
   radio far from the regulators, hot parts apart from sensors and electrolytics. Draw them as rectangles
   first and compare with the area each function needs (sum of courtyards x 2 for easy, x 1.5 for dense).
3. **Turn the big parts.** For each chip list its most critical nets and which side they leave; turn it so that
   this side faces the partner. A turn costs nothing now. Use 0/90/180/270; 45° only for reasons.
4. **Critical groups:** regulator with its loop, crystal, RF chain, memory, sensor front ends: arranged as
   in the datasheet's layout example, then moved as one.
5. **Small parts** at the pin they serve, sorted by how much a millimetre hurts: switching input capacitor,
   smallest bypass, crystal, termination and series resistors at the driver, ESD at the connector, larger
   bypass, feedback divider at the FB pin, pull-ups and LEDs last, wherever they do not disturb.
6. **Align.** Common edges and equal spacing make routing channels, look professional and help assembly.

## Distances (check against the assembler)

- Between small parts 0.25 mm at least, 0.5 mm comfortable, 1 mm round parts that are soldered by hand;
  3 mm from tall parts; 2-3 mm for test pads and rework round BGAs.
- 0.5 mm from the edge with milling, 1 mm and more with V-cut, ceramic capacitors 3 mm or parallel to the cut.
- Leave 1-1.5 mm in front of fine-pitch rows for the fan-out, and room for a ground via per ground pad.
- Second side: costs a second assembly run. Use it only if the board is full, first for large slow parts, test
  points and bypass capacitors under a BGA.

## Functions

- **Buck:** input ceramic across VIN and PGND pins with no via in between (that loop sees the current edges),
  inductor close to SW, small SW copper, output capacitor's ground near the input capacitor's ground, FB
  divider at the chip away from SW and the inductor. With a diode outside the chip the loop runs input ceramic, VIN,
  SW, diode, ground: place these three first, touching; `place check` measures it. See `smps.md`.
- **Crystal:** at the pins, load capacitors on the outer side with their ground to the chip's ground pin, nothing
  routed below on the next layer.
- **USB-C / Ethernet / HDMI:** connector, ESD, (common-mode choke, magnetics,) chip in one straight line, so
  that the pair runs without crossing. If + and - come out crossed, turn the chip or swap at the ESD part;
  many PHYs can invert polarity.
- **Memory:** by the maker's example; data byte lanes face the controller, address side by side, termination at
  the end of the fly-by.
- **Connector fields:** series resistors and ESD parts in a row right behind the connector.
- **Sensors:** temperature and humidity at the edge, away from heat, with slots or thin copper; magnetic ones
  away from inductors and speakers; IMUs away from holes and edges that bend.

## Reading `place check`

| Line | Do |
|---|---|
| ratsnest, crossings | compare before and after each idea; both should fall |
| most crossed | the nets to look at first; often one chip is turned wrongly |
| `HINT X turned to ...` | try it, keep it if the total falls |
| `HR-1 order` / `distance` | `place put` the smallest capacitor again, first |
| `HR-1 side` | capacitor and pin on opposite sides: move, or accept under a BGA |
| full % | above about 60 % on one side expect to need the second side or a larger board |
