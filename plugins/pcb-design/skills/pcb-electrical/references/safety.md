# Dangerous voltage, isolation, batteries

This reference helps to lay out a board that a test lab will accept; it does not replace the standard or the lab. Tell the
user that plainly when a board carries mains or more than 60 V DC / 30 V AC RMS, and ask which product standard
applies (IEC 62368-1 for electronics, 60335 household, 61010 measuring, 60601 medical, 60950 is withdrawn).

## Prefer to avoid
A certified AC/DC module or an external adapter keeps hazardous voltage off the user's board. Recommend it unless there is
a reason against it.

## Distances
- **Clearance** (through air) protects against flashover, depends on peak and transient voltage, altitude, pollution.
  **Creepage** (along the surface) protects against tracking, depends on RMS voltage, pollution degree and the board
  material (FR4 is usually material group IIIa/b).
- Usual planning values for 230 V mains, pollution degree 2, up to 2000 m, overvoltage category II:
  basic or functional between L and N before the fuse about 2.5-3 mm; basic insulation to protective earth 2.5-3 mm;
  **reinforced insulation mains to touchable secondary: 6.4 mm creepage at 320 V working voltage is common, 8 mm is
  the usual design target.** Read the exact values from the applicable standard's tables for the real working voltage.
- `calc spacing` gives IPC-2221 values for functional spacing. They are not enough for isolation.
- A slot of 1 mm or more under optocouplers and transformers lengthens the creepage. Below the barrier no copper on any
  layer, no text, no mounting screw that shortens the path. Inner layers count too: distance through the board material.
- Keep-out rectangle over all layers in the board file, and clearance classes with `voltage` on both sides.

## Parts across the barrier
Certified optocouplers, digital isolators (wide-body, 8 mm), Y1/Y2 capacitors, transformers with documented insulation. X2
capacitors between L and N with a discharge resistor (several in series for their voltage), fuse in L first, varistor after
the fuse, NTC or inrush limiter, protective earth with a wide, screwed connection that comes off last.

## Drawing and marking
Primary and secondary in separate frames with the barrier as a line; a warning on the sheet and the silkscreen, the
fuse's rating beside the fuse, symbols for earth and danger. Outline the hot area on the board.

## Testing
The first power-up with an isolating transformer, current limit and nobody touching; high-potential test in production.
Do not guide a layperson to work on live mains; suggest someone qualified.

## Lithium cells
Protection circuit, certified cell (IEC 62133, UN 38.3 for shipping), thermal sensor, fuse, charge within the cell's
limits, room for swelling, no heat source beside it, no sharp pins below it.
