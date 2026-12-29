# Price steps: a snapshot of late 2026

Collected from the fabs' pages through web search, not from an order. Use it for early choices, look at the live page
before promising anything.

**JLCPCB, bare boards.** 0.45 mm vias with 0.3 mm drill are free; smaller drills or pads ≤ 0.4 mm cost extra. Track/space
about 0.127 mm on 2 layers and 0.09 mm on 4+ (stay at 0.127-0.15 unless forced). Via-in-pad filled and capped is included on
6 layers and more, charged on 4. Blind and buried vias are not in the standard service. 2 oz needs wider tracks (0.15 mm+).
Default 4-layer build JLC04161H-7628: 0.21 mm outer dielectric; JLC04161H-3313: 0.1 mm.

**JLCPCB, assembly.** Economic: setup about 8 $, parts on one side, down to 0402 and 0.5 mm BGA pitch, limited finishes and
thicknesses. Standard: about 25 $ per side, both sides, all options. Extended parts about 1.5-3 $ per line, basic and preferred
without that fee in Economic. About 0.0016 $ per joint; through-hole parts by hand cost more each. Placement of 5 to
20 boards is therefore mostly fixed cost: fewer lines, one side.

**Eurocircuits.** Pooling classes: 6C (0.15 mm track/space, 0.25 mm finished drill) is the default and cheapest; the smallest
feature anywhere sets the class of the board.

**PCBWay and others.** 0.15 mm / 0.3 mm drill in the standard price; assembly quoted per job, parts sourced for you.

**At home or by hand.** 0805/0603, SOIC, SOT-23, 0.65 mm pitch and wider, no bottom-only pads, 1.27 mm or 2.54 mm headers; a
stencil for a few dollars and a hot plate make 0402 and QFN possible.

## What lowers cost without harming the design

- One value instead of three close ones; the assembler's basic resistors and capacitors in 0402/0603.
- All parts on one side; through-hole connectors only where force acts on them.
- Two regulators of the same type instead of two types.
- Round outline features by milling, no inner sharp corners (tool radius 0.5-1 mm); rectangular boards panelise best.
- Test points and programming header instead of an expensive connector; Tag-Connect style pads cost nothing per board.
- A module instead of chip, crystal, matching, antenna and certification at low numbers.
