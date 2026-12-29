# Supply distribution, decoupling, ground

## Decoupling
- One 100 nF (or what the datasheet says) per supply pin, plus one 1-10 µF per chip or per side, plus bulk where
  the supply enters the board. High-current cores need more small ones; see the maker's PDN guide.
- What counts is the loop inductance: pad, trace, via, plane, pin. A 0402 with short wide connections and vias
  right at the pads has about 0.5-1 nH, a 2 mm thin trace adds that much again. So: closest first, smallest
  first (HR-1), wide short traces, ground via at the pad, no via between capacitor and pin.
- With supply and ground planes less than about 0.1-0.25 mm apart, the planes spread the current, and the position
  of the larger capacitors hardly matters; the connection of each to the planes still does.
- Same value in the smallest package and several of them beats a decade ladder of values, whose resonances
  between neighbours can peak. Ladders are fine if the chip's guide shows one.
- Target impedance: `calc pdn`: allowed ripple voltage / current step, held up to the frequency where the
  package's own capacitance takes over (about 50-100 MHz).
- Analog and PLL supplies: a filter of 1-10 ohm or a bead with at least 1 µF behind it. Check the drop, and that bead and
  capacitor do not ring: the capacitor with some ESR, or a resistor instead.

## Traces, pours, vias
- Width from `calc track` at 10 K rise for normal boards, 20 K if hot spots are accepted. IPC-2221 is
  conservative outside, IPC-2152 more exact. Then check the voltage drop: resistance = 0.5 mohm per square at 1 oz.
  A 3.3 V rail should lose less than 1-2 % to the farthest load.
- Above about 2-3 A use pours instead of traces, on both sides, joined by vias at both ends.
- Vias carry 0.5-1 A each (0.3 mm drill). Spread them where the current enters, else the first ones take it all.
- Connector pins, fuses, shunts and coils have their own limits; follow the current through all of them and back.
- Star or tree from the regulator: loads with large steps get their own branch; sense the output at the load
  if the regulator can.

## Ground
- One unbroken plane. The return of a slow signal takes the path of least resistance, that of a fast one (above
  about 100 kHz) runs right below its trace. Place noisy parts so that their return does not pass sensitive ones.
- Every ground pad gets its own via. Shared vias and long traces to ground add common impedance.
- Chassis: connect shields and mounting holes on purpose; at several points for emission above 30 MHz, over a
  capacitor (with a large resistor across it) where a DC path is unwanted.

## Input
- Order: connector, fuse, TVS, reverse polarity protection, filter, bulk, regulator. The TVS clamps to the
  ground of the connector.
- Inrush: large capacitance after a switch or hot plug needs a soft start. USB allows 10 µF directly on VBUS.
- Sequencing: read the controller's and FPGA's rules; hold resets until all rails are good.
- Back-powering: a signal from a powered board into an unpowered one feeds it through the input diodes. Series
  resistor, or a buffer with IOFF.
