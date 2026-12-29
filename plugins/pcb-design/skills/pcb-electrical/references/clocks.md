# Crystals and clocks

## Crystal
1. From the crystal's datasheet: CL, ESR (maximum), C0, drive level, tolerance. From the chip's: transconductance
   or gm_crit_max, or the largest ESR; internal load capacitors, if it has them.
2. `calc crystal --cl 18p --esr 60 --f 8M --gm 25m`: capacitors `C = 2 (CL - Cstray)`, stray 2-5 pF (pins and board; ST
   reckons with 2-3), start-up margin
   at least 5. Too little margin: a crystal with lower CL or ESR, not smaller capacitors against its CL.
3. Drive level too high: series resistor at the chip's output, start with the reactance of the capacitor.
   32 kHz tuning forks take 0.5-1 µW and break above that.
4. Layout: crystal within a few mm of the pins, traces short and alike, load capacitors with a short common ground
   back to the chip's ground pin. Ground fill around, ground plane below (some makers want it cut away right under
   the pads to lower stray capacitance; follow theirs). No other trace beside or below. No vias.
5. The metal case of a four-pad crystal goes to ground.

Which pads belong to the crystal differs: in common 3225 parts 1 and 3 are the crystal, 2 and 4 the case.

## Oscillators and clock lines
- Oscillator module: own bypass capacitor and a bead or resistor in its supply, series resistor (22-33 ohm)
  at its output, so that driver plus resistor match the line.
- One driver, one load per line. Several loads need a buffer, or a daisy chain where each stub is short against
  `calc critical` of the edge.
- The edge counts, not the frequency: a 1 MHz clock with 1 ns edges is a fast signal. Choose the lowest drive
  strength that works; it is the cheapest EMC measure.
- Routing: first of all signals, component side, over whole ground, three widths from others, no via; if one is
  needed, a ground via beside it. Not along the board edge, not below connectors or inductors.
- Clocks of buses with timing travel with their data (source synchronous): match them as the bus asks.
- Jitter-sensitive clocks (ADC, PLL reference, SerDes): low-noise LDO, differential distribution, away from switch
  nodes.

## Net class
`frequency_mhz` (turns on ferroute's high-speed policy), `max_vias = 0`, `length_max_mm` (10 for crystals),
clearance 0.2-0.3 mm.
