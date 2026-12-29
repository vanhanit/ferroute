# Switching regulators

## Drawing
- Start from the maker's circuit for these voltages; run `calc buck` or `calc boost` as a check.
- Inductor: 20-40 % ripple current at the highest input; saturation above peak current incl. current limit;
  shielded. Smaller ripple means a larger part and a slower response.
- Input capacitor: ceramic with enough RMS current rating (`cin_rms`), twice the input voltage, plus bulk with ESR
  behind long cables. Output: from ripple and load step; count the capacitance that is left under DC voltage.
- Feedback resistors: 10-100 k total; the lower one near the value of the datasheet; feed-forward capacitor
  as an unfitted option.
- EN with a divider as undervoltage lockout, bootstrap 100 nF (series resistor of 0-10 ohm as an option to slow the
  edge), snubber footprints (unfitted) at the switch node above about 2 A.
- Frequency: high makes parts small, low makes less heat. Keep it and its harmonics away from radio bands and
  sampling rates (2.1 MHz in cars avoids AM).
- Light load: pulse skipping saves current, but makes low-frequency ripple; force PWM for sensitive analog.

## Layout, in this order
1. **The hot loop.** Buck: input ceramic, high-side switch, low-side switch, back to the capacitor's ground.
   Boost: switch, diode, output capacitor. Currents jump here within nanoseconds, each nH makes spikes. The small
   ceramic goes right at the pins, same side, no via, area of a few mm². Solid ground directly below.
2. **Switch node:** short and just wide enough. Its voltage jumps, so it is a radiating plate: no pour larger than
   the current needs, no copper of quiet nets beside it, none below on the next layer except ground.
3. **Inductor** close to the switch pin; no sensitive traces below it.
4. **Output capacitor:** its ground beside the ground of the input capacitor, so that ripple current does not run through
   the board's ground.
5. **Feedback:** divider at the FB pin, thin trace from the output capacitor or the load, on the far side from switch
   and inductor, over ground.
6. **Analog ground** (AGND, compensation, soft start) as a small island joined at one point, where the datasheet says.
7. **Heat:** exposed pad with a via array (`thermal.md`), pours on VIN, output and ground.
8. Vias for the current in groups; input and output with their pours, not thin traces.

## Net classes
`VIN`, `VOUT`: `current_a`. Switch node: `current_a`, `max_vias = 0`. FB and sense: a class of their own with more
clearance (0.3 mm). Lay loop, switch node and FB by hand in `.routes` or as `[[zone]]` rectangles.

## Isolated and offline
Flyback and others: creepage across the barrier first (`safety.md`), then two hot loops (primary with the clamp,
secondary with rectifier and first capacitor), Y capacitor right between the two grounds, transformer construction
from the maker's reference. Offer a certified module when quantities are under some thousand.

## Before release
Peak current below saturation at the lowest input; ripple current of all capacitors; heat at the highest
ambient; minimum on-time (`D_min / f_sw`) above the chip's; no-load and start into a full load.
