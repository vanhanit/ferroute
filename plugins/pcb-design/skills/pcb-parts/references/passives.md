# Passives and small parts

Rules of thumb from common practice. The datasheet of the chosen part and of the chip it serves decide.

**Ceramic capacitors.** C0G/NP0 for timing, filters, crystals, RF (stable, small values). X7R (or X5R up to
85 °C) for bypass. Never Y5V/Z5U. X5R/X7R lose capacitance under DC voltage: a 10 µF 6.3 V 0402 may keep
under 3 µF at 5 V. Take the maker's curve, or a voltage rating at least twice the working voltage and the
larger package. Cracks from bending: keep 1206 and up away from the board edge, parallel to it, or use soft
termination on battery and mains inputs.
Values that cover most boards: 100 nF 0402 16-25 V, 1 µF 0402/0603, 10 µF 0805 25 V, 22 µF 0805/1206.

**Bulk capacitors.** Polymer or aluminium for energy and damping: rate at 80 % (aluminium) or 50 % (tantalum
MnO2) of nominal. Ripple current and life at temperature decide, life doubles per 10 K less. A buck's
input cable plus low-ESR ceramics rings to twice the voltage on hot plugging: add bulk with ESR, or a TVS.

**Resistors.** 1 % thick film 0402/0603 by default. Power to half the rating (0402 63 mW, 0603 100 mW, 0805
125 mW, 1206 250 mW). Voltage limits: 0402 50 V, 0603 75 V, 0805 150 V, 1206 200 V: put several in series on
mains. Shunts: Kelvin layout, 1 % with a low TCR. Thin film 0.1 % only where accuracy asks for it.

**Inductors.** Saturation current above peak current (`calc buck`), at temperature, 20-30 % drop as the limit;
RMS current for heat; shielded for low noise; SRF well above the switching frequency. Ferrite beads: the
impedance is at 100 MHz without DC; at half their current little is left. A bead and a ceramic resonate:
damp it, or leave it out.

**Crystals.** Load capacitors from `calc crystal` with the crystal's CL and 3-5 pF stray; ESR against the
chip's limit; drive level; frequency tolerance summed with temperature and aging (USB full speed 2500 ppm,
Ethernet 50 ppm, BLE 40-50 ppm). 3225 four-pad is the common, cheap package. An oscillator module costs more and
always starts.

**Protection.** TVS: standoff voltage just above the highest normal voltage, clamping below the chip's limit
at the surge current, low capacitance on data (USB 2 < 3 pF, USB 3/HDMI < 0.5 pF). Polyfuses trip at about
twice the hold current, slower when cold, and lose hold current with heat. Fuses: 75 % of rating
continuous, breaking capacity above the source's fault current. Reverse polarity: P-MOSFET or ideal diode
rather than a Schottky above about 0.5 A.

**MOSFETs.** RDS(on) at the gate voltage really applied (3.3 V logic needs a 2.5 V-rated part), VDS 1.5-2x the
supply with inductive loads, gate pull-down so that it is off in reset.

**LEDs.** `calc led`. 1-2 mA is plenty for modern indicator LEDs. Check the pin's current limit.

**Connectors.** By mating part, current per pin (derate when several carry current), cycles, retention, and
through-hole tabs where a cable pulls. Keep one type per function so that cables cannot be swapped.
