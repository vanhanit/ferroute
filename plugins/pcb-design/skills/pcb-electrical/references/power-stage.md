# Motors, bridges, high current, batteries

## Bridges and motor drives
- Loop of bus capacitor, high side, low side: as in `smps.md`, one ceramic per half bridge right across it, bulk
  close behind (100-1000 µF per 10 A as a start; it also takes braking energy, so check the voltage rise).
- Gate loop: driver within about 10-20 mm of the gate, gate trace and its return side by side (0.5-1 mm wide), resistor
  5-50 ohm at the gate, faster off than on with a diode, 10-100 k gate to source. Return to the source pin, not
  to the power ground (Kelvin source).
- Bootstrap capacitor at the driver's pins, at least 10-20 times the gate charge / allowed drop. No 100 % duty.
- Dead time and shoot-through: hardware interlock is better than firmware. Gates low during reset.
- Shunts: Kelvin traces from the inner edges of the pads, side by side as a pair to the amplifier, filter at the
  amplifier. `[[loop]]` in the board file keeps them together.
- Power ground carries the motor current, logic ground hangs on it near the shunt or bulk capacitor. No logic return
  may share copper with motor current.
- Hall, encoder and phase cables: filters and ESD protection at the connector.

## High current
- Under 5 A: pours on both sides. 5-20 A: 2 oz or several layers, many vias, short. Above 20 A: bus bars, soldered
  wire, press-fit studs, or a metal-core board. Always compute heat (`P = I²R`) and drop.
- No thermal reliefs on the high-current pads (`pads = "solid"`), but tell the assembler; hand soldering needs heat.
- Screw terminals and connectors: count contacts, derate 20-30 % when they share current.

## Inductive loads
- Relays, solenoids, valves: freewheel diode at the coil, or Zener/TVS for fast release; MOSFET voltage above the
  clamp. Contacts that switch inductive AC loads: RC snubber or varistor across them.
- Keep the loop small and away from inputs.

## Batteries
- Li-ion: cell protection (over- and undervoltage, current, short) independent of the controller; charger limited to the
  cell's voltage and current, temperature sensing at the cell; no charging below 0 °C. See `safety.md`.
- Fuse at the pack, reverse polarity protection, connector that cannot be plugged wrongly.
- Fuel gauge shunt with Kelvin traces in the return or supply as the chip asks.
- Sleep current: sum regulator quiescent, dividers, pull-ups, leakage of protection. A 100 k divider at 4 V costs
  40 µA: switch it off or use megohms with a capacitor.

## Net classes
Phases, bus: `current_a` with `rise_c = 20`, `voltage` for the clearance. Gate nets 0.5 mm. Sense: pair with a small gap.
