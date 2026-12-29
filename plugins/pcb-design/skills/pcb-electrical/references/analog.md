# Precision analog and sensors

## Drawing
- Write the error budget first: offset, drift, noise, reference, resistor tolerance, ADC. The largest term gets
  the money.
- Op-amp: input and output range at the real supply (rail-to-rail is not 0 V), bandwidth 10-100 times the signal's,
  stable with the capacitive load (cable, ADC input: 10-100 ohm in series), bias current times source resistance.
- ADC input: RC filter with C0G at the pin, capacitor 10-20 times the sampling capacitor or more, resistor small
  enough to settle; corner by `calc rc`. Anti-aliasing: the filter must be down at half the sampling rate.
- Reference: own capacitor as the datasheet asks; not loaded by anything that steps. Ratiometric circuits (bridge,
  thermistor from the same reference as the ADC) cancel its error.
- Supply: LDO after a switching regulator; PSRR falls above 100 kHz, so add RC or bead + capacitor.
- Protection at inputs from outside: series resistor + clamp; count the clamp's leakage in the error.
- Low-level sensors: thermocouples (cold junction sensor at the connector), strain gauges (six-wire, instrumentation
  amplifier), photodiodes (transimpedance amplifier: feedback capacitor for stability, guard ring).

## Layout
- One ground plane, no split. Partition: analog at one end, digital at the other, the ADC on the border with both its
  grounds to the plane. Digital returns must not pass the analog part, so mind where the supply enters.
- Input network right at the amplifier's pins; the summing node as small as possible; no ground below the
  inverting node of fast amplifiers.
- Sensitive traces short, on one layer, between ground, far from clocks, switch nodes and inductors. Cross digital at 90°,
  if at all.
- Differential inputs as a pair with matched parts on both sides.
- High impedance (> 10 Mohm, pA): guard ring at the same potential on both layers, solder mask opened over it, no flux
  residues, PTFE or an air gap at the extreme.
- Temperature: matched resistors side by side, away from heat; symmetric copper at both pads, since each solder joint is a
  thermocouple.
- Current sense: Kelvin connection from the shunt's inner pad edges.
- Decoupling as everywhere (HR-1); reference capacitor before all others.

## Net classes
Analog inputs: clearance 0.3 mm, `max_vias = 0`-1; `[[loop]]` for sense pairs. A keep-out rectangle keeps digital traces out
of the analog area.
