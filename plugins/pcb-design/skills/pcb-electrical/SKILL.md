---
name: pcb-electrical
description: Electrical design rules and calculators for circuit boards by field - decoupling and power integrity, switching regulators, high current and motor drives, clocks and crystals, high-speed and differential pairs (USB, Ethernet, HDMI, PCIe, DDR), RF and antennas, precision analog, EMC and ESD, mains safety and creepage, thermal design. Use it whenever a trace width, impedance, crystal capacitor, inductor, decoupling, creepage distance or heat question comes up, or before drawing or laying out a circuit of one of these fields.
---

# Electrical rules by field

Load only the references for the fields the board has. Each says what matters in the drawing, in the
layout and in the net classes, with the reason, so that you can judge the case the rule did not foresee.

| Reference | Read it for |
|---|---|
| `references/power.md` | supply distribution, decoupling, current in traces and vias, ground |
| `references/smps.md` | buck, boost, flyback, inductor and capacitor choice, switching loops |
| `references/power-stage.md` | motors, half bridges, high current, batteries, relays, inductive loads |
| `references/clocks.md` | crystals, oscillators, clock distribution |
| `references/high-speed.md` | impedance, pairs, length matching, USB, Ethernet, HDMI, PCIe, MIPI, SD, DDR |
| `references/rf.md` | antennas, matching, 50 ohm lines, radio modules, GNSS |
| `references/analog.md` | sensors, op-amps, ADC/DAC, references, low noise, high impedance |
| `references/emc.md` | emission, immunity, ESD, filters, shields, cables |
| `references/safety.md` | mains, isolation, creepage and clearance, battery safety |
| `references/thermal.md` | heat in regulators, power parts and boards |

## Calculators

`python3 "${CLAUDE_PLUGIN_ROOT}/tools/pcb.py" calc TOPIC --help` prints options with units; values such as
`18p`, `4k7`, `8M` work. Each result names its formula.

| Question | Call |
|---|---|
| Track for a current | `calc track --current 2 --rise 10 [--layer inner] [--copper-um 70]` |
| Vias for a current | `calc via --current 3 --drill 0.3` |
| 50 ohm line, 90/100 ohm pair | `calc impedance --type microstrip --target 50 --h 0.21 --er 4.4`, `--type diff-microstrip --gap 0.15`, `cpwg`, `stripline`, `diff-stripline` |
| Is this trace a transmission line? | `calc critical --rise 1n` |
| Length for a skew in ps | `calc skew --ps 25` |
| Crystal capacitors, start-up margin | `calc crystal --cl 18p --esr 60 --f 8M [--gm 25m]` |
| Inductor and capacitors | `calc buck --vin-min 9 --vin-max 24 --vout 5 --iout 2 --fsw 500k --istep 1`, `boost` |
| Heat of a linear regulator | `calc ldo --vin 5 --vout 3.3 --iout 0.3 --theta-ja 90` |
| Divider, RC, LED, I2C pull-up | `calc divider --vout 5 --vref 0.8`, `rc`, `led`, `i2c` |
| Supply impedance target, capacitor resonance | `calc pdn --v 1.1 --istep 2 --c 100n --esl 0.5n --f 50M` |
| Spacing for a voltage | `calc spacing --v 60` |
| Via fence pitch | `calc wavelength --f 2.4G` |
| Thermal vias | `calc thermal-vias --n 9` |

In the board file give the physics (`current_a`, `zdiff_ohm`, `voltage`), and the same formulas fill in the
class. Hand calculation is for decisions before that.

## Order of authority

Datasheet and layout guide of the chosen chip, then the interface's standard, then these references. Where a
datasheet asks for something odd, there is usually a reason: follow it and note it. The formulas are
first-order; what depends on them critically (oscillator margin, impedance, loop stability, heat) is measured
on the first boards. Say so to the user instead of promising.
