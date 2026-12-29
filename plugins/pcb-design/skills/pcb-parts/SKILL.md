---
name: pcb-parts
description: Selects electronic components for a board - regulators, microcontrollers, sensors, connectors, passives, protection - with current price, stock, lifecycle, second sources, derating and a matching KiCad symbol and footprint, and records them in a parts file. Use it whenever someone needs a part chosen, replaced or compared, asks for something cheaper, in stock or available at LCSC, JLCPCB, Digi-Key or Mouser, wants a BOM costed or cleaned up, or when a design step needs a component that has not been decided. Asks the user when two choices are close.
---

# Choosing parts

The best part does the job with margin, can be bought in the planned quantity, keeps being made, fits
the assembly process, and is the cheapest that does all this. Prices and stock from memory are always
wrong: look them up, and write down the day.

## Steps

1. **List the functions** of `design/requirements.md` that need a part, with the values that decide:
   voltage, current, speed, accuracy, temperature, package limits.
2. **Search** for two to four candidates each (`references/sourcing.md` says where and how). Prefer parts
   the assembler keeps in stock (JLCPCB "basic" or "preferred"), then common ones with several distributors.
3. **Sort out:** recommended range covers the normal range, absolute maximum survives the surges (a 28 V part on a
   28 V supply does not), temperature grade of the exact ordering code, stock at least three times the need, status
   active, a package the user can handle (hand soldering: no BGA or bottom-pad-only parts), a second source or
   a pin-compatible alternative for everything that is not a commodity.
4. **Read the datasheet pages** that bite: pin table, absolute maximum, typical application, layout,
   and the errata of controllers. Note what the schematic needs (`why`, `note`).
5. **Compare total cost,** not unit price: the parts round the chip, board area, feeder fee for an extra
   line, assembly side. A 0.30 regulator with internal switches and 4 passives beats a 0.10 one with 12.
6. **Decide or ask.** Clear winner: take it and note why. Two close candidates, a part that shapes the
   product (controller, connector, display, battery, radio), or one that is expensive or poorly stocked:
   ask the user, with a table of at most four rows and your recommendation.
7. **Record** it in `design/parts.toml` and check:

```bash
python3 "${CLAUDE_PLUGIN_ROOT}/tools/pcb.py" parts design/parts.toml --boards 100
```

With `--sch hw/NAME.kicad_sch` it takes the quantities from the drawing.

## The parts file

One table per part. The key is what the drawing script writes, for passives simply the value.

```toml
[buck3v3]
symbol = "Regulator_Switching:TPS62130"     # pcb.py find sym TPS62130
footprint = "Package_DFN_QFN:..."           # only if the symbol has none, or another is wanted
mpn = "TPS62130RGTR"
mfr = "Texas Instruments"
lcsc = "C..."                               # number at the assembler
price = 1.10                                # one piece at the planned quantity, one currency for all
stock = 5200
checked = 2026-12-29                        # the day price and stock were read
class = "extended"                          # JLCPCB: basic, preferred, extended
status = "active"
alt = "TPS62140RGTR (2 A, same pins)"
why = "3-17 V in, 3 A, internal switches, 2.2 uH"

["100n"]
footprint = "Capacitor_SMD:C_0402_1005Metric"
mpn = "CL05B104KO5NNNC"
voltage = "16V"
```

Leave out a key you could not find out (`stock`, `price`, `class`, `status`); the check then asks for it. Never write a guess.
Fixed-voltage versions save the divider; adjustable ones let several rails share one line of the BOM.

Check symbol and footprint against the datasheet's pin table and land pattern (`pcb.py sym LIB:NAME`,
`pcb.py fp LIB:NAME`): a wrong footprint costs a board revision. KiCad's libraries have most parts; if not,
draw the symbol and footprint into the project's own library from the datasheet and mark them for review.

## Passives and derating

`references/passives.md` has the choices for capacitors, resistors, inductors, crystals, fuses, LEDs and
TVS diodes. The most common mistakes: MLCC capacitance lost under DC voltage, inductors chosen without
their saturation current, and crystal load capacitors copied from another board.

Merge values: a pull-up of 4.7 k or 10 k is the same to most circuits, and every line saved saves a reel,
a feeder and a chance for a mistake.
