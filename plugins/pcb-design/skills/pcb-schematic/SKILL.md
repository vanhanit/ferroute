---
name: pcb-schematic
description: Draws clean, professional KiCad schematics that read like an experienced engineer's - real wires, signal flow from left to right, supplies up and grounds down, functions in framed groups - and checks them with KiCad's ERC, a netlist comparison and a readability check. Use it whenever a schematic is to be drawn, extended, corrected, tidied up or converted from a description, datasheet application circuit or parts list, and for questions about pull-ups, decoupling, reset, boot pins or how to wire a chip.
---

# Drawing the schematic

A schematic is read a hundred times and drawn once. It should show at a glance what comes in, what
happens to it and what goes out. The sheet is written as a short Python script; the tool places symbols,
runs real wires, and checks the result. Nobody writes `.kicad_sch` text by hand.

## Steps

1. **Read** `design/requirements.md`, `design/parts.toml`, and for each chip the datasheet pages on pins
   and typical application. Load the references of `pcb-electrical` for the fields the board has.
2. **Plan the sheet** in a few lines before drawing: the blocks, their places (supply and inputs left or
   top, controller in the middle, outputs right), and which nets cross between blocks. Up to about 60 parts go
   on one A3 sheet; more, or a repeated function, go on child sheets.
3. **Look up** symbols and pin offsets: `pcb.py find sym WORDS`, `pcb.py sym LIB:NAME`.
4. **Write** `design/draw_schematic.py`. `references/drawing.md` has the language with a small example, and
   `${CLAUDE_PLUGIN_ROOT}/examples/usb-sensor-node/design/draw_schematic.py` a whole sheet.
5. **Run it** from the project folder. It saves, runs the ERC, compares the nets with your `expect` lines
   and checks readability, then prints the netlist:

```bash
python3 "${CLAUDE_PLUGIN_ROOT}/tools/pcb.py" run design/draw_schematic.py
```

6. **Read the netlist line by line** against the datasheets. The ERC cannot know that SDA went to SCL.
7. **Look at it:** `pcb.py sch view hw/NAME.kicad_sch`, then `--zoom x,y,w,h` on crowded parts. Fix what
   you would not hand to a colleague: text on wires, detours, empty corners beside crowded ones.
8. Hand it to the review (`pcb-review`, schematic part).

## What makes it readable

- **Left to right:** inputs left, outputs right; supplies point up, grounds down. In a stage such as a
  regulator, the parts stand in the order in which the current passes them.
- **Wires inside a function, names between functions.** If both ends are in one frame, draw the wire. A sheet
  of pins that all end in labels hides the circuit; the check calls that `label-soup`.
- **A frame with a heading per function,** with the figures that matter: "3.3 V supply, 300 mA". A note
  gives what the reader cannot see: a calculated value, a jumper's meaning, an I2C address.
- **Decoupling beside its chip,** largest first, smallest last, each with `decouples="U1.24"`.
- **No four-way junctions, few crossings,** wires straight. Move or mirror a part before accepting a crossing.
- **Good names:** short, capitals, function not pin: `MOTOR_EN`, `I2C1_SDA`; `_N` for active low; pairs end in
  `+`/`-` or `_P`/`_N` alike. Name every net that will need a rule (clocks, pairs, switching nodes, sense
  lines, high current), since the board rules find nets by name.
- **Nothing left unsaid:** `nc_rest` marks open pins and prints them; go through that list. Parts that are
  not fitted get `dnp=True`.

## What goes wrong electrically

`references/circuits.md` holds the small circuits every board needs (reset, boot, USB-C, I2C, dividers,
MOSFET switches, regulators, level shifting) with the mistakes seen most often. Check at least:

- every supply pin has its capacitor, also analog, backup and reference pins; exposed pads are connected;
- boot, enable, address and unused input pins are tied to a level, reset has its capacitor;
- voltage levels match at both ends of every signal, also while one side has no supply;
- outputs that must be off during reset have a pull resistor;
- connectors have protection, and pin 1 and the gender agree with the cable;
- a test point or header for each rail, reset, the debug port and one free UART.

If the datasheet and the example circuit disagree, or a choice changes cost or behaviour, ask the user.
