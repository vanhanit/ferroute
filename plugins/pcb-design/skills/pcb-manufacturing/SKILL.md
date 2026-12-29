---
name: pcb-manufacturing
description: Makes a circuit board cheap and safe to manufacture and assemble, and prepares the order - fab capabilities and price steps (layers, drill, track width, via-in-pad, finish), panelisation, fiducials, solder paste, assembly cost, BOM and placement files, Gerbers, order notes. Use it before choosing layers or parts when cost matters, whenever someone asks what a board costs, how to make it cheaper, whether JLCPCB, PCBWay, Eurocircuits or another fab can build it, or wants production files or an order prepared.
---

# Manufacturing: cheap to build, hard to build wrongly

Cost is decided early: layers, smallest feature, number of part lines, sides with parts. So read this once
during stage 1 and 2 of a project, not only at the end.

## Price steps

Prices and limits change; `references/cost.md` has a dated snapshot of the usual steps. Before an order open
the fab's capability page, or ask the user to. In general, in the order of effect:

1. **Layers:** 2 → 4 costs little in small sizes at the common fabs, 4 → 6 clearly more.
2. **Size:** up to 100 x 100 mm sits in the cheapest class at the pooling fabs.
3. **Assembly:** a setup fee per side, a fee per part line that is not in the assembler's basic stock, then joints.
   One side only and few lines count more than the parts' prices on short runs.
4. **Smallest feature:** 0.15 mm track/space and 0.3 mm drill are free nearly everywhere; below that the price jumps.
5. **Extras:** blind/buried vias, via-in-pad filled and capped, 2 oz copper, impedance test, castellated holes, ENIG or
   gold fingers, coloured mask, controlled stack-up, express.

If a single part forces a more expensive class (0.4 mm BGA), say so: another package may cost less in total.

## Design for manufacture and assembly

`references/dfm.md` has the checklist with numbers. The points that hurt most often: missing fiducials on machine-placed
boards, parts too close to the V-cut, unequal copper at 0402 pads (tombstones), big paste areas under exposed pads,
pin 1 marks hidden below the part, polarised parts turned in all directions, tall parts beside connectors.

## Files for the order

After the review:

```bash
python3 "${CLAUDE_PLUGIN_ROOT}/tools/pcb.py" release hw/NAME --house jlcpcb
```

This runs KiCad's DRC once more and stops at errors; else it writes Gerbers and drills (zip), placement and BOM in the house's columns, the schematic PDF and a STEP model to
`hw/release/`. Then check, because a wrong file costs a week:

- the picture of the Gerbers in the fab's preview: outline, holes, both masks, number of layers;
- BOM: every line has an order number, unfitted parts are absent;
- placement: rotation of polarised parts in the assembler's preview. Libraries disagree about zero degrees, so compare pin 1
  of ICs, diodes, LEDs and electrolytics one by one, and tell the user to do the same before paying;
- order notes: layers, thickness, copper, finish, colour, stack-up name with impedance control, what is not fitted, panel.

Never place an order or upload files yourself; hand the files and the settings to the user.

## Telling the cost

Give a table for the planned quantity: boards, parts, assembly setup, loading fees, stencil, shipping; total and per
piece; with the date and source of each number, and what would lower it most. `pcb.py parts design/parts.toml --sch
hw/NAME.kicad_sch --boards N --feeder FEE` sums the parts.
