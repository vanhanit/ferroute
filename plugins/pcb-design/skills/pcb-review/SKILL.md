---
name: pcb-review
description: Reviews schematics and board layouts independently before money is spent - runs KiCad ERC and DRC, ferroute's electrical audit and the house-rule checks, then goes through what no tool sees (datasheet against drawing, return paths, supply order, connectors, manufacturability) and reports ranked findings with a clear go or no-go. Use it after a schematic or layout is finished, before ordering, when someone asks "check my board", "is this schematic right", "why does ERC/DRC complain", or brings an existing KiCad project for a second opinion.
---

# Reviewing a schematic or a board

The review looks for what will make the first boards fail. Do it in a fresh context if possible, without the designer's
explanations: read the requirements, the files and the datasheets, and form an own opinion. Change nothing;
report. `pcb.py` stands for `python3 "${CLAUDE_PLUGIN_ROOT}/tools/pcb.py"`.

## Steps

1. Read `design/requirements.md` and `design/status.md` if present. A foreign project may have neither: take what came with
   the task, ask what the board shall do, or derive it and say so.
2. Copy the KiCad files to a temporary folder and work there: `route check` refills the pours in the file. Run the tools:

```bash
pcb.py sch check hw/NAME.kicad_sch        # ERC, netlist, readability
pcb.py bom hw/NAME.kicad_sch
pcb.py place check hw/NAME                # house rules on placement
pcb.py route check hw/NAME                # KiCad DRC, supply paths, ferroute's electrical report
pcb.py route nets hw/NAME VCC USB_*       # length by layer, widths, vias of a net
```

3. Look at the pictures: `sch view`, `board view`, `board view --bottom`, `--zoom` on the critical places.
4. Go through the checklists: `references/schematic-checklist.md` for the drawing, `references/layout-checklist.md` for the board.
   Take the sections that apply. For each chip compare the netlist with the datasheet's pin table; that is
   where the costly mistakes are. The link is in the symbol's Datasheet field; search the part number otherwise. Without a
   datasheet, compare with the pin names of the symbol and what you know of the part, and mark those findings as such.
5. Load the references of `pcb-electrical` for the fields of the board and check their "layout" points.

`sch check` works on any KiCad schematic. `place check` and `route check` work on any `.kicad_pcb`, too; without
`NAME.board.toml` they check against KiCad's own rules only, which is worth a remark: a board whose net classes are empty has
passed a DRC that knew nothing.

## Report

At most a page. Sort by what it costs to miss:

```markdown
**Verdict:** go | go after the blockers | no-go
**Blockers** (board will not work, is unsafe or cannot be built)
1. U3 pin 5 (EN) floats: regulator off or on at random. Datasheet p. 7. → 100 k to VIN.
**Should fix** (works, but at risk: EMC, margin, cost, yield)
**Consider**
**Checked and fine:** one line per area, so that it is clear what was looked at
**Not checked:** what and why (loop stability, antenna matching, prices ...)
```

Each finding names the place (reference and pin, net, or x,y), the reason, the source and the remedy. Do not report
taste as an error, and do not say "looks good" about something you have not checked. When you are not sure, say how sure
you are and how to find out.
