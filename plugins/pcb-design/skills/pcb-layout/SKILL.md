---
name: pcb-layout
description: Lays out circuit boards in KiCad like an experienced layout engineer - stack-up, net classes with calculated widths and impedances, placement by function and critical path, hand-planned critical traces, autorouting of the rest with ferroute, pours and stitching - and proves the result with DRC. Use it whenever a PCB is to be placed, routed, re-routed, made smaller, or moved to another layer count, and for questions about decoupling placement, differential pairs, trace width, impedance, ground planes, vias or DRC errors.
---

# Placing and routing

Placement decides 80 % of a layout. If the ratsnest is short and hardly crosses, routing is easy; if not, no
router saves the board. Rules come first, because the tools can only check what they have been told.

Read `${CLAUDE_PLUGIN_ROOT}/skills/pcb-design/references/house-rules.md` (HR-1 to HR-10) before
starting; they always apply. Below, `pcb.py` stands for
`python3 "${CLAUDE_PLUGIN_ROOT}/tools/pcb.py"`, run from the project folder, and `hw/NAME` for the project.

## 1. Rules: `hw/NAME.board.toml`

Outline, fab, stack-up, pours and one class per kind of net. `references/board-file.md` has every key;
`references/stackup.md` helps to choose layers. Give the physics (`current_a`, `zdiff_ohm`, `z0_ohm`,
`voltage`), and the tool works out width, gap and clearance for the real stack-up.

```bash
pcb.py board sync hw/NAME      # schematic + board file -> board, prints the classes: read them
```

Run it after each change to the schematic or the board file; it keeps placement and tracks. The same list
becomes KiCad's net classes, `.kicad_dru` and ferroute's rules, so every tool checks the same thing.

## 2. Placement: `hw/NAME.place`

One line per part, `REF x y rotation [B] [lock]`, in mm from the top left corner. Order (details in
`references/placement.md`):

1. Fixed parts: connectors, holes, buttons, display, antenna. `lock` them (HR-6).
2. The big parts, by signal flow, turned so that critical pins face their partner. `pcb.py place apply`,
   then `place check`: it prints ratsnest length, crossings and `HINT U1 turned to 180 ...`. Try the
   hints, compare numbers, look at `board view --rats`.
3. The small parts by the tool, most critical first, smallest capacitor first:

```bash
pcb.py place put hw/NAME C6@U1.24 C5@U1.24 C10@U1.5 Y1@U1.5 R7@D1.4
```

   Each goes to the best free spot beside the pin it serves and is noted in the file. Adjust by hand where a
   trace needs the room.
4. `place check` until no error is left and each warning has a reason. Then `board view` and look: groups
   visible, parts aligned, room for ground vias, connectors reachable. Show the user on boards that
   matter, since moving parts later is what costs.

## 3. Critical traces by hand: `hw/NAME.routes`

An autorouter does not know what a trace is for. Lay these yourself, in this order, on the component side:
switching loops, crystal, differential pairs, clocks, RF, sense lines, then the supply path through its
capacitors (HR-1). `references/routing.md` has the line format, worked patterns and layer planning.

```bash
pcb.py board pads hw/NAME U1 J1     # where the pads are
pcb.py route pre hw/NAME            # lays and locks the lines, checks clearance and supply order at once
```

A line `drop GND` puts a via beside each ground pad before other traces take the room. Lay differential
pairs completely, with every branch: a pair that is half done makes the router meander the other half.

## 4. The rest by ferroute

```bash
pcb.py route auto hw/NAME                    # keeps locked traces; long runs: --time-limit 600
pcb.py board silk hw/NAME
pcb.py route stitch hw/NAME GND 5            # stitching vias between the pours
pcb.py route check hw/NAME                   # KiCad DRC, house rules, ferroute's electrical report
```

If connections stay open, the placement is the cause more often than the router: look which nets fail, move
or turn parts there, give fine-pitch chips room, then `route pre` and `route auto` again. Allow
`--allow-move` only for parts you have not locked. Add layers last, and ask, since it costs money.
Without ferroute, everything can be laid through `.routes`.

## 5. Look and judge

View top and bottom (`board view hw/NAME`, `--bottom`, `--zoom x,y,w,h`). Would an expert take it as it is?
Follow the supply from the connector to the farthest pin, each fast net with its return path below it, and
the switching loop. Check that no pour is cut into strips and that no signal crosses a gap in its plane.
Then hand over to `pcb-review`.

## When a rule cannot be met

Say which rule, by how much, and what it would take (layers, size, another part). Never relax a rule in the
board file just to get rid of a message.
