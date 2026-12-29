---
name: pcb-design
description: Leads a circuit board project from an idea to ordered boards with KiCad - plans the stages, keeps the project state, hands each stage to the right skill and checks every result before the next one starts. Use it whenever someone wants a PCB, board, module, shield, breakout or electronic device designed, continued or changed as a whole ("make me a board that ...", "design a sensor node", "continue my PCB"), even if they never say KiCad. For one stage alone (only parts, only the schematic, only the layout, only a review) use that stage's skill directly.
---

# Leading a PCB project

A board fails for the mistakes of its earliest stage: a forgotten requirement, a part that cannot be
bought, a stack-up chosen after routing. So the work goes in stages, each ends in a file and a check,
and nothing starts on an unchecked result.

## Stages

| # | Stage | Skill | Result | Gate |
|---|---|---|---|---|
| 1 | What the board must do | `pcb-requirements` | `design/requirements.md` | the user has agreed; no open question that changes parts or size |
| 2 | Parts | `pcb-parts` | `design/parts.toml` | `pcb.py parts` without errors; unsure choices were the user's |
| 3 | Schematic | `pcb-schematic` | `design/draw_schematic.py`, `hw/NAME.kicad_sch` | `run` says RESULT: OK, picture looked at, review done |
| 4 | Board rules and placement | `pcb-layout` | `hw/NAME.board.toml`, `hw/NAME.place` | `place check` OK, placement seen (by the user too on a costly board) |
| 5 | Routing | `pcb-layout` | `hw/NAME.routes`, `hw/NAME.kicad_pcb` | `route check` OK: 0 errors, 0 unconnected, warnings explained |
| 6 | Review | `pcb-review` | findings in `design/status.md` | no blocker left |
| 7 | Manufacturing files | `pcb-manufacturing` | `hw/release/` | files checked, cost told |

`pcb-electrical` holds the rules and calculators for each field (power, clocks, high speed, RF, analog,
EMC, mains ...). Stages 2 to 6 look up only the fields the board has.

Size the process to the board. An LED blinker needs ten lines of requirements and one pass; a board
with DDR or mains needs every gate. Skip ceremony, never a check.

## Project state

Files carry the state, not the conversation, so that any stage can run in a fresh context:

```
design/requirements.md     stage 1
design/parts.toml          stage 2, read by the drawing script
design/draw_schematic.py   stage 3
design/status.md           this skill's file, under 60 lines
hw/NAME.*                  KiCad project, .board.toml, .place, .routes
```

`design/status.md` has three parts: the stage table with a verdict each; decisions, one line each (what,
why, who decided); open questions. Read it first when a project exists, update it at every gate.

## House rules

`references/house-rules.md` holds the rules HR-1 to HR-8 that apply to every board. Read it once before
stage 4, and hand it to whoever places or routes. If the project has `design/house-rules.md`, that file
wins where the two differ.

## Asking the user

Ask when the answer changes the board and cannot be looked up: which of two comparable parts, connector
type, size, budget, quantity, number of layers when cost doubles, trace style (45° is the default,
curves on request). Ask in one go per stage, with your recommendation first and the price of each choice.
Decide everything else yourself and note it under decisions.

## Working cheaply

- If sub-agents are available, give each stage (or each large function block) its own, with: the skill's
  name, the input files, the result file, and "report in at most 10 lines". Part research suits a small
  model (agent `part-scout`), the review a fresh context (agent `pcb-reviewer`), because the author of a
  drawing does not see their own mistakes.
- Never read `.kicad_*` files as text: they are huge. `${CLAUDE_PLUGIN_ROOT}/tools/pcb.py` prints short
  verdicts, `help` lists its commands. Edit the small source files and run the tool again.
- Datasheets: read the pages for pins, absolute maximum ratings, typical application and layout only.
- Look at a rendered picture after a change that moves things, not after every command.

## The tool

```bash
python3 "${CLAUDE_PLUGIN_ROOT}/tools/pcb.py" help
```

It needs Python 3.11+, KiCad 10's `kicad-cli` (or Docker, which then runs `kicad/kicad:10.0.8`) and, for
autorouting, [ferroute](https://github.com/vanhanit/ferroute/releases) on `PATH` or in `$FERROUTE`. If one
is missing, say so and offer to install it; everything before routing works without ferroute. A
complete small project to copy from is in `${CLAUDE_PLUGIN_ROOT}/examples/usb-sensor-node`.

## Changes later

Change the source file of the earliest stage concerned, then run the later stages again: the drawing
script redraws the sheet, `board sync` keeps placement and tracks, `place check` and `route check` show
what the change broke.
