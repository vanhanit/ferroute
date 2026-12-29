# pcb-design: Claude skills for circuit boards

A Claude Code plugin that designs circuit boards with KiCad the way an experienced engineer does: agree on
the requirements, choose parts that can be bought, draw a schematic people can read, place by
function and critical path, lay the critical traces by plan, let
[ferroute](https://github.com/vanhanit/ferroute) route the rest, and check every step with KiCad's ERC and
DRC.

| | |
|---|---|
| ![schematic](../../docs/images/skills_schematic.png) | ![board](../../docs/images/skills_board.png) |
| drawn by [`draw_schematic.py`](examples/usb-sensor-node/design/draw_schematic.py), ERC clean | placed and routed from the files in [`hw/`](examples/usb-sensor-node/hw), KiCad 10 DRC without errors |

## Install

```
/plugin install pcb-design --marketplace vanhanit/ferroute
```

Older versions of Claude Code need two steps: `/plugin marketplace add vanhanit/ferroute`, then
`/plugin install pcb-design@ferroute`.

Needed on the machine: Python 3.11 or later, KiCad 10 (`kicad-cli`) or Docker, `pdftoppm` (poppler) for the
pictures, and [ferroute](https://github.com/vanhanit/ferroute/releases) on `PATH` or in `$FERROUTE` for autorouting.
The tools use only Python's standard library.

## Use

Say what you want: "Design a USB-powered humidity sensor with an STM32, 50 pieces, assembled at JLCPCB." The skill
`pcb-design` leads through the stages and asks when a choice is yours. Each stage also works alone:

| Skill | Does |
|---|---|
| `pcb-design` | leads the project, keeps its state in `design/status.md`, holds the house rules |
| `pcb-requirements` | requirements, power budget, open questions |
| `pcb-parts` | parts by function, price, stock, lifecycle; asks when two are close |
| `pcb-schematic` | readable schematic, left to right, real wires, ERC and readability check |
| `pcb-layout` | stack-up, net classes from current and impedance, placement, routing |
| `pcb-electrical` | rules and calculators by field: power, SMPS, clocks, high speed, RF, analog, EMC, safety, heat |
| `pcb-manufacturing` | cost, design for manufacture and assembly, production files |
| `pcb-review` | independent review with a verdict |

Two agents help: `part-scout` looks up candidates on a small model, `pcb-reviewer` checks in a fresh context.

**Your own rules:** the house rules are in
[`skills/pcb-design/references/house-rules.md`](skills/pcb-design/references/house-rules.md). A project can
override them in its own `design/house-rules.md`.

## How it saves tokens

The skill texts are short and load their references only for the fields a board has. The state lives in small
text files (`parts.toml`, `draw_schematic.py`, `NAME.board.toml`, `.place`, `.routes`), never in the
conversation. The tools print verdicts, so the large KiCad files are never read.

## What it does not promise

Fab limits and prices in [`fabs.toml`](tools/pcbkit/fabs.toml) and
[`cost.md`](skills/pcb-manufacturing/references/cost.md) are a snapshot: compare them with the fab's page
before an order. Formulas are first order. Safety distances, radio approval, loop stability and antenna matching need
the standard, the lab or a measurement. Have someone look at the first design you order.

## Development

```bash
cd tools && python3 -m unittest discover -s tests     # no KiCad needed; one test uses it if present
claude plugin validate . --strict
```
