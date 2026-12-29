# The drawing language

Coordinates are grid steps of 1.27 mm (50 mil), x to the right, y down. KiCad's pins fall on this grid.
A4 landscape is 233 x 165 steps, A3 330 x 233; keep the bottom right 90 x 30 free for the title block.

```python
from pcbkit import blocks as b
from pcbkit.sch import P, Project

prj = Project("hw/node", title="Sensor node", rev="A", date="2026-12-29", paper="A3", parts="design/parts.toml")
s = prj.root

s.block("3.3 V supply, 300 mA", 116, 12, 98, 48)                 # frame: x, y, width, height
u2 = s.part("U2", "ldo", P(156, 26))                             # "ldo" is a key of parts.toml
rail = b.caps(s, P(122, 26), [("C1", "10u", "U2.3"), ("C2", "100n", "U2.3")], rail="VBUS")
s.wire(rail, u2["VI"])                                           # pins by name or number
b.caps(s, P(168, 26), [("C4", "100n", "U2.2"), ("C3", "22u", "U2.2")], end=P(200, 26))
s.wire(u2["VO"], P(168, 26)); s.power("+3V3", P(200, 26)); s.gnd(u2["GND"])

prj.expect("+3V3", "U2.2 C3.1 C4.1")                             # what the netlist must say
prj.done()
```

## Placing

`s.part(ref, id, at, value=None, rot=0, mirror=None, pin=None, unit=1, text=None, dnp=False, in_bom=None, **fields)`
- `id`: a key of the parts file or a KiCad symbol (`"Device:R"`). A `value` that is a key there (`"100n"`)
  brings footprint and MPN along. Without a parts file give `fp=` and `mpn=`.
- `pin="1"` puts that pin, not the centre, on `at`: the easy way to hang a part on a wire.
- `text=` left, right, top, bottom: where reference and value stand.
- `decouples="U1.24"` on a capacitor tells placement and checks which pin it serves.
- `dnp=True` is drawn but not fitted; `in_bom=False` is nothing to buy (test points and holes are so by themselves).
- `u1["PA11"]` is a point: `.x .y .up(2) .down(2) .left(2) .right(2) .out(3)` (away from the body);
  `u1.all("GND")` gives every pin of that name.

## Connecting

- `s.wire(a, b, c)` right-angled wire through the points; `first="h"` or `"v"` picks the first leg; returns
  the last point. Wires that end on a wire or pin join there, crossing wires do not.
- `s.power("+3V3", pin)`, `s.gnd(pin)`, `s.rail("+3V3", [pins])` joins pins on one side of a chip.
- `s.label("SCL", pin, stub=6)`; `s.labels(u1, {"PB6": "SCL", "PB7": "SDA"})`.
- `s.flag(point)` marks a net fed from outside (connector, battery, after a fuse), otherwise the ERC says
  "input power pin not driven".
- `s.nc(pin)`, `s.nc_rest(u1)` no-connect marks; the second prints which pins were left.
- `s.text("...", P(x, y))` a note.

## Ready-made groups (`blocks`)

| Call | Draws |
|---|---|
| `b.caps(s, at, [(ref, value, serves, size)], rail=, end=)` | row of capacitors, returns the rail's right end |
| `b.pull(s, ref, value, node, "+3V3" or "GND", length=3)` | resistor from a point to a supply |
| `b.series(s, ref, value, start, length=3, lib="Device:R", direction=1)` | part in line, returns the far side |
| `b.divider(s, at, (ref, v), (ref, v), rail=)` | two resistors, returns the tap |
| `b.crystal(s, ref, value, osc_in, osc_out, ((ref, v), (ref, v)))` | crystal with load capacitors |
| `b.led(s, ref, value, rref, rvalue, node)` | resistor and LED to ground |

## Child sheets

```python
mot = s.sheet("Motor", "motor.kicad_sch", P(230, 60), (30, 20), left=("PWM_A:in", "PWM_B:in"), right=("FAULT_N:out",))
mot.label("PWM_A", u5["INA"], kind="hier", shape="input")        # inside: the same name
s.label("M1_PWM_A", mot.ports["PWM_A"], stub=5)                  # outside: the pin of the box, wire it or name it
```
Supplies and grounds are global. A function used twice gets two sheets with their own references.

## Messages and what to do

| Message | Meaning |
|---|---|
| `wire-through-part`, `parts-overlap` | move the part, or add a corner point to the wire |
| `4-way-junction` | shift one branch by a step |
| `crossings` | mirror or move a part; a few at a bus or a connector are fine |
| `label-soup`, `label-for-wire`, `labels-in-block` | draw wires inside the function |
| `parts-overlap` with `(pins)` | pins run into or right beside the other part: three steps more distance |
| `block-on-title` | lower frame, or a larger sheet |
| `net NAME: expected ...` | wiring mistake, or your `expect` line is wrong; read the datasheet, not the drawing |
| ERC `pin_not_driven`, `power_pin_not_driven` | missing connection, or a `flag` |
