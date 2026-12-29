# Routing

## `hw/NAME.routes`

One trace per line: `NET width layer point point ...`. Everything laid here is locked, and `route pre`
starts afresh each time, so the file is the truth.

```
/USB_5V  0.5 F.Cu  J1.A4 F1.1                      # pad to pad, 45° bends are added; right angles at x,y points are cut off
VBUS     0.4 F.Cu  F1.2 12.2,12.4 12.2,15 D1.5     # corners in mm from the top left
+3V3     0.4 F.Cu  C3.1 21,22 v:B.Cu 27,22 v:F.Cu C8.1    # v drops a via, :LAYER goes on there
+3V3     0.3 F.Cu  C8.1 U1.48                      # capacitor first, then the pin (HR-1)
RF       0.35 F.Cu U2.4 +2,0 C7.1                  # +dx,dy from the point before
pair /USB_D- /USB_D+ 0.25 0.15 F.Cu  D1.6 D1.4  14.8,15 15.6,14.2 17.8,14.2  U1.32 U1.33
drop GND +3V3                                      # vias beside the pads of plane nets
```

- `pair NET NET width gap layer PADS centre-line PADS`: pads in the order of the nets at both ends. Take the
  width and gap that `board sync` printed for the class.
- `drop`: of GND every surface pad gets a via; of a supply only the largest capacitor of each pin, so that the
  current passes the capacitors.
- Nets named by a label carry a leading `/`; the pads are listed by `pcb.py board pads hw/NAME REF`.

## Order

1. Switching loops and high current, wide, on the component side; add pours for them as `[[zone]]` with `rect`.
2. Crystal, RF, differential pairs, clocks.
3. Sense lines, analog inputs, feedback: away from 1.
4. Supply through its capacitors, then `drop`.
5. Memory and matched buses.
6. The rest by ferroute; slow, low-power signals may change layers (HR-10).

## Two layers

Signals and supply on top, ground below. When a trace has to cross, dive to the bottom for a few millimetres,
square to the traffic above, and come up again; never run a long trace there that cuts the ground. One supply
trunk with branches serves better than a ring. Join the ground on top and bottom with `route stitch`, and add a
ground via at each end of a cut.

## Four layers

Supplies come from the plane: via, largest capacitor, smallest capacitor, pin. Signals on top over the ground
plane; the bottom is second choice, because its neighbour is the supply plane unless both inner layers are
ground. Fast nets stay on top.

## Details an expert looks at

- Leave fine-pitch pads straight along their long side, bend after the pad. Enter a pad at its middle.
- The same width all along, no thinner neck except at the pin. Equal bends, parallel runs, no small jogs.
- T-branches at 90°, no loops, no stubs on fast nets: daisy-chain in the order driver, series resistor, loads.
- Three trace widths between a clock and its neighbours (3W), more beside antennas and switch nodes.
- Vias: one per 0.5-1 A for the 0.3 mm drill (`calc via`); two at least for supplies; not in pads unless
  filled and capped, since solder runs into them.
- Pairs: equal length, coupled from the first millimetre, any mismatch taken up where it arises, in the bend
  or at the pads. Ground via beside each via pair.
- Meanders only after the direct route, legs at least 3 widths apart, inside the group's budget.
- Ground on the outer layers: remove dead islands, stitch at 1/20 of the wavelength that matters
  (`calc wavelength`), 5 mm is a good pitch below 1 GHz.

## USB-C receptacle (16 pins) without a via

The two D+ contacts (A6, B6) and the two D- contacts (A7, B7) alternate. Lead B7 and A6 out as the pair; join A7
to B7 by a small loop on the inner side of the pads, B6 to A6 on the outer side. Join the VBUS contacts behind
the pads. The example project's `.routes` file shows it.

## ferroute options worth knowing

`--time-limit S`, `--allow-move` (nudges unlocked parts), `--layers F.Cu,B.Cu` (signals only there),
`--curves` (bends become arcs, if the user wants round corners), `--seed N` (another try), `--finish` (goes on
from a partly routed board). `ferroute route --help` lists the rest.
