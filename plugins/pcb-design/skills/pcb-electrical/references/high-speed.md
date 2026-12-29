# High-speed signals

A trace is a transmission line when it is longer than about a sixth of the edge's travel: `calc critical --rise 1n`
gives 28 mm. The edge decides, not the clock. Below that, short and tidy is enough.

## Rules for all
1. **Reference plane** whole and unbroken below the full length, ground preferred. Never across a split, a slot or
   a row of antipads. Keep three trace heights to the plane's edge.
2. **Impedance** by the stack-up: class with `z0_ohm` or `zdiff_ohm`. Width constant from pad to pad.
3. **No stubs:** series resistor at the source, ESD part in line with the trace (through its pads), test points
   on the line, daisy chain instead of branches. Through-vias leave stubs: harmless below about 3 GHz.
4. **Few vias,** each with a ground via within 1 mm; pairs change layer together, symmetrically.
5. **Pairs:** both halves alike everywhere; coupled from pad to pad; mismatch taken up where it arises. Between
   pairs at least 3-5 gaps, to other signals 0.5 mm, to clocks more.
6. **AC coupling capacitors** 0402 or smaller, side by side, at the transmitter or as the standard says.
7. **Termination:** source series R = Z0 - driver impedance for one load; at the end for several.

## Interfaces (typical targets; the chip's layout guide wins)

| Interface | Impedance | Within the pair | Between pairs / to clock | Notes |
|---|---|---|---|---|
| USB 2.0 FS (12 Mb/s) | 90 diff, uncritical below 10 cm | 3 mm | | fine on 2 layers |
| USB 2.0 HS (480 Mb/s) | 90 ±10 % | 1.27 mm (50 mil) | | ≤ 4 vias, no stubs, 1.27 mm from clocks |
| USB 3 Gen 1/2 | 90 (85-90) | 0.12 mm (5 mil) | not needed TX to RX | ≤ 2 vias, ESD < 0.5 pF |
| Ethernet 100/1000 MDI | 100 | 1.27 mm / 0.5 mm | 50 mm | no plane under the magnetics' cable side |
| RMII | 50 | | data within 25 mm of the 50 MHz clock | series R at the driver |
| RGMII | 50 | | group within 2.5 mm; 1.5-2 ns clock delay in PHY, MAC or trace | check who adds it |
| SGMII, SerDes | 100 | 0.12 mm | | AC coupled |
| HDMI 1.4/2.0 | 100 | 0.12 mm | 2.5 mm to clock | ESD < 0.5 pF at the connector |
| MIPI CSI/DSI | 100 diff, 50 single | 0.12-0.25 mm | 0.5-1.5 mm to clock | short, few vias |
| PCIe Gen 1-3 | 85 or 100 | 0.12 mm | none between lanes | AC capacitors 75-220 nF at TX |
| LVDS | 100 | 0.25 mm | as clock rate asks | 100 ohm at the receiver |
| CAN, RS-485 | 120 cable; on the board short | | | termination only at the ends |
| SD/eMMC, QSPI (50-200 MHz) | 50 | | 1-3 mm to clock | clock series R 22-33 ohm |

## DDR memory
Do it by the controller maker's guide or copy a reference layout with its stack-up; timing budgets differ.
Typical for DDR3/4: byte lane (DQ, DM, DQS) on one layer with the same vias, DQ within ±0.25-0.5 mm of its DQS
(Intel asks ±3.5 ps on Agilex 5; match in time and count package lengths and via heights), DQS pair within 0.12 mm;
no matching from byte to byte; address, command and control within ±1-3 mm of the clock (±20 ps there), fly-by
with termination to VTT behind the last chip; DQS to clock within the write levelling range. 40-50 ohm
single, 80-100 diff. Pins inside a byte lane may usually be swapped, not across lanes, and not the ones used for
levelling. VREF filtered, away from data. Six layers at least; ground on both sides of the data layer or next to it.

## In the board file
Pair class with `pairs`, `zdiff_ohm`, `gap`, `skew_mm`, `max_vias`, `frequency_mhz` (the fundamental, 240 for USB HS).
Groups with `[[match]]`. Convert picoseconds with `calc skew`. Place so that lengths nearly fit before any meander.
