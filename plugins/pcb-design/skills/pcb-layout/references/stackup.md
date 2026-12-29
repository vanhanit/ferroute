# Choosing the stack-up

Choose it before placement: impedance widths, decoupling and the return paths all follow from the distance
to the nearest plane.

| Board | Layers | Order (top to bottom) |
|---|---|---|
| Slow logic, sensors, small currents, USB full speed over a few cm | 2, 1.6 mm | parts and signals + GND pour / GND, as whole as possible |
| Controller with USB HS, Ethernet, fast SPI, switching regulators, radio modules, EMC tests | 4 | signal / **GND** / power or GND / signal |
| Radio, or noisy and tight | 4 | signal / **GND** / **GND** / signal, supplies as pours and wide traces |
| BGA, DDR, many fast buses | 6 | signal / **GND** / signal / power / **GND** / signal |
| DDR4 and up, PCIe, large FPGA | 8+ | every signal layer beside a ground plane; ask the fab for the build |

**Two or four layers?** Four cost little more at the common fabs in small sizes, save area and design time and
mostly pass the EMC test at once. Stay with two if edges are slow and the bottom can stay a nearly unbroken
ground. Recommend, and let the user decide when the price difference matters.

**Which dielectric?** 50 ohm single and 90 ohm pairs on 2-layer 1.6 mm FR4 need traces about 3 mm wide or
coplanar ground: impractical beside fine-pitch pins, so fast nets belong on 4 layers. With `4l-7628` (0.21 mm to
the plane) 50 ohm is about 0.37 mm and 90 ohm pairs about 0.29 mm with a 0.15 mm gap; with `4l-3313` (0.1 mm) about 0.17 mm for both: half
as wide, better for BGA and connectors with fine pitch, better decoupling and less crosstalk.

**Rules**
- A signal's return current flows right below it. Keep that plane whole; a slot under a trace makes a loop
  antenna. Count antipads: a row of vias with overlapping clearances is a slot.
- When a signal changes its reference plane: GND to GND needs a ground via beside the signal via, GND to
  supply needs a capacitor beside it.
- Do not split ground into analog and digital. Separate by placement; one plane carries each return below its
  trace. A real gap belongs only at an isolation barrier.
- Copper balanced between the layers, otherwise the board bends. Pour the outer layers with ground, stitched.
- 1 oz outer copper is standard. 2 oz widens the smallest track and gap (0.15-0.2 mm) and costs extra; first try
  pours, both sides, and shorter paths.
- Reserve thickness and dielectric for the real order: name the fab's stack-up (such as JLC04161H-7628) in the
  order, with "impedance control" where a class depends on it.
