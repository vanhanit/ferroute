# RF and antennas

**First choice: a certified module** (ESP32, nRF, LoRa ...). It saves matching, measuring and most of the
approval. A chip-down design pays off at thousands of pieces, or where size forces it. Say this to the user.

## Module with antenna on it
- At a corner or edge, antenna pointing outward, best overhanging the board. Keep-out on all layers as the maker draws
  it (often 15 mm to each side): no copper, parts, screws, battery or cables near it, no metal in the case.
- Ground plane below the rest of the module, supply with 10-22 µF + 100 nF at its pin (bursts of 350-500 mA).

## 50 ohm line
- Four layers with ground on layer 2; class `z0_ohm = 50`, with ground beside it add `coplanar_gap = 0.2` (then the
  tool computes a grounded coplanar line). On 2 layers of 0.8 mm it is still feasible, on 1.6 mm hardly.
- Short, straight, curved or 45° bends, no vias, no stubs. The line's width near the pad width of 0402 parts avoids steps.
- Ground vias on both sides, pitch at most 1/20 wavelength (`calc wavelength --f 2.4G`: 3.5 mm; common is 1-2 mm).
- Nothing else in this area; no ground gaps below; crystals and switching regulators far away.

## Matching and antenna
- Copy the chip maker's reference: values, sizes, positions, layer distances. A changed stack-up changes the
  matching.
- Always foresee a pi network (series, two shunts) at the antenna, first fitted with 0 ohm. Values come from
  measuring with a network analyser in the real case, not from a calculation. Tell the user that this step exists.
- C0G capacitors and high-Q (wire-wound) inductors, 0402, shunt parts directly on the line, each with its own ground
  vias.
- Chip and printed antennas need the ground size of their datasheet; a shrunk ground shifts and weakens them.
- u.FL or test connector for measuring; a switch or 0 ohm link chooses.

## Receiver sensitivity
- GNSS and sub-GHz receivers hear the board's own noise: harmonics of clocks and regulators. Keep DC/DC and fast buses
  apart, shield can footprint as an option, LNA close to the antenna, SAW filter as the maker shows.
- Two radios: distance or time-sharing; check that harmonics of one do not fall into the band of the other.

## Approval
Modules carry their approval only with the antenna types and the layout listed. Names to mention: RED (EU), FCC (US),
and that a lab decides.
