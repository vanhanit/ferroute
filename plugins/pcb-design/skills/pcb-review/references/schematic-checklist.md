# Schematic checklist

**Each chip**
- Every pin against the datasheet: number, name, direction, voltage; symbol variant fits the ordered package.
- All supply pins connected and decoupled, incl. analog, I/O, backup, reference, charge pump, exposed pad.
- Enable, reset, boot, mode, address and test pins at a defined level; no-connect pins left as the datasheet says.
- Absolute maximum ratings: supply with tolerance and surge, inputs above the supply, also when one side is off.
- Errata of controllers and radios read.

**Supplies**
- Sum of loads against regulator, connector, fuse; heat at worst case; dropout at the lowest input.
- Feedback divider recalculated (`calc divider`), inductor and capacitors recalculated (`calc buck`), capacitor voltage and DC bias.
- Sequencing, inrush, reverse polarity, TVS level, behaviour with USB and battery at the same time.

**Signals**
- TX/RX, MISO/MOSI, SDA/SCL, D+/D- crossed rightly, also at connectors, seen from both sides.
- Level compatibility (VOH/VOL against VIH/VIL), pull-ups present once, addresses unique.
- Controller pins support the wanted function at the same time (timer, ADC channel, DMA, wake-up), checked in the pin table.
- Drivers off during reset and programming.
- Crystal: `calc crystal`; termination and series resistors; connector pinout, gender, mirrored cable.

**Outside world**
- ESD, overvoltage, wrong plugging at each connector; ground pins enough; shield treatment.
- Isolation barrier complete, no signal crosses it by accident.

**Making and testing**
- Part numbers, status, stock, alternatives; values merged; unfitted parts marked.
- Test points, debug access, status LED, revision.

**Reading**
- Left to right, wires inside functions, no crossing that can be misread, notes for non-obvious values.
