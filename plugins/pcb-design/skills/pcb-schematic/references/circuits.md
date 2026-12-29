# Small circuits every board needs

Values are common starting points; the datasheet of the chip in question wins. The last column is the
mistake seen most often.

| Circuit | Usual form | Watch out |
|---|---|---|
| Reset (active low) | 100 nF to GND at the pin, internal or 10 k pull-up, button across the capacitor | debugger and supervisor drive the same net: open drain only |
| Boot pins | 10 k to the normal level, pad or button for the other | pin shared with a peripheral that drives it at power-up |
| SWD / JTAG | VREF, SWDIO, SWCLK, GND, nRST, SWO if free | connector pinout differs between makers; put VREF on it |
| UART | TX to RX crossed, header or pads | name nets from the board's view: `UART_TX` leaves this board |
| I2C | one pull-up per line per bus, `calc i2c --vdd 3.3 --cbus 100p` | pull-ups on every module in parallel; address clash |
| SPI | one chip select each with pull-up; 22-33 ohm in series at the driver of long clocks | MISO contention when a chip ignores CS |
| Open-drain interrupt | 10 k pull-up to the controller's supply | pulled to a higher rail than the pin tolerates |
| Voltage divider to ADC | `calc divider`, 10-100 nF at the pin | drains the battery all the time; ADC pin above supply when off |
| LED | `calc led`, 1-2 mA | GPIO that may only sink; blue/white LED on 3.3 V |
| Low-side switch | N-MOSFET, gate 10-100 ohm in series, 10-100 k to GND, diode across the coil | gate threshold is not "fully on"; look at RDS(on) at 2.5/4.5 V |
| High-side switch | P-MOSFET with NPN/N-MOSFET, or a load switch chip | gate-source limit of 12/20 V on higher supplies; inrush |
| Level shift, I2C | two N-MOSFETs (BSS138) or a translator chip | too slow for SPI above about 1 MHz |
| Level shift, push-pull | 74LVC1T45, 74LVC2T45, TXS/TXB types | auto-direction parts dislike pull-ups and long cables |
| Power good / sequencing | open-drain PG of the first into EN of the next | EN above its limit when tied to the input |

**USB-C, 2.0 device (sink).** 5.1 k from CC1 to GND and another from CC2 to GND, separate, never joined.
Join the two D+ contacts and the two D- contacts. ESD array between connector and chip (USBLC6-2SC6 class,
VBUS on its supply pin). Fuse or limiter in VBUS, at most 10 µF directly on VBUS, SBU open, shield to ground.
A controller without its own D+ pull-up (STM32F103) needs 1.5 k from D+ to 3.3 V. For more than 5 V use a PD
sink chip; check its default when the source offers less.

**Linear regulator.** Input and output capacitors of the type and ESR the datasheet asks for: old parts
(AMS1117, LM1117) want ESR at the output, a tantalum or a resistor in series; with ceramics alone they may oscillate. Newer
ones are made for ceramics (LDL1117 has the same pins). Dropout at full current and lowest input.
Heat: `calc ldo`. Reverse current when the output stays charged.

**Buck converter.** Copy the maker's circuit for this output voltage: inductor from `calc buck`, input ceramic
at the pins, bootstrap capacitor, feedback from the output capacitor, EN divider for undervoltage lockout,
soft start, compensation, PG pull-up. Name the switch node `SW_...` for the rules.

**Battery.** Protection (cell or board), charger with the right termination and temperature input, load
sharing with a P-MOSFET when it must run while charging, fuel gauge or switched divider, reverse polarity.

**Crystal.** `calc crystal --cl 18p --esr 60 --f 8M --gm-crit-max ...` (ST lists gm_crit_max per chip in
AN2867; others give a maximum ESR). 32.768 kHz crystals want 6-9 pF types and tiny capacitors.

**RS-485 / CAN.** 120 ohm termination only at the two ends (jumper), fail-safe bias unless the transceiver has
it, TVS (SM712, or a CAN type), common ground or isolation, transceiver enable with a defined level at reset.

**Unused parts.** Op-amp: follower with input at mid supply. CMOS logic inputs: tied, never open. Controller
pins: left open and set to output or analog in firmware, unless the datasheet asks for a level.
