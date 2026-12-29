---
name: pcb-requirements
description: Turns an idea for an electronic device or circuit board into a short, checkable requirements file - functions, interfaces, power budget, environment, size, standards, quantity and budget - and finds the questions that must be answered before parts are chosen. Use it at the start of every board project, when someone describes what a device should do, asks for a power budget, battery life or block diagram, or wonders what they need to decide before designing hardware.
---

# Requirements for a board

The result is `design/requirements.md`: at most a page or two that the later stages can check against.
A requirement that nobody can test ("low power", "small") causes the expensive kind of surprise, so give
each one a number, or mark it as an assumption.

## How to work

1. Write down what the user has said, with numbers. Look up what can be looked up (interface limits,
   module currents, standards) instead of asking.
2. Fill the gaps with sensible assumptions, marked `(assumed)`.
3. Ask the user in one round, only about gaps that would change parts, size, layers, cost or safety.
   Recommend an answer for each. The list below shows what usually matters.
4. Draw the block diagram, make the power budget, list the risks. Ask for agreement.

## What usually matters

- **Function:** what it measures, drives, shows or sends; accuracy, rate, latency; what happens on failure.
- **Supply:** source (USB, battery, mains adapter, PoE, vehicle), voltage range incl. surges and reverse
  polarity, currents typical and peak, battery life with the duty cycle, on/off behaviour.
- **Interfaces:** connectors by exact type, speeds, cable length, hot plugging, isolation, who sits at the
  other end. Programming and debug access counts as an interface.
- **Mechanics:** outline, height on both sides, holes, connector positions, enclosure, weight, vibration.
- **Environment:** temperature (inside the case), moisture, dust, outdoors, sterilisation.
- **Rules:** CE/FCC (radio modules with approval save a certification), mains or medical isolation,
  automotive, RoHS. Say which ones probably apply; whether they are met is for a test lab to say.
- **Making it:** quantity now and later, budget per board, who assembles (hand, fab, contract), dates.
- **Firmware:** which chip families the team knows, wireless updates, memory.

## The file

```markdown
# NAME: requirements          revision, date
## Purpose                    two or three sentences
## Functions                  F1 ... with a number and how it is tested
## Block diagram              blocks and the nets between them, supply left, outputs right
## Interfaces                 table: name, connector, signals, speed, voltage, protection
## Power budget               table: rail, load, typical, peak, duty, then regulators and input
## Mechanics and environment
## Standards that may apply
## Quantity, cost, fab        target cost per board, assembly, preferred supplier
## Assumptions
## Risks                      what could sink the design, and how it is tested early
```

## Power budget

List every load per rail at typical and peak current. Add 25-30 % margin for the regulator, more for
radios (bursts: ESP32 class 350-500 mA, LTE 2 A). Work backwards through the regulators to the input:
`P_in = P_out / efficiency`; for a linear regulator `I_in = I_out`, and `(Vin - Vout) * I` becomes heat.
Choose linear below about 0.3-0.5 W of heat, else a buck. For batteries sum charge per day: sleep
current, wake-up energy, regulator quiescent current, self-discharge; use 70-80 % of the rated capacity.

## Which fields the board has

End the file with a line such as `Fields: smps, usb, clocks, rf` using the names of the references of
`pcb-electrical` (its table of contents lists them). Later stages load exactly those.
