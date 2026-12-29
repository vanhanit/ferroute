# SPDX-License-Identifier: AGPL-3.0-only
"""USB sensor node: run with `pcb.py run design/draw_schematic.py` from the project folder."""
from pcbkit import blocks as b
from pcbkit.sch import P, Project

prj = Project("hw/node", title="USB sensor node", rev="A", date="2026-12-29", paper="A3", parts="design/parts.toml")
s = prj.root

# ---- 1 USB-C input: the connector's pins set the rows, everything flows to the right
s.block("USB-C input, 5 V / 500 mA", 12, 12, 100, 76, note="R7: full-speed pull-up, the F103 has none inside")
j1 = s.part("J1", "usb_c", P(26, 42), text="top")
f1 = b.series(s, "F1", "fuse", j1["A4"], length=12)
s.label("USB_5V", j1["A4"].right(1))
s.wire(f1, P(66, f1.y))
s.flag(P(60, f1.y))
s.power("VBUS", P(66, f1.y))
for pin, ref, x in (("A5", "R1", 44), ("B5", "R2", 50)):
    r = s.part(ref, "Device:R", P(x, 64), "5k1", pin="1")
    s.wire(j1[pin], P(x, j1[pin].y), r["1"])
    s.gnd(r["2"])
for a, z in (("A6", "B6"), ("A7", "B7")):              # both rows of contacts belong together
    s.wire(j1[z], j1[z].right(3), j1[a].right(3), j1[a])
d1 = s.part("D1", "esd", P(76, 41))
s.wire(j1["A7"], P(66, j1["A7"].y), P(66, d1["1"].y), d1["1"])
s.wire(j1["A6"].right(3), d1["3"])
s.label("USBC_D-", P(54, j1["A7"].y))
s.label("USBC_D+", P(54, d1["3"].y))
s.label("USB_D-", d1["6"], stub=16)
s.label("USB_D+", d1["4"], stub=16)
b.pull(s, "R7", "1k5", P(92, d1["4"].y), "+3V3", length=10)
s.power("VBUS", d1["5"])
s.gnd(d1["2"])
s.rail("GND", [j1["SH"], j1["A1"]], stub=0)
s.nc_rest(j1)

# ---- 2 3.3 V supply
s.block("3.3 V supply, 300 mA", 116, 12, 98, 48)
u2 = s.part("U2", "ldo", P(156, 26))
rail = b.caps(s, P(122, 26), [("C1", "4u7", "U2.3"), ("C2", "100n", "U2.3")], rail="VBUS")
s.wire(rail, u2["VI"])
b.caps(s, P(168, 26), [("C4", "100n", "U2.2"), ("C3", "10u", "U2.2")], end=P(200, 26))
s.wire(u2["VO"], P(168, 26))
s.power("+3V3", P(200, 26))
s.gnd(u2["GND"])

# ---- 3 Microcontroller
s.block("Microcontroller", 116, 64, 98, 114)
u1 = s.part("U1", "mcu", P(174, 128))
s.rail("+3V3", [u1[p] for p in ("1", "24", "36", "48", "9")])
s.rail("GND", [u1["VSS"], u1["VSSA"]], stub=1)
b.caps(s, P(120, 78), [("C5", "4u7", "U1.24"), ("C6", "100n", "U1.24"), ("C7", "100n", "U1.36"),
                       ("C8", "100n", "U1.48"), ("C13", "100n", "U1.9"), ("C14", "1u", "U1.9")], rail="+3V3")
b.crystal(s, "Y1", "xtal", u1["PD0"], u1["PD1"], (("C10", "27p"), ("C11", "27p")))
s.labels(u1, {"PA11": "USB_D-", "PA12": "USB_D+", "PA13": "SWDIO", "PA14": "SWCLK", "PB6": "SCL", "PB7": "SDA",
              "NRST": "NRST", "PB0": "LED"}, stub=6)
s.gnd(b.series(s, "R3", "10k", u1["BOOT0"], length=6, direction=-1))
s.nc_rest(u1)

# ---- 4 Reset and debug
s.block("Reset and SWD", 12, 94, 100, 44)
j2 = s.part("J2", "swd", P(24, 118), mirror="y")
s.power("+3V3", j2["1"])
s.labels(j2, {"2": "SWCLK", "4": "SWDIO", "5": "NRST"}, stub=5)
gnd = P(j2["3"].x + 14, 130)
s.wire(j2["3"], P(gnd.x, j2["3"].y), gnd)
s.flag(gnd.up(4))
s.gnd(gnd)
n = s.wire(P(72, 114), P(90, 114))
s.label("NRST", P(72, 114), side="left")
c9 = s.part("C9", "Device:C", P(78, 116), "100n", pin="1")
s.wire(P(78, 114), c9["1"])
s.gnd(c9["2"])
sw = s.part("SW1", "button", P(90, 116), rot=270, pin="1", text="right")
s.wire(n, sw["1"])
s.gnd(sw["2"])

# ---- 5 Sensor
s.block("Humidity and temperature", 220, 12, 90, 48)
u3 = s.part("U3", "sensor", P(284, 36))
for net, pin, ref, x in (("SCL", "2", "R4", 262), ("SDA", "1", "R5", 254)):
    y = u3[pin].y
    s.wire(u3[pin], P(236, y))
    s.label(net, P(236, y), side="left")
    b.pull(s, ref, "4k7", P(x, y), "+3V3", length=y - 28)
s.gnd(u3["4"])
top = u3["3"].up(2)
c12 = s.part("C12", "Device:C", P(298, top.y + 2), "100n", pin="1", decouples="U3.3")
s.wire(u3["3"], top, P(298, top.y), c12["1"])
s.power("+3V3", top)
s.gnd(c12["2"])

# ---- 6 Status LED
s.block("Status LED", 220, 64, 90, 28)
s.label("LED", P(234, 78), side="left")
b.led(s, "D2", "green", "R6", "1k", P(234, 78))

prj.expect("+3V3", "U1.1 U1.9 U1.24 U1.36 U1.48 U2.2 U3.3 J2.1 R7.1")
prj.expect("USB_D+", "D1.4 U1.33 R7.2")
prj.expect("NRST", "U1.7 J2.5 C9.1 SW1.1")
prj.done()
