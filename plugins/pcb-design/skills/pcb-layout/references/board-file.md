# `hw/NAME.board.toml`

All lengths in mm, places from the top left corner of the board, y down.

```toml
fab = "jlcpcb"             # standard, jlcpcb, pcbway, eurocircuits, or a table with own limits
stackup = "4l-7628"        # 2l-1.6, 2l-0.8, 4l-7628, 4l-3313, 6l-3313
size_mm = [46, 30]         # or outline_mm = [[0,0],[46,0],[46,30],[0,30]]
corner_mm = 2
finish = "ENIG"
track = 0.2                # defaults of nets without a class
clearance = 0.15
via = 0.5
drill = 0.3
# min_drill = 0.2          # accept smaller holes, for example the thermal vias in the ESP32 modules' footprints; costs extra
# min_spokes = 1           # thermal relief spokes KiCad asks for, default 2

[[zone]]                   # pour; without rect/outline_mm it covers the board
net = "GND"
layers = ["F.Cu", "In1.Cu", "B.Cu"]
# pads = "solid"           # or "thermal" (default); priority, clearance, min_width, name, inset

[[zone]]
net = "+3V3"
layers = ["In2.Cu"]

[[keepout]]                # antenna, isolation gap, mounting hardware
rect = [40, 0, 6, 12]      # x, y, width, height
layers = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
no = ["copperpour", "tracks", "vias", "footprints"]

[[hole]]
at = [3.5, 3.5]
fp = "MountingHole:MountingHole_3.2mm_M3"

[[class]]
name = "Power"
nets = ["VIN", "+5V*"]     # names as in the drawing, * allowed
current_a = 2.0            # width and vias per layer change follow (rise_c = 10)
track = 0.5                # at least this

[[class]]
name = "USB"
pairs = [["USB_D+", "USB_D-"]]
zdiff_ohm = 90             # or z0_ohm = 50 for single lines, coplanar_gap = 0.2 for RF
gap = 0.15
skew_mm = 1.2
max_vias = 2
frequency_mhz = 240        # ferroute's high-speed policy: plane below, no detours

[[class]]
name = "Mains"
nets = ["L", "N"]
voltage = 325              # peak; functional spacing only, see safety.md for isolation

[[match]]                  # equal length over several nets; ferroute tunes and checks it
name = "DDR_BYTE0"
nets = ["DQ?", "DM0", "DQS0*"]
skew_mm = 0.5              # or by = "delay" with skew_ps

[[loop]]                   # keep a signal and its return together (shunt sense, current loops)
nets = ["SHUNT+", "SHUNT-"]

[[text]]
text = "NODE A  2026-12"
at = [30, 1.6]
```

`pcb.py board rules hw/NAME` rewrites only the rules. Names that match no net are reported: usually an
unnamed net in the drawing that deserves a label.

Numbers behind the presets are in `tools/pcbkit/fabs.toml`, a snapshot to compare with the fab before an
order. If an impedance class comes out above about 0.35 mm on a dense board, take the stack-up with the
thinner dielectric; if it comes out below the fab's limit, a thicker one or a wider gap.
