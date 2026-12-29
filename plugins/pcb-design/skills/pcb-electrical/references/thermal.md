# Heat

1. **Sum the losses** of each part at the worst case: linear regulator `(Vin - Vout) I + Vin Iq`; switching regulator from its
   efficiency curve; MOSFET `I² RDS(on)` hot (x 1.5) plus switching loss; diode `Vf I`; shunt `I² R`.
2. **Junction temperature** `Tj = Ta + P * theta_JA`. Theta_JA of the datasheet holds for the JEDEC board: a small 2-layer board
   is 1.5-2 times worse. Ambient inside a closed case is 10-20 K above the room. Aim at 20-30 K under the limit.
3. **Copper is the heat sink.** Per 1 W count on about 15 cm² of connected copper for 40 K rise, less with planes. Heat spreads
   well in a plane next to the part and badly through the board, so join layers with vias.
4. **Exposed pad:** via array 0.2-0.3 mm drill, 1-1.2 mm pitch, all under the pad and to all ground layers
   (`calc thermal-vias`). Open vias suck solder: keep the drill ≤ 0.3 mm, tent the far side, or have them filled and capped. Split
   the paste into windows with 50-70 % coverage.
5. **No thermal relief** on pads that carry heat; relief on all other pads to planes, else they solder badly.
6. **Placement:** spread hot parts, sensors and electrolytics away, hot parts where air flows, not under a display or battery.
7. **Heat to the case:** gap pad on the board's far side below the part, with copper there and no tall parts.

Heat-sensitive measurement: a slot round the sensor, thin traces, no plane below.

First boards: measure with an infrared camera or thermocouple at full load in the case. A calculation is within ±30 % at best.
