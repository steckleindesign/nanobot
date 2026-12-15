# Femtobot board (not designed yet: decisions and part choices only)

Started 2026-12-06. Purpose: everything plugs in, no soldering by hand. Replaces the Adafruit DRV8833 breakout and loose wiring.

## Decided by Paul (2026-12-06)

- Tether carries 12 V (same brick as Nanobot); regulated on the board.
- Two separate 5 V regulators: one for the Pi, camera and sensors, one for the motors. Motors run at 5 V (rated 6 V).
  Both are the adjustable type, so the motor rail can be changed to 6 V later by swapping one resistor value.
- Carried over from 2026-11-19: four N20 motors with encoders (Adafruit 4638), Pi Zero 2 W as the only brain,
  Camera Module 3 at one end, TF-Luna at the other.

- 2026-12-06 (later): **height option B, a low-profile 2x20 socket** under the Pi; robot grows to about 34-35 mm.
- 2026-12-06 (later): **no TF-Luna.** Paul: "lets get practical now and not waste space". The nose is free; the tray's
  Luna wall goes in the next tray revision.
- 2026-12-06 (later): Paul is satisfied 3 A is ample for four motors; no stall measurement needed.

## Claude's defaults, not yet confirmed by Paul

- Four independent motor channels (2 x DRV8833), encoders straight to Pi pins.
- Two white headlight LEDs and one UV LED position, switched from Pi pins.
- One Qwiic socket.
- Fuse, reverse-polarity protection and a TVS on the 12 V input.

## Parts checked at JLCPCB on 2026-12-06 (live stock)

| Use | Part | JLC # | Stock | Note |
|---|---|---|---|---|
| Both regulators | AP63301WU-7, 3 A adjustable buck, TSOT-23-6 | C2158003 | 3,806 | Same family and footprint as rev E's U10 (AP63200); divider and feed-forward cap as there |
| Motor drivers | DRV8833PWPR, TSSOP-16 with pad | C50506 | 34,711 | 1.5 A per bridge, 2.7 to 10.8 V |
| Encoder/motor sockets | JST SH 6-pin, SM06B-SRSS-TB | C160405 | 13,623 | ONLY if the motor cable is JST SH: to confirm |
| Qwiic | JST SH 4-pin, SM04B-SRSS-TB | C160404 | 21,840 | |

## Open before layout

1. Low-profile 2x20 socket: pick a part in stock at JLCPCB. The Pi's press-on header pins are about 6 mm long, so the
   socket must either be deep enough or be the pass-through kind with holes in the board under it. A keyword search
   on 2026-12-06 found only the standard 8.5 mm part (C2897421); needs a proper search by height.
2. UPDATE 2026-12-06 (later): Paul will solder at Hack Manhattan, so each motor gets a row of six labelled solder
   holes plus a cable-tie slot; no sockets or bought cables. Still needed: which of blue/black is encoder power.
   Earlier note, superseded: Motor cable (Paul, 2026-12-06): the supplied cable ends in loose, tinned wires. Preferred fix: four 6-pin sockets
   on the board plus bought plug-to-plug cables, IF the motor-end plug is a standard pitch. Paul to measure the plug's
   width across its six contacts (5 mm = 1.0 mm pitch, 6.25 = 1.25, 7.5 = 1.5). Fallback: push-in terminals on the board.
   From Adafruit's listing (4638): stall about 0.2 A per motor at 6 V; white/red = motor, yellow/green = encoder A/B,
   blue/black = encoder power and ground, with sellers disagreeing on which is which: check on a real motor.
3. Board outline and holes: fixed after the tray fit-check on 2026-12-10. Tray rev B: no Luna wall, room for the board.
