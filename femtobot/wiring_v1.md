# Femtobot wiring, quick version (v1)

For the solder session at Hack Manhattan. Uses parts already owned: Pi Zero 2 W, one Adafruit DRV8833 breakout
(product 3297), four Adafruit 4638 motors with their cables. Written 2026-12-06; nothing here has been built or tested.

## Before soldering: check on one motor

Sellers disagree on which of the **blue** and **black** wires is encoder power. Look at the motor's small circuit board
for labels (VCC / GND, or + / -), or check with the multimeter's continuity beep: the ground wire usually connects to
the board's large copper area. Write the answer here: encoder power = ______, encoder ground = ______.
The table below calls them ENC+ and ENC-.

## Parts to bring or find there

- Pin headers for the DRV8833 board (it may have shipped with loose headers)
- One electrolytic capacitor, 470 to 1000 uF, 10 V or more
- A small piece of perfboard or stripboard, to make three shared rails (5 V, 3.3 V, GND)
- Female-ended jumper leads to plug onto the Pi's header pins (about 20)
- Heat-shrink or tape

## Which motor is which

Looking down on the robot with the camera end pointing away from you: motors 1 and 3 drive the wheels on one side,
motors 2 and 4 the other side (they alternate along the body). Call the 1+3 side LEFT and the 2+4 side RIGHT.
If a side runs backwards in the first test, the software flips it; nothing needs re-soldering.

## Power and motor driver

| From | To | Note |
|---|---|---|
| Pi pin 2 (5 V) | 5 V rail on the perfboard | |
| Pi pin 6 (GND) | GND rail | |
| Pi pin 1 (3.3 V) | 3.3 V rail | encoder power only |
| 5 V rail | DRV8833 **VM** | motor power. The VM pin has no reverse-polarity protection: check twice. |
| GND rail | DRV8833 **GND** | |
| Capacitor + | 5 V rail, close to the driver | the striped side of the capacitor is MINUS |
| Capacitor - | GND rail | |
| Pi pin 11 (GPIO17) | DRV8833 **AIN1** | left side |
| Pi pin 13 (GPIO27) | DRV8833 **AIN2** | left side |
| Pi pin 15 (GPIO22) | DRV8833 **BIN1** | right side |
| Pi pin 16 (GPIO23) | DRV8833 **BIN2** | right side |
| Pi pin 18 (GPIO24) | DRV8833 **SLP** | REQUIRED. The board holds SLP low by default, which keeps the driver off. |

## Motors (red and white wires)

| Wire | To |
|---|---|
| Motor 1 red + Motor 3 red | DRV8833 Motor A, first terminal |
| Motor 1 white + Motor 3 white | DRV8833 Motor A, second terminal |
| Motor 2 red + Motor 4 red | DRV8833 Motor B, first terminal |
| Motor 2 white + Motor 4 white | DRV8833 Motor B, second terminal |

The driver board limits each side to 1 A; two motors stalled draw about 0.4 A.

## Encoders (yellow, green, blue, black)

| Wire | To |
|---|---|
| All four ENC+ | 3.3 V rail. NEVER the 5 V rail: 5 V encoder signals can damage the Pi. |
| All four ENC- | GND rail |
| Motor 1 yellow, green | Pi pin 29 (GPIO5), pin 31 (GPIO6) |
| Motor 2 yellow, green | Pi pin 36 (GPIO16), pin 37 (GPIO26) |
| Motor 3 yellow, green | Pi pin 38 (GPIO20), pin 40 (GPIO21) |
| Motor 4 yellow, green | Pi pin 35 (GPIO19), pin 22 (GPIO25) |

The encoders are optional for a first drive. If time is short, wire power, driver and motors first, and insulate the
unused encoder wire ends so they cannot touch anything.

## Supply

5 V, 2.5 A or more, into the Pi's micro-USB port marked PWR IN. Short, thick cable (1 to 2 m).

## First power-up

1. Before connecting the Pi: multimeter on continuity between the 5 V rail and GND rail. It must NOT beep (a brief
   chirp while the capacitor charges is normal).
2. Wheels off the ground. Power on. Nothing should move (SLP is low until the software raises it).
3. Run `python3 drive.py --test`: each side turns forward for one second in turn.
