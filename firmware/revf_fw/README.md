# Rev F firmware

One board, two robots. Everything is shared except one file of numbers per robot.

| Build | Robot | Numbers |
|---|---|---|
| `make ROBOT=claw` | claw robot (printed legs, claws on the front feet) | `src/robot_claw.c` |
| `make ROBOT=walker` | simple walker on ROBOTIS brackets | `src/robot_walker.c` |

`make test` runs the walking code on the desk with twelve pretend servos (no hardware). `~id` on the console says which build is running.

**State, 2026-12-26: written before the boards arrived. Both builds compile and the desk test passes. Nothing has run on a board or moved a servo.**

## What is in

- USB console and the Pi link (UART4, opens when the Pi sends `@nanobot`), as on rev D.
- Power: servo supplies, four leg switches, tool supply, leg and tool currents, fault pin (`~p`, `~rails`, `~leg`, `~tool`, `~off`).
- Servo buses A and B, Protocol 2.0 (`~x scan`, `~x id`, `~x r` ...).
- Walking: stand, walk in any direction, turn, four gaits (crawl, amble, trot, pace), height, step lift. A walk command that would turn a joint faster than 400 deg/s is slowed and says so.
- Claws on J21 (left) and J22 (right), front lights on J24 and J25 (`~l 50`).
- Servo directions and centre trims kept in flash (`cal`).

Nothing powers up by itself: the legs stay off until `on`.

## Not in yet

IMU, the two I2C sockets, USB-C power controller, the tool-ID socket's meaning, reaction to a fault or to a stalled servo, low-voltage cut-off (the input monitor is not fitted on these boards), the crystal (the internal oscillator is used).

## Unchecked guesses

- Servo directions (`sign` in the robot files). Set on the real robot with `cal sign`.
- The flash page used for settings (last page; the two-bank layout of this chip is taken from ST's library, not tested).
- Claw pulse widths (1100 open, 1900 closed): set with `clawcal`.
- The claw robot's crawl gait is too fast for the servos at its normal rate; the firmware refuses and suggests a lower `rate`.

## First power-up of a board (no servos)

The full first-day list, with what to measure at each step, is in `FIRST_DAY.md`. In short:

1. Slide switch to OFF. Power on XT30 (12 V supply, current limit about 0.5 A if it has one). Nothing should get warm.
2. Hold BOOT, tap RST, then `make ROBOT=walker flash`. LED 1 should blink once a second.
3. `../revd_fw/con.py`, then `~id` and `~p`. Supplies should read "off".
4. Slide switch to ON, `~rails on`: "servo supplies good". `~leg 1 on`, `~p`: leg 1 on, near 0 mA. `~off`.

## Giving the servos their IDs

Every new servo is ID 1, so name them one at a time: leg (1 front left, 2 front right, 3 rear left, 4 rear right) times ten, plus 1 hip, 2 knee, 3 ankle.

1. Plug ONE servo into J11. `~rails on`, `~leg 1 on`, `~x scan` should show ID 1 on bus A.
2. `~x id 1 11`. Label it. Unplug, next servo, `~x id 1 12`, and so on.
3. For legs 3 and 4 the IDs 31-43 belong to bus B: name them on J11 as well, then plug them into J13 / J14.

## Assembly pose

Fit the horns with every servo at centre (2048: `~x g <id> 2048` with torque on) and the leg like this: thigh level, shin straight out in line with it, and the leg pointing 45 degrees outward from straight ahead (front legs) or straight back (rear legs).

## First stand

1. Robot on a stand, feet in the air. `on hold` powers the legs without moving them.
2. `q` shows each joint's angle as the firmware believes it. Move one joint a little with `j <leg> <hip> <thigh> <ankle>`; if it goes the wrong way, `cal sign <leg> <joint> -1` (or `1`).
3. Small centre errors: `cal trim <leg> <joint> <deg>`. `cal save` keeps both.
4. `stand`, then on the floor: `walk 30`, `stop`, `walk 30 90` (sideways), `walk 0 0 20` (turn), `gait amble`.
