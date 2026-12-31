# Rev F board: first day

The order to power things up, and what to measure at each step. Written 2026-12-31, before the boards arrived:
nothing here has been tried. Commands are the ones in `README.md` (`help` on the console lists them).

Tools: multimeter, the 12 V supply with its XT30 lead, a USB-C cable to the laptop, one servo that already has
its number, the oscilloscope for step 5.

**Stop and switch off if:** anything gets warm or smells, the supply's current limit cuts in, or a 5 V reading is
outside 5.0 to 5.2 V. Write down the step and the reading before trying again.

Where to measure (pin numbers from `hardware/rev_f/README.md`):

| What | Plus | Minus | Should read |
|---|---|---|---|
| Computer supply | J31 (Pi socket) pin 2 or 4 | J31 pin 6 | 5.1 V whenever power is in |
| Leg 1 to 4 supply | J11 to J14 pin 2 | pin 1 of the same plug | 0 V until switched on, then 5.1 V |
| Claw supply | J21 or J22 pin 2 | pin 3 of the same plug | 0 V until `~tool on`, then 5.1 V |

These two boards have no input monitor (it was out of stock), so the board cannot tell you its input voltage:
measure the supply with the multimeter.

## 0. Before any power

1. Look the board over: no solder bridges on the processor and the three converters, nothing loose, nothing missing
   that the pictures in `hardware/rev_f/pictures/` show.
2. **Check the XT30 polarity.** The pin order came from the footprint's markings, not from the maker's drawing.
   With the multimeter on continuity: the supply lead's minus must reach pin 1 of J11 (ground), not its plus.
   The board has reverse protection, but find this out with the meter, not with 12 V.
3. Resistance, board unpowered: J31 pin 2 to pin 6, and J11 pin 2 to pin 1. Neither may be a dead short (0 ohms).
4. Slide switch to OFF (slider towards the board's left edge). No Pi, no servos, no lights plugged in.

## 1. Laptop USB only (no 12 V)

The processor runs from the laptop's USB cable alone, so the first power-up risks only the small parts.

1. USB-C cable from the laptop to J3 (the processor's socket, not the power one).
2. Hold BOOT, tap RST, then `make ROBOT=walker flash`. LED 1 should blink once a second.
3. `../revd_fw/con.py`, then `~id` (says which build) and `~p` (supplies read "off").

If it answers, the 3.3 V supply and the processor work.

## 2. 12 V, switch still OFF

1. Unplug nothing. Set a current limit of about 0.5 A if the supply has one. Plug in the XT30.
2. Measure the computer supply: 5.1 V. Measure leg 1: 0 V.
3. Hold a finger on each of the three converters and the parts by the XT30 for half a minute: nothing warm.
4. `~p` still answers.

Plug the 12 V in only with the switch OFF. With the switch ON the leg supplies can come up for a moment before the
processor is awake.

## 3. Leg and claw supplies, nothing plugged in

1. Switch to ON. `~rails on`: it should say the servo supplies are good.
2. `~leg 1 on`. Measure J11: 5.1 V. `~p`: leg 1 on, close to 0 mA.
3. The same for legs 2, 3 and 4 (J12, J13, J14), one at a time.
4. `~tool on`. Measure J21: 5.1 V.
5. `~off`. Measure again: everything back to 0 V, computer supply still 5.1 V.
6. Switch to OFF and try `~rails on` again: the supplies must stay off. That proves the switch works without firmware.

## 4. One servo

1. `~off`. Plug one numbered servo into J11. Raise the current limit to about 2 A.
2. `~rails on`, `~leg 1 on`, `~x scan`: its number shows on bus A.
3. Turn it by hand a little and read it (`~x r`); then torque on and `~x g <number> 2048`: it goes to centre.
4. `~p`: leg 1 should read a few tens of mA with the servo holding still.
5. `~off`, move the servo to J13, `~leg 3 on`, `~x scan`: it shows on bus B.

Passing this step proves both servo buses.

## 5. The one open point worth a look: the large capacitors

Each servo supply has a 220 uF capacitor, more than the converter maker's table allows for. With the oscilloscope
on J11 pin 2 (ground clip on pin 1):

1. Watch the supply come up at `~leg 1 on`: it should rise once and settle, without ringing that goes on.
2. Watch it while the servo from step 4 moves back and forth: it should stay within about 0.2 V of 5.1 V and not
   swing in a steady wave.

Take a photo of both screens for me.

## 6. USB-C power instead of 12 V

1. Everything off, XT30 out. A USB-C charger that can give 20 V (a laptop charger) into J2, the power socket.
   A plain 5 V charger is ignored on purpose.
2. Computer supply: 5.1 V. Repeat step 3.1 and 3.2.
3. Then both plugged in at once: nothing changes, nothing warms up.

## 7. The Pi

1. Power off. Pi Zero 2 W face down on J31, on its standoffs.
2. Power on (switch OFF). The Pi boots; the computer supply stays close to 5.1 V while it does.
3. From the Pi, open the link (it sends `@nanobot`); `link` on the console shows whether it is open.

## 8. Lights and claws

- LED strip on J24: `~l 50` lights it at half brightness. Then J25.
- Claw robot only: a claw servo on J21, `~tool on`, then `clawcal` to find its open and closed positions.

## 9. Then the robot

Continue with "Assembly pose" and "First stand" in `README.md`: one whole leg first, then all four with the robot
on a stand and its feet in the air.

## What cannot be checked on day one

- Whether the USB-C power chip holds the sensor bus down when only the XT30 is in (links R111 and R112). The
  firmware does not use that bus yet, so nothing depends on it today.
- The motion sensor: no driver yet.
- Low-voltage cut-off: not possible on these boards without the input monitor.

## The second board

Take it through steps 0 to 3 the same day, before any parts are fitted to either board. If both pass, the fault
of one later on is not a reason to stop.
