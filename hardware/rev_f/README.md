# Rev F main board (2026-12-24)

One board for 12 Dynamixel X330 servos, one Raspberry Pi Zero 2 W (plugged straight onto it) and the sensors.
72 x 56 mm, 6 layers, parts on both sides, fits the rear bay of `mech/print_sets/hybrid_xl330`. Nothing ordered yet. The brief is `BRIEF.md`.
The earlier two-Pi schematic (80-pin MCU) is in `old_two_pi_80pin/`.

```
uv run python gen_sch.py pdf      # schematic, netlist check, ERC, bom.csv, rev_f.pdf
python3 place.py 12               # placement.json (fixed power blocks + annealed small parts)
python3 heights.py                # part heights for the body CAD check
python3 gen_pcb.py                # unrouted.kicad_pcb: planes, power pours, power vias
python3 maze.py 800               # signal routing -> routed.kicad_pcb; continues from maze_state.txt, --fresh starts over.
                                  # MZ=<folder> SEED=<n> runs a variant in its own folder (several side by side, take one with 0 conflicts)
python3 finish.py                 # labels, ground stitching -> rev_f.kicad_pcb
python3 drc.py rev_f.kicad_pcb    # design rules + comparison with the schematic
python3 gen_fab.py                # fab/: gerbers, BOM, placement file for JLCPCB
```

Layers: F parts and power, In1 ground, In2 signals, In3 supply rails (VIN and the three 5 V rails), In4 ground, B parts and signals.

**The Pi** needs a normal header (pins on its top side) and sits FACE DOWN in J31, camera connector to the robot's left. Two 11 mm M2.5 standoffs hold its free edge.

## Dropped against the first version

80-pin MCU (not stocked at JLCPCB) became the 64-pin STM32G474RBT6. To fit: second Pi port, fifth servo port, third ToF port, spare header, rail-voltage sensing, buzzer.
ToF 1 shares its I2C bus with the INA226 and HUSB238. The IMU is now an ICM-42670-P (pinout read in TDK DS-000451): **needs a new driver**, its registers differ from the ICM-42686-P.
The Pi can reset the MCU (GPIO27), select its boot loader (GPIO22) and flash it over the serial link.

## Block diagram

```
XT30 9-20 V -> F101 15 A -> Q101 + U101 LM74700 (ideal diode) --+
                                                                 +-> R101 3 mOhm -> VIN
USB-C PD -> U102 HUSB238 (asks 20 V / 3 A, falls back)           |     (U104 INA226: V and I)
         -> U103 eFuse (on > 8.0 V, off > 22 V, 3.5 A, no back-feed) --+

VIN -> U201 buck A 5.1 V 10 A -> +5V_SA -> U301 leg 1 (front left)   5.0 A limit, current monitor
                                         -> U302 leg 2 (front right)
                                         -> U305 tools 3.0 A -> 3 x (50 mOhm + INA180) -> J21, J22, J23
VIN -> U202 buck B 5.1 V 10 A -> +5V_SB -> U303 leg 3 (back left), U304 leg 4 (back right)
VIN -> U203 buck P 5.1 V       -> +5V_P  -> J31 (Pi), lights J24, J25
                                         -> U204 3.3 V (also from the MCU USB port) -> MCU, IMU, ToF, buffers

MCU STM32G474RBT6:  USART2 + DE -> U307 -> bus A: J11, J12        USART3 + DE -> U308 -> bus B: J13, J14
                    UART4 -> Pi, I2C1 -> ToF J41 + INA226 + HUSB238, I2C2 -> ToF J42
                    SPI1 -> IMU, TIM8 -> 3 hobby servos, TIM3 -> 2 lights
```

Legs off, computers on: slide switch SW201 (to GND) or MCU pin `SRV_OFF` (high = off, pulled up) holds the
EN pin of bucks A and B low. The servo rails are off until firmware drives `SRV_OFF` low. `SRV_PG` high means
both rails are good. During the first milliseconds at power-up the rails can start before 3.3 V exists.

## Changes from the proposal in the brief, with reasons

| Proposed | Drawn | Why |
|---|---|---|
| One fuse + reverse protection + ORing | LM74700 ideal diode on XT30; an eFuse on USB-C | The eFuse gives the USB path what the PD rules need: at most 2 uF on VBUS before it, slow start (0.6 V/ms), 8 V under-voltage lockout so a 5 V-only charger is ignored, reverse blocking |
| Servo rail switched by a series switch | Bucks A and B are switched by their EN pins | No extra power switch; the bucks discharge the rail when off |
| Physical button | Slide switch | Works without firmware and shows its state |
| Input voltage and current measurement | INA226 on I2C1, as rev D/E | Firmware for it exists |
| Per-leg protection OR measurement | Both: one TPS259470A per leg | Current limit 5.0 A, monitor output 0.121 V/A, fault line |
| Hobby servo current | 50 mOhm + INA180A2 per output, one 3 A eFuse for all three | The eFuse monitor is specified from 0.5 A up only; a holding claw draws less |
| Servo PWM buffer chip | 74HCT125 on the tool rail, 220 R per output | 5 V signals as rev D/E, protects the MCU |
| Rail 5.0 V | 5.10 V (75k / 10k; TI's table gives 73.2k for 5.0 V) | Makes up cable and eFuse drop; the official Pi supply is 5.1 V |

## Power tree, current budget, dissipation

Servo figures: stall 1.47 A (XL330-M077) and 1.80 A (M288) at 5 V, standby 17 mA (ROBOTIS e-manual, read today).
One leg stalled = 4.74 A; one bus = 9.5 A; all = 19 A. Walking 4-5 A total is the brief's guess.

| Stage | Limit | Walking (guess) | Worst case | Dissipation walking / worst |
|---|---|---|---|---|
| XT30 path: F101, Q101 (4 mOhm assumed), R101 3 mOhm | 15 A fuse | 4 A at 12 V | 13.7 A at 9 V (all stalled) | 0.1 W / 0.75 W FET + 0.56 W shunt |
| USB path: U103, 28 mOhm typ, 45 max | 3.5 A | 2.2 A at 20 V | 3.25 A | 0.14 W / 0.48 W |
| Buck A or B (each), 19.4 + 8.5 mOhm FETs | 10 A, valley limit 10-13.8 A | 2.3 A | 9.5 A (bus stalled) | about 0.3 W / about 2.3 W in the chip + 1 W inductor (my estimate, not TI's curve); at 30 K/W that is +70 K: stall is a transient case |
| Buck P | same part | 2.5 A | 4.5 A | about 0.3 W / 0.6 W |
| Leg eFuse (each) | 5.0 A +-10 % | 1.2 A | 4.74 A | 0.04 W / 0.63 W typ, 1.0 W max |
| Tools eFuse + 3 shunts | 3.0 A | 0.3 A | 3 A | 0.01 W / 0.25 W + 0.05 W per shunt |
| 3.3 V buck U204 + OR diode | 2 A | 0.3 A | 0.6 A | about 0.2 W |
| Light outputs (PTC F401, F402) | 0.75 A hold | - | 0.5 A each | resistors are on the LED strip |

Input power: walking about 45 W; all stalled about 123 W. USB-C delivers 60 W at most (20 V, 3 A): enough to
walk, not for every servo stalled at once. The XT30 covers everything from 9 V up.
Computer rail budget: 1.2 A average for a Pi Zero 2 W with camera (third-party measurements found today:
0.35 A typical, 1.35-1.46 A peaks without camera; the AI Camera's own draw was not looked up), 1.0 A lights at full (2 x 0.5 A),
0.4 A for 3.3 V.

## MCU pin map

STM32G474RBT6, LQFP-64: 51 signals, see `pinmap.py`; `check_pinmap.py` compares it with the tables in ST DS12288: 0 problems.

## Connectors

| Ref | Part | Pins |
|---|---|---|
| J1 | XT30PW-M, right angle | 1 = GND, 2 = + (from the silkscreen marks of KiCad's footprint, not from the Amass drawing) |
| J2 | USB-C 16-pin, power only | VBUS, CC1, CC2, D+/D- to the HUSB238 |
| J3 | USB-C 16-pin, MCU | full-speed device; VBUS feeds only the 3.3 V diode OR |
| J11-J14 | JST S3B-EH-A, side entry | 1 = GND, 2 = VDD 5 V, 3 = DATA (ROBOTIS e-manual). J11, J12 bus A; J13, J14 bus B |
| J21, J22 | 1x3 2.54 mm vertical header (claws) | 1 = PWM, 2 = +5 V, 3 = GND |
| J23 | 1x4 2.54 mm vertical header (nose tool: chassis gripper) | 1 = PWM, 2 = +5 V, 3 = GND, 4 = tool ID (resistor to GND in the tool, 10k pull-up on the board) |
| J24, J25 | JST PH 2-pin, vertical (lights) | 1 = +5 V through a PTC, 2 = LED return, PWM-switched to GND |
| J31 | 2x20 2.54 mm socket | Raspberry Pi header, Pi face down; 5 V on 2 and 4, serial on 8 / 10, GPIO17 shutdown, GPIO27 MCU reset, GPIO22 MCU boot |
| J41, J42 | JST SH 4-pin, Qwiic order (ToF) | 1 = GND, 2 = 3V3, 3 = SDA, 4 = SCL; 4.7k pull-ups; one I2C bus each |
| J5 | 2x5 1.27 mm | SWD as rev E, with SWO |

## New ICs: what was read and what is from memory

Datasheets were downloaded today into the session scratchpad and read as text.

| Part | Read today (source) | Used in the schematic |
|---|---|---|
| TPS56A37 (U201-U203) | TI SLVSHC9: pin table, absolute maximums (VIN 32 V, EN/FB/MODE/PG/SS 6 V), 5 V reference design, table 7-2, UVLO equations 3-5 | pins EN 1, FB 2, AGND 3, PG 4, SS 5, SW 6, BOOT 7, VIN 8, PGND 9, MODE 10; L 3.3 uH, 3 x 22 uF out, 2 x 22 uF + 0.1 uF in, 0.1 uF boot, MODE 52.3k, SS 47 nF, feed-forward 150 pF; FB 75k / 10k is my change. The 6 A TPS56637 and 8 A TPS56837 are pin-compatible |
| TPS259470A (U103, U301-U305) | TI SLVSFC9C: variant table, pin table, absolute maximums (IN 28 V, EN/OVLO/FLT 6.5 V), ILIM = 3334 / RILM, monitor gain 182 uA/A (165-200), C(dVdt) pF = 2000 / (V/ms), ITIMER, UVLO/OVLO equations 10-11, fault table | pins EN 1, OVLO 2, AUXOFF 3, FLT 4, IN 5, OUT 6, DVDT 7, GND 8, ILM 9, ITIMER 10; RILM 665 R (legs), 1.1k (tools), 953 R (USB); 3.3 nF slow start; ITIMER 22 nF = 18 ms of up to twice the limit |
| LM74700-Q1 (U101) | TI SNOSD17G: pin table SOT-23-6, absolute maximums (+-65 V), VCAP capacitor 0.1 uF, EN to ANODE | KiCad's symbol agrees with the table |
| HUSB238 (U102) | Hynetek datasheet rev 2.0 and register map rev 1.1 (SparkFun copies): DFN-10 pin table, absolute maximums (VIN 30 V, CC 25 V), VSET/ISET tables, request rules, I2C address 0x08 | VSET open = 20 V, ISET 22.6k = 3 A, 10 R + 1 uF on VIN, GATE open |
| SN74LVC2G241 (U307, U308) | TI SCES210P pin table; ROBOTIS reference circuit (image `3v3_ttl_circuit.png`, viewed) | exactly the ROBOTIS circuit at 3.3 V: 10k pull-ups on DATA and RXD, 10k pull-down on the enable |
| INA180A2 (U401-U403) | TI SBOS741H: pinout A (OUT 1, GND 2, IN+ 3, IN- 4, VS 5), gain 50, common mode to 26 V | |
| TLV62569 (U204) | TI datasheet: SOT-23-5 pins, VIN max 6 V, VFB 0.6 V, R2 100k with 6.8 pF, 2.2 uH | 453k / 100k = 3.32 V |
| STM32G474 | ST DS12288 tables 12 and 13 | see pin map |
| X330 servos | ROBOTIS e-manual XL330-M288: 3.7-6 V, 3.3 V TTL (5 V tolerant), connector pins, stall currents | |

From memory or from KiCad's symbols only, NOT read today: INA226 (as used on rev E), USBLC6-2SC6, 2N7002, AO3400A, SMBJ diodes,
PESD5V0S1BA, B5819W, MSK12C02 switch, GCT USB4105 (including its current rating), crystal load
capacitors. (XT30 pad order: KiCad's footprint and JLCPCB's symbol agree, AMASS's drawing not read.)

## BOM

`bom.csv`: 243 parts, every line with a JLCPCB part number whose stock, value and package were read on 2026-12-24.

## Review of 2026-12-24 (second pass) and what it changed

- C210, C220 (servo rail bulk) are now 220 uF 10 V in 6.3 x 5.4 mm cans (C970694). C220 sits under the Pi's mini-HDMI socket, where only 7.8 mm is free; the 7.7 mm can left 0.1 mm.
  Free height under a face-down Pi (11.0 mm board to board, 8.5 mm socket + 2.5 mm header body): 7.8 mm under HDMI (u 50.5-61.7, v 22.5-30), 8.0 mm under the two micro-USB sockets
  (u 10.5-18.5 and 23-31, v 24.6-30.6), about 9.4 mm elsewhere. C104 stands 0.6 mm in front of the micro-USB power socket, so it is now a 5.4 mm can too
  (47 uF 35 V, C7469958; input bulk is 100 + 47 uF). XT30 and USB-C power plugs are 12.6 mm apart: about 1.3 mm between the largest plug bodies, left as it is.
- R111, R112 (0R) sit between I2C1 and the HUSB238. Its data sheet does not say what its I2C pins do while the chip has no supply (XT30 only). If I2C1 hangs then, lift both links.
- Wide supply tracks now get larger vias from the router (0.5 mm track: 0.6/0.3 mm via; 0.7 mm track: 0.7/0.4 mm). Before, the tool-servo supply ran through single 0.2 mm holes.
- finish.py fills the free area of In2 with +3V3. Resistance from the 3.3 V converter to the MCU fell from 0.42 Ohm to 0.05-0.08 Ohm.
- Current paths, all layers and vias modelled (0.1 mm grid, 60 C copper, 1 oz outside, 0.5 oz inside), worst-case currents:
  XT30 to shunt 28 mV at 13.7 A; shunt to buck A or B 36 mV at 6.2 A; buck to a leg eFuse 47-70 mV at 5 A; eFuse to leg plug 13 mV; ground return under 11 mV;
  buck P to the Pi 23 mV at 2.5 A; tool rail to claw R / nose 55 mV, to claw L 220 mV at 1.3 A (80 mm of 0.7 mm track on In2: acceptable, the servo still sees 4.85 V).
- Inductor C408464 saturates at about 10 A; a whole bus stalled (9.5 A + ripple) is at its edge. Fine for walking, a part with 14 A saturation would be the upgrade.
- The 74HCT125 is fed from the switched tool rail: firmware must hold PWM1-3 low while TOOL_EN is low, or the inputs feed the chip through its protection diodes.
- Leg eFuses block reverse current: a back-driven leg can only charge its own 22 uF. Watch the servos' voltage reading during hard stops.
- USB D+/D- are 43-47 mm with several vias and not a matched pair: fine at full speed (12 Mbit/s).
- SW201: slider towards pin 1 (board's left, also left when seen from behind the robot) = legs off. Pin function from memory of the MSK12C02 drawing.

## Not verified, and assumptions

- Bulk capacitor: a 220 uF can on each servo rail is beyond TI's table (10 x 22 uF maximum); loop not checked.
- Buck dissipation numbers are my conduction-loss estimates.
- Bucks A and B share one EN divider (33k / 5.9k); I doubled the pin currents in TI's equation.
- U103: with the USB cable out, the XT30 voltage must stay at or under 21 V (OUT may be at most 21 V above IN).
  TI's suggested TVS from OUT to IN is not fitted.
- SMBJ20A clamps above the 28 V rating of U103 at high surge current.
- HUSB238 shares I2C1 with the INA226; its behaviour on the bus without VBUS is not documented.
- Standalone, the HUSB238 asks for 3 A at most. More needs I2C control and a 5 A cable.
- Regeneration: the leg eFuses block reverse current, so braking energy stays on the leg's 22 uF.
- MG92B stall current is not known to me; the sense range is 1.3 A.
- Pi and AI Camera current: see the budget. No per-Pi fuse.

## Placement file: taken from JLCPCB's own footprints (2026-12-24)

`gen_fab.py` no longer uses rotation rules per package. For every part it reads JLCPCB's footprint for that part number (`jlc_footprints.json`) and
finds the angle and origin that put JLCPCB's pads on this board's pads with the same number (same function for diodes and LEDs: JLCPCB numbers
C2286's anode as pad 1). It stops if a part does not fit. Refresh the data after any part change: fetch `https://easyeda.com/api/products/<C-number>/svgs`
for every number in bom.csv into an empty folder (one a second; the `/components` address refuses scripts), then `python3 -I jlc_extract.py <folder> bom.csv jlc_footprints.json`.

The first placement file (rules carried over from rev E) was wrong for 20 parts, found by this comparison: XT30 half a turn and 5 mm off, the four leg
connectors half a turn, the three buck converters, input FET, HUSB238, 3.3 V converter, both bus buffers and four small FETs a quarter turn.
The method reproduces every correction that was confirmed on rev D and E (LQFP, JST PH, USB-C offset, INA226 on the bottom at a quarter turn).
Also confirmed by it: JLCPCB's symbol for the XT30 calls pad 1 "-" and pad 2 "+", as wired here; its S3B-EH drawing has pin 1 at the same end as KiCad's.

Still look at the preview before paying: pin-1 dots of U201-U203, U102, U204, U307, U308, Q101, the leg connectors opening outwards, XT30 opening to the rear.
J31 (Pi socket) is placed by pad pattern only, JLCPCB numbers its pins differently; the part is the same both ways round.
