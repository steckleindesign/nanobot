# Nanobot main board (power distribution + STM32G474)

KiCad 9 project for the nanobot's single main board. It takes 12 V from a wall adapter,
makes two 5 V servo rails and a 3.3 V logic supply, and carries the **STM32G474QBT6**
that drives **16 TowerPro MG90S servo channels**: four legs of three servos (one leg per
board corner) plus lidar pan, claw and two spares. The board is **100 x 60 mm** with
parts on both sides.

The directory and file names still say `pdb` (it started as a separate power
distribution board); the MCU moved onto it in rev C. Rev D shrank the board from
160 x 80 mm to 100 x 60 mm (see "What rev D gave up" below).

| File | Contents |
|---|---|
| `pdb.kicad_sch` | Root sheet: input jack, fuse, reverse-polarity FET, INA226 current monitor |
| `bucks.kicad_sch` | 2x TPS54560 buck regulators (servo rails A and B) |
| `distribution.kicad_sch` | 74HCT541 buffers, pull-down and series resistor arrays, 16 servo headers |
| `mcu.kicad_sch` | STM32G474QBT6, 3.3 V buck, USB-C, SWD, crystal, IMU, buttons, Qwiic and UART connectors |
| `pdb.kicad_pcb` | Board layout (see PCB section below) |
| `pdb.kicad_sym`, `sym-lib-table` | Project symbol library (the IMU symbol), written by `gen_pdb.py` |
| `review/pdb_review.pdf` | Block-by-block review guide (Typst source + `build.py` alongside) |
| `gen_pdb.py` / `gen_pcb.py` | Generator scripts. `python3 gen_pdb.py` rebuilds the schematic, exports a netlist and asserts all pin-level connectivity; `python3 gen_pcb.py` rebuilds the board. **Regenerating overwrites manual edits.** |

## Architecture

```
wall 12V ─ J1 barrel jack ─ F1 7A ─ Q1 PMOS ─ R2 2mΩ ─┬── VIN (12 V; D3 TVS, C1 bulk)
                            fuse    rev-pol   INA226   │
                                                      ├─ U2 buck → +5V_SA → left corners:  servos 1–3, 7–9,  AUX 13, 15, buffer U7
                                                      ├─ U3 buck → +5V_SB → right corners: servos 4–6, 10–12, AUX 14, 16, buffer U8, J8
                                                      └─ U10 buck → +3V3 → MCU, IMU, INA226, Qwiic

STM32 timer pin ─ PWMn ─┬─ 74HCT541 ─ DRVn ─ 100 Ω ─ SPWMn ─ servo header n
                        └─ 100 k to GND
```

- **One 5 A rail per side of the robot.** Rail A feeds both left corners, rail B both
  right corners. A stalled leg sags the other leg on its side, but not the other side and
  not the logic supply.
- **One leg per board corner.** Each corner has the three headers of one leg and one AUX
  header in a row along the long edge.
- **The MCU has its own regulator.** U10 (AP63203, fixed 3.3 V buck) runs straight from
  VIN, so the MCU keeps running when a servo rail sags or current-limits.
- **Buffers between the MCU and the servo leads.** Two 74HCT541 re-drive the 3.3 V timer
  outputs at 5 V (HCT V_IH = 2.0 V) and keep servo-cable faults away from the MCU pins.
  Each buffer is powered from the servo rail of the corners it drives. 100 k pull-downs on
  the buffer inputs hold every output low (no pulses) while the MCU is in reset; 100 Ω in
  series with each output protects against shorted servo leads.
- **INA226** (I2C address `0x40`) measures total input current and voltage across the
  2 mΩ shunt: 1.25 mA/LSB, ±40 A range. It sits on the MCU's I2C4.
- **The board is powered only from the 12 V input.** USB carries data; VBUS is not used,
  so the MCU and the buffers always power up and down together.

### What rev D gave up to fit 100 x 60 mm

| Rev C (160 x 80 mm) | Rev D (100 x 60 mm) |
|---|---|
| 4 servo rails, one per leg (20 A total) | 2 servo rails, one per side (10 A total) |
| Separate 5 A logic buck + 3.3 V LDO | Small 3.3 V buck (AP63203) straight from VIN |
| Buffers on the logic rail | Buffers on the servo rail they serve |
| 11 electrolytic capacitors | 5 |
| Barrel jack + XT30 battery footprint | Barrel jack only |
| Mini-blade fuse in a holder | Soldered SMD fuse |
| J4 spare 5 V output, J9 expansion header (PA0–PA3) | Removed (PA0–PA3 are unconnected) |
| All parts on top | 21 small parts on the bottom |

## MCU pin assignment (STM32G474QBT6, LQFP-128)

One timer per board corner; channel 4 of the timer is that corner's AUX output.

| Servo | Corner | Header | MCU pin | Timer channel |
|---|---|---|---|---|
| 1, 2, 3 | 1 (top-left) | J101, J102, J103 | PE2, PE3, PE4 | TIM3 CH1, CH2, CH3 |
| 13 (lidar) | 1 | J113 | PE5 | TIM3 CH4 |
| 4, 5, 6 | 2 (top-right) | J104, J105, J106 | PC6, PC7, PC8 | TIM8 CH1, CH2, CH3 |
| 14 (claw) | 2 | J114 | PC9 | TIM8 CH4 |
| 7, 8, 9 | 3 (bottom-left) | J107, J108, J109 | PC0, PC1, PC2 | TIM1 CH1, CH2, CH3 |
| 15 (spare) | 3 | J115 | PC3 | TIM1 CH4 |
| 10, 11, 12 | 4 (bottom-right) | J110, J111, J112 | PD12, PD13, PD14 | TIM4 CH1, CH2, CH3 |
| 16 (spare) | 4 | J116 | PB14 | TIM15 CH1 |

AUX 16 is on TIM15 rather than TIM4 CH4 because PD15 sits next to a VDD/VSS pair and
is left free for that pair's decoupling capacitor.

| Function | MCU pins |
|---|---|
| USB full speed | PA11 (D−), PA12 (D+) |
| SWD | PA13 (SWDIO), PA14 (SWCLK), PB3 (SWO), PG10 (NRST) |
| HSE crystal, 16 MHz | PF0, PF1 |
| IMU on SPI1 | PA4 (CS), PA5 (SCK), PA6 (MISO), PA7 (MOSI), PC4 (INT1), PC5 (INT2) |
| INA226 on I2C4 | PF14 (SCL), PF15 (SDA), PF13 (ALERT) |
| Qwiic connector J7 on I2C3 | PG7 (SCL), PG8 (SDA), 4.7 k pull-ups on board |
| UART connector J8 on USART3 | PC10 (TX), PC11 (RX) |
| Status LED | PE1 (high = on) |
| BOOT0 button | PB8 (10 k pull-down; hold while resetting for the USB DFU bootloader) |

Every assignment above was checked on 2026-11-12 against ST's published pin database for
the STM32G474Q(B-C-E)Tx (the data STM32CubeMX uses): pin numbers, pin names and the
availability of each timer channel and peripheral signal on its pin all match, as do the
power pins. Peripheral conflicts between functions were not checked; CubeMX will show
those when you set up the firmware project. The "B" part has 128 KB of flash.

## Power budget

MG90S: 4.8–6 V, ~10 mA idle, 100–200 mA moving, **0.7–1.2 A stall**. Rail at 5.0 V
keeps stall current and servo heating down with margin below the 6 V max.
Walking gait ≈ 4–6 A total continuous, i.e. 2–3 A per rail.

Each rail carries six leg servos and two AUX channels on one TPS54560 (5 A,
current-limited). Six leg servos stalled at once draw 4.2–7.2 A, so **a rail can hit its
current limit in a full-side stall**; the rail then sags until the load drops. The MCU is
not affected (own regulator), and the other side keeps its rail. Total servo capability
is 10 A at 5 V ≈ 4.7 A at the 12 V input.

## Input

**v1 is wall-power only.**

- **Wall adapter:** 12 V / 5 A desktop brick with a 5.5x2.1 mm center-positive plug into
  J1 (CUI PJ-063AH: 2.0 mm pin, rated 8 A).
- **F1 is a soldered 7 A SMD fuse** (Littelfuse Nano2 451/453 footprint). Both rails at
  their 5 A limit draw about 4.7 A from 12 V.
- Q1 (P-FET, drain toward input) gives lossless reverse-polarity protection;
  D1 (10 V zener) clamps the gate.
- D3 (SMBJ16A TVS, VIN→GND, after Q1) clamps hot-plug ringing and surges.
- **Battery:** there is no battery connector in rev D. A battery can use the barrel jack.
  Before using a LiPo, add an EN/UVLO divider on the bucks (TPS54560 datasheet §8.3.4;
  EN currently floats = always on).

## Servo buck design values (U2 and U3, TPS54560BDDA)

| Item | Value | Note |
|---|---|---|
| f_SW | ~400 kHz | RT/CLK = 243 kΩ |
| FB divider | 52.3 k / 10 k | V_OUT = 0.8 V x 6.23 = 4.98 V |
| L | 8.2 µH, ≥7 A I_sat | Bourns SRP1245A-8R2M |
| Catch diode | SS56 (60 V/5 A schottky, SMC) | non-synchronous topology |
| C_IN | 10 µF/25 V X7R 1206 + 100 nF | per buck, plus 220 µF/25 V bulk at the input |
| C_OUT | 2x 47 µF/16 V X5R 1210 + 470 µF polymer | plus a second 470 µF polymer beside the buffer, near the far corner, and 10 µF at every corner |
| Compensation | 35.7 k + 4.7 nF, 47 pF | from TI's 5 V/5 A datasheet example — **not yet verified**: check in WEBENCH and on the bench (load-step with a servo stall) |
| EN | floating = enabled | fine for wall power; add UVLO divider before any battery use |
| BOOT | 100 nF BOOT→SW | |

Thermals: at 5 A/12 V→5 V the TPS54560 dissipates roughly 1.5 W through its PowerPAD
into the ground plane.

## 3.3 V regulator (U10, AP63203WU)

Fixed-output 3.3 V synchronous buck in TSOT-23-6, 3.8–32 V in, 2 A. IN and EN are tied to
VIN (always on), FB senses the output at the inductor.

| Item | Value |
|---|---|
| C_IN | C90, 10 µF/25 V X7R 1206 |
| Boot capacitor | C98, 100 nF |
| L | L6, 4.7 µH, ≥1.5 A, 4x4 mm (Bourns SRN4018 footprint) |
| C_OUT | C91 + C97, 2x 22 µF 0805 |

Checked against the Diodes Inc. datasheet on 2026-11-12: pinout (1 FB, 2 EN, 3 VIN, 4 GND,
5 SW, 6 BST), EN tied directly to VIN (allowed, 35 V maximum), 10 µF input, 2 x 22 µF output
and 100 nF boot capacitor all match. The part switches at 1.1 MHz. The datasheet's table
suggests 3.9 µH for 3.3 V; 4.7 µH is inside its stated 2.2–10 µH range and was kept.

## Connector pinouts

**Servo headers J101–J116** (0.1" x3): **1 = PWM, 2 = +5 V, 3 = GND**; GND is the pin
nearest the board edge. MG90S lead: orange = PWM, red = +5 V, brown = GND.

**J5 — SWD, 2x5 1.27 mm Cortex debug header** (standard pinout): 1 = VTref (+3V3),
2 = SWDIO, 3/5/9 = GND, 4 = SWCLK, 6 = SWO, 7 = key, 8 = n/c, 10 = NRST.

**J6 — USB-C**, device, full speed. CC1/CC2 have 5.1 k pull-downs. No ESD array is fitted.

**J7 — Qwiic / JST-SH 4-pin, I2C3:** 1 = GND, 2 = +3V3, 3 = SDA, 4 = SCL.

**J8 — UART, 0.1" x4, USART3:** 1 = GND, 2 = +5 V (servo rail B), 3 = TX (MCU out),
4 = RX (MCU in). Signals are 3.3 V. Pin 1 is nearest the board edge.

## BOM summary (suggested parts)

| Ref | Qty | Part |
|---|---|---|
| U9 | 1 | STM32G474QBT6 (LQFP-128, 0.4 mm pitch) |
| U10 | 1 | Diodes AP63203WU-7 (TSOT-23-6, fixed 3.3 V buck) |
| L6 | 1 | 4.7 µH, ≥1.5 A shielded inductor, 4x4 mm (Bourns SRN4018-4R7M) |
| U11 | 1 | TDK ICM-42686-P (LGA-14) |
| U2, U3 | 2 | TI TPS54560BDDA (HSOP-8 PowerPAD) |
| U1 | 1 | TI INA226AIDGSR (VSSOP-10) |
| U7, U8 | 2 | SN74HCT541PWR (TSSOP-20) |
| Q1 | 1 | Vishay SUD50P04-08 (P-ch 40 V, 8 mΩ, TO-252) |
| Y1 | 1 | 16 MHz crystal, 3225 4-pad, with 2x 10 pF (match to the crystal's load capacitance) |
| FB1 | 1 | 600 Ω @ 100 MHz ferrite bead, 0603 |
| D1 | 1 | BZT52C10 (SOD-123) |
| D3 | 1 | SMBJ16A unidirectional TVS (SMB) |
| RN1–RN4 | 4 | 100 kΩ 4x0603 convex resistor array (buffer input pull-downs) |
| RN5–RN8 | 4 | 100 Ω 4x0603 convex resistor array (servo output series) |
| D11, D12 | 2 | SS56 / B560C (DO-214AB) |
| D2, D21, D22, D30 | 4 | green LED 0805 (VIN, rail A, rail B, MCU status) |
| L1, L2 | 2 | Bourns SRP1245A-8R2M (8.2 µH, 14 A sat) |
| R2 | 1 | 2 mΩ 3 W 2512 (WSL25122L000FEA) |
| F1 | 1 | 7 A SMD fuse, Littelfuse Nano2 451/453 series (e.g. 0451007.MRL) |
| SW1, SW2 | 2 | Omron B3U-1000P |
| J1 | 1 | CUI PJ-063AH (5.5 mm barrel, 2.0 mm pin, 8 A) |
| J5 | 1 | 2x5 1.27 mm SMD pin header (shrouded Cortex debug header also fits) |
| J6 | 1 | GCT USB4105-GF-A |
| J7 | 1 | JST SM04B-SRSS-TB |
| J8 | 1 | 0.1" pin header, 1x4 |
| J101–J116 | 16 | 1x3 0.1" pin header |
| C80–C87 | 8 | 100 nF 0402 X7R (MCU decoupling) |
| C1 | 1 | 220 µF/25 V SMD electrolytic (8x10) |
| C17, C27, C71, C72 | 4 | 470 µF/10 V polymer or hybrid (8x10), two per rail |
| C91, C97 | 2 | 22 µF/10 V X5R 0805 |
| R/C small | — | 0603 X7R / 1 % as marked; 10 µF = 25 V X7R 1206; 47 µF = 16 V X5R 1210 |

## JLCPCB part numbers (looked up by the user, 2026-11-12)

All are "extended" parts. Stock is what the JLCPCB parts library showed that day.

| Ref | Part | JLCPCB / LCSC number | Stock |
|---|---|---|---|
| U9 | STM32G474QBT6 | C730127 | 27 |
| U2, U3 | TPS54560BDDAR | C1850354 | 30,000 |
| U11 | ICM-42686-P | C19191783 | 3 (ICM-42688-P has over 1,000) |
| U10 | AP63203WU-7 | C780769 | 197 |
| U1 | INA226AIDGSR | C49851 | 68,000 |
| L1, L2 | SRP1245A-8R2M | C2047609 | 32 |
| Q1 | SUD50P04-08-GE3 | C506582 | 1,792 |
| U7, U8 | SN74HCT541PWR | C436096 | 24,407 |

## Bring-up checklist

1. Fit only F1/Q1/D1/R1/R2/D3 + C1. Apply 12 V, check VIN present, reverse the
   input and confirm nothing conducts.
2. Fit U10 and its parts (bottom side). Check 3.3 V and scope its switch node before the
   MCU goes on.
3. Fit the MCU section. Connect SWD and check the debugger sees the part; flash a blink
   on PE1; check USB enumerates.
4. Fit buck A (U2) + its passives. Verify 4.95–5.05 V, scope the SW node, then
   load-step it (1–2 A electronic load) and check stability. Repeat for buck B (U3).
5. Read the INA226 at `0x40` on I2C4 and the IMU WHO_AM_I on SPI1.
6. With the MCU held in reset every servo PWM pin should sit at 0 V. Then verify 5 V PWM
   amplitude at a servo header before plugging in servos.
7. Plug servos in one corner at a time; watch rail sag during stall (grab a leg), then
   stall both legs on one side together.

## PCB layout (`pdb.kicad_pcb`, generated by `gen_pcb.py`)

**100 x 60 mm, 4 layers, parts on both sides.** `python3 gen_pcb.py` rebuilds the whole
board from the schematic netlist (about 1 minute); regenerating OVERWRITES manual layout
edits.

| Layer | Use |
|---|---|
| F.Cu | 100 components, high-current copper (wide tracks), most signal runs |
| In1.Cu | solid GND plane |
| In2.Cu | power planes: rail A (left end), rail B (right end), +3V3 (centre and top middle), VIN (bottom middle plus a lane up to each buck) |
| B.Cu | signal routing, GND pour, 21 small components |

Floor plan. The power section is point-symmetric about the board centre:

| Area | Contents |
|---|---|
| Corner 1, top-left | J101–J103, AUX J113 |
| Corner 2, top-right | J104–J106, AUX J114 |
| Corner 3, bottom-left | J107–J109, AUX J115 |
| Corner 4, bottom-right | J110–J112, AUX J116 |
| Left end | buck A (U2) next to corner 1; buffer U7, rail A LED and 470 µF next to corner 3 |
| Right end | buffer U8, rail B LED and 470 µF next to corner 2; buck B (U3) next to corner 4 |
| Top middle | RESET/BOOT buttons, Qwiic, SWD, USB-C, UART |
| Centre | MCU, crystal |
| Bottom middle | 12 V input chain, right to left: jack, shunt, Q1 with the fuse above it, bulk capacitor |

In each corner the header nearest the corner is the lowest-numbered servo of that leg and
the fourth header is the AUX channel; all four are on a 5.08 mm pitch. Mounting holes are
2.2 mm (for the 2 mm hip-servo screws), 4 mm in from each corner (92 x 52 mm pattern), with
a 3.3 mm radius around each kept free of tracks and vias. Board thickness is 1.6 mm.

Bottom-side parts: the four pull-down arrays RN1–RN4, the 3.3 V buck (U10, L6, C90, C91,
C97, C98), the INA226 with its capacitor and pull-ups (U1, C3, R3–R5), the IMU with its
capacitors (U11, C95, C96), the gate clamp (D1, R1) and the TVS (D3). The tallest
bottom-side part is about 2.5 mm; the tallest top-side parts are the 10 mm capacitors.

How it is built:
- **Placement and all high-current copper are explicit** in the script (VIN, switch
  nodes, rail bars, via fields into the planes). Buck B is buck A rotated 180°.
- **The shunt is Kelvin-sensed**: one via just inside each shunt pad goes down to the
  INA226 directly underneath, and the VIN plane has a small void around the VIN sense via.
- **MCU power pins are hand-wired**: each VDD/VSS pair has a 100 nF 0402 lying radially
  at the pins and a pair of plane vias under the package body.
- **The buffer blocks are hand-wired**: each input has a via to its pull-down array on
  the bottom side; outputs run straight into the series arrays.
- **The 3.3 V buck and the USB-C pad field are hand-wired.**
- **Everything else is routed by the grid router at the bottom of the script**: MCU
  signals, the 16 servo outputs, local analog nets, one GND via per pad, taps into the
  power planes.

Design rules used: 0.2 mm tracks, 0.15 mm clearance, 0.6/0.3 mm vias (0.8/0.4 mm for
power). The MCU is 0.4 mm pitch. 1 oz outer copper is fine (the rails run on planes, not
traces).

`gen_pcb.py` debug aids: `STAGE=place` stops after placement and power copper;
`DEBUGNET=<net>` routes one net.

**Status (2026-11-12):** `python3 gen_pdb.py` passes all pin-level netlist checks
(538 nodes) and `kicad-cli sch erc --severity-all` reports 0 violations.
`kicad-cli pcb drc --schematic-parity --severity-all pdb.kicad_pcb` reports 0 errors,
0 unconnected items and 0 schematic-parity issues. 67 warnings remain: 66 cosmetic
silkscreen ones (reference designators over pads and each other in dense areas) and one
`lib_footprint_mismatch` on J6, which is KiCad re-writing the layer list of the USB
connector's two mechanical holes on a 4-layer board (harmless).

Not verified: buck loop compensation (see the table above); the ICM-42686-P reserved-pin treatment (pin 7 grounded, pins
2/3/10/11 open — check the datasheet); how much servo-rail noise reaches the PWM outputs
now that the buffers run from the servo rails. No board has been built.
