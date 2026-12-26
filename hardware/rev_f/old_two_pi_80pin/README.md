# Rev F main board: schematic stage (2026-12-24)

One board for 12 Dynamixel X330 servos, two Raspberry Pi Zero 2 W and the sensors. **Schematic only: no PCB
layout, nothing ordered, nothing committed.** The brief is `BRIEF.md`.

State: `gen_sch.py` generates 6 sheets, 273 parts. All 849 declared pins match the exported netlist, the
hand-written checks pass, ERC reports 0 violations. All 6 page images were looked at.

```
uv run python gen_sch.py          # generate, verify against the netlist, ERC, bom.csv, area estimate
uv run python gen_sch.py pdf      # the same, then rev_f.pdf and pages/page-N.png
python3 check_pinmap.py <stm32g474 datasheet as pdftotext -layout text>
```

| File | What |
|---|---|
| `gen_sch.py` | generator (framework copied from `../rev_e/gen_pdb.py`) |
| `pinmap.py`, `check_pinmap.py` | MCU pin map and its check against the ST datasheet tables |
| `rev_f.kicad_sch` + `power_in`, `bucks`, `legs`, `io`, `mcu` `.kicad_sch` | generated schematic |
| `rev_f.pdf`, `pages/` | PDF export and page images |
| `bom.csv` | draft BOM with footprint and area estimate per part |
| `revf.kicad_sym` | project symbols (TPS56A37, TPS259470A, HUSB238, 74LVC2G241, FET, IMU) |

## Block diagram

```
XT30 9-20 V -> F101 15 A -> Q101 + U101 LM74700 (ideal diode) --+
                                                                 +-> R101 3 mOhm -> VIN
USB-C PD -> U102 HUSB238 (asks 20 V / 3 A, falls back)           |     (U104 INA226: V and I)
         -> U103 eFuse (on > 8.0 V, off > 22 V, 3.5 A, no back-feed) --+

VIN -> U201 buck A 5.1 V 10 A -> +5V_SA -> U301 leg 1 (front left)   5.0 A limit, current monitor
                                         -> U302 leg 2 (front right)
                                         -> U306 tools 3.0 A -> 3 x (50 mOhm + INA180) -> J21, J22, J23
VIN -> U202 buck B 5.1 V 10 A -> +5V_SB -> U303 leg 3 (back left), U304 leg 4 (back right), U305 port 5 (spare)
VIN -> U203 buck P 5.1 V       -> +5V_P  -> J31, J32 (Pi 1, Pi 2), lights J24, J25, buzzer
                                         -> U204 3.3 V (also from the MCU USB port) -> MCU, IMU, ToF, buffers

MCU STM32G474MBT6:  USART2 + DE -> U307 -> bus A: J11, J12        USART3 + DE -> U308 -> bus B: J13, J14, J15
                    UART4 -> Pi 1, UART5 -> Pi 2, I2C1/2/3 -> ToF J41/J42/J43, I2C4 -> INA226 + HUSB238
                    SPI1 -> IMU, TIM1 -> 3 hobby servos, TIM3 -> 2 lights, TIM2 -> buzzer, 13 ADC inputs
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
| Input voltage and current measurement | INA226 on I2C4, as rev D/E | Firmware for it exists |
| Per-leg protection OR measurement | Both: one TPS259470A per leg | Current limit 5.0 A, monitor output 0.121 V/A, fault line |
| Hobby servo current | 50 mOhm + INA180A2 per output, one 3 A eFuse for all three | The eFuse monitor is specified from 0.5 A up only; a holding claw draws less |
| Servo PWM buffer chip | SN74AHCT125 on the tool rail, 220 R per output | 5 V signals as rev D/E, protects the MCU |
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
Computer rail budget: 2 x 1.2 A average for a Pi Zero 2 W with camera (third-party measurements found today:
0.35 A typical, 1.35-1.46 A peaks without camera; the AI Camera's own draw was not looked up), 1.0 A lights at full (2 x 0.5 A),
0.4 A for 3.3 V.

## MCU pin map: STM32G474MBT6, LQFP-80 (12 x 12 mm body)

Why 80 pins: 66 signal pins are used. LQFP-64 has 52 I/O. It would fit only with an I2C multiplexer for
the ToF ports and without rail-voltage sensing. LQFP-100 works too and is 2 mm larger each way.
`check_pinmap.py` result: 66 pins, 0 problems. Every AF number and name below is the cell of Table 13 in ST
DS12288 (downloaded today), ADC channels are from Table 12, pin numbers from KiCad's symbol (ST pin database).

| Pin | Port | Net | Function | Pin | Port | Net | Function |
|---|---|---|---|---|---|---|---|
| 14 | PA2 | DXLA_TX | USART2_TX AF7 | 39 | PB10 | DXLB_TX | USART3_TX AF7 |
| 17 | PA3 | DXLA_RX | USART2_RX AF7 | 42 | PB11 | DXLB_RX | USART3_RX AF7 |
| 13 | PA1 | DXLA_DE | USART2_RTS_DE AF7 | 45 | PB14 | DXLB_DE | USART3_RTS_DE AF7 |
| 66 | PC10 | PI1_TX | UART4_TX AF5 | 68 | PC12 | PI2_TX | UART5_TX AF5 |
| 67 | PC11 | PI1_RX | UART4_RX AF5 | 71 | PD2 | PI2_RX | UART5_RX AF5 |
| 33 | PE10 | PI1_SD | GPIO | 35 | PE12 | PI2_SD | GPIO |
| 32 | PE9 | PWM1 (claw 1) | TIM1_CH1 AF2 | 73 | PB4 | LED_PWM1 | TIM3_CH1 AF2 |
| 34 | PE11 | PWM2 (claw 2) | TIM1_CH2 AF2 | 74 | PB5 | LED_PWM2 | TIM3_CH2 AF2 |
| 36 | PE13 | PWM3 (nose tool) | TIM1_CH3 AF2 | 58 | PA10 | BUZ | TIM2_CH4 AF10 |
| 18 | PA4 | IMU_CS | GPIO | 22 | PC4 | IMU_INT1 | GPIO |
| 19 | PA5 | IMU_SCK | SPI1_SCK AF5 | 20 | PA6 | IMU_MISO | SPI1_MISO AF5 |
| 21 | PA7 | IMU_MOSI | SPI1_MOSI AF5 | 72 | PB3 | SWO | TRACESWO AF0 |
| 65 | PA15 | TOF1_SCL | I2C1_SCL AF4 | 78 | PB9 | TOF1_SDA | I2C1_SDA AF4 |
| 57 | PA9 | TOF2_SCL | I2C2_SCL AF4 | 56 | PA8 | TOF2_SDA | I2C2_SDA AF4 |
| 54 | PC8 | TOF3_SCL | I2C3_SCL AF8 | 55 | PC9 | TOF3_SDA | I2C3_SDA AF8 |
| 52 | PC6 | I2C4_SCL | I2C4_SCL AF8 | 53 | PC7 | I2C4_SDA | I2C4_SDA AF8 |
| 12 | PA0 | IMON_L1 | ADC12_IN1 | 8 | PC0 | IMON_L2 | ADC12_IN6 |
| 9 | PC1 | IMON_L3 | ADC12_IN7 | 10 | PC2 | IMON_L4 | ADC12_IN8 |
| 11 | PC3 | IMON_L5 | ADC12_IN9 | 26 | PB2 | IMON_USB | ADC2_IN12 |
| 24 | PB0 | IS_T1 | ADC1_IN15 | 25 | PB1 | IS_T2 | ADC1_IN12 |
| 43 | PB12 | IS_T3 | ADC1_IN11 | 23 | PC5 | TOOL_ID | ADC2_IN11 |
| 46 | PB15 | V5_SA_SNS | ADC2_IN15 | 44 | PB13 | V5_SB_SNS | ADC3_IN5 |
| 30 | PE7 | V5_P_SNS | ADC3_IN4 | 49 | PD10 | SRV_OFF | GPIO out, high = legs off |
| 3 | PC14 | SRV_PG | GPIO in | 2 | PC13 | LEG_FLT | GPIO in, low = an eFuse reports a fault |
| 31 | PE8 | TOOL_EN | GPIO out | 47, 48 | PD8, PD9 | LED1, LED2 | GPIO |
| 59, 60 | PA11, PA12 | USB_DM, USB_DP | USB | 63, 64 | PA13, PA14 | SWDIO, SWCLK | AF0 |
| 5, 6 | PF0, PF1 | HSE 16 MHz | OSC | 7, 77 | PG10, PB8 | NRST, BOOT0 | system |
| 75, 76 | PB6, PB7 | X_PB6, X_PB7 | spare: USART1 TX/RX AF7 | 69, 70 | PD0, PD1 | LEG_EN1, LEG_EN2 | GPIO out, high = leg on |
| 37, 38 | PE14, PE15 | LEG_EN3, LEG_EN4 | GPIO out, high = leg on | 4 | PC15 | LEG_EN5 | GPIO out (3 mA pin) |

Reset-state notes from the same datasheet: PB4 has a pull-up at reset (NJTRST), so the light gates have 4.7k
pull-downs. PB6 gets a 5.1k pull-down while PA9 is high until firmware sets `UCPD1_DBDIS`.
The IMU, SWD, USB, crystal and BOOT pins are the same ports as rev D/E. Everything else moved: the firmware
needs a new pin table and a Dynamixel driver.

## Connectors

| Ref | Part | Pins |
|---|---|---|
| J1 | XT30PW-M, right angle | 1 = GND, 2 = + (from the silkscreen marks of KiCad's footprint, not from the Amass drawing) |
| J2 | USB-C 16-pin, power only | VBUS, CC1, CC2, D+/D- to the HUSB238 |
| J3 | USB-C 16-pin, MCU | full-speed device; VBUS feeds only the 3.3 V diode OR |
| J11-J15 | JST S3B-EH-A, side entry | 1 = GND, 2 = VDD 5 V, 3 = DATA (ROBOTIS e-manual). J11, J12 bus A; J13, J14, J15 bus B |
| J21, J22 | 1x3 2.54 mm right-angle header (claws) | 1 = PWM, 2 = +5 V, 3 = GND |
| J23 | 1x4 2.54 mm right-angle header (nose tool: chassis gripper) | 1 = PWM, 2 = +5 V, 3 = GND, 4 = tool ID (resistor to GND in the tool, 10k pull-up on the board) |
| J24, J25 | JST PH 2-pin, side entry (lights) | 1 = +5 V through a PTC, 2 = LED return, PWM-switched to GND |
| J31, J32 | JST GH 7-pin, latching (Pi 1, Pi 2) | 1, 2 = +5 V; 3, 4 = GND; 5 = to Pi RXD; 6 = from Pi TXD; 7 = shutdown request / status. 330 R in each signal |
| J41-J43 | JST SH 4-pin, Qwiic order (ToF) | 1 = GND, 2 = 3V3, 3 = SDA, 4 = SCL; 4.7k pull-ups; one I2C bus each |
| J5 | 2x5 1.27 mm | SWD as rev E, with SWO |
| J4 | 1x4 2.54 mm holes, no header fitted | 1 = 3V3, 2 = GND, 3 = PB6, 4 = PB7 |

## New ICs: what was read and what is from memory

Datasheets were downloaded today into the session scratchpad and read as text.

| Part | Read today (source) | Used in the schematic |
|---|---|---|
| TPS56A37 (U201-U203) | TI SLVSHC9: pin table, absolute maximums (VIN 32 V, EN/FB/MODE/PG/SS 6 V), 5 V reference design, table 7-2, UVLO equations 3-5 | pins EN 1, FB 2, AGND 3, PG 4, SS 5, SW 6, BOOT 7, VIN 8, PGND 9, MODE 10; L 3.3 uH, 3 x 22 uF out, 2 x 22 uF + 0.1 uF in, 0.1 uF boot, MODE 52.3k, SS 47 nF, feed-forward 150 pF; FB 75k / 10k is my change. The 6 A TPS56637 and 8 A TPS56837 are pin-compatible |
| TPS259470A (U103, U301-U306) | TI SLVSFC9C: variant table, pin table, absolute maximums (IN 28 V, EN/OVLO/FLT 6.5 V), ILIM = 3334 / RILM, monitor gain 182 uA/A (165-200), C(dVdt) pF = 2000 / (V/ms), ITIMER, UVLO/OVLO equations 10-11, fault table | pins EN 1, OVLO 2, AUXOFF 3, FLT 4, IN 5, OUT 6, DVDT 7, GND 8, ILM 9, ITIMER 10; RILM 665 R (legs), 1.1k (tools), 953 R (USB); 3.3 nF slow start; ITIMER 22 nF = 18 ms of up to twice the limit |
| LM74700-Q1 (U101) | TI SNOSD17G: pin table SOT-23-6, absolute maximums (+-65 V), VCAP capacitor 0.1 uF, EN to ANODE | KiCad's symbol agrees with the table |
| HUSB238 (U102) | Hynetek datasheet rev 2.0 and register map rev 1.1 (SparkFun copies): DFN-10 pin table, absolute maximums (VIN 30 V, CC 25 V), VSET/ISET tables, request rules, I2C address 0x08 | VSET open = 20 V, ISET 22.6k = 3 A, 10 R + 1 uF on VIN, GATE open |
| SN74LVC2G241 (U307, U308) | TI SCES210P pin table; ROBOTIS reference circuit (image `3v3_ttl_circuit.png`, viewed) | exactly the ROBOTIS circuit at 3.3 V: 10k pull-ups on DATA and RXD, 10k pull-down on the enable |
| INA180A2 (U401-U403) | TI SBOS741H: pinout A (OUT 1, GND 2, IN+ 3, IN- 4, VS 5), gain 50, common mode to 26 V | |
| TLV62569 (U204) | TI datasheet: SOT-23-5 pins, VIN max 6 V, VFB 0.6 V, R2 100k with 6.8 pF, 2.2 uH | 453k / 100k = 3.32 V |
| STM32G474 | ST DS12288 tables 12 and 13 | see pin map |
| X330 servos | ROBOTIS e-manual XL330-M288: 3.7-6 V, 3.3 V TTL (5 V tolerant), connector pins, stall currents | |

From memory or from KiCad's symbols only, NOT read today: INA226 (as used on rev E), ICM-42686-P (symbol copied
from rev E, whose README already says the RESV pins are unchecked), USBLC6-2SC6, 2N7002, AO3400A, SMBJ diodes,
PESD5V0S1BA, B5819W, MLT-8530 buzzer, MSK12C02 switch, GCT USB4105 (including its current rating), crystal load
capacitors, XT30 pad order.

## Draft BOM

`bom.csv` lists all 273 parts. **No JLCPCB stock or price was checked today.** The LCSC numbers in the file
(HUSB238_002DD C7471904 seen in a search result today; the others from memory) are candidates only. Not chosen
yet: Q101 (40 V, under 4 mOhm, 5 x 6 mm, gate rated 20 V), the 3.3 uH inductors (TI used a 15 A saturation
part), the 15 A fuse. Four footprints do not exist in KiCad's library and must be drawn before layout:
TPS56A37 (RPA), TPS259470A (RPW), the inductor, the buzzer. Their footprint fields are empty in the schematic.

## Size estimate

Sum of footprints with courtyards: about 3590 mm2 with side-entry connectors, part of which hangs over the board edge (it was 2850 with vertical ones: bucks 750, io 640, input 580, MCU 500, legs 370); the
per-footprint areas are my estimates in `gen_sch.py`, not measured courtyards. Through-hole parts (about
450 mm2) block both sides. At 45 % fill on two sides that needs about 3700 mm2.

**Smallest outline believed to route on 4 layers, estimated BEFORE the change to side-entry connectors: about 72 x 52 mm.
Not re-estimated since; connector edge length is now the limit (about 175 of 248 mm of perimeter, before mounting holes)** (62 % of rev E's 100 x 60 mm), with four
M3 holes. 65 x 50 mm may be possible but I would not promise it. Not tried in layout.

- Height: tallest parts are the 2.54 mm headers (8.6 mm), electrolytic cans (7.9 mm) and vertical EH headers
  (7.5 mm). Under a 12 mm limit the PLUGS do not fit on vertical headers (a servo plug stands about 17 mm).
  Side-entry EH headers and right-angle servo headers fit, but then need board edge.
- Edge: XT30, two USB-C, two Pi connectors, three ToF connectors and the switch need about 78 mm of edge;
  side-entry Dynamixel and servo headers add about 75 mm. The perimeter is 248 mm, so most of it is connectors.

## Not verified, and assumptions

- Bulk capacitor: a 330 uF can on each servo rail is beyond TI's table (10 x 22 uF maximum); loop not checked.
- Buck dissipation numbers are my conduction-loss estimates.
- Bucks A and B share one EN divider (33k / 5.9k); I doubled the pin currents in TI's equation.
- U103: with the USB cable out, the XT30 voltage must stay at or under 21 V (OUT may be at most 21 V above IN).
  TI's suggested TVS from OUT to IN is not fitted.
- SMBJ20A clamps above the 28 V rating of U103 at high surge current.
- HUSB238 shares I2C4 with the INA226; its behaviour on the bus without VBUS is not documented.
- Standalone, the HUSB238 asks for 3 A at most. More needs I2C control and a 5 A cable.
- Regeneration: the leg eFuses block reverse current, so braking energy stays on the leg's 22 uF.
- MG92B stall current is not known to me; the sense range is 1.3 A.
- Pi and AI Camera current: see the budget. No per-Pi fuse.

## Owner's decisions, applied 2026-12-24

1. LQFP-80 kept. 2. 60 W on USB-C accepted. 3. Side-entry connectors: Dynamixel S3B-EH, right-angle servo headers,
S2B-PH for the lights. 4. Lights: two switched, PWM-dimmed 5 V outputs, 0.5 A each, 0.75 A PTC per output; the LEDs and
their resistors sit on a small strip by the cameras. 5. Slide switch kept. 6. Each leg has its own enable
(`LEG_EN1`..`LEG_EN5`, high = on, 100k pull-down: a leg is OFF until firmware turns it on). This used PD0, PD1, PE14, PE15
and PC15, so the spare header is down to PB6 / PB7. 7. SN74AHCT125 (U404) buffers the three hobby-servo PWM signals to
5 V; it runs from the tool rail. Its pinout agrees with KiCad's symbol; the TI datasheet was NOT read.

Still open: board outline and hole pattern (wait for the chassis).
