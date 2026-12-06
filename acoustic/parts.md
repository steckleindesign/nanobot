# Acoustic array: parts research (snapshot 2026-11-20/21)

Stock and prices are from JLCPCB's parts API on the dates above (qty 1, USD). Facts marked
"datasheet" were read from the manufacturer document; anything else is a listing value.
Downloaded datasheets were in the session scratchpad and are not kept here.

## Confirmed by Paul 2026-11-21

- FPGA: XC7A50T-2FGG484I, LCSC C506728, $35.96, stock 142 (alternates: XC7A50T-2FGG484C C1550658
  $33.79 stock 75; XC7A35T-2FGG484I C1521727 $32.05 stock 822). 484 balls, 1.0 mm, 23 x 23 mm.
  Pin file: `xc7a50tfgg484pkg.txt`. Banks with I/O: 14 (42), 15 (50), 16 (50), 34 (37), 35 (50).
  Has an unused GTP quad (bank 216) and VCCO_13 balls with no bonded I/O: tie-offs being researched.
- Microphone: Knowles SPH0641LU4H-1, LCSC C2879853, $3.61, stock 1,000.
- JTAG: AMD 2x7 2 mm header; Paul's Alinx cable has that socket.

The Spartan-7 section below is kept for reference only (not used).

## Not used: Spartan-7 FTGB196 (196 balls, 1.0 mm, 15 x 15 mm)

| Part | LCSC | Stock | $ |
|---|---|---|---|
| XC7S50-2FTGB196I | C6934299 | 6 | 50.53 |
| XC7S50-1FTGB196I | C1551006 | 7 | 50.53 |
| XC7S50-1FTGB196C | C1550986 | 3 | 53.95 |
| XC7S25-1FTGB196C | C1521683 | 1 | 78.75 |
| XC7S50-2CSGA324I (0.8 mm fallback) | C1521730 | 463 | 51.16 |
| XC7S25-2CSGA225I (0.8 mm fallback) | C1521711 | 379 | 44.67 |

DigiKey: zero stock, 52-week lead. Pin files `xc7s25ftgb196pkg.txt` / `xc7s50ftgb196pkg.txt` are identical.

- 100 user I/O: bank 14 (50) and bank 34 (50), plus config bank 0.
- Rails: VCCINT 1.0 V (D6 D8 E7 E9 F6 G9 H6 J9 K6 K8), VCCBRAM 1.0 V (E5 G5 J5, tie to VCCINT supply),
  VCCAUX 1.8 V (F10 H10 K10 L9), VCCO_0 (N6 N8), VCCO_14 (G13 K13 N13), VCCO_34 (G2 K2 N2), all VCCO 3.3 V.
  VCCADC F8, GNDADC F7, VREFP H8, VREFN G7, VP G8, VN H7, DXP J8, DXN J7, VCCBATT B8.
  XADC tie-offs (UG480) and VCCBATT handling NOT yet checked.
- Config (bank 0): CCLK A8, PROGRAM_B L7, INIT_B P8, DONE P9, M0 M7, M1 M8, M2 M9, CFGBVS N7,
  TCK A7, TMS M6, TDI P7, TDO P6. Bank 14: D00/MOSI B11, D01/DIN B12, D02 D10, D03 C10, FCS_B C11,
  PUDC_B B10, EMCCLK A10.
- Master SPI x4: M[2:0] = 001 (M0 = 1). CFGBVS to VCCO_0 (3.3 V). PUDC_B to GND or VCCO_14 via <= 1k.
- Pull-ups (UG470): PROGRAM_B and INIT_B <= 4.7k to VCCO_0; DONE 330R or 4.7k optional; FCS_B 2.4k;
  D02, D03 4.7k.
- Decoupling, XC7S50 (UG483): VCCINT 1x100u 3x4.7u 5x0.47u; VCCBRAM 1x100u 1x47u 1x4.7u 1x0.47u;
  VCCAUX 1x47u 1x4.7u 3x0.47u; each VCCO bank 1x47u (may be shared) 2x4.7u 4x0.47u.
- Power (DS189): order VCCINT, VCCBRAM, VCCAUX, VCCO; ramp 0.2 to 50 ms per rail.
- JTAG: AMD 2x7, 2.00 mm, shrouded. Pin 2 VREF (3.3 V), 4 TMS, 6 TCK, 8 TDO, 10 TDI, 12 and 14 NC,
  odd pins GND. Header Molex 87832-1420, C492354. Paul's Alinx cable has this 2x7 socket.

## Microphones (all bottom-port PDM, all "extended")

| Part | LCSC | Stock | $ | Ultrasound |
|---|---|---|---|---|
| TDK T3902 | C3171752 | 6,099 | 1.56 | Not specified; plot ends at 20 kHz, rising. DigiKey: obsolete. |
| Knowles SPH0641LU4H-1 | C2879853 | 1,000 | 3.61 | Explicit ultrasonic mode, clock 3.072 to 4.8 MHz. Same body size as T3902; pads not compared. |
| Infineon IM73D122V01 | C5563886 | 875 | 2.69 | Resonance 37 kHz, response plot published. 4 x 3 x 1.2 mm. |
| Knowles SPH0641LM4H-1 | C497724 | 5,963 | 1.68 | Datasheet not read. |

T3902 datasheet facts: body 3.50 x 2.65 x 0.98; pins 1 DATA, 2 SELECT, 3 GND (ring), 4 CLK, 5 VDD;
1.65 to 3.63 V; about 0.65 mA each; clock 1.0 to 3.3 MHz (standard) or 4.1 to 4.8 MHz (high
performance), nothing between; SELECT = GND -> data valid for rising-edge capture, SELECT = VDD ->
falling edge; no pull resistors on DATA; board port hole 0.5 to 1.0 mm; no wash, no air in the port.

## Power: three TLV62569PDDCR bucks (C398365, $0.19)

PG is open-drain and may drive the next EN: 5 V -> 1.0 V -> (PG) 1.8 V -> (PG) 3.3 V. FB 0.6 V.
Each: L 2.2 uH (Sunlord SWPA4030S2R2MT, C36409), CIN 4.7 uF (C19666), COUT 10 uF (C15850).
Capacitors: 47 uF 0805 C16780, 100 uF 1206 C15008, 0.47 uF 0603 C1623, 100 nF 0402 C1525.

## Config flash (3.3 V, must be on Vivado's Spartan-7 list)

MX25L3233FM2I-08G, 32 Mbit, C190802, $1.13 (or MX25L12833F 128 Mbit, C2802705). W25QxxJV is NOT on
the list. XC7S50 bitstream is 17.5 Mbit. Macronix datasheet not yet read.

## USB

FT232HL (LQFP-48) C51997 $9.37; EEPROM 93LC56B-I/SN C183620 (must be the 16-bit "B" type);
crystal 12 MHz 3225 C9002 with about 27 to 33 pF load caps (C86287 / C70465); REF 12k 1% (C25752);
USB-C 16-pin HRO TYPE-C-31-M-12 C165948; CC 5.1k x2 (C25905); ESD USBLC6-2SC6 C7519.
FT232H: EEDATA to DI direct and to DO through 2.2k, DO pulled up; VPHY and VPLL each via an LC filter.

## Clock, oscillator, misc

- Clock fan-out CDCLVC1108PWR 1:8, C560966, $3.21; output skew <= 50 ps; fast edges, so 33R series
  (C25105) at each output.
- Oscillator 50 MHz 3225, YXC OT2EL4C4JI-111OLP-50M, C5203552; datasheet not read.
- 2x20 2.54 mm header C25503140; LEDs C2286 (red), C12624 (green); button C318884.
- Resistors 0402: 4.7k C25900, 10k C25744, 330R C25104, 2.2k C25879. Ferrite 600R 0603 C1002.

## Second research pass (2026-11-21): facts for the confirmed parts

### XC7A50T-2FGG484I
- Decoupling (UG483 Table 2-2): VCCINT 1x330u 3x4.7u 5x0.47u; VCCBRAM 1x100u 1x0.47u; VCCAUX 1x47u
  2x4.7u 5x0.47u; VCCO_0 1x47u; each other VCCO bank 2x4.7u 4x0.47u plus one 47u per four banks.
  Sizes: 4.7u 0805, 0.47u 0603, 47u/100u 1210, 330u tantalum 7343. Ceramic replacing tantalum may
  lose about half its capacitance.
- Unused GTP quad (UG482 Table 5-4): MGTAVCC -> GND, MGTAVTT -> GND, MGTRREF -> GND, MGTRX P/N -> GND,
  MGTTX P/N float, MGTREFCLK P/N float.
- Unused XADC (UG480 / UG475): VCCADC -> VCCAUX (never GND), GNDADC -> GND, VREFP -> GND, VREFN -> GND,
  VP/VN -> GND, DXP/DXN -> GND. VCCBATT -> GND or VCCAUX.
- The 50T die has no bank 13. VCCO_13 balls and NC balls exist for migration to 75T/100T; VCCO_13 may
  go to a common supply, ground, or float. No AMD instruction found for NC balls (leave open).
- Power (DS181): order VCCINT, VCCBRAM, VCCAUX, VCCO; ramp 0.2 to 50 ms; (VCCO - VCCAUX) > 2.625 V for
  at most 800 ms at 85 C. Minimum power-on current about 215 mA VCCINT, 62 mA VCCAUX, 62 mA VCCBRAM,
  41 mA per VCCO bank.
- Config (UG470): M[2:0] = 001; PROGRAM_B and INIT_B <= 4.7k to VCCO_0; DONE 330R optional; FCS_B
  <= 4.7k and D02, D03 4.7k to VCCO_14; CFGBVS high; PUDC_B to GND or VCCO_14 (low = pull-ups on I/O
  during configuration). Bitstream 17.5 Mbit. Config balls: DONE G11, CCLK L12, PROGRAM_B N12,
  INIT_B U12, M0 U11, M1 U10, M2 U9, CFGBVS U8, TCK V12, TMS T13, TDI R13, TDO U13; bank 14: D00 P22,
  D01 R22, D02 P21, D03 R21, FCS_B T19, PUDC_B U22, EMCCLK V22.

### Flash MX25L3233F (on Vivado's Artix-7 list as mx25l3273f [mx25l3233f])
SOP-8: 1 CS#, 2 SO/IO1, 3 WP#/IO2, 4 GND, 5 SI/IO0, 6 SCLK, 7 HOLD#/IO3, 8 VCC. 2.65 to 3.6 V.
Quad Enable bit is 0 from the factory; whether Vivado sets it is NOT verified (x1 config works regardless).

### Knowles SPH0641LU4H-1 (datasheet Rev B)
- Pins 1 DATA, 2 SELECT, 3 GND (ring), 4 CLOCK, 5 VDD. VDD 1.62 to 3.6 V.
- Clock: standard 1.024 to 2.475 MHz; ultrasonic 3.072 to 4.8 MHz, duty 48 to 52 %, edges <= 3 ns.
  "Do not power up into ultrasonic mode": start the clock in the standard range, then raise it.
- SELECT = VDD: latch on the falling edge. SELECT = GND: latch on the rising edge. DATA is high-Z on
  the other half cycle, so two mics share a line. Data valid 18 to 40 ns after the edge.
- About 0.85 to 1.0 mA each in ultrasonic mode; DATA load <= 140 pF.
- 0.1 uF at each VDD pin, and NOT a class-2 (X7R/X5R) dielectric near the mic.
- Response (read off the plot): +9.5 dB at 20 kHz, peak +14.5 dB near 25 kHz, +8 dB at 40 kHz,
  +12.5 dB at 80 kHz.
- No wash, no air or vacuum on the port, at most 3 reflows.
- KiCad has symbol `Sensor_Audio:SPH0641LU4H-1` and footprint `Sensor_Audio:Knowles_LGA-5_3.5x2.65mm`
  (pads match the datasheet; its 0.5 mm port hole is KiCad's choice, the datasheet gives none).

### Others
- Oscillator C5203552: 1 OE (high or open = on), 2 GND, 3 OUT, 4 VDD; 3225; needs 10 to 100 nF.
- USB-C HRO TYPE-C-31-M-12: KiCad footprint `Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12`.
- USBLC6-2SC6: 1 and 6 I/O1, 3 and 4 I/O2, 2 GND, 5 VBUS; KiCad symbol `Power_Protection:USBLC6-2SC6`.
- JTAG header Molex 87832-14xx: KiCad `Connector_Molex_Milligrid:Molex_8783214xx_2x07_P2.0mm_Header_Vertical_Polarized`
  (SMD; Molex drawing not read, peg variant unconfirmed).
