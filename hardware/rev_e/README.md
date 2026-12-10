# Nanobot main board, rev E (in progress)

Rev D (ordered 2026-11-12) stays untouched in `../rev_d/`. This folder holds the next revision.
File names still say `pdb` so the generators work unchanged.

## Status (2026-11-21)

- `gen_pdb.py`: rev E schematic, unchanged by the back-connector layout. ERC 0 violations.
- `gen_pcb.py`: rev E layout with **all cables leaving the back edge** (see below). Fully routed:
  0 routing failures, 0 unconnected, 0 schematic parity issues, no electrical DRC errors. Left:
  silkscreen overlaps only (not tidied).
- Routing is order-sensitive. The signal phase is shuffled by `SEED` (default 3, found by running
  seeds 1-14 in parallel; seed 3 was the first to connect everything, in 4 attempts, about
  17 minutes with 14 jobs running). Any placement change means a new seed search:
  `NONET=1 GIVEUP=1 SEED=n OUT=/some/path.kicad_pcb python3 gen_pcb.py` per seed.
- **2026-12-03: U10 is the adjustable AP63200/AP63201 with divider R68/R69 + C99** (the fixed AP63203 was out
  of stock). Made by `swap_u10_adjustable.py` on the routed board; `gen_pcb.py` is not ported and refuses to
  overwrite `pdb.kicad_pcb`. Run order now: `gen_pdb.py`, (board exists), `swap_u10_adjustable.py` (once),
  `gen_fab.py`. Fixed-regulator version kept in `../archive/rev_e_fixed3v3_2026-12-02/`.
- `gen_fab.py`: rev E version since 2026-12-02; files in `fab/`. Order of runs: `gen_pcb.py`, then
  `add_roller_holes.py` (two M2 holes for the trash-roller bracket, added after routing), then `gen_fab.py`.
- The previous layout (jack and USB on the long edges, fully routed) is kept in
  `../archive/rev_e_side_connectors_2026-11-16/`.

## Back-edge connectors (2026-11-21, Paul's request)

Back = the short edge at the lidar end, between the corners with servos 1-3 and 7-9.

| Part | Where now | Before |
|---|---|---|
| J6 USB-C | back edge, 19 mm from the servo 1-3 long edge | top long edge |
| J1 12 V jack | back edge, on the centre line (30.5 mm) | bottom long edge |
| J5 SWD header | 13 to 21 mm in from the back edge, behind the USB socket (vertical header) | top long edge |
| F1, Q1, R2, U1, C1, D3 (input fuse, FET, shunt, monitor, bulk, TVS) | behind the jack | bottom middle |
| Buck A (U2, L1, D11, C15-C17, R15, U13) | one strip along the bottom edge between the lower corners | back end |
| U10 3.3 V regulator | underside, top middle; fed by a 0.4 mm track from the VIN lane | underside, bottom middle |

Not yet checked for this layout:
- Buck A is a new arrangement, not the block proven on rev D: one 47 uF (C16) and the rail shunt are
  on the underside at the inductor's output vias; the polymer and the other 47 uF sit 6 to 14 mm away
  on a 1.7 mm branch. Loop compensation was unverified before and still is.
- Buck A's switch node passes about 2 mm below the VDDA ferrite FB1 and 4 mm from the IMU footprint.
- USB D+ and D- are about 65 mm long, routed separately (not as a pair) with 4 and 7 vias. Fine for
  full-speed USB on paper; not tested.
- Tall parts on the underside near the centre: C16 (1210, about 2.5 mm).
- The SWD header is not on the edge itself; the cable has to bend back under the sensor deck.

## What rev E adds to rev D

| Addition | Parts | MCU pins |
|---|---|---|
| Four pillar holes for the sensor deck (M2.5) | H5-H8 | - |
| 12 V feed to the deck | J17 (JST PH 2-pin, pin 1 = +12 V), F2 self-resetting fuse | - |
| Deck signals, 2x10 1.27 mm ribbon header | J9, R74 (lidar PWM pull-down), R66/R67 (I2C2 pull-ups) | see table below |
| Current monitor per servo rail (underside) | R15, R25 (2 mOhm), U13 (0x41), U14 (0x44), C18, C28 | I2C4 with U1; ALERT pins unused |
| Foot contacts x4 at the short edges | J11-J14, R70-R73 (10k pull-up), R75-R78 (1k series) | PA0, PB12, PA1, PD10 |
| USB ESD protection (underside) | U15 USBLC6-2SC6 | - |

Removed: UART header J8 (its USART3 now goes to the deck). Moved: RESET/BOOT buttons, the four
corner 10 uF capacitors (now underneath), TVS D3.

The rail monitors read **negative** current for current flowing to the servos (IN+ is on the
servo side; the pin order suited the layout that way).

### J9 (ribbon to the deck)

| Pin | Net | MCU pin | Pin | Net | MCU pin |
|---|---|---|---|---|---|
| 1 | LIDAR_TX | PA10 (USART1_RX) | 2 | LIDAR_PWM | PA15 (TIM2_CH1) |
| 3 | QW2_SCL | PA9 (I2C2) | 4 | LINK_TX | PC10 (USART3_TX) |
| 5 | QW2_SDA | PA8 (I2C2) | 6 | LINK_RX | PC11 (USART3_RX) |
| 7 | X_PG4 | PG4 (SPI1_MOSI) | 8 | X_PC12 | PC12 |
| 9 | X_PG3 | PG3 (SPI1_MISO) | 10 | +3V3 | - |
| 11 | X_PG2 | PG2 (SPI1_SCK) | 12 | GND | - |
| 13, 15, 17 | not connected | - | 14, 16 | not connected | - |
| 19 | X_PD8 | PD8 | 18, 20 | GND | - |

Only five spare MCU pins reach the deck. More did not route: the area beside the MCU is full at
100 x 60 mm.

## Checked against primary sources

- New MCU pin functions: ST pin database (`STM32G474Q(B-C-E)Tx.xml` from STM32CubeMX).
- Lidar connector, pin order, 230400 baud, "PWM must be grounded when unused": LD19 datasheet V2.5
  and STL-19P datasheet V1.0.

## Not yet checked

- JLCPCB part numbers and stock for the new parts (F2, U15, J9, J17, J11-J14).
- USBLC6-2SC6 pin numbers come from the KiCad symbol only.
- F2 value (1.1 A hold) against the deck's real 12 V current.

## Changes of 2026-11-29 (after rev D bring-up)

Decided by Paul after running rev D on the robot:

- **Hip screw holes H1-H4 are 3.0 mm** (rev D: 2.2 mm, too small for the servo shaft screws). A
  keep-out on every copper layer leaves 0.75 mm of bare board beyond the hole wall (copper starts
  2.25 mm from the hole centre; rev D had 0.25 mm). Foot-contact headers J11 and J14 moved 0.2 mm to
  clear the larger holes.
- **Rev E carries the hip servos directly**, at the existing corner pattern, 92 x 52 mm between hole
  centres. Firmware on this board: `BODY_HALF_LEN_MM` 46, `BODY_HALF_WID_MM` 26 (the rev D robot
  uses the old hip plate, 100 x 45 mm).
- Barrel jack J1 stays as it is. Edge rails are not a concern (they snap off).
- LED resistors raised (the rev D LEDs are far too bright): R6 4.7 k -> 47 k (VIN), R4/R5 1 k -> 10 k
  (rails), R63 1 k -> 4.7 k (status). The 47 k JLCPCB part number in `gen_fab.py` is from memory.
- Silkscreen: header numbers now carry the joint (`1H 2K 3F` = hip, knee, foot), and a legend at
  the top centre gives the front direction and which leg is on which headers.

State after the change: schematic checks pass, board fully routed, 0 unconnected, schematic parity
clean, no DRC errors; 91 silkscreen-only warnings (87 before this change). Not proposed changes left
out: an on/off switch and labelled test points (not asked for). Previous layout with 2.2 mm holes:
`../archive/rev_e_holes22_2026-11-21/`.
