# Nanobot main board, rev E (in progress)

Rev D (ordered 2026-11-12) stays untouched in `../pdb/`. This folder holds the next revision.
File names still say `pdb` so the generators work unchanged.

## Status (2026-11-14)

- `gen_pdb.py`: rev E schematic. Connectivity check passes (622 nodes), ERC 0 violations.
- `gen_pcb.py`: rev E layout. Fully routed: 0 routing failures, 0 unconnected, 0 schematic parity
  issues, no electrical DRC errors. Left: about 94 silkscreen overlaps and one courtyard overlap
  (R60 against J9). A run takes about 6 minutes and the routing phases retry several times.
- `gen_fab.py`: **still the rev D version**; no rev E manufacturing files or part numbers yet.
- The Raspberry Pi, lidar, 5 V supply for them, Qwiic sockets and the jumper header are on the
  sensor deck (`../deck/`), not on this board.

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
