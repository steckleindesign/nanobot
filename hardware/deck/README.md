# Nanobot sensor deck, rev A (in progress)

A second board, 100 x 60 mm, that stands on four M2.5 pillars about 22 mm above the main board
(rev E, `../rev_e/`). It is the shelf for the Raspberry Pi Zero 2 W and the lidar, and it replaces
loose wiring between them and the main board. Generated like the main board:

    python3 gen_sch.py     # schematic + connectivity check
    python3 gen_pcb.py     # layout + routing (several minutes)

Both overwrite manual KiCad edits.

## What is on it

| Part | Function |
|---|---|
| J2, 2x20 socket | Raspberry Pi Zero 2 W. **The Pi sits face-up with its header soldered on the underside**, so socket pin n = Pi pin n. The footprint is the pin-header pattern on purpose (KiCad's socket footprint is mirrored). |
| H5-H7 | Lidar mounting holes, **2.2 mm for M2 screws** (changed 2026-12-02 from M2.5, per the STL-19P datasheet): two 46.80 mm apart, the third 31.92 mm away on their centre line (LD19 / STL-19P / STL-27L). The lidar goes on 5-6 mm spacers so the pillar screw heads fit under it. |
| J3, JST ZH 4-pin | Lidar: 1 Tx, 2 PWM, 3 GND, 4 +5 V |
| JP1 | Lidar data -> Pi serial input (RXD, pin 10). Closed as made; cut to free the Pi's serial input. |
| J1, JST PH 2-pin | 12 V from main board J17 (pin 1 = +12 V) |
| U1, L1, C1-C5 | AP63205 5 V / 2 A regulator for the Pi, lidar and J6 |
| J4, 2x10 1.27 mm | Ribbon to main board J9, pin for pin |
| J5 | Qwiic on the Pi's I2C (3.3 V from the Pi) |
| J7, J8 | Qwiic on the MCU's I2C2 (3.3 V and pull-ups from the main board) |
| J6, 2x10 2.54 mm | Jumper header. Odd pins = MCU side, even pins = Pi side. Jumper caps across 5-6, 7-8, 9-10, 11-12 link MCU SPI1 to Pi SPI0. |
| H8, H9 | Two spare M2.5 holes at the front edge. The camera bracket (2026-12-02) clamps under the Pi's two front screws and does not use them. |
| H1-H4 | Pillar holes, same coordinates as `PILLARS` in `../rev_e/gen_pcb.py` |

Pi TXD (pin 8) is wired straight to the MCU's USART3_RX through the ribbon.

## J6 pinout

| Pin | MCU side | Pin | Pi side |
|---|---|---|---|
| 1 | +3V3 (main board) | 2 | +5 V |
| 3 | GND | 4 | GND |
| 5 | PG2 (SPI1_SCK) | 6 | GPIO11 SCLK |
| 7 | PG3 (SPI1_MISO) | 8 | GPIO9 MISO |
| 9 | PG4 (SPI1_MOSI) | 10 | GPIO10 MOSI |
| 11 | PD8 | 12 | GPIO8 CE0 |
| 13 | PC12 | 14 | GPIO25 |
| 15 | LINK_TX (PC10, USART3_TX) | 16 | GPIO24 |
| 17 | LIDAR_PWM (PA15) | 18 | GPIO18 |
| 19 | GND | 20 | GND |

## Assumptions and things not yet checked

- Front of the robot = right-hand short edge (Pi and camera end, between the corners with servos 4-6
  and 10-12); the lidar is at the back. Decided by Paul on 2026-11-16.
- Camera bracket height limit: the lidar's optical window is centred 27 mm above its base (LD19
  drawing: 34.8 mm tall, window centre 7.8 mm below the top, window about 6 mm high). On 6 mm
  spacers that is about 33 mm above the deck, lower edge about 30 mm. Keep the camera and bracket
  below about 29 mm above the deck.
- Lidar hole pattern is from the LD19 datasheet drawing; where the holes sit relative to the lidar's
  outline is estimated (the pattern itself is what matters for the board).
- The lidar kit's 4-pin cable is assumed to be wired straight through, ZH to ZH. Check with a
  multimeter before plugging it into J3.
- Pi mounting (changed 2026-12-02, Paul): the board has a 2.5 mm tab on each long edge under the Pi
  (x 155..185, flush with the Pi's own overhang) carrying four M2.5 holes on the Pi's 58 x 23 mm
  pattern. The Pi is held by its 40-pin socket AND four standoffs; standoff length = the socket stack
  height, nominally 11 mm, to be measured with the real socket and hammer header before buying.
  Outline is now 100 x 65 mm overall. Previous board: `../archive/deck_no_pi_holes_2026-12-02/`.
- Manufacturing files: `python3 gen_fab.py` -> `fab/` (2026-12-02). Part numbers are from a web search, to be
  confirmed in JLCPCB's library at upload.
- Height stack (22 mm pillars, 6 mm lidar spacers, 11 mm Pi socket height) is from nominal part
  heights, not measured.
  
ssh -t -i ~/.ssh/aicamera_ed25519 pstecklein@aicamera.local 'sudo sh -c "rm -f /boot/firmware/wifi-diag.sh /boot/firmware/wifi-diag.txt; sed -i /wifi-diag.sh/d /boot/firmware/user-data; apt update && apt install -y imx500-all && apt install -y --no-install-recommends python3-picamera2 python3-opencv python3-munkres && reboot"'
