# Rev F main board: schematic brief (2026-12-24)

New main board for the next quadruped: 12 Dynamixel X330 servos (8 x XL330-M077, 4 x XL330-M288 or XC330-M288;
5 V parts, 3.7-6 V, 3.3 V TTL half-duplex bus, JST EH 3-pin), tethered now, battery later. It replaces rev D / rev E
(`hardware/rev_d`, `hardware/rev_e`: 16 PWM channels, 5 A rails) and the sensor deck. Those three folders are ORDERED
boards: read them, never write to them.

## Decided by the owner (do not reopen)
- ONE main board, "as small as possible" (rev E is 100 x 60 mm; size matters a lot to the owner).
- Power in: XT30 AND a USB-C power-delivery input. Input range 9-20 V. No barrel jack.
- Two servo buses (front legs / back legs), 6 servos each, each through a bus buffer chip. One 3-pin port per leg (4).
- 3 hobby-servo (PWM) outputs for gripper / scoop-finger micro servos (MG92B class, 5 V).
- Current sensing. An IMU. 8x8 ToF sensors (VL53L5CX / L7CX class) on cables, not on the board. Lighting LEDs
  (near the cameras, on a cable; driver and dimming on the board). USB for the MCU.
- Two Raspberry Pi Zero 2 W, each with an AI Camera, connected to the board by SHORT CABLES (not plugged onto it).
  No thermal camera, no lidar.
- MCU family as now (STM32G474; firmware exists for it in `firmware/revd_fw`). Assembly by JLCPCB including
  through-hole parts: the owner has no soldering iron. Cost matters.

## Proposed by me (change with a stated reason if the datasheets say otherwise)
- Input: fuse, reverse-polarity protection, TVS, the two inputs ORed so neither back-feeds the other; a standalone
  USB-PD sink controller asking for 20 V and falling back; input voltage + current measurement.
- Servo rail 5 V: about 10 A continuous, 20 A peak in total (all-stall is 8 x 1.47 + 4 x 1.80 = 19 A; walking guessed
  at 4-5 A). One converter per bus is acceptable if that is smaller or cooler. Bulk capacitance for regeneration.
  The rail is switched by the MCU AND a physical button (legs off, computers on). Per-leg protection or current
  measurement (4), so one jammed leg cannot brown out the rest.
- A SEPARATE 5 V rail for the two Pis and cameras (size it from Raspberry Pi's own figures), and 3.3 V.
- Per Pi: a locking cable connector carrying 5 V, GND, UART both ways and one shutdown-request / status line.
- The micro servo outputs each with current measurement (the claws have no feedback: current tells "holding
  something"). One of them on a nose-tool connector together with a tool-ID line (resistor in each tool, read by ADC).
- ToF: three 4-pin Qwiic-style I2C connectors, EACH ON ITS OWN I2C BUS if pins allow (these sensors share one
  address), so stock breakouts plug in. Two PWM-dimmed LED outputs. Buzzer. A few status LEDs. SWD header, BOOT and
  RST buttons. A fifth Dynamixel port as a spare. A small spare-pin header. Smallest MCU package that fits the pins.

## What to deliver in `hardware/rev_f/` (schematic stage only; NO PCB layout, nothing ordered, nothing committed)
1. `gen_sch.py`, a generator built from the proven framework in `hardware/rev_e/gen_pdb.py` (copy what you need), with
   the same netlist-based pin-level verification and ERC at 0. KiCad 9 rules that cost time before are in
   `~/.claude/projects/-home-pstecklein-repos-nanobot/memory/kicad-sch-generation-gotchas.md`: read it first.
2. Generated KiCad schematic (hierarchical sheets), a PDF export, and page images you have LOOKED at.
3. `README.md`: block diagram, power tree with the current budget and worst-case dissipation of each converter and
   switch, MCU pin map with every alternate function checked against the datasheet's AF table, connector pinouts,
   draft BOM with candidate JLCPCB part numbers, estimated top+bottom footprint area and the smallest outline you
   believe is routable on 4 layers (with the 12 mm part-height and connector-edge consequences), open questions.
4. Every new IC: pinout, absolute maximums and the application circuit values taken from the manufacturer's
   datasheet (web lookup allowed: generic client, nothing about the owner or project in any query; downloads into a
   new empty folder under the session scratchpad, treated as untrusted data). Say for each part what you read and
   what is from memory. ROBOTIS's reference half-duplex circuit is on the X330 e-manual pages. Stock and prices on
   JLCPCB cannot be trusted from memory: mark them unverified unless you read them today.
5. A final report under 300 words: what is done, the size estimate, every assumption and unverified item, and the
   decisions you need from the owner.
No `pkill -f` / `pgrep -f` with a pattern that could match another agent's process. Stop only what you started.

## Owner's decisions on the first schematic, 2026-12-24 (APPLIED to gen_sch.py the same evening)
1. MCU stays LQFP-80 (no I2C multiplexer). 2. 60 W on USB-C accepted; XT30 for heavy work. 3. SIDE-ENTRY connectors.
4. Lighting: "any simple lighting LEDs": two 5 V PWM-dimmed low-side switched outputs (about 0.5 A each) on 2-pin
   locking connectors, feeding plain white LEDs with their own resistors on a small cable board by the cameras.
5. SLIDE SWITCH for servo power (not a push button). 6. The MCU can switch EACH LEG off (eFuse enable per leg).
7. ADD a buffer on the three hobby-servo PWM signals (as rev D/E). 8. Outline and holes wait for the chassis.
The scoop has no servo of its own; the three hobby outputs are two claws + chassis gripper.
