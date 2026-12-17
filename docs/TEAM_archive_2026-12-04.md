# Nanobot team board

Shared status for every Claude Code session working on the nanobot (and for Paul). One file,
three workstreams. Read it at the start of a session, update your own section when something
changes, and put anything another workstream must know in **Decisions** or **Questions**.

Rules
- Keep entries short and dated (YYYY-MM-DD). Facts and decisions, not code.
- Edit only your own workstream section; append to the shared sections.
- When you change an interface (pin, connector, baud, protocol, hole pattern), add a dated
  line under **Interfaces** and a **Questions** line for whoever it affects.
- Detailed notes stay in each repo (`nbfirmware/`, `nanobot/rev_e/README.md`,
  `nanobot/deck/README.md`, `nanobot/plan/`, `aicamera/SETUP.md`). This file points at them.

Sessions as of 2026-11-16: firmware = `nbfirmware` (Nucleo-32 F303, 12 MG90S),
pcb/planning = `nanobot` (rev D ordered, rev E + sensor deck in progress, plan PDF),
pi/perception = `aicamera` (Pi Zero 2 W, AI Camera, lidar).

---

## Today's important todos (2026-12-02, from Paul)

Goal: settle everything that has to be ORDERED, PCBs first because they take a few weeks to ship.
Order below is by lead time, not the order Paul listed them. Tick and date items as they close.

Boards (longest lead time, do first)
- [ ] **Rev E PCB: finalize, add any necessary sensors.** Open: which sensors go on the board itself
      (BNO085 on board vs Qwiic; foot contacts already on J11-J14), fab files, JLCPCB placement-origin
      check per connector, part numbers (47k C25819 unverified), silkscreen tidy. Paul to check on the
      1:1 prints: USB-C / barrel plug spacing (11.55 mm), screw head under 6.5 mm at the 3 mm hip holes,
      hip pattern, legend.
- [ ] **Review lidar and deck dimensions.** (2026-12-02: datasheet check done, pattern matches; lidar
      holes to become M2; Pi tabs + holes added. Left: camera holes, real-unit check, fab files.)
      Original note: Deck pillar holes, lidar hole pattern against the real
      STL-19P (D500 kit, here), Pi position, camera end; deck fab files still pending.

Printed parts (about a week from JLC3DP; need measurements from the robot)
- [x] **Hip bracket measurements** (2026-12-02: measured, rev A designed, awaiting Paul's check of the
      picture and two assumptions). Original note: (L concept, nuts): ear hole spacing and diameter, ear thickness,
      knee servo position relative to hip servo, orientation / mirrored pairs. Then design the part.
- [ ] **Shorten the knee bracket** (femur link; rev B is 40 mm between axes). Decided 2026-12-02: 35 mm (first said 30, changed so the horns point straight). Rev C generated, not ordered.
      Needs MG92B horn measurements; arms must be skewed or tips trimmed.
- [ ] **AI camera bracket.**
- [ ] **Thermal camera bracket.**
- [ ] **Printed feet** to replace the screwed-in purple pieces (maybe).
- [ ] **Trash pickup system** design. Decided 2026-12-02: roller UNDER the body, robot squats onto the
      item. Open: roller size, cradle, mounting (proposed: from the M2.5 pillar holes), squat height.

Hardware
- [ ] **Verify screw sizes** for every screw in the build (hip holes M3, femur plate M2 flat-head +
      nuts, servo ears, deck pillars M2.5, brackets) and make one shopping list.

---

## Project in one paragraph

A small quadruped (about 300 g, 12 MG90S today) for two demos: pest-control inspection in
tight spaces (thermal camera, NoIR camera, lidar) and litter pickup (sticky pad or roller
under the belly). Priority is demo footage over gait polish. Electronics: rev D main board
(STM32G474, two 5 V 5 A servo rails) ordered 2026-11-12; rev E and a sensor deck for the Pi
Zero 2 W and lidar are being designed. Actuators: Dynamixel XL330-M288-T ordered 2026-11-13
(3 servos + FPX330 frames) for a one-leg prototype, lead time late Nov to mid Dec.

---

## Workstream: firmware (nbfirmware)

Status 2026-11-16
- Nucleo-32 F303K8 drives 12 MG90S over a text CLI on USART2 (38400) and an HM-10 BLE
  console on USART1 (PB6/PB7, 9600). Drive mode `D`, path `W`, turn `y`, creep gaits, trot,
  hop, IK with stance/height/lean parameters. Flash about 59 KB of 64 KB.
- This week: body lean `b<mm>` (default 10 mm forward), calibration table reduced to centre +
  direction per servo with per-joint-type swings, `n` = standing stance, `c`/`x0` =
  calibration pose, `m<deg>` to probe how far the hips can swing toward the body middle.
- Known gait problems: robot tips back when a back leg lifts; back feet push outward instead
  of straight back; about 50 % ground gain. Causes identified so far: hip swing toward body
  middle calibrated at only 10 deg (clips every stride), USB + power tether pulling the body
  back (visible in the 2026-11-11 videos), servo leads looping to the floor.

Next
- Hip range probe (`m`), top-view and side-view walking videos with the tether held overhead.
- Dynamixel Protocol 2.0 driver (ping, ID/baud, goal position, sync write, read position/
  current) on the Nucleo, PB6 single-wire half-duplex + 4.7 k pull-up, ready before the
  XL330s arrive.
- Nucleo power without USB: 5 V to VIN works; 5V pin gave a brownout loop. Plan: power bank
  or Schottky + 2200 uF hold-up.
- Lint roller on the current robot (no holes, no tools): mini/travel roller 60-70 mm wide,
  25-30 mm dia, axle across the body at the fore-aft centre, surface touching the floor at the
  40 mm walking height. Mount = pencil axle in two zip-tie loops through the PCB, or the cut-down
  handle foam-taped to the belly. Measure the working axle position vs the corner holes and post
  it here for the rev E bracket holes.
- Pickup demo = low walk over the wrapper with the fixed roller; no press/lift sequence.

Needs from others
- pcb: a TTL half-duplex Dynamixel bus on rev E (see Questions Q1).
- pi: the command set the Pi will send to the MCU, so the CLI grammar can be frozen
  (today it is single-letter commands + decimal args, lines end with Enter, see
  `nbfirmware/Core/Src/main.c` `cmd_help()`).

## Workstream: pcb and planning (nanobot)

Status 2026-11-16 (corrected by the pcb session)
- Rev D ordered 2026-11-12 (2 assembled, IMU footprint unfitted). JLCPCB's placement review is
  done; they corrected the USB-C connector position (my CPL had it 1.3 mm off). Estimated
  weight 47 g, centre of gravity within 2 mm of the board centre. Files: `pdb/`.
- Rev E main board (`rev_e/`): schematic verified, layout fully routed, DRC electrically clean.
  100 x 60 mm, same corner layout as rev D, still **16 PWM servo channels for MG90S**. Adds:
  four M2.5 deck pillar holes, J17 12 V to the deck (JST PH, fused), J9 2x10 1.27 mm ribbon,
  INA226 per servo rail (0x41, 0x44; readings are negative for current to the servos), four
  foot-contact headers (PA0, PB12, PA1, PD10), USB ESD part. Removes J8. RESET/BOOT moved.
  Not done: silkscreen tidy-up, JLCPCB part numbers, fab files, review document.
  **No Dynamixel bus yet** (see Q1). Nothing in rev E has been ordered.
- Only five spare MCU pins reach the deck (PG2, PG3, PG4 = SPI1; PD8; PC12). More did not
  route at 100 x 60.
- Sensor deck rev A (`deck/`): schematic verified, fully routed, clean. Pi Zero 2 W on a 2x20
  socket, **face-up with its header soldered on the underside**; lidar holes H5-H7 + JST ZH J3;
  AP63205 5 V 2 A; Qwiic J5 on the Pi's I2C, J7/J8 on MCU I2C2; jumper header J6 (odd pins MCU,
  even pins Pi); camera holes H8/H9 are placeholders. Pillars H1-H4 match the main board.
  Stack height about 65 mm above the main board (22 mm pillars, 6 mm lidar spacers, 35 mm lidar).
- Weight (Paul, 2026-11-15): robot 290 g today; Nucleo + power board 50 g. My estimate for the
  full rev E robot with deck, Pi, lidar, camera and roller is 415 to 430 g (not measured).
- Lidar: LDROBOT STL-19P (Waveshare D500 kit) ordered 2026-11-14, slow post.

Details from the pcb session not recorded above (added 2026-11-16)
- **Pi serial link is one-way as built.** The Pi has one serial input (RXD, pin 10) and the
  deck gives it to the lidar (JP1 closed). Pi TXD (pin 8) goes to MCU USART3_RX (PC11). MCU
  USART3_TX (PC10) only reaches deck J6 pin 15, opposite Pi GPIO24, which is not a hardware
  UART input. So by default the Pi can command the MCU but gets nothing back over UART. Reply
  paths: SPI (jumper caps on J6 5-6, 7-8, 9-10, 11-12 join MCU SPI1 PG2/PG3/PG4 + PD8 to Pi
  SPI0), or cut JP1 and let the MCU read the lidar (USART1_RX PA10) and wire PC10 to Pi RXD.
- Lidar wiring on the deck: J3 JST ZH 1.5 mm 4-pin, pin 1 Tx, 2 PWM, 3 GND, 4 5 V (from the
  datasheet; cable order not checked on a real unit). Lidar data goes to both Pi RXD and MCU
  PA10. The lidar's PWM pin must be grounded when unused: rev E R74 pulls it down, and PA15
  (TIM2_CH1) can drive it for speed control. 47 g, 54 x 46 x 35 mm, rated to 60 klux. The
  STL-27L has the same mounting and connector if more range is wanted later.
- Other MCU pins on the ribbon: I2C2 = PA9 SCL / PA8 SDA (deck Qwiic J7/J8, pull-ups on rev E).
  Full tables in `rev_e/README.md` (J9) and `deck/README.md` (J6).
- Foot contacts (rev E J11-J14): 10 k pull-up to 3.3 V and 1 k in series, so wire each switch
  to ground; the pin reads low when the foot is down. FOOT1 PA0, FOOT2 PB12, FOOT3 PA1,
  FOOT4 PD10.
- Rev E power to the deck: J17 is 12 V through a 1.1 A resettable fuse. The deck's 5 V 2 A
  regulator feeds the Pi, the lidar and J6. INA226 ALERT pins are not connected.
- Rev D facts for bring-up: USB D+ PA12, D- PA11, no VBUS sense pin, no USB ESD part; Qwiic J7
  on I2C3; J8 = USART3 PC10/PC11. The USB-C connector position was the one placement error
  found (JLCPCB corrected it); check that connector first when the boards arrive.
- IMU: use the BNO085 breakout as a plug-in. The on-board ICM-42688 footprint stays unfitted on
  rev D and rev E.
- Mechanical limits (Paul): keep the robot small, main board stays 100 x 60 mm (80 x 50 was
  tried and does not fit); the deck uses its own four M2.5 pillars and must not share the hip
  servo corner holes; keep the stack as short as possible. No 3D printer or laser cutter;
  Adafruit parts preferred.
- Camera: the bracket bolts to the deck and the camera to the bracket; camera plus bracket must
  stay under about 29 mm above the deck to clear the lidar beam (window centre is 27 mm above
  the lidar base, lidar on 6 mm spacers). Candidates in Paul's cart: Adafruit 1434 adjustable
  mount, 5721 panel mount kit; fit with the AI Camera not confirmed. Deck holes H8/H9 wait on
  this choice.
- Pi mounting: the Pi sits across the deck, overhangs each long edge by 2.5 mm and is held by
  the 2x20 socket only.
- FPGA: not on rev E (no data rate here needs one). Experiments can plug into deck J6.
- Hardware still to buy for the stack, exact parts not chosen: 22 mm M2.5 pillars, 6 mm lidar
  spacers, 20-way 1.27 mm ribbon cable, 2-pin JST PH lead. Extra sensors pcb suggested: VL53L1X
  range sensor, BME280.
- Ordering rule: rev E and the deck are not ordered before rev D has been powered up and Paul
  says go. Plan document: `plan/nanobot_plan.pdf`; it asks for the final sensor list by
  2026-11-27 and still shows the roller under the belly.

Next
- Q1 resolved 2026-11-16: rev E stays a 16-channel MG90S board. A separate Dynamixel connector
  does not fit (smallest JST GH is about 8 x 7 mm, the gap near servo power is 5.6 mm), and the
  only free alternative, handing the AUX 15 header to the bus, costs a PWM channel, so neither
  is in rev E. Bench option stays PC12 on the deck (J6 pin 13), 2 A supply.
- Then: silkscreen, part numbers, fab files with footprint-origin checks, review document.
- 2026-11-21 Rev E re-laid out at Paul's request: **USB-C, the 12 V jack and the SWD header are
  now at the BACK** (the lidar end, between the corners with servos 1-3 and 7-9), so bench cables
  trail behind the robot. Jack on the centre line of the back edge, USB next to it, SWD header
  just behind the USB socket. Buck A moved to a strip along the bottom edge; the input fuse, FET
  and shunt sit behind the jack. Fully routed, 0 unconnected, no electrical DRC errors. Schematic,
  pins, J9, J17 and the deck are unchanged. Buck A's new arrangement is untested (see
  `rev_e/README.md`). Old layout kept in `rev_e_side_connectors_2026-11-16/`.
- Waiting on Paul: 130 g dead-weight walking test, camera bracket choice, lidar hole
  measurement, rev D bring-up results.

Roller mechanism, pcb review of video IMG_2712 (2026-11-16; proposal to Paul, not decided)
- What the video shows: a lint-roller head hung in FRONT of the front legs on its own handle,
  rubber-banded over the top of the board. The robot walks it onto a piece of tissue. The clip
  ends with the roller resting on the tissue and the tissue still on the floor, so it does not
  show a completed pickup.
- Keep: roller in front of the legs (reaches the litter before the feet kick it; camera sees
  roller and target together; better than the under-belly position in the plan). Passive
  roller, no servo. Weight forward also counters the tip-back when a back leg lifts.
- Change: (1) hinged trailing arm instead of a rigid mount, so the roller rests on the floor
  under its own weight and does not prop up the front feet as the body bobs; (2) wider roller,
  60 to 70 mm across the front instead of the roughly 25 mm head in the video; (3) low profile,
  arm stays below the sensor deck and out of the lidar scan plane (the handle now loops over
  the top); (4) a hinge stop so standing taller lifts the roller clear for carrying, instead
  of dragging it the whole walk.
- How to build it without a 3D printer: two side plates in 1.6 mm FR4 ordered from JLCPCB with
  the boards, bolted at the front edge, roller axle between them. Needs two mounting holes at
  the front of the main board or the deck. Which board has room is not checked yet; nothing is
  ordered, so the holes can still be added.
- Open, from Paul: did the tissue come up stuck to the roller when the robot was lifted; did
  the robot walk worse with the roller dragging; roller width, diameter and weight with handle.

Needs from others
- firmware: the FPX330-H101 drawing (hole pattern, footprint) before any corner change; which
  USART the Dynamixel driver prefers on the G474, if it matters.
- pi: Q4 (which lidar), and whether the Pi will use the SPI link or the UART link to the MCU.
- 2026-11-18 pcb ack of the pi session's Q3/Q4/Q6 answers: deck stays as drawn. JP1 stays
  closed, J6 pins 15-16 stay as drawn (PC10 opposite GPIO24, jumper cap = "moving" flag).
  Agreed: the deck is not ordered until the lidar holes H5-H7 are measured on the real unit.
  Open for Paul: BNO085 on the Pi's Qwiic (J5) or on the MCU's (J7/J8).

## Workstream: pi and perception (aicamera)

Status 2026-11-18 (corrected by the pi session)
- Working: Pi Zero 2 W, Raspberry Pi OS Lite 64-bit (Debian 13), `aicamera.local`, key-only
  SSH. AI Camera (IMX500) runs on-sensor object detection at 16 to 21 results per second
  (`aicamera/detect.py`); `aicamera/stream.py` serves live video with boxes to a browser on
  port 8000 (no password). Setup steps: `aicamera/SETUP.md`. Detailed design notes (thermal
  camera wiring, mapping, stop-and-look, exploration): `aicamera/NOTES.md`.
- WiFi depends on a boot option: `brcmfmac.feature_disable=0x2080000` in
  `/boot/firmware/cmdline.txt`. Without it the Pi fails to join the home network (WPA2/WPA3
  mixed). Reflashing the card loses it.
- Nothing is wired to the Pi's GPIO yet: the Pi has no header until the hammer-in header
  arrives. So the MLX90640, the BNO085, any lidar and the MCU link are all untested on the Pi.
  The thermal + colour fusion on Paul's TODO list waits on that header.
- Lidar: the pi session plans around the STL-19P only (see Q4). No lidar code exists yet. The
  TF-Mini is not part of the Pi work.
- Before the lidar or the MCU link can use the Pi's serial port, the Pi needs the login console
  removed from `cmdline.txt` (`console=serial0,115200` is still there) and
  `dtoverlay=disable-bt` so pins 8/10 get the full UART (needed for 230400 baud). Not done;
  needs Paul's sudo password.
- Power: no throttling seen on USB power, 36.5 C idle. Draw not measured (my estimate 0.6 to
  1 W idle, 2 to 3 W streaming).

Design direction discussed with Paul (2026-11-16; proposal, no code written, not approved)
- Lidar is for crawl-space mapping only, not for the outdoor litter demo.
- Lidar data is used on the Pi. The Pi records lidar, camera, thermal and IMU with timestamps
  from one clock (about 3 to 5 GB per hour); the 3D map is built afterwards on the laptop.
- Paul's constraint: walking is unreliable, so step counts and commanded distances must not be
  used for position. Position comes from fitting each lidar scan to the map, with the IMU gyro
  for the turn. Movement is stop-and-look: stand level and scan, walk a 20 to 30 cm burst,
  stand level and scan again, correct the aim.
- Goal for autonomy: frontier exploration (walk toward the nearest unexplored edge of the map,
  return to the entrance when none are left or the battery is low), as a small custom program
  on the Pi, built first as a laptop simulator.
- Open for Paul: where the single BNO085 goes. The mapping needs gyro and tilt on the Pi
  (deck J5), and the Pi cannot hear the MCU over UART. The firmware does not use an IMU today.
  My suggestion: Pi side.

Next: header on the Pi, then Qwiic chain (MLX90640, BNO085) on the Pi's I2C, thermal view in
the stream, serial port setup, lidar bring-up when it arrives (first by hand over the kit's
USB adapter on the laptop), MCU link.

Needs from others
- firmware: see the Q3 answer (three small additions to the CLI).
- pcb: nothing changes on the deck (see Q6 answer). Please keep J6 pins 15-16 as they are.

---

## Interfaces (contracts between workstreams)

| Interface | Today (rev D / Nucleo) | Rev E + deck | Owner |
|---|---|---|---|
| Pi <-> MCU link | none (Nucleo CLI over USB/BLE) | Pi TXD -> MCU USART3_RX PC11 via ribbon J9 pin 6, 3.3 V, baud TBD (propose 115200). **One-way by default**: Pi RXD is used by the lidar; replies go over SPI or need JP1 cut (see pcb section) | pi + firmware |
| Command protocol | text CLI, single-letter commands, decimal args, Enter-terminated | same grammar unless pi asks otherwise | firmware |
| Servo bus (MG90S) | 2.54 mm headers, 3 per corner, 5 V rails A/B | same | pcb |
| Servo bus (XL330) | prototype: rev D J8 (GND, 5 V, PC10 single-wire) + 4.7 k to 3.3 V, JST GH 1.25 mm | **not in rev E yet** (Q1) | pcb |
| Qwiic | Pi I2C (deck J5); MCU I2C2 (deck J7/J8); rev D J7 on I2C3 | as listed | pcb |
| Lidar | TF-Mini on the current robot | STL-19P, 230400 baud, deck J3 -> Pi RXD (JP1) and MCU USART1 RX | pi |
| Mechanical | PCB corner holes 2.2 mm, 92 x 52 mm pattern; hip horns screwed to PCB | XL330 hinge frame FPX330-H101 bolts to the corner (drill pattern TBD from H101 drawing) | pcb |
| Power | 5 V servo rails; Nucleo on USB | 12 V in (jack on the back edge since 2026-11-21, USB and SWD there too), two 5 V 5 A rails, deck 5 V 2 A for Pi + lidar | pcb |

---

## Social media (shared; anyone appends ideas, dated)

Paul, 2026-11-19: building the audience is the top priority right now. Instagram is at about 80
followers. Every workstream should think about what it can produce that films well, and add
ideas here.

Approach (pcb/planning session's suggestion, 2026-11-19; not yet tested against results)
- One numbered series: "Day N of building a robot that picks up trash". Reels of 7 to 15 s, a
  text hook on screen in the first second, one idea per reel, four or five a week.
- Show the rough state on purpose (janky walk, falls, glue). Build-in-public beats polish at
  this follower count.

Ideas that can be shot now
- Walk with the power cable held up, cable in frame: "my robot only walks on a leash".
- Lint-roller pickup (footage exists, `~/IMG_2712.MOV`).
- Thermal camera view of a hand, mug or pet, split screen with the robot.
- Scale shot: robot on a palm or beside a soda can.
- Glued knee/foot horns flexing, as the "before" for the printed femur plates.
- Falls and leg tangles.
- Femtobot teaser: four tiny motors and the TF-Luna "face" on the desk.
- Cute moves, added to the firmware 2026-11-19 (UART command `q`, see Decisions): wave, sit
  and wave, bow, push-ups, wiggle, sit, head tilt, dance, tippy taps.

Ideas for when parts arrive
- Before/after: glued leg vs printed femur plate.
- First walk off the leash (rev D board + battery).
- Femtobot driving under the fridge, with its camera view.
- Robot reacting to what the AI camera sees (detection -> move).

Results log (append: date, reel, views, what seemed to work)
- none yet

---

## Decisions (append, dated)

- 2026-11-11 Demos over gait polish: steerable creep + teleop, then under-sofa and pickup videos.
- 2026-11-12 Rev D ordered from JLCPCB unchanged (2 assembled, about $415).
- 2026-11-13 Next actuator: Dynamixel XL330-M288-T, Protocol 2.0, TTL half-duplex, 5 V.
  3 servos + FPX330-H101 x4 + FPX330-S101 x4 ordered for a one-leg prototype.
- 2026-11-14 Lidar: LDROBOT STL-19P ordered (pcb/plan).
- 2026-11-16 MG92B interim servo swap rejected: gait problems are kinematic, not torque.
- 2026-11-16 **Rev E stays an MG90S board** (Paul). Keep the 16 PWM channels and headers; no
  Dynamixel redesign now. XL330 one-leg prototype runs off the Nucleo / rev D J8 / rev E PC12 on
  the deck. A single GH bus connector on rev E is welcome only if it costs nothing; a
  Dynamixel-only board is a later revision once the prototype leg proves out.
- 2026-11-16 Front of the robot = the Pi / camera end; lidar at the back (Paul). Matches the deck
  design as drawn.
- 2026-11-16 Sensors (firmware session with Paul): skip VL53L5CX 8x8 ToF (STL-19P covers the
  scan plane; only needed for autonomous driving), skip CO2, skip FSR+ADC (rev E foot contacts
  are switch inputs: use lever microswitches), skip INA260 (rev D/E have INA226). Adafruit cart:
  ICS-43434 I2S mic (6049), lever microswitches x6, 2.54 mm jumper shunts, M2 + M2.5 standoff
  kits, STEMMA QT cables + QT-to-header cable, calipers, USB power bank; optional Camera Module 3
  Wide NoIR + 850 nm LEDs (pest demo), one VL53L4CD as a cliff sensor.
- 2026-11-16 Roller hand test: a lint roller picks up small objects well (Paul). Roller under the
  body stays in the plan. Weights and the 130 g dead-weight walking test still pending.
  Pickup needs only light pressure, so the roller can be a fixed mount with its surface 1 to
  2 mm below the belly plane at the 40 mm walking height; the robot's weight loads it and `h50`
  lifts it clear. No roller servo or press sequence needed (firmware).
- 2026-11-16 Bluetooth: HM-10 BLE + "BLE Serial tiny" iPhone app for teleop; HC-05 rejected.
- 2026-11-18 Hips now screw to a bigger PCB (Paul): hip screws form a rectangle 100 mm front to
  back, 45 mm side to side. Firmware `main.c` updated by the pcb session at Paul's request:
  `BODY_HALF_LEN_MM` 30 -> 50, `BODY_HALF_WID_MM` 20 -> 22.5 (assumes each screw is on its hip
  axis). Paul had already widened the hip swing (30 deg each way). Builds, 59.1 KB; not flashed
  or tested. Note this differs from the rev D / rev E corner pattern (92 x 52 mm).
- 2026-11-18 MG90S femur plate (Paul + pcb session): the glued, pinned horn pair between knee
  and foot servo is replaced by a printed two-piece clamp around the stock horns (cover 3.2 mm
  with arm pockets, base 2.0 mm, two M2 x 5 screws), **40 mm between knee and foot axes**
  (was 35). Files and generator in `nanobot/mech/femur_plate/`. First print = three fit
  versions (0.1 / 0.2 / 0.3 mm clearance), 4 sets of each, ordered 2026-11-18. Firmware `FEMUR_LEN_MM`
  stays 35 until the plates are fitted, then 40 and recalibrate knee and foot centres.
- 2026-11-18 Thermal camera running on the Pi (set up by the pcb session with Paul; pi session
  please fold into `aicamera/SETUP.md`): MLX90640 on Pi pins 1/3/5/6, I2C enabled at 1 MHz
  (`dtparam=i2c_arm=on,i2c_arm_baudrate=1000000`), venv `~/thermal-env` (Adafruit library),
  `~/thermal.py` (one frame to thermal.jpg), `~/thermal_stream.py [2|4|8|16]` = live view on
  port 8001. Measured about 7.7 frames/s at setting 16; Paul keeps that. BNO085 due 2026-11-21.
- 2026-11-18 XL330-M288-T stock check (pcb session, web search): no seller verified with the
  plain servo on the shelf at normal price. Robotis US sold out, "estimated end of November";
  Generation Robots mid-December; DigiKey does not carry it. Seeed Studio lists the same servo
  as Reachy Mini spares (ID pre-set to 1, 2 or 6, $31.40, limit 2 per account, stock not
  confirmed). Paul keeps the Robotis US order. Advice given: stay on MG90S for now, no third
  servo family.
- 2026-11-18 **Check the XL330 connector before buying housings.** This file says JST GH
  1.25 mm; the pcb session believes the XL330 uses the X-series cable, JST EH 2.5 mm (EHR-03 /
  B3B-EH-A). Neither is verified against the Robotis manual. Firmware session: please confirm.
- 2026-11-18 Pi header: Paul's current Pi Zero 2 W has the hammer header on the TOP face (pins
  up), fine for bench work. The deck stays as designed (Pi face-up, header on the underside);
  a spare Pi gets an underside header when the deck is ordered.
- 2026-11-18 Bench Pi <-> Nucleo link (planned, not wired yet): three jumpers, Pi pin 8 (TXD)
  -> Nucleo D4 (PB7, USART1 RX), Pi pin 10 (RXD) <- D5 (PB6, USART1 TX), pin 6 -> GND, HM-10
  unplugged, 9600 baud, `/dev/serial0`; each board on its own supply. Pi sends whole moves
  with the existing text commands. Next after that: driving script, detection -> drive, both
  cameras on one page, untethered run.
- 2026-11-18 Pi I2C bus runs at 1 MHz for the thermal camera. The BNO085 (due 2026-11-21) is
  believed to be rated to 400 kHz only (not verified); if it misbehaves on the shared bus, drop
  the bus to 400 kHz. Camera/thermal fusion: only a warm-spot overlay, and only once both
  cameras are rigidly mounted. VL53L5CX stays skipped (not useful for flat litter under the body).
- 2026-11-18 Paul ordered an ST debug probe from DigiKey (about $25; exact model and whether a
  10-pin 1.27 mm cable for rev D came with it are not confirmed). Other suggestions below not
  ordered as far as known.
- 2026-11-18 DigiKey order suggestions from the pcb session (Paul's order, status unknown):
  STLINK-V3MINIE + 10-pin 1.27 mm debug cable for rev D, 3.3 V USB-serial cable, spare 7 A
  input fuse for rev D, 4.7 k resistors, 1N5819, 2200 uF cap, M2 x 5 screws for the femur plates.

- 2026-11-19 (pcb/planning, firmware edit at Paul's request): added cute moves to
  `nbfirmware/Core/Src/main.c`, command `q` lists them, `q<n> [cycles]` runs one (1 wave,
  2 sit and wave, 3 bow, 4 push-ups, 5 wiggle, 6 sit, 7 head tilt, 8 dance, 9 tippy taps);
  each ends standing, `z` stops. Builds (text 61396 of 64 KB flash, about 4 KB spare) but is
  Paul ran them on the robot and reported 2026-11-20 that they worked (no per-move detail given). Backup of the previous file: `main.c.bak-2026-11-19-before-cute`.
- 2026-11-19: new side project "femtobot" (wheeled, fits the 38 mm gap under the fridge), files
  in `nanobot/femtobot/`. Wheels and a Pololu DRV8833 ordered; printed tray not ordered.

- 2026-11-19: two FPGA side projects started by Paul (pcb/planning session). (1) Acoustic imaging
  array, `nanobot/acoustic/` (plan PDF + microphone layout script): 64 digital microphones and an
  Artix-7 on one custom board, for locating sound, including ultrasound from pests. Paul wants the
  FPGA on the first board to practise FPGA board design. Plan only; no parts chosen or priced.
  (2) High-speed visual tracker, separate repo `~/repos/fpga-tracker` (AXKU5 + Alinx AN5020
  camera); plan only, waits for the boards.

- 2026-11-20 (pcb/planning, firmware edit at Paul's request): walk reworked in
  `nbfirmware/Core/Src/main.c`. Analysis: with the 100 x 45 mm hip pattern, feet 55 mm out and
  10 mm forward lean, the centre of mass (assumed at the body centre) is about 9 mm OUTSIDE the
  support triangle whenever a front leg lifts; the old creep had no body shift. Changes: the body
  now moves `S<mm>` (default 12) away from each leg before it lifts; the swing is up / across /
  down instead of a triangle; `w7`..`w12` now run on the drive engine (same code as `D`, `W`, `y`).
  Builds (text 61068). NOT yet tried on the robot. The shift uses hip travel, so start with `b0`
  and `r30`. Trot unchanged. Backup: `main.c.bak-2026-11-20-before-gait`.
- 2026-11-20 later (same session): Paul tried it with `b0` `r30`: walk better, but the TRAILING
  legs drag (back legs going forward, front legs going backward). Joint limits ruled out by
  calculation; the trailing leg lifts with the least balance margin (12 mm vs 21 mm for the
  leading leg), and backward used the forward leg order (4 mm). Second change: `S<mm>` is now a
  balance margin (default 18) computed from where the planted feet really are at each keyframe;
  leg order reverses when walking backward; defaults now lean 0, stride 30. Builds (text 61328).
  NOT yet tried on the robot. Backup: `main.c.bak-2026-11-20-before-balance`.
  Paul then raised both hip limits 30 -> 40 deg himself and reported the walk "looking better".
- 2026-11-20 (same session): trot (`w11`/`w12`) swing changed from a triangle to up / across /
  down, same as the walk; nothing else in the trot changed. Builds (text 61068). NOT yet tried
  on the robot. Backup: `main.c.bak-2026-11-20-before-trot`.
- 2026-11-22 (pcb/planning): acoustic array board fully routed, `nanobot/acoustic/acoustic_final.kicad_pcb`
  (0 unconnected, schematic parity clean, DRC clean apart from silkscreen warnings, no rule exceptions, no
  vias in pads). Reproducible: `gen_pcb.py` -> `route_run.py ab` -> `route_import.py` -> `finish_board.py`.
  Not ordered. Still to do: silkscreen, JLCPCB BOM check, fab files; buck converter placement worth a look.
- 2026-11-22 (pcb/planning, firmware edit at Paul's request): **BNO085 moved from the Pi to the Nucleo**
  for a self-levelling demo (robot on a hand-held plate). Wiring: Qwiic red -> 3V3, black -> GND,
  yellow SCL -> D12 (PB4), blue SDA -> D11 (PB5); software I2C, because PB6/PB7 carry the HM-10.
  Breakout is upside down under the body, X to the back, Y to the left. New commands in
  `nbfirmware/Core/Src/main.c`: `I` prints body roll/pitch, `L [gain 1..20]` holds the body level
  (integral loop at 50 Hz through `body_feet()`), `z` or `L0` stops. Console input now goes through a
  small queue so typing is not lost during IMU reads. Builds (text 64192, about 1.1 KB flash left;
  only the new functions are size-optimised). NOT yet tried on the robot. Backup:
  `main.c.bak-2026-11-22-before-level`. pi session: the Pi has no IMU now; `~/sense_stream.py`'s
  orientation panel will be blank until a second BNO085 or an MCU -> Pi link exists.
- 2026-11-22 (pcb/planning, at Paul's request): firmware project moved from `~/nbrestartpins` to
  `~/repos/nanobot/nbfirmware` and renamed `nbfirmware` (`.ioc`, `.project`, `.cproject`, launch file,
  `Debug/makefile`, output `Debug/nbfirmware.elf`). Old path no longer exists; older entries in this
  file were updated to the new name. Clean rebuild matches (text 64192). The UART banner still prints
  `nbrestartpins ready` (left alone: flash is tight and scripts may match it). CubeIDE needs the
  project re-imported from the new location.
- 2026-11-27 (Paul): **13 MG92 servos ordered; this iteration of nanobot will use them** in place of the
  MG90S, for more torque. Supersedes the 2026-11-16 "MG92B swap rejected" line. To check on arrival
  (pcb/planning, none verified): horn shape vs the printed femur plate pockets (plates were drawn for
  MG90S horns), case and ear dimensions vs the hip mounting, stall current vs the 5 A per side rails,
  full recalibration of centres and directions.
- 2026-11-28 (pcb/planning with Paul): **rev D first power-up OK** on board 1. Before power: input and
  both 5 V rails read megaohms to ground; photos checked against the design (all five electrolytics,
  D3/D1/D11/D12, U2/U3 pin 1, MCU pin 1 correct; U1, U7, U8, U10 markings not readable). On 12 V:
  three green LEDs, 5 V measured on one servo header. LEDs take seconds to fade with no load (normal).
  One dropout that cleared when the barrel plug was reseated: suspected loose plug (jack pin is
  2.0 mm; adapter J652-1205000D plug size not confirmed). Still to measure: the other 5 V rail,
  3.3 V, heat after a few minutes. Not yet tried: USB, SWD, any firmware (no G474 port exists yet).
- 2026-11-28 later: rev D board 1: both 5 V rails and 3.3 V measured good, nothing warm. The JLCPCB
  edge rail had to be snapped off before a USB-C plug fits. **USB bootloader works**: hold BOOT, tap
  RST, release BOOT -> `0483:df11` on the laptop (`dfu-util` installed). First program flashed over
  USB: `revd_bringup/blink/` (bare-metal blink of D30 on PE1; `make flash`). dfu-util ends with
  "Error during download get_status" after `:leave`; that is the chip leaving the bootloader, not a
  failure. Whether D30 blinks: awaiting Paul. No debug probe used.
- 2026-11-28 end of day (pcb/planning with Paul), rev D board 1 status:
  - D30 blinks with `revd_bringup/blink/`, so the MCU runs code from flash. Power, MCU, USB and flashing
    are all proven without a debug probe.
  - New project `revd_fw/` (Makefile build, no CubeIDE; ST's HAL, G4 device headers and USB library are
    cloned into `revd_fw/vendor/`). Stage 1 = USB serial console (0483:5740 "nanobot rev D console"),
    1 Hz heartbeat on D30, `v` reads input volts/amps from the INA226 on I2C4, `~dfu` reboots into the
    USB bootloader. Runs on the 16 MHz internal oscillator, USB on HSI48. **Builds (19 KB), NOT flashed
    or tested yet.** `nbfirmware/` (Nucleo) is untouched.
  - Not yet done on rev D: servo PWM outputs, the walking code port, BNO085 on Qwiic J7, the crystal,
    SWD, load tests of the 5 V rails. Board 2 not powered.
  - Servo is confirmed as TowerPro MG92B. Stall current to be measured on the first one (multimeter in
    series, or `v` on rev D) before trusting the 5 A per side rails.
  - Level mode (`L`, Nucleo firmware): Paul reported the tilt range is too small. Calculated limits at
    the default stance are 17 deg roll, 23 deg pitch, set by the knees' +/-40 deg calibrated limit, not
    by the 25 deg cap. Proposed: knee limits to +/-55 deg after a hand probe. Not changed; awaiting Paul.
  - Paul's next step: fit the printed femur plates. Check an MG92B horn in a plate before committing.
  - New idea from Paul (2026-11-27), nothing started: a compact 12-DOF quadruped on N20 gear motors with
    one central control board. pcb advice given: N20s do not make it the smallest; prove one leg first.
- 2026-11-29 (pcb/planning with Paul): two mechanical misfits found.
  - Femur plates: the round hub pockets fit, the arm pockets are slightly too short for the horn in all
    three clearances. Workaround given: trim the horn tip (does not change the 40 mm axis spacing).
    Which horn (MG90S or MG92B) and the measured horn length are still to come; CAD not changed yet.
  - **Rev D corner holes (2.2 mm) are too small for the servo shaft screw.** Do not simply drill them
    out: measured in `pdb.kicad_pcb`, copper starts 1.35 mm from each hole centre on all four layers
    (GND on three, the +5 V servo rail plane on inner layer 2), so a hole of 2.7 mm or more cuts into
    both and a metal screw would short the 5 V rail to ground. Safe limit by hand is about 2.4 mm.
    Screw diameter not measured yet. **Rev E action (pcb): enlarge the corner holes and the copper
    pull-back around them before ordering**, once the screw size is known.
- 2026-11-29 (Paul): **this build keeps the old hip PCB as the mechanical frame; rev D rides on top of
  it as the electronics board.** Rev D's corner holes are not drilled out. Body geometry in firmware
  therefore stays at the old plate's hip pattern (100 x 45 mm, `BODY_HALF_LEN_MM` 50, `BODY_HALF_WID_MM`
  22.5). How rev D is fixed to the old plate is not decided (hole patterns differ: 92 x 52 vs 100 x 45).
  **Next PCB: larger hip screw holes** (Paul). pcb to do in `rev_e/` before ordering: enlarge the four
  corner holes and widen the copper pull-back on all layers; needs the shaft screw's thread diameter.
- 2026-11-29 (pcb/planning): `revd_fw/` is now stage 2: adds the 16 servo outputs (TIM3 PE2-5, TIM8
  PC6-9, TIM1 PC0-3, TIM4 PD12-14, TIM15 PB14; 1 us resolution, 20 ms period). Outputs are off (pins
  driven low) at power-up. Console: `a<us>` all outputs, `p<n> <us>` one output (1-16), `off`, `s` list,
  `v` input volts/amps, `~dfu`. Builds (21 KB). **Still not flashed or tested**; alternate-function
  numbers are from memory of the datasheet, to be confirmed by measuring each header. MG92B servos
  are on hand (Paul).
- 2026-11-29 (pcb/planning with Paul): `revd_fw/` stage 2 **flashed and running on rev D board 1.**
  USB console works first try (`/dev/serial/by-id/usb-nanobot_nanobot_rev_D_console_*`; udev rule
  `/etc/udev/rules.d/99-nanobot.rules` gives access; `revd_fw/con.py <cmd> ...` sends commands from the
  laptop). INA226 answers on I2C4 (id 0x5449): input 12.26 V, about 8 mA idle with no servos (the
  sensor's offset is of that order, so treat small readings as rough). All 16 outputs commanded to
  1500 us; **not yet measured at the headers** (expect about 0.37 V DC average). Known cosmetic bug:
  the help text is cut off at 160 characters.
- 2026-11-29: Paul checked the rev D servo outputs with an oscilloscope while all 16 were commanded to
  1500 us: "the pwms looked great" (which headers, and the measured amplitude/width, not reported).
  Paul owns an oscilloscope (useful for the buck switch-node and load-step checks still open in
  `pdb/README.md`). Next: first MG92B on header 1.
- 2026-11-29: **first servo moved on rev D.** One MG92B on header 1 centred at 1500 us and swept
  1300-1700 us on command from the laptop (Paul watched it). Chain proven end to end: USB console,
  firmware, TIM3, buffer, 5 V rail A. Open: `~dfu` (reboot into the bootloader by command) did NOT
  work, the board came straight back as the console; a fix (remap ROM to address 0 before the jump)
  and peak input-current tracking for `v` are built but not flashed, so flashing still needs BOOT +
  RST. MG92B moving/stall current not measured yet.
- 2026-11-29: rev D firmware can now be **reflashed with no button presses**: `~dfu` works after the
  fix (SYSCFG remap of the ROM to address 0 + VTOR = 0 before jumping to 0x1FFF0000); `make update` in
  `revd_fw/` does the whole thing. `v` now reports peak and average input current (2 ms sampling).
  First MG92B numbers, one unloaded servo on header 1, read at the 12 V input: idle about 10 mA;
  sweeping 1000 <-> 2000 us, **peak 383 mA at the input, roughly 0.85 A on the 5 V side** (x2.2,
  assumed 90 % regulator efficiency), average 24 mA. Stall current not measured yet. Six such servos
  starting together would be about 5 A on one rail, i.e. at the regulator's rating.
- 2026-11-29: MG92B held-horn test on rev D header 1 (Paul blocking the horn by hand, move commanded
  for about 1.2 s): **peak 433 mA at the 12 V input, roughly 0.95 A on the 5 V side**; average over
  the 2 s window 127 mA, which works out to about 210 mA input (about 0.45 A at 5 V) sustained during
  the hold. Whether the horn was fully stopped is not confirmed, so treat 0.95 A as a lower bound for
  stall. Six on one rail at that peak = about 5.7 A against the 5 A rating: marginal only if all six
  stall together. Rail dip not yet looked at with the scope.
- 2026-11-29: **all 12 MG92B servos running from rev D** (headers 1-12, no load, horns being fitted).
  Suggested leg mapping given to Paul, not yet confirmed as wired: back-left 1-3, front-left 4-6,
  back-right 7-9, front-right 10-12, each hip/knee/foot, front = the edge between corners 4-6 and
  10-12. Input current at 12 V: 26 mA with 12 servos plugged and outputs off; 51 mA with all 12
  holding 1500 us (about 0.1 A on the 5 V side in total). Switched on one at a time: every servo
  responds (start or small-move peak 160 to 560 mA at the input each, i.e. about 0.4 to 1.2 A at
  5 V). Both rails, all four leg timers and both buffers therefore carry real servos. Input stayed at
  12.25 V. Target for horn fitting at 1500 us: hip straight out, femur horizontal, lower leg vertical.
- 2026-11-29: **rev D lost power once during servo testing.** While servos were being swung one at a
  time in groups (hips done, first knee command sent), the whole board went dark and dropped off USB;
  Paul brought it back. Load at that moment was about one servo moving (roughly 0.4 A at the 12 V
  input), far below the supply's 5 A, so overload is unlikely. Prime suspect: the barrel plug contact
  (adapter J652-1205000D plug vs the jack's 2.0 mm pin), which also dropped out once with no load on
  2026-11-28. Not confirmed. Until it is fixed, do not trust the robot standing or walking on this
  supply connection. Hips 1, 4, 7, 10 were seen by the firmware test to swing +/-200 us and return.
- 2026-11-29: slow group sweep on rev D with all 12 MG92B (`revd_fw/sweep.py`, +/-200 us, 6 s per
  group, board stayed up). Input current: hips (1, 4, 7, 10) peak 136 mA, average 61 mA; **knees
  (2, 5, 8, 11) peak 563 mA, average 301 mA**; feet (3, 6, 9, 12) peak 581 mA, average 133 mA. Back at
  1500 us the total is 52 mA again. The knee group drawing about five times the hip group suggests a
  knee working against something (load or a mechanical stop); which joint, and which servos Paul saw
  not moving, still to be reported.
- 2026-11-29: **the MG92B on rev D header 8 does not move** (Paul's observation) and draws stall-level
  current whenever it is commanded away from 1500 us: alone, slow +/-200 us sweep = average 337 mA at
  the input (about 0.75 A at 5 V) against 38 mA for header 7's servo in the same test; steps to 1750
  and 1250 us average 312 and 422 mA; back at 1500 us the board total returns to 44 mA. So the header
  and signal are fine and the servo is being driven but is jammed or blocked. Output 8 switched off.
  Not yet checked: whether something is physically blocking it, or whether the servo is faulty (a
  13th spare exists). This one servo explains the high knee-group current logged above.
- 2026-11-29: header 8's MG92B, unplugged, **cannot be turned by hand** (Paul). So it is mechanically
  locked: jammed gearbox, or a screw (shaft/horn screw too long) bearing on the gear train. Board and
  header 8 are cleared. Next: back out the shaft screw and retest by hand; if still locked, replace it
  with the 13th servo (which leaves no spare).
- 2026-11-29: header 8's servo freed up after Paul worked on it (what he changed is not yet recorded;
  a too-long or overtightened shaft screw was the suspect). Retest: slow sweep average 40 mA at the
  input (was 337 mA), steps 43 to 47 mA average, same as the other servos. **All 12 MG92B now move
  normally on rev D** and hold at 1500 us.
- 2026-11-29: **console bug found during the all-12 slow sweep, and the board is currently off USB.**
  (1) `sweep.py` sent 12 set-commands per burst; the stage 2 firmware echoed every character with a
  blocking USB write, its 256-byte receive buffer overflowed, and commands were corrupted: output 12
  was left at 500 us and output 1 at 1373 us until put back by hand. The sweep itself ran (peak 932 mA,
  average 211 mA at the input for 12 servos moving slowly). (2) Fix written: non-blocking transmit
  queue, 1 KB receive queue with USB flow control so nothing is dropped, set-commands print nothing,
  `sweep.py` reads the outputs back at the end. (3) That build was flashed with `make update` and the
  board has NOT enumerated since ("device not responding to setup address"). Cause not known:
  candidates are a fault in the new build, the ROM handing over with address 0 still mapped to the
  ROM (start-up now sets VTOR/MEMRMP explicitly; built, not flashed), or another input power dropout.
  Servo outputs are off in this state. Recovery path is BOOT + RST and `make flash`.
- 2026-11-29 later: rev D console fixed and verified. After a power cycle the lossless-console build
  enumerated normally (heartbeat was blinking throughout, so the firmware had been running and only
  USB was dead). Conclusion: the failure came from the ROM bootloader handing over without a reset,
  not from the build. With start-up now setting VTOR and MEMRMP itself, `make update` (no buttons)
  worked twice in a row. `revd_fw/stress.py` floods 3000 set-commands (26 KB in 2 s) at the empty AUX
  outputs 13-16 and reads back: PASS twice, outputs 1-12 untouched. Rule adopted: new console or
  motion code is tested on the AUX outputs before any servo is commanded. Power-up inrush with 12
  servos attached reads about 985 mA peak at the 12 V input.
- 2026-11-29: clean all-12 slow sweep on rev D with the fixed console (+/-200 us, one swing per 3 s,
  9 s): input peak 721 mA, average 163 mA (about 1.6 A peak, 0.36 A average on the 5 V side); every
  output read back at 1500 us afterwards; 37 mA holding. Board stayed up.
- 2026-11-29: **robot rebuilt on rev D** (Paul): old hip PCB as the frame, rev D on top, 12 MG92B,
  printed femur plates fitted, standing. Wiring: each leg on its own corner; hips on headers 1, 4, 7,
  10; knees on 2, 5, 8, 11; feet on 3, 6, 9, 12. Which board edge is the robot's front is NOT yet
  confirmed.
- 2026-11-29 (pcb/planning): **walking code ported to rev D, built, not flashed or tested.**
  `revd_fw/src/app.c` is generated once from `nbfirmware/Core/Src/main.c` by `revd_fw/port_app.py`
  (the record of every change): servo table and calibration for headers 1-12, console over USB, IMU
  software I2C moved to Qwiic J7 (PG7/PG8), `FEMUR_LEN_MM` 35 -> 40, `STANCE_OUT_MM` 55 -> 60 (so the
  default stand is still all joints at 0), Bluetooth console dropped for now. From here `app.c` is
  the file to edit; `nbfirmware/` stays as the Nucleo version. New behaviour: **servos are off at
  power-up**; `~on` switches them on one at a time, `~off` makes them limp. Board commands start with
  `~` (`~v`, `~s`, `~p<n> <us>`, `~dfu`, `~?`); everything else is the old command line unchanged.
  Assumptions to verify on the robot: front = edge between headers 4-6 and 10-12 (FL 4-6, FR 10-12,
  BL 1-3, BR 7-9); joint directions carried over per leg and joint from the old table; all neutrals
  1500 us; joint limits unchanged (hip +/-40, knee +/-40, foot -40/+60 deg) though the legs are new.
  The whole firmware now builds at -Os (52 KB of 128 KB); the Nucleo build was -O0.
- 2026-11-29: **ported walking firmware flashed and running on the robot** (rev D, `make update`).
  With servos off, the leg maths checks out: stand = every joint 0 = 1500 us, feet 60 mm out and
  40 mm down; height 30 gives knee +14, foot -13 deg, mirrored correctly left/right. `~on` works
  (servos on one at a time, 61 mA at the input holding). Slip: my dry-run left the height at 30 mm, so
  `~on` put the legs in that slight crouch (knees/feet about 14 deg off neutral) instead of neutral;
  corrected with `h40`, all 12 outputs now 1500 us, servos live. Still to verify with Paul watching:
  which end is the front, each joint's direction, joint limits with the new legs.
- 2026-11-29: hip direction check on the rev D robot: `Jh10` swings all four hips toward the board end
  with headers 4 and 10 (Paul). So the four hip directions are consistent and match the assumed
  front (FL 4-6, FR 10-12, BL 1-3, BR 7-9). Knee and foot directions not yet reported.
- 2026-11-29: direction checks on the rev D robot (Paul watching, 10 to 20 deg moves). Hips: correct.
  Knees: `Jk15` made the body go "down then up", read as correct (crouch then return); not
  double-checked. **Feet: all four were reversed** (commanded outward, they tucked in). Foot
  directions flipped in `revd_fw/src/app.c` (and in `port_app.py`): header 3 +1, 6 -1, 9 -1, 12 +1.
  Reflashed; `Jf15` now drives 3 and 12 to 1650 us and 6 and 9 to 1350 us. Paul's confirmation of
  the corrected feet is pending.
- 2026-11-29: corrected feet confirmed by Paul (`Jf15`: "legs went out then in"). All 12 joint
  directions on the rev D robot now agree with the walking code. Height test run next (`h30`, `h48`,
  `h40`); Paul's observation pending.
- 2026-11-29 (Paul's call): the robot should go to neutral by itself at power-on, as the old one did.
  `revd_fw` changed: 0.5 s after start-up the servos are switched on one at a time (80 ms apart) at the
  neutral stand pose; `~off` still makes them limp. **Built, not flashed yet** (board was powered
  off): the firmware on the robot still starts with servos off and needs `~on`. Height test
  (`h30`/`h48`/`h40`) ran without limit or reach flags, input peak 135 mA; Paul's view of it not recorded.
- 2026-11-29: stand-up-at-power-on firmware flashed on the rev D robot; after the restart it switched
  the servos on by itself, all 12 at 1500 us, 42 mA holding. **Hazard found on the laptop side:**
  ModemManager is running on `fpgadev` and probes the board's USB serial port every time it connects
  (its log shows it testing the device), and those probe bytes arrive at the robot's command line. An
  unrequested servo-list reply was seen right after the restart; no output changed. Fix requested from
  Paul (needs sudo): add `ENV{ID_MM_DEVICE_IGNORE}="1"` for 0483:5740 in
  `/etc/udev/rules.d/99-nanobot.rules`. Until then, stray commands at connect time are possible.
- 2026-11-29 end of session: stored poses run on the rev D robot with Paul watching: `x3` spread,
  `x2` crouch, `x1` tall stand (about 66 mm body height with the 40 mm femurs), `x2` again. No limit
  or reach problems reported; input current 47-57 mA holding, 328 mA peak for the tall-to-crouch move.
  Left in the crouch pose. Not yet tried on this build: the remaining poses, body moves, single-leg
  lift, any gait, level mode (BNO085 not yet on Qwiic J7). ModemManager ignore rule: still to be
  confirmed as installed.
- 2026-11-29 (pcb/planning, at Paul's request): **femur plate rev B drawn, not ordered.**
  `mech/femur_plate/gen_plate.py` now adds a straight 1.5 mm run-on slot past each horn tip (pocket
  reaches 17.0 mm from the hub centre plus clearance, was 15.5 mm); arm taper, hub holes, 40 mm axis
  spacing, thickness and screws are unchanged. Outputs `femur_revB_{cover,base}_c{10,20,30}.stl/.step`
  and `plate_drawing_revB.png`; rev A files and generator (`gen_plate_revA_2026-11-18.py`) kept.
  Thinnest walls at the loosest fit: 5.4 mm between pockets, 3.1 mm to a screw hole. Still unknown:
  the actual horn length and whether these are MG90S or MG92B horns, and which clearance fitted, so
  1.5 mm is an allowance, not a measured fix.
- 2026-11-29: rev E change list proposed to Paul, nothing changed in `rev_e/` yet. Corner holes to
  about 3 mm fit without moving any track (nearest non-plane copper is 3.6 mm from a hole centre);
  waiting for the shaft screw's thread and head diameter. Also proposed: a power connector that cannot
  work loose, on/off switch, hip hole pattern decision (board 92 x 52 vs robot 100 x 45), no edge rail
  over the USB connector, dimmer LEDs, test points, leg/joint silkscreen and a front arrow.
- 2026-11-29 (Paul's decisions, pcb/planning applied them): **rev E updated and re-routed.** Hip holes
  3.0 mm with a 0.75 mm copper-free margin on all layers; rev E carries the hips directly at its
  92 x 52 mm corner pattern (firmware on rev E: body half-length 46, half-width 26); barrel jack and
  edge rails unchanged; LED resistors raised about tenfold; silkscreen shows hip/knee/foot per header
  and a front/leg legend. Result: schematic verified, 0 unconnected, parity clean, no DRC errors,
  91 silkscreen warnings. Details in `rev_e/README.md`; previous layout in `rev_e_holes22_2026-11-21/`.
  Still open before any order: silkscreen tidy-up, JLCPCB part numbers (47 k is unverified), fab files,
  untested buck A arrangement. Not ordered.
- 2026-11-29 (Paul): **printed parts must use nuts, not screws threaded into the nylon** (it damages
  the print). Femur plate rev B changed to suit: M2 flat-head screw countersunk into the base's
  servo-side face, M2 hex nut in a pocket on the cover's outer face (1.15 mm wall to the plate edge);
  needs M2 x 6 flat-head screws and M2 nuts. Regenerated, not ordered.
- 2026-11-29: hip-to-knee bracket requested (Paul): the perforated metal strip between hip and knee
  servo bends too much. Concept only so far, `mech/hip_bracket/concept.png` / `concept.py`: one printed
  block with a collar around the hip servo and a window frame for the knee servo, both servos held by
  both ears. Servo dimensions and positions in it are placeholders. Needs Paul's measurements and
  photos; will use nuts.
- 2026-11-30: hip-to-knee bracket: Paul found the first (box) concept too complex. Simple concept drawn
  instead, `mech/hip_bracket/concept_L.png` / `concept_L.py`: a spine in the gap between the two servo
  bodies, two horizontal tabs under the hip servo's ears, two vertical tabs behind the knee servo's
  ears, a triangular gusset each side of the corner; four screws with nuts; about 28 x 34 x 34 mm,
  3.7 cm3. It locates on the ear holes only. Placeholder dimensions; the model is checked not to
  overlap either placeholder servo. Box concept kept as `concept_box.*`. Awaiting Paul's go-ahead and
  measurements: ear hole spacing and diameter, ear thickness, knee servo position relative to the hip
  servo.
- 2026-11-30: rev E pre-order checks. Paul prefers the simple hip bracket concept and will bring the
  measurements. Checks handed to Paul (physical, with real parts): 1:1 prints `rev_e/rev_e_top_1to1.pdf`
  and `rev_e_bottom_1to1.pdf`; **USB-C and barrel jack are 11.55 mm centre to centre on the back
  edge**, which is tight for fat plugs (a 12.3 mm wide USB-C overmould plus an 11 mm barrel plug would
  touch), so measure his real plugs; hip screw head must be under 6.5 mm across; hips at the 92 x 52 mm
  pattern must clear each other and the back connectors; silkscreen legend vs how he wants the legs.
  Checks owed by pcb before any order (not done, no fab files exist for rev E yet): every connector's
  placement origin against JLCPCB's own footprint (the rev D USB-C mistake), rotations, part numbers,
  then the JLCPCB placement preview with Paul.
- 2026-11-30 (Paul): on the rev D robot the thin hip brackets bend inward so much that the robot cannot
  hold itself up in the neutral pose. **Power-on pose changed to `x3` "spread"** (front hips +30 deg,
  back hips -30 deg, knees and feet neutral): `POWER_ON_POSE 3` in `revd_fw/src/app.c`. Flashed;
  after restart the hips read 1800/1200/1200/1800 us on headers 4/10/1/7. `n` and the gaits still use
  the centred stance. `make update` failed once because a stray character was sitting in the robot's
  command buffer and garbled `~dfu`; the target now sends an empty line first. The ModemManager
  ignore rule is still NOT installed on the laptop (the rule file has no ID_MM_DEVICE_IGNORE line).
- 2026-11-30 (Paul, posing the rev D robot by hand over `screen /dev/ttyACM0`): plain spread was still
  a struggle; **spread plus knees 20 deg down holds better**. Added as stored pose `x8` "spread tall"
  (hips +30/+30/-30/-30, knees -20, feet 0) and made the power-on pose (`POWER_ON_POSE 8`) in
  `revd_fw/src/app.c`. Flashed 2026-11-30 with `make update`; after restart the robot came up in it (hips +/-30, knees -20, feet 0).
- 2026-11-30 (pcb/planning, at Paul's request): **walking set up for the "spread tall" build; flashed,
  NOT yet walked on the robot.**
  - New tool: `revd_fw/sim/` compiles the unchanged `src/app.c` for the laptop and runs commands in
    simulated time (`make -C sim && ./sim/sim "n" "w7 2"`). Per command it reports each joint's range
    against its limits, any joint sitting on a limit, unreachable foot targets, and the smallest
    balance margin (body centre inside the grounded feet, centre of mass assumed at the body centre,
    rigid legs). Its balance figure is not meaningful for roll/pitch moves or the trot.
  - Finding: in the exact power-on pose (hips at 30 deg = feet 22 mm fore/aft) the hips hit their
    40 deg limit on every creep step, at any stride or balance margin tried.
  - New defaults in `app.c`: height 51 mm, feet 38 mm out (both as in the pose), stance spread 16 mm
    (hips about 23 deg, `WALK_SPREAD_MM`), stride 16 mm (was 30), balance margin 8 mm (was 18), lift
    20 mm. `h` now accepts 30 to 85 mm out. Simulated `w7 2` and `w8 2`: no joint on a limit (hips 7 to
    36 deg), balance margin 8.0 mm. Simulated `y90` turn: a joint does sit on its limit.
  - Unknowns: whether the robot holds itself up with hips at 23 deg instead of 30; 8 mm of margin is
    thin and the real legs bend; ground gain. First tests to do with Paul: `n`, then `w7 1`.
- 2026-11-30: **knee directions were reversed on the rev D robot; fixed and flashed.** Paul saw the
  feet fold inward and never lift when stepping. Two checks agreed: in the pose commanded as "knees
  down 20 deg" the femurs sloped UP away from the body, and moving the knees to 0 made the body rise.
  My reading of the 2026-11-29 knee test ("down then up" = body sinking) was wrong. All four knee
  directions flipped in `revd_fw/src/app.c` (header 2 -1, 5 +1, 8 +1, 11 -1). Everything recorded
  about knee-dependent poses between 2026-11-29 and this entry was physically inverted: "tall stand"
  was a low sprawl, "crouch" was tall, and "spread tall" was really a low sprawl.
  - Pose `x8` is now "sprawl": hips +/-30 deg, femurs up 20 deg, lower legs vertical; body 24 mm up,
    feet 62 mm out, 36 mm fore/aft. Same servo pulses as before, so the robot's power-on pose is
    physically unchanged.
  - Walking defaults redone for that shape: height 24 mm, 62 mm out, spread 28 mm (hips about 24 deg),
    stride 16 mm, lift 12 mm, balance margin 12 mm. Simulated `w7 2`, `w8 2` and `y45`: no joint on a
    limit (hips 12 to 35 deg, knees 6 to 36, feet -26 to 39), balance margin 11.9 mm. The 16 mm-spread,
    51 mm-height defaults from the previous entry are superseded.
  - NOT yet walked on the robot. Stored poses x1, x2, x4-x7 have not been looked at since the flip.
- 2026-11-30: first walk attempt on the rev D robot after the knee fix: **the feet did not leave the
  ground** (Paul) with lift 12 mm and balance margin 12 mm. Diagnostic typed by Paul: body shifted
  14 mm diagonally away from the front-left leg by hand (`f` commands), then that foot lifted 16 mm:
  "foot comes clearly off the ground and stays up". So the legs can lift; the gait was not shifting
  the body enough and lifted too little. Defaults changed in `revd_fw/src/app.c`: balance margin 18 mm,
  lift 16 mm, spread 24 mm (hips about 21 deg), step time 800 ms, stride 16 mm. Simulated `w7 2` and
  `w8 2`: no joint on a limit, margin 17.9 mm. **Built, not flashed** (Paul's terminal holds the port);
  the same values can be typed live: `e24`, `S18`, `u16`, `v800`, `n`, `w7 1`.
- 2026-11-30: second walk attempt (typed live: `e24 S18 u16 v800`): **feet still drag, only the
  front-left lifts slightly** (Paul). Cause found in the simulator: the requested 16 mm lift was being
  capped to 12 mm by the gait's own headroom check against the 40 deg knee limit, although the real
  trajectory at 16 to 20 mm of lift only needs 38 to 42 deg. Wider or taller stances do not help (the
  feet then run out of reach or hit the +60 deg foot limit when the body shifts). Changes in
  `revd_fw/src/app.c`, **built, not flashed** (Paul's terminal holds the port):
  `KNEE_SWING_BENT_DEG` 40 -> 55 (to be confirmed by hand with `Jk45`, `Jk50`), default lift 18 mm,
  and a new command `C<x> <y>` = assumed centre-of-mass offset in mm (forward, left) used by the
  balance shift, default 0 0. Simulated `w7 2` / `w8 2`: 18 mm lift, no joint on a limit, margin 18 mm.
  Open: front-left lifting more than the others suggests the weight sits toward the back right, or a
  cable is pulling; not measured.
- 2026-11-30: lift fix flashed on the rev D robot (knee limit 55 deg, lift 18 mm, margin 18 mm, spread
  24 mm, 800 ms steps). Knees driven to 45 and 50 deg from the stance: holding current 69 mA at the
  input, i.e. nothing binding. `w7 1` run with Paul watching: input current peak 502 mA, average
  107 mA, firmware reports no clipped joint. Whether the feet now clear the ground: awaiting Paul.
- 2026-11-30: gait tuning stopped until the rev D legs are calibrated (Paul's call; the walk still
  dragged three feet, only the front-left lifting, and the per-leg cause was not found). Paul is
  measuring every joint by hand with raw pulses (`~p<header> <us>`).
  **Hip limits measured (Paul), pulse in us: end toward the leg's own end of the body / neutral / end
  toward the body's middle:** header 1 (BL) 600 / 1500 / 1900; header 4 (FL) 2400 / 1500 / 1100;
  header 7 (BR) 2400 / 1500 / 1100; header 10 (FR) 600 / 1500 / 1900. So every hip swings 900 us
  toward its own end and only 400 us toward the middle. The 600 and 2400 values are where he was told
  to stop, so the outward limit is at least that. The firmware has 400 us (40 deg) both ways. Not yet
  measured: knees, feet, true neutrals, us per degree. Nothing changed in the code for this yet.
- 2026-11-30 (Paul, clarifying the hip numbers): the 900 us outward swing is where each hip has turned
  90 deg (leg pointing straight along the body), chosen as the limit, not a collision. The 400 us
  inward limit is a real collision between legs, at about 40 deg. Both figures give **about 10 us per
  degree for the MG92B**, the value the firmware already assumes (by eye, not gauged). Hip range to
  use: 90 deg toward the leg's own end, 40 deg toward the middle.
- 2026-12-01 (Paul): the MG92B / printed-bracket build is too flimsy for now, so he is **going back to the
  original robot (MG90S, horn-to-horn legs, same frame) with the rev D board replacing the Nucleo, the
  power board and the loose wiring**. `revd_fw/` now builds two firmwares for the same board; they share
  the board layer (`src/main.c`, `src/usb.c`) and differ only in the walking code:
  `make ROBOT=mg90s` -> `src/app_mg90s.c` (original robot) and `make ROBOT=mg92b` -> `src/app.c` (new
  robot). `ROBOT` has no default, on purpose; outputs go to `build/<robot>/`. `~id` (and `~?`) on the
  console says which one is running; `make ROBOT=... update` prints it before flashing.
  `app_mg90s.c` was made by `port_mg90s.py` from `nbfirmware/Core/Src/main.c` (state of 2026-11-22,
  level mode included): geometry (35 mm femur), limits, poses, gaits and commands unchanged, calibration
  of 2026-11-10 unchanged but re-indexed to the headers. **Wiring for the original robot: each leg into
  its own corner, hip - knee - foot: BL 1-2-3, FL 4-5-6, BR 7-8-9, FR 10-11-12; front = board edge
  between headers 4-6 and 10-12.** It goes to the neutral stand at power-on, as before. Differences from
  the Nucleo: console is USB only (no HM-10 Bluetooth), BNO085 goes on Qwiic J7 (PG7 SCL / PG8 SDA).
  Simulator: `make -C sim all`, `./sim/sim_mg90s "n" "w7 2"` (walk stays inside all limits, 18 mm
  margin). Built, simulated, **not yet flashed or run on the robot**. MG92B calibration (knees, feet)
  is on hold.
- 2026-12-01 (later): mg90s firmware flashed to the SECOND rev D board (first power-up of that board; USB,
  DFU, INA226 all work: 12.26 V, 8 mA idle) and the original robot walks on it. With the Nucleo and power
  board gone the 18 mm balance margin looks like over-leaning; Paul finds `S12` good for every leg except
  front right, where the robot falls forward-right when that foot lifts, so the weight sits forward and
  right of centre. Added the `C<x> <y>` weight-offset command (already in the mg92b build) to
  `src/app_mg90s.c`; built and simulated, awaiting flash and Paul's tuning. Defaults not changed yet.
- 2026-12-01 (Paul, original robot on rev D): with `S12` and `C5 -5` every leg lifts on its own; he wants
  strides past `r40`. **Hip limits measured on the original robot: 900 us (90 deg) toward the leg's own end
  (pulses 600 / 2400), 500 us (50 deg) toward the middle; about 10 us per degree.** Set in
  `src/app_mg90s.c` (`HIP_SWING_END_DEG 90`, `HIP_SWING_MID_DEG 50`, were 40 / 40); start-up stance pinned
  to `stance_set(0)` so the walk's default stance is unchanged (bare `e` now gives a 20 mm X stance). Built,
  not flashed. Simulator: the hips were never the cap; at `r45` and above the FOOT joint sits on its 60 deg
  outward limit in every stance tried. Next measurement needed: foot outward limits (headers 3, 6, 9, 12),
  then knees.
- 2026-12-01 (Paul): **foot limits on the original robot: 90 deg outward, 50 deg inward** (were 60 / 40). Set
  in `src/app_mg90s.c` together with the hip limits above; built, awaiting flash. Simulator with `S12`,
  `C5 -5`: `r45` to `r60` now run with every joint inside its limits and the 12 mm margin intact; at `r70`
  the margin drops to 7 mm. Knee limits still the old 40 / 40 (not measured).
- 2026-12-01 (Paul, on the robot): longer strides balance BETTER on the original robot; **`r80` "looks
  great"**, with `S12` and `C5 -5`. These are now the power-on defaults of the mg90s build (`GAIT_STEP_MM
  80`, `body_shift_mm 12`, weight offset 5 mm forward / 5 mm right); stride cap raised from 80 to 90 (at
  `r100` the hips reach their 50 deg inward limit in the simulator). The simulator's static balance margin
  is only ~1 mm at `r80` and negative at `r90`, so it is pessimistic for this robot: trust the robot over
  the margin figure. Built, awaiting flash.
- 2026-12-01 (Paul): back to the MG92B robot; **it now holds itself up at the 1500 us neutral pose**. So
  `src/app.c` (ROBOT=mg92b) drops the low "sprawl" setup: power-on pose 0 (neutral), walk set up like the
  original robot's (40 mm high, feet 60 mm out, stance spread 0, 600 ms steps, 20 mm lift, margin `S12`,
  stride `r36`, weight offset 0). Hip limits set to the measured 90 deg own-end / 40 deg middle. Knee
  (40 down / 55 bent) and foot (40 in / 60 out) limits are still unmeasured guesses; in the simulator the
  foot's 60 deg limit caps the stride at about `r40`, as it did on the original robot before
  re-measuring. Sprawl version kept as `src/app.c.bak-2026-12-01-sprawl-walk`. Built, awaiting flash.
- 2026-12-01 (Paul, MG92B robot): all four knees move the wrong way (down and up swapped) with the build
  above. Knee directions in `src/app.c` flipped back to the original robot's (headers 2 and 11 +1,
  headers 5 and 8 -1), undoing the flip of 2026-11-30; presumably the legs were refitted since then.
  Check after flashing: `x1` ("stand") must raise the body. Built, awaiting flash.
- 2026-12-01 (Paul, MG92B robot): `x1` raises the body, so the knee flip-back is confirmed. `h40 72` moved
  the feet INWARD, so the feet were reversed too: all four foot directions in `src/app.c` flipped back
  (headers 3 and 12 -1, headers 6 and 9 +1). **Every joint direction on the MG92B robot now equals the
  original robot's.** Feet can swing the full 90 deg outward (limit raised from the guessed 60; inward
  still the guessed 40). Paul wants the feet flared outward when walking ("feet straight down dont work
  as well for this build"): default stance now 70 mm out at 40 mm height (lower legs about 17 deg
  outward); power-on pose still neutral. Simulator: `r36` and `r45` keep the 12 mm margin, `r50` 9 mm.
  Built, awaiting flash; check after flashing: `h40 72` must flare the lower legs outward.
- 2026-12-01 (Paul, MG92B robot walking): with all directions right, the walk works. It still sags a
  little at 40 mm height; crouched and flared is better. **Chosen on the robot: `h30 75`, `u30`, `r60`**
  (height 30 mm, feet 75 mm out, lift 30 mm, stride 60 mm; `S12`, no weight offset). These are now the
  mg92b build's defaults; power-on pose is still neutral and the robot moves to the crouched stance when a
  walk starts. Knee peak about 46 deg against an unmeasured 55 deg limit. Built, awaiting flash.
- 2026-12-02 (Paul): today's todo list added at the top of this file. His calls so far: **rev E is
  probably fine as it is, no extra sensors**; thermal camera = the Adafruit MLX90640 breakout he has
  been using (bracket to be designed for that board); **pickup roller goes UNDER the body and the robot
  squats onto the item** (reverses the 2026-11-16 pcb proposal of a roller in front of the legs; matches
  the plan PDF). Consequence to check: rev E has parts on its underside (C16 about 2.5 mm tall), so the
  roller cradle must hang from standoffs; the four M2.5 deck pillar holes pass through rev E and can
  take screws from below, so no board change is expected.
- 2026-12-02 (Paul): cameras = Raspberry Pi AI Camera + Adafruit MLX90640 breakout, on a printed bracket
  bolted to the deck's front edge (nuts, no threads in nylon), **both tilted 10 deg down**. pcb proposes
  one bracket for both and 3 to 4 deck holes instead of the two guessed ones (H8/H9); hole pattern must
  be fixed before the deck is ordered.
- 2026-12-02 (Paul): **deck gets wider under the Pi so the Pi can be screwed down**; Pi header stays on
  the UNDERSIDE (Pi face-up, deck socket wiring unchanged), fitted with a solderless hammer header (pcb
  to confirm a kit that installs from the underside before he buys). Done in `deck/gen_pcb.py`: a
  2.5 mm tab on each long edge at x 155..185, flush with the Pi's own overhang (robot no wider), four
  M2.5 holes on the Pi's 58 x 23 mm pattern, for 11 mm standoffs. Previous deck kept in
  `deck_no_pi_holes_2026-12-02/`. Re-routed: 0 unconnected, 0 parity issues, 0 DRC errors (18 silkscreen
  warnings). Deck outline is now 100 x 65 mm overall. Camera-bracket holes still the two guessed ones.
- 2026-12-02 lidar check against Paul's STL-19P datasheet (`~/datasheets/LIDAR/STL-19P_Datasheet.pdf`,
  mounting drawing p.7, tolerance +-0.2): pattern = two holes 46.8 apart + third 31.92 from their line;
  outline 54 x 46.29, height 35; window centre 7.8 below the top (27.2 above the base); ZH1.5 4-pin:
  1 Tx, 2 PWM (ground if unused), 3 GND, 4 5V; 230400 baud; 290 mA; 45 g. **All of this matches the deck
  as drawn.** New fact: the lugs are 2.5 mm through holes with a 4.46 x 2 mm counterbore on top, so the
  lidar takes **M2 screws** from above (an M2.5 head does not fit the counterbore). The deck's three
  lidar holes are M2.5 size (2.7 mm) and will be reduced to M2 (2.2 mm) in the same re-route as the
  camera-bracket holes. Not in the datasheet: which face the connector is on relative to the single
  lug (decides cable routing to J3; check on the real unit).
- 2026-12-02 dual camera bracket, first concept (`mech/cam_bracket/concept_cam.py`, `.png`, `.step`; NOT
  for printing, camera dimensions nominal): one printed plate tilted 10 deg down just ahead of the deck's
  front edge, AI Camera left and MLX90640 right (seen from the front), M2 screws + nuts; carried by two
  arms clamped under the Pi's two FRONT M2.5 mounting screws (possible now that the deck has Pi holes),
  so it needs no deck holes of its own and clears the jumper header and Qwiic sockets that fill the
  front edge. Top at 28 mm above the deck (limit 29). To check: access to the Pi's USB / HDMI ports
  (they face the plate, about 20 mm gap), SD card, ribbon route. Awaiting Paul's view; if accepted, the
  deck's two guessed camera holes (H8/H9) can go or stay as spares.
- 2026-12-02 measurements from Paul (calipers): MLX90640 breakout has 4 holes, about 3 mm diameter,
  about 20 mm apart across and 12.5 mm apart vertically (centre to centre; matches Adafruit's nominal
  20.32 x 12.7). MG92B body about 22.5 mm long by 12 mm wide. Still needed: list sent to Paul.
- 2026-12-02 MG92B measured by Paul: ear holes 28 mm centre to centre, 2 mm diameter; 31 mm overall
  across the ears; ear 2 mm thick; underside of body to underside of ears 20.5 mm; body 22.5 x 12 mm.
  Heights from the flat bottom: 25 mm to the flat top of the case, 29 mm to the top of the round casing
  around the shaft, 34 mm to the tip of the spline. (So the case stands 2.5 mm above the top of the ears.)
  Shaft centre about 5 mm from the nearer short end of the body. Still needed for the hip bracket: the
  knee servo's position and orientation relative to the hip servo.
- 2026-12-02 (Paul) hip bracket layout: hip shaft vertical, knee shaft along the robot's front-back
  direction, the two servos exactly 90 deg to each other; "the side of the knee servo case lines up with
  the top of the hip servo case"; left legs mirror right legs (so two mirrored bracket versions). pcb
  could not tell from that whether the knee servo stands on end or lies on its side; asked Paul with
  `mech/hip_bracket/knee_A_or_B.png`.
- 2026-12-02 (Paul): knee servo arrangement = A (standing on end, long side vertical), centred front to
  back on the hip servo, gap "as close as possible, a few mm is fine if it is stronger". **Hip bracket
  rev A designed** from his MG92B measurements: `mech/hip_bracket/hip_bracket.py` ->
  `hip_bracket_revA.png`, `hip_bracket_revA_A.step/.stl` and the mirrored `_B_mirror`. L shape, 32 x 33 x
  33 mm, about 4.3 g, 7.4 mm spine in the 8 mm gap, 4 mm tabs, four M2 screws + plain nuts, hip axis to
  knee axis kept at 20 mm (firmware value), knee axis 17.5 mm below the hip case top. Two things assumed
  and put to Paul: which end of the hip servo its shaft is near (`HIP_LONG`), and that the knee shaft is
  at the lower end of the knee servo (read from the photo of 2026-11-29). Needs 2 of each hand. Not
  ordered.
- 2026-12-02 (Paul): **next knee link (femur plate) is to be 30 mm between axes** (40 now). Two findings:
  (1) the horns are about 15.5 to 17 mm from hub centre to tip, so two horns pointing at each other need
  about 33 mm; at 30 mm the arms must be skewed about 10 deg so they pass side by side (generator has
  `SKEW_DEG`; screws move, plate about 16 mm wide), or the horn tips trimmed about 2 mm each. Needs the
  MG92B horn measurements first. (2) Simulator with a 30 mm femur: stance `h30 65` (feet 10 deg flared)
  walks at `r45` with the full 12 mm margin and at `r60` with 3 mm; today's `h30 75` is out of balance
  range. Firmware `FEMUR_LEN_MM` stays 40 until the new plates are fitted.

- 2026-12-02 (Paul, later): corrections to the hip bracket and the link. **Knee shaft is at the UPPER
  end of the knee servo** (not the lower). The hip servo's long end direction as drawn is right. The
  bracket must not stand above the top of the hip servo's case. **Knee link is 35 mm, not 30**, so the
  horns point straight at each other.
  - **Hip bracket rev B** (`mech/hip_bracket/hip_bracket.py`, outputs `hip_bracket_revB*`; rev A files
    deleted). Same L piece, 32 x 33 x 33 mm, about 4.3 g, four M2 screws + nuts. To keep both knee
    screws with nothing above the hip case top, the knee servo sits 5.25 mm lower than "its end level
    with the hip case top" (its own ear overhangs its end by 4.25 mm). Knee axis is 10.25 mm below the
    hip case top, 20 mm out from the hip axis. Paul still has to check the picture. Not ordered.
    Update, same day -> **rev C** (outputs `hip_bracket_revC*`, rev B files deleted): Paul said the
    bracket height is now right but the shafts were in opposite corners. Knee servo turned 180 deg
    about the vertical so the knee shaft comes out of the face next to the hip shaft (both shafts in
    the same top corner; `HIP_LONG = -1`). Outer size, weight and screw count unchanged. Knee shaft
    face is 6.25 mm from the hip axis along the shaft direction. Awaiting Paul's check. Not ordered.
  - **Femur plate rev C** (`mech/femur_plate/gen_plate.py`, outputs `femur_revC_*`,
    `plate_drawing_revC.png`): 35 mm between axes, 51.5 x 16.5 mm (2 mm wider than rev B), the two arm
    pockets join into one channel, screws at y = +-4.75. Uses the horn dimensions of 2026-11-18; the
    MG92B horn has not been measured separately. Not ordered.
    Update, same day (Paul): the horn is 20 mm end to end and identical on MG90S and MG92B. The
    generator had 19 mm, which is why the rev A pockets were short. Rev C regenerated with 16.5 mm hub
    centre to tip plus 1 mm spare; the pocket still ends 17.5 mm from each axis.
    Paul confirmed 2026-12-02: the 16.5 mm width is fine, and hip bracket rev C looks right. Both
    designs are settled pending the order (2 x each bracket hand; plates per leg as before).
  - Simulator with a 35 mm femur (firmware still says 40 until the plates are fitted): today's
    `h30 75` works at `r45` (margin 10 mm) but not `r60`; `h30 70` gives 12 mm at `r45`, 5.5 mm at `r60`.

- 2026-12-02 (Paul): printed parts move from JLC3DP to **Makelab (Brooklyn)** for faster iteration:
  FDM has a $15 minimum (about 1 business day), MJF nylon a $125 minimum (5+ business days). Plan: FDM
  fit-check first (PETG preferred, PLA acceptable), then MJF PA12. FDM order: hip bracket rev C 2 x A +
  2 x B_mirror, femur rev C cover + base 4 x each in the 0.30 mm fit, and the camera bracket below.
- 2026-12-02: **camera bracket rev A**, first printable try (`mech/cam_bracket/cam_bracket.py`, outputs
  `cam_bracket_revA.step/.stl/.png`; `concept_cam.*` is the old placeholder, do not print). Built from
  hole patterns only: MLX 20 x 12.5 mm (Paul measured, 3 mm holes), AI Camera standard Pi camera pattern
  21 x 12.5 mm M2 (NOT measured). Boards stand on 3.5 mm bosses in front of open windows, M2 x 10
  screws + nuts, 10 deg down tilt, arms under the Pi's two front M2.5 screws. 36.5 x 64 x 23.6 mm, top
  28.1 mm above the deck. Unverified: AI Camera hole pattern and which way up it goes (drawn connector
  edge down), ribbon path, Pi height above the deck (nominal 12.4 mm). Paul accepts a reprint.
  Update: AI Camera pattern CONFIRMED from the product brief (`~/datasheets/CAMERA/pi-ai-camera-product-brief.pdf`,
  page 4): board 25 x 23.862 mm, four 2.2 mm holes, 21 mm across (2 mm from each side edge), rows 12.5 mm
  apart with the upper row 2 mm below the top edge, ribbon at the bottom edge, 11.9 mm deep overall.
  Matches rev A as drawn; no change to the part.
  **Rev B** same day (`cam_bracket_revB.*`, supersedes rev A): Paul measured AI Camera holes about
  1.8 mm (brief: 2.2; M2 screw to be tried, else M1.6), MLX holes about 2.8 mm -> MLX side now has
  2.8 mm holes and larger bosses for M2.5 screws; AI side stays M2. AI lens sticks out about 7 mm, MLX
  slightly less, board backs 1-2 mm (bosses are 3.5 mm). Still nominal: Pi top height above the deck.
  Rev B redesigned same day (Paul: M2 fits the AI Camera; boards BEHIND the front plate so only the
  lenses show): boards on 1.5 mm posts on the plate's back face, screws from the front (M2 x 8, M2.5 x 8),
  nuts behind the boards; lens window for the AI Camera, can window + Qwiic band for the MLX; plate
  8 mm ahead of the deck edge; arms continue as 3 mm strips outside the boards; AI half of the plate
  reaches down to deck level. 36.5 x 64 x 28.5 mm. AI lens shows about 3 mm, MLX can about 2 mm.

- 2026-12-02: **rev E and deck prepared for ordering** (not ordered; waiting on Paul's decisions).
  - Rev E: `rev_e/gen_fab.py` updated from the rev D version (backup `gen_fab.py.revd-bak`); new part
    numbers from web search, to be confirmed in JLCPCB's library: USBLC6-2SC6 C7519, 1.1 A PTC C142746,
    JST PH 2-pin C131337, 2x10 1.27 mm SMD header C59981, 1x2 2.54 mm header C124375 (least certain).
    47k C25819 confirmed. Through-hole origin correction now also covers J11-J14 and J17; rotations
    of U15, J9, J17, J11-J14 are unverified -> check JLCPCB's placement preview.
  - Rev E **roller holes** (Paul): two 2.2 mm (M2) holes H9 (154.0, 108.0) and H10 (154.0, 142.5),
    i.e. 4 mm ahead of the MCU centre, 22 mm above and 12.5 mm below it, 34.5 mm apart. Added AFTER
    routing by `rev_e/add_roller_holes.py` (run between gen_pcb.py and gen_fab.py; it re-checks the
    spots are copper-free). Board before: `pdb.kicad_pcb.before-roller-holes`. DRC: 0 unconnected,
    0 parity, no electrical errors; one courtyard overlap H10/C83 (M2 pan head clears C83 by about
    0.2 mm: put the screw HEAD on top, nut underneath). H9 drills through the "7-9 BR" legend.
    Update, same day (Paul: upper hole too high, wanted it as far from the MCU as the lower one):
    **H9 moved to (154.0, 113.0)**, 17 mm above the MCU centre (lower hole 12.5 mm below), holes now
    29.5 mm apart. That is the lowest copper-free spot (1.96 mm free radius). True even spacing
    (y = 117.5) has tracks on both outer layers and needs a full re-route / seed search. Fab files and
    renders regenerated.
  - Deck: lidar holes now 2.2 mm (M2); H8/H9 kept as spare M2.5 holes. Re-routed: 0 failures, 0
    unconnected, 0 parity, 18 silkscreen warnings. New `deck/gen_fab.py`; files in `deck/fab/`
    (17 parts, all with numbers: AP63205WU-7 C2071056, SWPA5040S4R7MT C48496, B4B-ZR C157997, 2x20
    socket C2977589, 2x10 2.54 header C42372518 (uncertain), rest reused from rev D).
  - Open decisions for Paul: accept rev E's untested buck A layout; 1:1 print checks; quantities;
    through-hole assembly by JLCPCB; IMU fitted or not.
  - Paul 2026-12-02: **fit the IMU (U11) on rev E if JLCPCB has stock**, otherwise order without it
    (`_no_imu` files). Hip screw head measured about 4 mm across, so it fits the 6.5 mm allowance at
    the 3 mm hip holes. Still open: buck A risk, quantities, through-hole assembly OK.
  - Paul 2026-12-02: lowest squat is limited by the hip servos hanging below the board, **about 25 mm
    (an inch) from the board's underside to the floor**. So the trash roller plus its cradle must fit
    in about 25 mm: roller of roughly 20 mm diameter or less, touching the floor only in the squat.
  - Paul 2026-12-02: order quantity **2 assembled + 5 bare boards**; through-hole assembly by JLCPCB is
    OK. Confirmed: **7 boards of rev E and 7 of the deck, 2 of each assembled**. Still open: accept rev E's buck A changes.

- 2026-12-02 (Paul): **accepts rev E's buck A / rail-shunt changes; order as is.** Placement audit of
  both boards before ordering: every placement point is at the centre of its part's pads (except J1
  and Q1, whose offsets are the ones proven on rev D), sides all correct, nothing missing, no part
  overlaps in DRC. Rotations are proven only for part types assembled on rev D. NOT proven (check in
  JLCPCB's placement preview): rev E U15 SOT-23-6 (set to +270 like TSOT-23-6; a 180 deg error would
  short VBUS to GND through the part), J17 and deck J1 (JST PH, 12 V polarity), deck J3 (JST ZH),
  J9/J4 (2x10 1.27 mm), J11-J14, deck J2/J6 headers, deck L1, deck U1 (TSOT-23-6 on the top side;
  rev D only had it underneath).

- 2026-12-03 status (Paul):
  - **Boards not ordered yet.** JLCPCB has no AP63203WU-7 (U10, 3.3 V regulator; no drop-in substitute
    exists for this footprint). Paul pre-ordered 7 via JLCPCB Parts (C780769, est. 9 days). When it is
    in his parts library: order rev E (`_no_imu` BOM/CPL; the IMU is also short) AND the deck in one
    cart to share shipping. Quantities: PCB qty as the form allows (5 or 10), 2 assembled of each.
    All other rev E BOM lines matched and were in stock on 2026-12-02.
  - **Makelab FDM order placed**, pickup 2026-12-08: hip bracket rev C (2 + 2), femur rev C c30 (4 + 4),
    camera bracket rev B.
  - Paul has the screws and the Pi hammer header; the 20-pin 1.27 mm ribbon cable is ordered. Still to
    buy/check: JST PH 2-pin lead (must be pin 1 to pin 1), M2.5 standoffs.
  - Trash pickup trial with a roller under the belly WORKED on the current robot. Both builds walk well.
  - Femtobot: Pololu 32x7 wheels have arrived; tray print waits on a wheel measurement.
  - **Lidar viewer**: `lidar/lidar_stream.py` (pyserial + stdlib). Reads the STL-19P on a serial port
    and serves a live top-down view at http://<host>:8002 (`/scan.json` for the data, `--sim` to test
    without a lidar). Parser and web server tested in simulation only; not yet run with the real lidar.

- 2026-12-03: **plan document updated** (`plan/nanobot_plan.typ` / `.pdf`, previous version kept as
  `nanobot_plan.typ.bak-2026-11-16`): new short version, timeline from 30 Nov, action table, roller as
  fixed under-body cradle, rev E and deck order status, new sections on printed parts and on the two
  robots, refreshed decisions and open questions. The weight section is still the November estimate.

- 2026-12-03: correction to "no drop-in substitute for U10": the automotive-grade **AP63203QWU-7
  (JLCPCB C5248536)** is the same chip family, same TSOT-23-6 package, fixed 3.3 V. Stock at JLCPCB not
  known (LCSC showed none; DigiKey about 4,000). If JLCPCB has it, use `rev_e/fab/bom_jlcpcb_no_imu_U10Q.csv`
  with the unchanged `cpl_jlcpcb_no_imu.csv`. NOT yet verified: I have not opened the Q part's
  datasheet to compare its pin table with the plain part's; do that before ordering with it.

- 2026-12-03 (Paul: 9 days is too long, change the copper): **rev E's 3.3 V regulator U10 is now the
  ADJUSTABLE AP63200WU-7 (C2071868; AP63201WU-7 C2071044 is equivalent)** on the same TSOT-23-6 pads,
  with a feedback divider added on the underside beside it: R68 4.7k (+3V3 to FB), R69 1.5k (FB to GND),
  C99 4.7 nF across R68. VOUT = 0.8 V x (1 + 4.7/1.5) = 3.307 V. Read from datasheet DS41326 rev 3-2:
  identical pinout for all four family members, FB 0.8 V +-1 %, adjustable parts switch at 500 kHz (the
  fixed ones at 1.1 MHz), table 1 for 3.3 V = 196k / 62k / 100 pF / 6.8 uH. Deviations, deliberate:
  divider scaled down 42x with the same ratio and the same feed-forward zero (7.2 kHz vs 8.1 kHz), to
  reuse BOM values; L6 stays 4.7 uH (ripple about 1.0 A p-p, peak about 0.8 A at this rail's load, part
  rated 1.5 A). NOT built or measured.
  - How: `rev_e/gen_pdb.py` (schematic; ERC 0, connectivity check passed), then
    `rev_e/swap_u10_adjustable.py` patches the ROUTED board (routing untouched: one 3.35 mm track leg
    removed, three 0603 parts, five short tracks, one GND via), then `gen_fab.py`. DRC: 0 unconnected,
    0 parity issues, no new errors. `gen_pcb.py` is NOT ported and now refuses to overwrite the board.
  - Files: `rev_e/fab/` regenerated (147 placements without IMU). `bom_*_U10_AP63201.csv` = same with
    the AP63201. Board with the fixed AP63203: `rev_e_fixed3v3_2026-12-02/`. 1.5k = C22843 (basic).
  - Paul still has the 7 x AP63203WU-7 pre-order; they must NOT be fitted to this board version: a fixed 3.3 V
    part behind this divider would push the 3.3 V rail up to the 12 V input and destroy the MCU.
  - To check at JLCPCB: stock of C2071868 / C2071044, and of the deck's AP63205WU-7 (C2071056).
  - Paul 2026-12-03: **C2071868 (AP63200WU-7) is in stock at JLCPCB** -> rev E can be ordered with
    `bom_jlcpcb_no_imu.csv`. Deck's C2071056 still to be confirmed at upload.

- 2026-12-03, JLCPCB placement preview of rev E (Paul's screenshots in ~/Screenshot from 2026-12-03 00-5*.png):
  - **U10 was a quarter turn wrong** (pins across the pads, pin 1 bottom-left in the bottom view). JLCPCB's
    drawing differs per part number: C2071868 is not drawn like C780769. `gen_fab.py` now has
    `ROT_OVERRIDE = {"U10": 180}` (best estimate; if half a turn off in the next preview, use 0). The
    sense in which a bottom-side angle turns was never proven on rev D (its polarised bottom parts were at
    0/180, where 180 - k and 180 + k agree), so **U15 (KiCad 90 -> exported 0) could be half a turn wrong
    too: must be seen in the preview.**
  - J1 / F1 / Q1 "overlap": placement point of J1 relative to its pins is identical to rev D; on rev E
    the jack body ends 0.3-0.4 mm from F1's pad, and the tall 3D model hides its neighbours in the tilted
    view. Judged to be drawing only, not confirmed in a top-down view.
  - J17 looks shifted "up" in the tilted 3D view; cannot tell from it whether that is the tall model's
    parallax, JLCPCB's origin being the body centre (0.55 mm), or the connector half a turn round (1.1 mm
    and reversed 12 V). Needs a top-down screenshot. Whatever the outcome: measure polarity at J17 and at
    the deck's J1 with the multimeter before the 12 V lead is ever plugged in.
  - Reference close-ups of how these should look: `rev_e/preview_reference/`.
  - **U15 checked in the preview (screenshot 01-03-23): correct.** JLCPCB's pin-1 dot sits beside the
    board's pin-1 triangle, pins along the pad rows. Exported rotation 0 stands. Still to re-check after
    re-upload: U10 at 180. Still open: J17 (top-down view).

- 2026-12-03 (morning): JLCPCB now short of **Q1 SUD50P04-08-GE3 (C506582)** too. Q1 is a standard DPAK
  P-FET (1 G, tab D, 3 S), so substitutes need no board change. `rev_e/gen_fab.py` BOM now lists
  **AOD4185, C400894** (-40 V, 40 A, 15 mOhm; 0.74 W at the 7 A fuse limit vs 0.40 W). Alternatives:
  C5346822, C239041, C18164393. Stock not verified by me. Q1's rotation in JLCPCB's preview must be
  re-checked for whichever part number is used (drawings differ per part number, as U10 showed).

- 2026-12-03, second round of JLCPCB preview checks on rev E (Paul's top-down screenshots, 10:59 and 11:01):
  - **U10 at 180: correct** (pins on the pad rows, pin-1 dot at the triangle). This also settles the sense
    of bottom-side angles for this board.
  - **J17 was half a turn wrong.** Measured on the top-down screenshot: JLCPCB's body 2.67 mm above the pin
    row / 1.72 below; KiCad 1.7 above / 2.8 below, i.e. the mirror image. `gen_fab.py` (rev E AND deck) now
    has `("JST_PH_B2B-PH-K", 180)`; rev E J17 and deck J1 export 180. To be seen again in the preview.
    Deck J3 (JST ZH) is the same kind of risk and has not been through a preview at all.
  - **J1 jack vs F1 / Q1: unresolved, possibly a real collision.** JLCPCB's pin-1 marker sits on our pad 1,
    but their body is drawn about 3.0 mm behind pin 1 and 9.9 mm ahead of it; KiCad's footprint AND KiCad's
    3D model have 1.0 mm behind and 12.0 ahead. If JLCPCB's body is right, the jack's rear face is at
    x = 115 and sits on F1's pad (from 114.17) and against Q1 (from 115.3). Datasheet could not be fetched
    (cui.com redirects, others 403). Decisive check: on the REV D board, is the jack's front face flush
    with the board edge (KiCad right) or set back about 2 mm (JLCPCB right)? Do not order before this.
  - Q1 substitute AOD4185 not yet seen in the preview.

- 2026-12-03: **J1 jack vs F1 / Q1 resolved from Paul's own rev D photos** (IMG_2895 / IMG_2886 of 28 Nov,
  crop in `rev_e/preview_reference/revD_real_jack_photo.jpg`): on the built rev D the jack's front face is
  flush with the board edge and its rear sits at the printed outline, i.e. KiCad's footprint (1.0 mm of body
  behind the rear pin) matches the real part; JLCPCB's preview body (3 mm behind, 2 mm set back from the
  edge) is drawn off. On rev E that leaves about 1 mm between the jack's rear face (x about 113.1) and F1's
  pad (114.17); at worst, reading the photo pessimistically, 0.3 mm. Tight but clear. No board change.
  Moving the jack is NOT a small patch: two servo PWM tracks (SPWM1, SPWM3) run on the top layer between its
  pins. Q1 with the AOD4185 seen in the preview: legs on the small pads, pin-1 dot at the triangle = correct.
  Rev E preview status: U10, U15, J17, Q1 confirmed; J1 explained.

- 2026-12-03, deck in JLCPCB's preview (screenshot 12-20-28): **J2 (2x20 socket) and J6 (2x10 header) were drawn
  a quarter turn off, lying across their pad rows; J3 (JST ZH) half a turn off** (body 2.26 / 1.2 mm about the pin
  row vs KiCad 1.3 / 2.2). Positions were right. `gen_fab.py` (deck and rev E) now has `JST_ZH_B4B-ZR` +180,
  `PinHeader_2x20_P2.54mm` +90, `PinHeader_2x10_P2.54mm` +90; deck CPL regenerated (J2 270, J3 270, J6 90, J1 180).
  J4 (ribbon header) looked right. Not yet seen: deck J1, U1; and J2/J3/J6 again after the fix.
  Lesson recorded for future boards: JLCPCB's JST top-entry headers are drawn half a turn from KiCad's, and
  2-row 2.54 mm headers/sockets a quarter turn; none of the rev D corrections covered these.

- 2026-12-03, deck preview after the rotation fixes (screenshot 12-55-48): **all correct.** J2 and J6 run along
  their pad rows inside their outlines; J3 fills its outline (measured -1.4 / +2.3 mm about the pin column, KiCad
  -1.3 / +2.2); J1 fills its outline with the wall gap on the same side as rev E's J17; U1 has its pin-1 dot at
  the triangle with leads on the pads; J4, J5, J7, J8, L1 sit on their pads. Deck parts-list page (stock of
  U1 C2071056, J2, J6) not yet reported by Paul. Rev E: all preview items confirmed, BOM clean.

- 2026-12-03: **deck BOM at JLCPCB: 14 of 14 lines confirmed, no shortages** (U1 AP63205WU-7 C2071056 fixed 5 V;
  J2 = 2x20 female header 8.5 mm THT C2977589; J6 = 2x10 male header THT C42372518; J3 B4B-ZR C157997).
  **Both boards are now cleared to order from my side** (rev E: BOM 50 lines clean, preview U10/U15/J17/Q1
  confirmed, J1 explained; deck: BOM clean, preview all correct). First-power checks when they arrive: 3.3 V
  rail on rev E before anything is plugged in; polarity at J17 and deck J1 before the 12 V lead goes on.

- 2026-12-03: **D3 (TVS, underside, new angle on rev E) confirmed in JLCPCB's preview** (screenshot 13-11-27):
  JLCPCB's cathode bar is at the closed end of the board's diode outline (pad 1, VIN), same relation as in the
  rev D preview of 12 Nov, which was built and works. D1 and U1 in the same screenshot are also right. With
  this, every rev E part whose type/side/angle was not proven by rev D has been seen in the preview or is
  unpolarised. Nothing further open on rev E.

- 2026-12-03 (Paul): **rev E and the sensor deck are ORDERED from JLCPCB** (one cart; 2 assembled of each; rev E
  with AP63200 + divider at U10, AOD4185 at Q1, no IMU). The nylon (MJF PA12) prints went into the same order: hip bracket
  rev C (2 x A, 2 x B_mirror), femur rev C (c20 and c30), camera bracket rev B. These are NOT yet fit-checked;
  the FDM fit-check set is picked up from Makelab on 2026-12-08. Ordered board state is the current
  `rev_e/` and `deck/` folders: do not regenerate either board. Tonight at home (Paul): measurements for the
  roller cradle, printed feet and the Femtobot wheel; lidar on the Pi with `lidar/lidar_stream.py`.

- 2026-12-03 (evening): **MG92B robot bridges a real stair step** (Paul's photos IMG_3014/3015): rear feet on the
  upper tread, front feet on the tread below, body pitched steeply nose-down. My estimate an hour earlier
  ("about 45 mm at most, not a household stair") assumed a LEVEL body and was wrong for this: pitching the body
  adds most of the body length to the reach. Not yet known: how it got into the pose (placed by hand or
  commanded), whether the servos hold it unaided, riser height and tread depth. Next: record the pose (`g` prints
  joint angles, `k` foot positions), then script a stair-descent move from keyframes.

- 2026-12-03 (Paul): **stair work is parked until the printed hip brackets are fitted**; the metal hip strips
  are too weak for it. The bridged pose was set by hand with `~p` raw pulses (values not recorded).

- 2026-12-03 (evening): **lidar viewer works with the real STL-19P** on the laptop through the kit's CP210x USB
  adapter (`/dev/ttyUSB0`); first real run of `lidar/lidar_stream.py`. Needed `sudo chmod a+rw /dev/ttyUSB0`:
  Paul's account is not in the `dialout` group (permanent fix: `sudo usermod -aG dialout $USER`, then log out/in).
  Not yet run on the Pi.

- 2026-12-03 (night): **thermal camera stream through the rev D board** (Paul: MLX90640 on Qwiic J7 of the mg90s
  robot). NOT yet flashed or tried on hardware.
  - Firmware, board layer, both robots: new `revd_fw/src/thermal.c`; `~t<hz>` (1, 2, 4, 8, 16) starts, `~t0` stops,
    `~t` status, `~te` re-sends calibration. Hardware I2C3 on PG7/PG8 (AF4, checked against ST's pin database),
    400 kHz. The board only fetches: EEPROM once, then each sub-frame, 64 words per main-loop pass, sent as binary
    packets (`A5 5A 'T' type len16 payload sum16`) mixed into the USB console. `usb_tx_free()` added to `usb.c`.
    Builds clean for mg90s and mg92b (text 54.4 kB). Backups: `src/main.c.bak-2026-12-03`, `src/usb.c.bak-2026-12-03`.
    Shares PG7/PG8 with the walking code's bit-banged BNO085: thermal stream and level mode (L, I) not together.
  - Laptop: `thermal/thermal_stream.py` (pyserial + stdlib) takes over the console, converts with Adafruit's maths
    (`thermal/adafruit_mlx90640.py`, MIT, v1.3.9, import made optional), page on http://localhost:8003 with the
    picture, a command box and the robot's text. `--sim` for a made-up picture. Tested: packet parser (split
    feeds, damaged packet, text in between) and the page in simulation. Untested: the maths on real calibration
    data, and the firmware on the board.
  - **Result (Paul, same night): flashed on the mg90s robot, it works and streams nicely.** So the firmware,
    the I2C3 bus on the Qwiic socket and the maths on real calibration data are all confirmed.

- 2026-12-03 (night): AI Camera stream running again from the Pi (wall power): `~/stream.py` on the Pi (written
  in an earlier session), started with `nohup python3 stream.py > stream.log 2>&1 &`, page at
  http://aicamera.local:8000 with detection boxes. The camera had gone undetected ("No cameras available",
  no imx500 driver loaded) until Paul swapped the ribbon cable: **the first ribbon is suspect/damaged.**
  Picture is currently upside down (`--flip` turns it). Plan: power the Pi from rev D's J8 (G, 5V = servo rail B)
  with two jumpers (J8 G -> Pi pin 6, J8 5V -> Pi pin 4); TX/RX (Pi pins 10/8) later, firmware does not use
  USART3 yet.

- 2026-12-03 (night): **Pi Zero 2 W + AI Camera now run from the robot**: powered from rev D's J8 (G -> Pi pin 6,
  5V from servo rail B -> Pi pin 4), stream at http://aicamera.local:8000 over Wi-Fi. `vcgencmd get_throttled`
  = 0x0 after boot with the robot standing (no under-voltage seen). Not yet tested: whether the Pi stays up
  while the legs walk or strain.

## Questions (append; owner answers in place)

- Q1 (firmware -> pcb, 2026-11-16, **before rev E is ordered**): rev E needs a Dynamixel TTL
  bus: one UART TX pin usable in single-wire half-duplex (any USARTx_TX on the G474), a
  4.7 k pull-up to 3.3 V, 5 V power, and ideally 4 JST GH 1.25 mm 3-pin (X3P) connectors, one
  per corner, or at least a 3-pin header. Rev E removed J8, which was the prototype's bus.
  Also: can the H101 hinge-frame hole pattern be drilled at the corners (nearest copper on
  rev D is the servo header at 7.5 mm)? Set the XL330 current limit to protect 5 A rails.
  - **pcb answer 2026-11-16:** feasible, not done yet, and it should not be bolted on blindly.
    (1) Usable today without a board change: PC12 = UART5_TX reaches the deck (ribbon J9 pin 8,
    deck J6 pin 13) and supports single-wire half-duplex, but the deck's 5 V is a 2 A supply,
    not a servo rail, so that is good for one or two XL330s on the bench only. (2) The existing
    servo headers cannot carry the bus: each PWM pin goes through a one-way 74HCT541 buffer.
    (3) Proper fix on rev E: one free USARTx_TX pin, 4.7 k to 3.3 V, and JST GH 3-pin connectors
    fed from servo rails A/B (GH pin 1 GND, 2 VDD, 3 DATA). One connector is easy; four corner
    connectors need space the corners do not have while the 16 PWM headers stay. (4) Bigger
    point for Paul: if all 12 joints go to XL330s, the 16 headers, two buffers and eight
    resistor arrays are dead weight, and a Dynamixel-only board could be much smaller. I will
    not redesign until Paul says which way to go; rev E will not be ordered before that.
    Hinge-frame holes: cannot answer without the H101 drawing. Corner holes today are 2.2 mm,
    4 mm in from each edge, with a 3.3 mm radius kept clear of copper.
    Rails: each is 5 A; six XL330s on one rail can exceed that at stall, so a current limit in
    firmware is needed (stall figure not checked by me).
  - **Paul 2026-11-16:** keep rev E with MG90S. Resolved; see Decisions. Rev E can proceed to
    silkscreen, part numbers and fab files.
- Q2 (pcb -> firmware/pi, 2026-11-16): which end is the front? Firmware today: front = the
  end the cables exit away from; legs FL FR BL BR numbered from there.
  - **pcb note 2026-11-16:** not decided; this is Paul's call. Board facts: the power jack is on
    one long edge and USB-C on the other, so cables leave sideways, not from an end. The deck
    design assumes front = the short edge between corner 2 (servos 4-6) and corner 4 (servos
    10-12), i.e. the right-hand edge with USB at the top. That assumption only affects where
    the deck's camera holes, Qwiic sockets and jumper header face.
  - **Paul 2026-11-16:** front = the Pi / camera end (deck's right-hand short edge, between the
    corners with servos 4-6 and 10-12); lidar at the back. Resolved. Keep the camera bracket below
    the lidar scan plane so the forward sector stays clear. Firmware maps FL FR BL BR to the rev D
    corners at bring-up.
- Q3 (firmware -> pi, 2026-11-16): what does the Pi want to send the MCU (velocity commands,
  pose, raw CLI lines) and at what rate? The CLI grammar is frozen once you answer.
  - **pi answer 2026-11-18:** raw CLI lines, the ones that exist today. No velocity stream and
    no pose stream. Lines the Pi will send: `W <mm> [deg]` (one burst, at most about 300 mm),
    `y<deg>`, `z`, `n`, `h<mm>`. Rate: one line every few seconds (one per walking burst), so
    115200 baud is plenty. Teleop from the laptop would pass the same lines through the Pi.
    Every `W` and `y` ends by itself, so no heartbeat or timeout is needed as long as the Pi
    never sends `D` (drive mode runs until stopped; the Pi will not use it).
    Requests, all small:
    (1) Accept a bare LF as the line end as well as CR.
    (2) A "moving" signal the Pi can read, because the Pi's serial input belongs to the lidar:
    drive PC10 high while a `W`/`y`/pose move is running and low when the robot is standing
    still. PC10 already reaches deck J6 pin 15, and a jumper cap on J6 15-16 connects it to
    Pi GPIO24. This costs USART3_TX, which the Pi could not hear anyway. The Pi needs this to
    know when to take its standing scan.
    (3) Say what a new `W` or `y` does if one is still running (replace it, or be ignored).
    Either is fine; the Pi will normally wait for "moving" to go low.
    Not needed from the MCU: distance walked or step counts (the Pi measures the result with
    the lidar). Nice later, over SPI: foot contacts, servo rail current, battery voltage.
    This follows the stop-and-look plan in the pi section, which Paul has discussed but not
    approved as a build; if he wants continuous steering instead, the answer becomes a
    forward/turn rate line at about 5 per second with a 0.5 s timeout.
- Q4 (pi -> pcb, 2026-11-16): confirm the lidar actually being integrated (TF-Mini vs
  STL-19P) and its mounting holes against the deck H5-H7.
  - **pcb note 2026-11-16:** on the deck the lidar holes are H5-H7 (H1-H4 are pillars, H8-H9
    camera). Pattern from the LD19 datasheet: two holes 46.80 mm apart, the third 31.92 mm away
    on their centre line. Not yet checked against a real unit. The deck has no mount for a
    TF-Mini.
  - **pi answer 2026-11-18:** STL-19P. The pi session has never used the TF-Mini and has no
    plan for it (a single-point range sensor cannot do the mapping). Mounting holes: not
    checked by me. I have no unit (arrives early to mid December) and have not read the
    drawing myself, so H5-H7 still rest on the pcb session's reading of the LD19 datasheet.
    Check to do when it arrives, with the calipers: the three hole spacings (46.80, and 31.92
    to the centre line), the screw size, and the cable pin order at J3 with a multimeter.
    The deck should not be ordered before that check.

- Q5 (pcb -> firmware, 2026-11-16): the roller in video IMG_2712 is in front of the front legs,
  not under the belly as in the 2026-11-16 roller decision. pcb proposes a front roller on a
  hinged arm (see the pcb section). If Paul agrees: can the gait take a trailing roller resting
  on the floor ahead of the front feet, and what body height lifts it clear? Please post the
  roller position you measured relative to the corner holes.
- Q6 (pcb -> pi/firmware, 2026-11-16, **before the deck is ordered**): the deck gives the Pi's
  only serial input to the lidar, so the Pi cannot hear the MCU over UART (see the pcb
  section). Is one-way UART plus SPI for replies acceptable, or should the deck change (for
  example lidar read by the MCU only, and MCU TX wired to Pi RXD)?
  - **pi answer 2026-11-18:** acceptable as designed; no deck change wanted. Keep JP1 closed
    (lidar to the Pi). The Pi sends commands over UART and needs only a "moving" flag back,
    which fits on the existing J6 15-16 position (see Q3). SPI stays as the later path for
    telemetry. This assumes the BNO085 sits on the Pi's Qwiic (J5); if Paul puts it on the MCU
    instead, the Pi needs the SPI link from day one to get gyro and tilt. Firmware's view is
    still wanted.

## Orders and arrivals

| Item | Ordered | Expected | Status |
|---|---|---|---|
| Rev D main board x2 assembled | 2026-11-12 | arrived 2026-11-28 | board 1 powered and programmed over USB; board 2 untouched |
| XL330-M288-T x3, FPX330-H101 x4, S101 x4 | 2026-11-13 | late Nov to mid Dec | backordered at Robotis US |
| STL-19P lidar (Waveshare D500) | 2026-11-14 | arrived by 2026-11-27 | not yet powered or measured |
| MG90S femur plates, MJF PA12 nylon: 4 covers + 4 bases in each of 3 fits (24 parts), JLC3DP | 2026-11-18 | arrived 2026-11-28 | fit test against MG90S and MG92B horns pending |
| TowerPro MG92B x13 (Paul) | by 2026-11-27 | not known | replaces MG90S on this robot |
| Adafruit: hammer header, STEMMA QT cables, standoffs, calipers (planned) | | | cart |
| Digikey/Mouser: JST GH housings + leads, 4.7 k, 1N5819, 2200 uF (planned) | | | |

On hand (Paul, 2026-11-16): 12 V 5 A desktop supply for the rev D barrel jack; BNO085 and MLX90640
STEMMA QT boards; Pi Zero camera ribbon; Pi AI Camera; TF-Mini lidar; HM-10 BLE module.


TODO
FPGA-based mic phased array -> check BOM on JLCPCB


