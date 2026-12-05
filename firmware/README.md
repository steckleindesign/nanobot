# Firmware

## `revd_fw/`: rev D main board (STM32G474QBT6)

One board, two robots. The board layer (`src/main.c`, `src/usb.c`, `src/thermal.c`, `src/dxl.c`) is shared; the walking code
is one file per robot:

| Build | Walking code | Robot |
|---|---|---|
| `make ROBOT=mg90s` | `src/app_mg90s.c` | Original robot: MG90S servos, horn-to-horn legs |
| `make ROBOT=mg92b` | `src/app.c` | Newer build: MG92B servos, printed knee links |

`ROBOT` has no default on purpose: the wrong build drives the legs to the other robot's angles.

### Building

Needs `arm-none-eabi-gcc` and `dfu-util`. The Makefile looks for the compiler that ships with STM32CubeIDE under
`/opt/st/stm32cubeide_*/`; edit `TOOLS` at the top of the Makefile if yours is elsewhere. The ST libraries in
`vendor/` are git submodules (`git submodule update --init`). The Arm CMSIS core headers are taken from
`../nbfirmware/Drivers/CMSIS/Include`.

    make ROBOT=mg90s           # build
    make ROBOT=mg90s update    # build and flash over USB; the running firmware reboots itself into the bootloader
    make ROBOT=mg90s flash     # build and flash after holding BOOT and pressing RST

### Using it

The board appears as a USB serial port (`screen /dev/ttyACM0`). Lines starting with `~` go to the board layer,
everything else to the walking code.

| Command | Does |
|---|---|
| `?` / `~?` | List the walking commands / the board commands |
| `~id` | Say which robot this firmware was built for |
| `n` | Stand at the walking stance |
| `w7 2` | Walk forward (gait 7, 2 cycles) |
| `h <height> [out]` | Body height and how far out the feet stand, mm |
| `r<mm>`, `u<mm>`, `v<ms>` | Stride, step lift, step time |
| `~on` / `~off` | Servos on / limp |
| `~v` | Input voltage and current |
| `~p<n> <us>` | Raw pulse on header n; bypasses the walking code's joint limits |
| `~t<hz>` / `~t0` | Stream an MLX90640 thermal camera on the Qwiic socket / stop |
| `~x ...` | Dynamixel bus servos (Protocol 2.0) on the 4-pin serial header; `~x` alone lists the commands. Not yet tested against a servo. |
| `~dfu` | Reboot into the USB bootloader |

Servo headers on both robots: back-left 1-2-3, front-left 4-5-6, back-right 7-8-9, front-right 10-11-12
(hip, knee, foot in each group).

### Simulator

`make -C sim` builds `sim` (mg92b) and `sim_mg90s`: the walking code compiled for the desktop, which runs console
commands and reports joint ranges and static balance margin.

    ./sim/sim "h30 75" u30 r60 "w7 2"

### Thermal camera stream

`~t4` makes the board read the camera's raw sub-frames over I2C3 and send them up the USB console as binary
packets (format in `src/thermal.c`). The temperature maths runs on the laptop. The stream shares two pins with
the bit-banged BNO085 used by level mode (`L`, `I`), so the two cannot run together.

## `nbfirmware/`: Nucleo-32 F303K8

The earlier firmware, an STM32CubeIDE project, kept as the ancestor of the walking code. `revd_fw/port_app.py`
and `port_mg90s.py` record how the two walking files were derived from it.

## `revd_bringup/`

A bare-metal blink used to check rev D's power, clock and USB bootloader at first power-up.
