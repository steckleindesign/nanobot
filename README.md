# nanobot

A small 12-servo quadruped robot, built around a custom STM32G474 main board, for two jobs: inspecting
tight spaces (thermal camera, AI camera, lidar) and picking up litter with a sticky pad under its belly.

This repository is being published in stages. **So far it contains the firmware only.** The board designs,
printed parts and laptop-side tools will follow.

## Layout

| Folder | Contents | Published |
|---|---|---|
| `firmware/revd_fw/` | Current firmware for the rev D main board (STM32G474): USB console, 16 servo outputs, walking gaits, thermal-camera streaming | yes |
| `firmware/nbfirmware/` | The earlier Nucleo-32 (STM32F303) firmware that the walking code was ported from; also supplies the CMSIS core headers used by `revd_fw` | yes |
| `firmware/revd_bringup/` | Minimal blink program used for the first power-up of rev D | yes |
| `hardware/` | KiCad boards (rev D, rev E, sensor deck), generated from Python | not yet |
| `mech/` | 3D-printed parts (CadQuery) | not yet |
| `tools/` | Laptop viewers for the lidar and the thermal camera | not yet |
| `docs/` | Plan and notes | not yet |

## Getting the code

The ST libraries are git submodules:

    git clone --recursive https://github.com/steckleindesign/nanobot.git

See `firmware/README.md` for building and flashing.

## Licence

No licence has been chosen yet for the original code in this repository. Third-party code keeps its own
licence: the ST HAL, CMSIS device and USB device libraries (submodules, and `firmware/nbfirmware/Drivers/`),
and Arm CMSIS.
