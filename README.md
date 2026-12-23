# Aurora

Aurora is a 24 V white LED strip driver used in my living room.

## Overview

- Operated by an off-the-shelf IR controller
- Equipped with an ESP32 module
- MOSFET switch with a passive LC filter to reduce flicker
- Current measurement circuit
- ESP32 firmware project included

## Repository contents

- `aurora_hw/` — KiCad hardware design (schematic, PCB, PDF, manufacturing outputs)
- `main/` — ESP32 firmware source (ESP-IDF project)
- `CMakeLists.txt`, `sdkconfig` — ESP-IDF project configuration

## Known issues

- **Power supply hardware bug:** the AMS1117-5.0 LDO cannot tolerate 24 V input and should be replaced with a suitable alternative. An optional miniature 5 V buck converter can be soldered on the board instead.
- **Firmware/PWM:** the firmware uses a poorly chosen PWM frequency of 19.5 kHz, which may interfere with 38 kHz IR remote modulation.

## Photos

![Aurora](photos/PXL_20260702_165133420.MP.webp)
![Aurora](photos/PXL_20260702_165148073.MP.webp)
