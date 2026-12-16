# firmware/ — embedded code

**Owner:** Hardware integration. Code for the microcontroller (e.g. ESP32/Arduino/Teensy) that drives motors and reads
sensors at the low level.

## Contents
| Path | Purpose |
|---|---|
| `src/` | firmware source |
| `include/` | headers |
| `protocol/` | serial/wireless protocol between MCU and the ROS2 host |

## Protocol contract
Document the command/telemetry packet format in `protocol/` and keep it in sync with
`ros2_ws/src/amr_hardware` (motor driver / encoder driver).

## Build & Flash (PlatformIO)
```bash
cd firmware
pio run                  # compile
pio run -t upload        # flash ESP32 over USB
pio device monitor -b 115200
```

## Notes
- Pin assignments and UART/sensor settings live in `include/config.h`; binary frame structs live in `include/protocol.h`.
- Wireless only if using external processing — no cables during runs.
