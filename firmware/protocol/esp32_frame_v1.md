# ESP32 → Pi 4 UART Telemetry Frame Protocol (v1, Simple / No CRC)

> **Shared contract:** Keep this document in sync with `config/sensor_params.yaml` (`sensors.esp32_bridge.frame`) and `ros2_ws/src/amr_hardware/amr_hardware/esp32_bridge.py`.

## Link Settings (from `config/sensor_params.yaml`)
- **Transport:** UART / USB-serial (`/dev/ttyUSB0` or `/dev/serial0`)
- **Baud rate:** `115200` (8N1)
- **Endianness:** Little-endian (`little_endian: true`)

---

## Binary Frame Layout (`format: binary`)

```
+--------+--------+---------+-------------+--------------------+
| 0xAA   | 0x55   | version | payload_len | payload (N bytes)  |
| (u8)   | (u8)   | (u8)    | (u8)        | packed fields      |
+--------+--------+---------+-------------+--------------------+
|<--- header --->|
```

- **`header`**: 2 bytes (`0xAA`, `0x55`). Used by the receiver to sync on stream start or after noise.
- **`version`**: `uint8`, currently `1`.
- **`payload_len`**: `uint8`, exact byte length of `payload` (currently `38` bytes for the v1 fields below).
- **`payload`**: packed C struct (`__attribute__((packed))`) matching `sensors.esp32_bridge.frame.fields` in order.

### v1 Payload Fields (`38` bytes total)

| Offset | Field Name | Type | Size (B) | Unit |
|---:|---|---|---:|---|
| 0 | `imu.ax` | `float32` | 4 | m/s² |
| 4 | `imu.ay` | `float32` | 4 | m/s² |
| 8 | `imu.az` | `float32` | 4 | m/s² |
| 12 | `imu.gx` | `float32` | 4 | rad/s |
| 16 | `imu.gy` | `float32` | 4 | rad/s |
| 20 | `imu.gz` | `float32` | 4 | rad/s |
| 24 | `range.distance_m` | `float32` | 4 | m |
| 28 | `encoders.left_ticks` | `int32` | 4 | ticks |
| 32 | `encoders.right_ticks` | `int32` | 4 | ticks |
| 36 | `encoders.dt_ms` | `uint16` | 2 | ms |

---

## ASCII CSV Mode (`format: ascii_csv`)

For quick bench debugging, set `format: ascii_csv` in `config/sensor_params.yaml`. Each line is newline-terminated (`\n`) with comma-separated values in the exact order of `fields`:

```text
0.01,-0.02,9.81,0.0,0.0,0.05,1.25,1024,1020,20
```

## Updating the Frame Later
To reorder, add, or change field types:
1. Update the packed struct in ESP32 firmware.
2. Update `sensors.esp32_bridge.frame.fields` (and bump `version` if breaking) in `config/sensor_params.yaml`.
3. Update the table above. No Python driver rewrite is needed as long as field names in `sensors.<sensor>.fields` still match.
