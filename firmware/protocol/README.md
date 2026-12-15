# firmware/protocol/ — ESP32 <-> ROS2 host

Serial protocol between the ESP32 (sensors/MCU) and the ROS2 host (`ros2_ws/src/amr_hardware`).
This is a **shared contract** — keep it in sync with:
- `config/sensor_params.yaml` (`sensors.esp32_bridge.frame`)
- `ros2_ws/src/amr_hardware/amr_hardware/serial_link.py`

## Transport (placeholder)
- Link: UART (USB-serial or Pi4 UART) — confirm port/baud in `config/sensor_params.yaml`.
- Default: `115200` baud, 8N1, timeout 100 ms.

## Frame (default, config-driven)
The driver decodes frames using the schema in `config/sensor_params.yaml`. Change the schema there
(and update this doc) when the ESP32 payload changes.

Binary frame layout (default):
```
[0xAA][0x55][version:u8][payload_len:u8][payload...][crc16_modbus_le:u16]
```

- `version`: frame format version (default `1`).
- `payload_len`: number of payload bytes (must match schema).
- `checksum`: CRC-16/Modbus over bytes from header through end of payload (little-endian on wire).

Default payload (little-endian), in order:

| Field | Type | Unit | Notes |
|---|---|---:|---|
| `imu.ax` | float32 | m/s^2 | linear accel X |
| `imu.ay` | float32 | m/s^2 | linear accel Y |
| `imu.az` | float32 | m/s^2 | linear accel Z |
| `imu.gx` | float32 | rad/s | angular vel X |
| `imu.gy` | float32 | rad/s | angular vel Y |
| `imu.gz` | float32 | rad/s | angular vel Z |
| `range.distance_m` | float32 | m | ultrasonic range |
| `encoders.left_ticks` | int32 | ticks | cumulative left wheel ticks |
| `encoders.right_ticks` | int32 | ticks | cumulative right wheel ticks |
| `encoders.dt_ms` | uint16 | ms | sample period (optional if schema changed) |

## Notes
- If the ESP32 firmware uses different units/order/types, update `config/sensor_params.yaml` frame schema and this table together.
- Command messages (motor setpoint/e-stop) are a separate contract (future) — document here when added.
