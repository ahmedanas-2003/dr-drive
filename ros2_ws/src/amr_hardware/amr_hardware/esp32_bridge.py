"""Single-owner ESP32 UART bridge node (config-driven frame parser, no CRC).

Owns the serial port to the ESP32, parses config-defined binary or ASCII CSV
frames from config/sensor_params.yaml, and publishes decoded packets as JSON on
raw_topic (/hw/esp32/packet).
"""

from dataclasses import dataclass
import json
import struct
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .config_loader import load_sensor_params, require_key


TYPE_FORMATS: Dict[str, Tuple[str, type]] = {
    'int8': ('b', int),
    'uint8': ('B', int),
    'int16': ('h', int),
    'uint16': ('H', int),
    'int32': ('i', int),
    'uint32': ('I', int),
    'float32': ('f', float),
    'float64': ('d', float),
}


@dataclass(frozen=True)
class FieldSpec:
    """Single field entry in sensors.esp32_bridge.frame.fields."""

    name: str
    field_type: str
    unit: str = ''
    optional: bool = False


class FrameSchema:
    """Compiled representation of sensors.esp32_bridge.frame (no CRC)."""

    def __init__(
        self,
        frame_format: str,
        version: int,
        little_endian: bool,
        header: bytes,
        fields: List[FieldSpec],
    ):
        if frame_format not in ('binary', 'ascii_csv'):
            raise ValueError(
                f"Unsupported frame format '{frame_format}' (expected binary | ascii_csv)"
            )
        if frame_format == 'binary' and not header:
            raise ValueError('Binary frame format requires non-empty header bytes')
        if not fields:
            raise ValueError('Frame schema requires at least one field')

        self.frame_format = frame_format
        self.version = int(version)
        self.little_endian = bool(little_endian)
        self.header = bytes(header)
        self.fields = fields

        endian_prefix = '<' if self.little_endian else '>'
        fmt_chars = []
        for field in self.fields:
            if field.field_type not in TYPE_FORMATS:
                raise ValueError(
                    f"Unsupported field type '{field.field_type}' for field '{field.name}'"
                )
            fmt_chars.append(TYPE_FORMATS[field.field_type][0])

        self.payload_struct = struct.Struct(endian_prefix + ''.join(fmt_chars))
        self.payload_size = self.payload_struct.size

    @classmethod
    def from_config(cls, cfg: Dict[str, Any]) -> 'FrameSchema':
        """Build a FrameSchema from sensors.esp32_bridge.frame in sensor_params.yaml."""
        for key in ('format', 'version', 'little_endian', 'header', 'fields'):
            if key not in cfg:
                raise KeyError(f"Missing required key '{key}' in esp32_bridge.frame config")

        raw_header = cfg['header']
        if not isinstance(raw_header, list):
            raise ValueError('esp32_bridge.frame.header must be a list of byte integers')
        header_bytes = bytes(int(b) & 0xFF for b in raw_header)

        fields = [
            FieldSpec(
                name=str(entry['name']),
                field_type=str(entry['type']),
                unit=str(entry.get('unit', '')),
                optional=bool(entry.get('optional', False)),
            )
            for entry in cfg['fields']
        ]

        return cls(
            frame_format=str(cfg['format']),
            version=int(cfg['version']),
            little_endian=bool(cfg['little_endian']),
            header=header_bytes,
            fields=fields,
        )

    def encode_frame(self, values: Dict[str, Any]) -> bytes:
        """Encode a dict of field values into a wire frame (binary or ascii_csv)."""
        ordered_vals = []
        for field in self.fields:
            if field.name not in values:
                raise KeyError(f"Missing value for field '{field.name}'")
            py_type = TYPE_FORMATS[field.field_type][1]
            ordered_vals.append(py_type(values[field.name]))

        if self.frame_format == 'ascii_csv':
            return (','.join(str(v) for v in ordered_vals) + '\n').encode('ascii')

        payload = self.payload_struct.pack(*ordered_vals)
        return self.header + bytes([self.version & 0xFF, len(payload) & 0xFF]) + payload


class FrameParser:
    """Streaming parser for [header][version:u8][payload_len:u8][payload...] or ASCII CSV."""

    def __init__(self, schema: FrameSchema):
        self.schema = schema
        self._buf = bytearray()
        self.rx_ok = 0
        self.rx_bad_version = 0
        self.rx_bad_length = 0

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, chunk: bytes) -> List[Dict[str, Any]]:
        if not chunk:
            return []
        self._buf.extend(chunk)
        if self.schema.frame_format == 'ascii_csv':
            return self._parse_ascii_csv()
        return self._parse_binary()

    def _parse_ascii_csv(self) -> List[Dict[str, Any]]:
        decoded: List[Dict[str, Any]] = []
        while b'\n' in self._buf:
            idx = self._buf.index(b'\n')
            raw_line = bytes(self._buf[:idx]).strip()
            del self._buf[: idx + 1]
            if not raw_line:
                continue
            try:
                parts = raw_line.decode('ascii').split(',')
            except UnicodeDecodeError:
                self.rx_bad_length += 1
                continue
            if len(parts) != len(self.schema.fields):
                self.rx_bad_length += 1
                continue
            try:
                record = {
                    field.name: TYPE_FORMATS[field.field_type][1](token.strip())
                    for field, token in zip(self.schema.fields, parts)
                }
            except ValueError:
                self.rx_bad_length += 1
                continue
            self.rx_ok += 1
            decoded.append(record)
        return decoded

    def _parse_binary(self) -> List[Dict[str, Any]]:
        decoded: List[Dict[str, Any]] = []
        header = self.schema.header
        hdr_len = len(header)

        while True:
            start = self._buf.find(header)
            if start == -1:
                if len(self._buf) >= hdr_len:
                    del self._buf[: len(self._buf) - (hdr_len - 1)]
                break
            if start > 0:
                del self._buf[:start]

            if len(self._buf) < hdr_len + 2:
                break

            version = self._buf[hdr_len]
            payload_len = self._buf[hdr_len + 1]

            if version != self.schema.version:
                self.rx_bad_version += 1
                del self._buf[:1]
                continue

            if payload_len != self.schema.payload_size:
                self.rx_bad_length += 1
                del self._buf[:1]
                continue

            total_len = hdr_len + 2 + payload_len
            if len(self._buf) < total_len:
                break

            payload = bytes(self._buf[hdr_len + 2 : total_len])
            values = self.schema.payload_struct.unpack(payload)
            del self._buf[:total_len]

            self.rx_ok += 1
            decoded.append(
                {field.name: val for field, val in zip(self.schema.fields, values)}
            )

        return decoded


class Esp32BridgeNode(Node):
    """Owns the ESP32 UART port and publishes decoded packets as JSON on /hw/esp32/packet."""

    def __init__(self):
        super().__init__('esp32_bridge')

        self.declare_parameter('config_dir', '')
        config_dir = str(self.get_parameter('config_dir').value) or None

        sensors_cfg = load_sensor_params(config_dir)
        cfg = require_key(sensors_cfg, 'esp32_bridge', 'sensor_params.yaml:sensors')

        self.port = str(require_key(cfg, 'port', 'sensors.esp32_bridge'))
        self.baud_rate = int(require_key(cfg, 'baud_rate', 'sensors.esp32_bridge'))
        self.timeout_s = float(require_key(cfg, 'timeout_ms', 'sensors.esp32_bridge')) / 1000.0
        self.reconnect_interval_s = float(
            require_key(cfg, 'reconnect_interval_s', 'sensors.esp32_bridge')
        )
        raw_topic = str(require_key(cfg, 'raw_topic', 'sensors.esp32_bridge'))
        frame_cfg = require_key(cfg, 'frame', 'sensors.esp32_bridge')

        self.schema = FrameSchema.from_config(frame_cfg)
        self.parser = FrameParser(self.schema)

        self._serial: Optional[Any] = None
        self._last_open_attempt = 0.0
        self._was_open = False
        self._seq = 0

        self.packet_pub = self.create_publisher(String, raw_topic, 20)
        self._poll_timer = self.create_timer(0.005, self._poll_uart)

        self.get_logger().info(
            f'esp32_bridge started (port={self.port}, baud={self.baud_rate}, '
            f'format={self.schema.frame_format}, topic={raw_topic})'
        )

    def _is_open(self) -> bool:
        return self._serial is not None and bool(getattr(self._serial, 'is_open', False))

    def _open_serial(self) -> bool:
        if self._is_open():
            return True
        now = time.monotonic()
        if now - self._last_open_attempt < self.reconnect_interval_s:
            return False
        self._last_open_attempt = now

        try:
            import serial  # Lazy import so tests work without pyserial installed
        except ImportError as exc:
            raise RuntimeError(
                'pyserial is required for esp32_bridge. Install with: sudo apt install python3-serial'
            ) from exc

        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baud_rate,
                timeout=self.timeout_s,
            )
            self.parser.reset()
            return True
        except serial.SerialException:
            self._serial = None
            return False

    def _close_serial(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

    def _poll_uart(self) -> None:
        if not self._is_open():
            if not self._open_serial():
                if self._was_open:
                    self._was_open = False
                    self.get_logger().warn(
                        f'Lost ESP32 serial connection on {self.port}; retrying every '
                        f'{self.reconnect_interval_s:.1f}s'
                    )
                return

        if not self._was_open:
            self._was_open = True
            self.get_logger().info(f'Connected to ESP32 on {self.port}')

        try:
            waiting = getattr(self._serial, 'in_waiting', 0)
            chunk = self._serial.read(waiting if waiting > 0 else 1)
        except Exception:
            self._close_serial()
            return

        if not chunk:
            return

        for fields in self.parser.feed(chunk):
            self._seq += 1
            payload = {
                'stamp_ns': self.get_clock().now().nanoseconds,
                'seq': self._seq,
                'fields': fields,
            }
            msg = String()
            msg.data = json.dumps(payload, separators=(',', ':'))
            self.packet_pub.publish(msg)

    def destroy_node(self):
        self._close_serial()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
