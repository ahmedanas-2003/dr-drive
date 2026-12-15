"""Range driver node (ultrasonic): consumes ESP32 packets and publishes sensor_msgs/Range."""

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Range
from std_msgs.msg import String

from .config_loader import load_sensor_params, require_key


class RangeDriverNode(Node):
    """Subscribes to /hw/esp32/packet and publishes /range (sensor_msgs/Range)."""

    def __init__(self):
        super().__init__('range_driver')

        self.declare_parameter('config_dir', '')
        config_dir = str(self.get_parameter('config_dir').value) or None

        sensors_cfg = load_sensor_params(config_dir)
        cfg = require_key(sensors_cfg, 'ultrasonic', 'sensor_params.yaml:sensors')

        topic = str(require_key(cfg, 'topic', 'sensors.ultrasonic'))
        packet_topic = str(require_key(cfg, 'packet_topic', 'sensors.ultrasonic'))
        self.frame_id = str(require_key(cfg, 'frame_id', 'sensors.ultrasonic'))
        self.min_range = float(require_key(cfg, 'min_range', 'sensors.ultrasonic'))
        self.max_range = float(require_key(cfg, 'max_range', 'sensors.ultrasonic'))
        self.field_of_view = float(require_key(cfg, 'field_of_view', 'sensors.ultrasonic'))

        fields_cfg = require_key(cfg, 'fields', 'sensors.ultrasonic')
        self.f_distance = str(require_key(fields_cfg, 'distance_m', 'sensors.ultrasonic.fields'))

        self.range_pub = self.create_publisher(Range, topic, 20)
        self.packet_sub = self.create_subscription(String, packet_topic, self._on_packet, 20)

        self.get_logger().info(
            f'range_driver started (packet={packet_topic}, topic={topic}, '
            f'frame_id={self.frame_id}, range=[{self.min_range}, {self.max_range}] m)'
        )

    def _on_packet(self, msg: String) -> None:
        try:
            packet = json.loads(msg.data)
            fields = packet['fields']
        except (ValueError, KeyError, TypeError):
            return

        if self.f_distance not in fields:
            return

        distance = float(fields[self.f_distance])
        if math.isnan(distance):
            return
        if distance < self.min_range:
            distance = float('-inf')
        elif distance > self.max_range:
            distance = float('inf')

        range_msg = Range()
        stamp_ns = packet.get('stamp_ns')
        if isinstance(stamp_ns, int) and stamp_ns > 0:
            range_msg.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
        else:
            range_msg.header.stamp = self.get_clock().now().to_msg()
        range_msg.header.frame_id = self.frame_id
        range_msg.radiation_type = Range.ULTRASOUND
        range_msg.field_of_view = self.field_of_view
        range_msg.min_range = self.min_range
        range_msg.max_range = self.max_range
        range_msg.range = distance

        self.range_pub.publish(range_msg)


def main(args=None):
    rclpy.init(args=args)
    node = RangeDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
