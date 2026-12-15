"""IMU driver node: consumes decoded ESP32 packets and publishes sensor_msgs/Imu."""

import json

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from .config_loader import load_sensor_params, require_key


class ImuDriverNode(Node):
    """Subscribes to /hw/esp32/packet and publishes /imu/data (sensor_msgs/Imu)."""

    def __init__(self):
        super().__init__('imu_driver')

        self.declare_parameter('config_dir', '')
        config_dir = str(self.get_parameter('config_dir').value) or None

        sensors_cfg = load_sensor_params(config_dir)
        cfg = require_key(sensors_cfg, 'imu', 'sensor_params.yaml:sensors')

        topic = str(require_key(cfg, 'topic', 'sensors.imu'))
        packet_topic = str(require_key(cfg, 'packet_topic', 'sensors.imu'))
        self.frame_id = str(require_key(cfg, 'frame_id', 'sensors.imu'))
        fields_cfg = require_key(cfg, 'fields', 'sensors.imu')

        self.f_ax = str(require_key(fields_cfg, 'ax', 'sensors.imu.fields'))
        self.f_ay = str(require_key(fields_cfg, 'ay', 'sensors.imu.fields'))
        self.f_az = str(require_key(fields_cfg, 'az', 'sensors.imu.fields'))
        self.f_gx = str(require_key(fields_cfg, 'gx', 'sensors.imu.fields'))
        self.f_gy = str(require_key(fields_cfg, 'gy', 'sensors.imu.fields'))
        self.f_gz = str(require_key(fields_cfg, 'gz', 'sensors.imu.fields'))

        self.orientation_cov = [
            float(x) for x in require_key(cfg, 'orientation_covariance', 'sensors.imu')
        ]
        self.angular_vel_cov = [
            float(x) for x in require_key(cfg, 'angular_velocity_covariance', 'sensors.imu')
        ]
        self.linear_accel_cov = [
            float(x) for x in require_key(cfg, 'linear_acceleration_covariance', 'sensors.imu')
        ]

        for name, cov in (
            ('orientation_covariance', self.orientation_cov),
            ('angular_velocity_covariance', self.angular_vel_cov),
            ('linear_acceleration_covariance', self.linear_accel_cov),
        ):
            if len(cov) != 9:
                raise ValueError(f'sensors.imu.{name} must have 9 elements (3x3 row-major)')

        self.imu_pub = self.create_publisher(Imu, topic, 20)
        self.packet_sub = self.create_subscription(String, packet_topic, self._on_packet, 20)

        self.get_logger().info(
            f'imu_driver started (packet={packet_topic}, topic={topic}, frame_id={self.frame_id})'
        )

    def _on_packet(self, msg: String) -> None:
        try:
            packet = json.loads(msg.data)
            fields = packet['fields']
        except (ValueError, KeyError, TypeError):
            return

        required = (self.f_ax, self.f_ay, self.f_az, self.f_gx, self.f_gy, self.f_gz)
        if not all(k in fields for k in required):
            return

        imu_msg = Imu()
        stamp_ns = packet.get('stamp_ns')
        if isinstance(stamp_ns, int) and stamp_ns > 0:
            imu_msg.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
        else:
            imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = self.frame_id

        imu_msg.linear_acceleration.x = float(fields[self.f_ax])
        imu_msg.linear_acceleration.y = float(fields[self.f_ay])
        imu_msg.linear_acceleration.z = float(fields[self.f_az])

        imu_msg.angular_velocity.x = float(fields[self.f_gx])
        imu_msg.angular_velocity.y = float(fields[self.f_gy])
        imu_msg.angular_velocity.z = float(fields[self.f_gz])

        imu_msg.orientation_covariance = self.orientation_cov
        imu_msg.angular_velocity_covariance = self.angular_vel_cov
        imu_msg.linear_acceleration_covariance = self.linear_accel_cov

        self.imu_pub.publish(imu_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ImuDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
