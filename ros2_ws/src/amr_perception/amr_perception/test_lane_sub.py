"""Dev helper: subscribe to LaneDetection messages and print them."""

import math

import rclpy
from rclpy.node import Node

from amr_interfaces.msg import LaneDetection


class LaneDetectionTestSub(Node):
    """Subscribes to LaneDetection from lane_detection_node and logs each message."""

    def __init__(self):
        super().__init__('test_lane_sub')

        self.declare_parameter('lane_topic', '/perception/lane')
        lane_topic = str(self.get_parameter('lane_topic').value)

        self.subscription = self.create_subscription(
            LaneDetection,
            lane_topic,
            self.lane_callback,
            10,
        )
        self.get_logger().info(f'Subscribed to LaneDetection on {lane_topic}')

    def lane_callback(self, msg: LaneDetection):
        heading_deg = math.degrees(msg.heading_error)
        self.get_logger().info(
            f'LaneDetection | lateral_offset={msg.lateral_offset:+.4f} m, '
            f'heading_error={msg.heading_error:+.4f} rad ({heading_deg:+.2f} deg), '
            f'confidence={msg.confidence:.2f}, '
            f'frame={msg.header.frame_id}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionTestSub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
