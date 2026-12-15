"""Dev helper: publish test images to /camera/image_raw, cycling every second."""

import os

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class FakeCameraNode(Node):
    """Publishes test images repeatedly, alternating between configured images."""

    def __init__(self):
        super().__init__('fake_camera_node')

        test_dir = os.path.abspath(
            os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'test')
        )
        default_image_paths = [
            os.path.join(test_dir, 'fake_image_1.jpg'),
            os.path.join(test_dir, 'fake_image_2.jpg'),
        ]

        self.declare_parameter('image_paths', default_image_paths)
        self.declare_parameter('image_path', '')
        self.declare_parameter('topic', '/camera/image_raw')
        self.declare_parameter('publish_period_s', 1.0)

        single_image_path = str(self.get_parameter('image_path').value)
        if single_image_path:
            image_paths = [single_image_path]
        else:
            image_paths = list(self.get_parameter('image_paths').value)

        topic = str(self.get_parameter('topic').value)
        publish_period_s = float(self.get_parameter('publish_period_s').value)

        self.pub = self.create_publisher(Image, topic, 10)
        self.bridge = CvBridge()

        if not image_paths:
            raise ValueError('No test images configured in image_paths/image_path.')

        self.frames = []
        self.image_names = []
        for path in image_paths:
            frame = cv2.imread(path)
            if frame is None:
                raise FileNotFoundError(
                    f'Could not read test image: {path}. '
                    'Set parameter image_paths or image_path to valid image files.'
                )
            self.frames.append(frame)
            self.image_names.append(os.path.basename(path))

        self._frame_idx = 0

        # Publishes and switches to the next image at a fixed rate.
        self.timer = self.create_timer(publish_period_s, self.publish_image)
        self.get_logger().info(
            f'Fake camera cycling {self.image_names} on {topic} every {publish_period_s:.2f}s'
        )

    def publish_image(self):
        frame = self.frames[self._frame_idx]
        self._frame_idx = (self._frame_idx + 1) % len(self.frames)

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
