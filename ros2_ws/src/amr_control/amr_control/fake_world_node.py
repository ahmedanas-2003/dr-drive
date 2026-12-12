"""TEST TOOL: a fake robot + track in ROS, so the control stack can run Task 1/2 without Gazebo.

Replaces Gazebo, perception and localization together:
  subscribes /cmd_vel
  publishes  /perception/lane (15 Hz, delayed), /perception/obstacles (10 Hz),
             /state_estimate (20 Hz)
Do NOT run it together with the real perception/localization nodes or Gazebo.
Parameters: task (1 or 2), lane_delay (s), lane_width (m).
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from amr_interfaces.msg import LaneDetection, Obstacle, ObstacleArray

from amr_control.fake_world import FakeWorld

DT = 0.02   # physics step (s), 50 Hz


class FakeWorldNode(Node):

    def __init__(self):
        super().__init__('fake_world_node')
        task = self.declare_parameter('task', 2).value
        delay = self.declare_parameter('lane_delay', 0.10).value
        width = self.declare_parameter('lane_width', 0.40).value
        self.world = FakeWorld(task=task, lane_width=width, lane_delay=delay)
        self.cmd = (0.0, 0.0)
        self.reported = set()

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.lane_pub = self.create_publisher(LaneDetection, '/perception/lane', 10)
        self.obs_pub = self.create_publisher(ObstacleArray, '/perception/obstacles', 10)
        self.odom_pub = self.create_publisher(Odometry, '/state_estimate', 10)

        self.create_timer(DT, self.physics)
        self.create_timer(1 / 15, self.pub_lane)
        self.create_timer(0.1, self.pub_obstacles)
        self.create_timer(0.05, self.pub_odom)
        self.create_timer(1.0, self.report)
        self.get_logger().info(f'FAKE WORLD running Task {task} (camera delay {delay}s)')

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)

    def physics(self):
        self.world.move(self.cmd[0], self.cmd[1], DT)
        w = self.world
        if w.collided and 'collision' not in self.reported:
            self.reported.add('collision')
            self.get_logger().error(f'COLLISION with a box at x={w.x:.2f} m')
        for ty, n in w.touches.items():
            key = (ty, n)
            if key not in self.reported:
                self.reported.add(key)
                self.get_logger().warn(f'wheel touched tape y={ty:+.2f} m (touch #{n}) '
                                       f'at x={w.x:.2f} m')

    def stamp(self, msg, frame):
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame

    def pub_lane(self):
        e_y, e_psi, conf = self.world.lane()
        msg = LaneDetection()
        self.stamp(msg, 'base_link')
        msg.lateral_offset = float(e_y)
        msg.heading_error = float(e_psi)
        msg.curvature = 0.0
        msg.confidence = float(conf)
        self.lane_pub.publish(msg)

    def pub_obstacles(self):
        msg = ObstacleArray()
        self.stamp(msg, 'base_link')
        r = self.world.ultrasonic()
        if r is not None:
            o = Obstacle()
            o.range = float(r)
            o.bearing = 0.0
            o.lane = 0
            o.distance_from_start = 0.0
            o.confidence = 0.9
            msg.obstacles.append(o)
        self.obs_pub.publish(msg)

    def pub_odom(self):
        (x, y, yaw), v = self.world.odometry()
        msg = Odometry()
        self.stamp(msg, 'odom')
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.twist.twist.linear.x = float(v)
        self.odom_pub.publish(msg)

    def report(self):
        w = self.world
        self.get_logger().info(f't={w.t:5.1f}s  x={w.x:5.2f} m  y={w.y:+.3f} m  '
                               f'v={w.v:.2f} m/s')


def main(args=None):
    rclpy.init(args=args)
    node = FakeWorldNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
