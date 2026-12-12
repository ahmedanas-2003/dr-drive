"""Motion controller: Stanley lane following -> /cmd_vel (Task 1).

Lane change (Task 2) and the speed PI are added in later steps.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from amr_interfaces.msg import LaneDetection, ObstacleArray, MissionState

from amr_control.config_loader import load_control_params
from amr_control.control_law import lane_follow_command
from amr_control import mission_states as ms


class MotionControllerNode(Node):
    """Reads perception, state estimate and mission state, publishes /cmd_vel."""

    def __init__(self):
        super().__init__('motion_controller_node')

        # All numbers come from config/ (SSOT); the launch file passes its folder.
        config_dir = self.declare_parameter('config_dir', '').value
        if not config_dir:
            raise RuntimeError('parameter config_dir is empty: start with the launch file, or '
                               'add  --ros-args -p config_dir:=$HOME/dr-drive/config')
        self.p = load_control_params(config_dir)
        self.get_logger().info(f'control params: {self.p}')

        self.lane = None
        self.lane_time = None            # when the last lane message arrived
        self.obstacles = None
        self.state = None
        self.mission = ms.IDLE

        # Inputs (HANDBOOK 9.3)
        self.create_subscription(LaneDetection, '/perception/lane', self.on_lane, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles',
                                 self.on_obstacles, 10)
        self.create_subscription(Odometry, '/state_estimate', self.on_state, 10)
        self.create_subscription(MissionState, '/mission/state', self.on_mission, 10)

        # Output
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Control loop at 20 Hz
        self.create_timer(0.05, self.control_loop)
        self.get_logger().info('motion_controller_node started (Stanley lane following)')

    def on_lane(self, msg):
        self.lane = msg
        self.lane_time = self.get_clock().now()

    def on_obstacles(self, msg):
        self.obstacles = msg

    def on_state(self, msg):
        self.state = msg

    def on_mission(self, msg):
        self.mission = msg.state

    def control_loop(self):
        v, w = 0.0, 0.0                                   # default: stopped
        if self.mission in ms.DRIVING and self.lane is not None:
            age = (self.get_clock().now() - self.lane_time).nanoseconds * 1e-9
            v, w = lane_follow_command(self.lane.lateral_offset, self.lane.heading_error,
                                       self.lane.confidence, age, self.p)
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = MotionControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
