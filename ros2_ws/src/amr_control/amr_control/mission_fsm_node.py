"""Mission state machine. Task 1 rule for now: IDLE -> LANE_FOLLOW_RIGHT once a lane is seen.

The Task 2 transitions (obstacle -> lane change -> return -> finish) come in step C6.
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from amr_interfaces.msg import LaneDetection, ObstacleArray, MissionState

from amr_control.config_loader import load_control_params
from amr_control import mission_states as ms


class MissionFsmNode(Node):
    """Decides the current mission state and publishes it on /mission/state."""

    def __init__(self):
        super().__init__('mission_fsm_node')

        config_dir = self.declare_parameter('config_dir', '').value
        if not config_dir:
            raise RuntimeError('parameter config_dir is empty: start with the launch file, or '
                               'add  --ros-args -p config_dir:=$HOME/dr-drive/config')
        self.p = load_control_params(config_dir)

        self.state = ms.IDLE
        self.lane = None
        self.obstacles = None
        self.estimate = None

        # Inputs (HANDBOOK 9.3)
        self.create_subscription(LaneDetection, '/perception/lane', self.on_lane, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles',
                                 self.on_obstacles, 10)
        self.create_subscription(Odometry, '/state_estimate', self.on_estimate, 10)

        # Output: 10 Hz, so the controller reacts quickly to a state change
        self.state_pub = self.create_publisher(MissionState, '/mission/state', 10)
        self.create_timer(0.1, self.step)
        self.get_logger().info('mission_fsm_node started in IDLE')

    def on_lane(self, msg):
        self.lane = msg

    def on_obstacles(self, msg):
        self.obstacles = msg

    def on_estimate(self, msg):
        self.estimate = msg

    def set_state(self, new):
        if new != self.state:
            self.get_logger().info(f'{ms.NAMES[self.state]} -> {ms.NAMES[new]}')
            self.state = new

    def step(self):
        if self.state == ms.IDLE and self.lane is not None \
                and self.lane.confidence >= self.p['confidence_min']:
            self.set_state(ms.LANE_FOLLOW_RIGHT)

        msg = MissionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = self.state
        msg.description = ms.NAMES[self.state]
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionFsmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
