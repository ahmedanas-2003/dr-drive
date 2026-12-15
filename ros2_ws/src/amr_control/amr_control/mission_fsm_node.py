"""Mission supervisory FSM node (HANDBOOK 10.2) driven by SSOT config/."""

import os
from typing import Optional

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
import yaml

from amr_interfaces.msg import LaneDetection, MissionState, ObstacleArray

# Mission FSM states (HANDBOOK 10.2)
IDLE = 0
LANE_FOLLOW_RIGHT = 1
LANE_FOLLOW_LEFT = 2
LANE_CHANGE_LEFT = 3
LANE_CHANGE_RIGHT = 4
OBSTACLE_STOP = 5
FINISHED = 6
FAULT = 7

STATE_NAMES = {
    IDLE: 'IDLE',
    LANE_FOLLOW_RIGHT: 'LANE_FOLLOW_RIGHT',
    LANE_FOLLOW_LEFT: 'LANE_FOLLOW_LEFT',
    LANE_CHANGE_LEFT: 'LANE_CHANGE_LEFT',
    LANE_CHANGE_RIGHT: 'LANE_CHANGE_RIGHT',
    OBSTACLE_STOP: 'OBSTACLE_STOP',
    FINISHED: 'FINISHED',
    FAULT: 'FAULT',
}


def _resolve_config_dir(explicit_dir: str = '') -> str:
    if explicit_dir:
        return os.path.abspath(explicit_dir)
    current = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        candidate = os.path.join(current, 'config')
        if os.path.isfile(os.path.join(candidate, 'control_gains.yaml')):
            return candidate
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent
    raise FileNotFoundError('Could not locate SSOT config/ folder containing control_gains.yaml')


class MissionFsmNode(Node):
    """Decides the current mission state and publishes it on /mission/state."""

    def __init__(self):
        super().__init__('mission_fsm_node')

        self.declare_parameter('config_dir', '')
        cfg_dir = _resolve_config_dir(str(self.get_parameter('config_dir').value))

        with open(os.path.join(cfg_dir, 'control_gains.yaml'), 'r', encoding='utf-8') as f:
            ctrl_cfg = yaml.safe_load(f)['control']
        with open(os.path.join(cfg_dir, 'lane_geometry.yaml'), 'r', encoding='utf-8') as f:
            track_cfg = yaml.safe_load(f)['track']

        self.lane_width = float(track_cfg['lane_width'])
        self.track_length = float(track_cfg['track_length'])
        self.trigger_distance = float(ctrl_cfg['lane_change']['trigger_distance'])
        self.settle_tolerance = float(ctrl_cfg['lane_change']['settle_tolerance'])

        self.state = LANE_FOLLOW_RIGHT
        self.lane: Optional[LaneDetection] = None
        self.obstacles: Optional[ObstacleArray] = None
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.has_estimate = False

        self.create_subscription(LaneDetection, '/perception/lane', self.on_lane, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles', self.on_obstacles, 10)
        self.create_subscription(Odometry, '/state_estimate', self.on_estimate, 10)

        self.state_pub = self.create_publisher(MissionState, '/mission/state', 10)
        self.create_timer(0.1, self.step_fsm)  # 10 Hz

        self.get_logger().info(
            f'mission_fsm_node started (state={STATE_NAMES[self.state]}, '
            f'trigger={self.trigger_distance}m, track_length={self.track_length}m)'
        )

    def on_lane(self, msg: LaneDetection) -> None:
        self.lane = msg

    def on_obstacles(self, msg: ObstacleArray) -> None:
        self.obstacles = msg

    def on_estimate(self, msg: Odometry) -> None:
        self.robot_x = float(msg.pose.pose.position.x)
        self.robot_y = float(msg.pose.pose.position.y)
        self.has_estimate = True

    def _obstacle_within_trigger(self) -> bool:
        if self.obstacles is None or not self.obstacles.obstacles:
            return False
        nearest = min(obs.range for obs in self.obstacles.obstacles)
        return nearest <= self.trigger_distance

    def _transition(self, new_state: int, reason: str) -> None:
        if new_state != self.state:
            self.get_logger().info(
                f'FSM: {STATE_NAMES[self.state]} -> {STATE_NAMES[new_state]} ({reason})'
            )
            self.state = new_state

    def step_fsm(self) -> None:
        if self.state not in (IDLE, FINISHED, FAULT):
            if self.has_estimate and self.robot_x >= self.track_length:
                self._transition(FINISHED, f'reached x={self.robot_x:.2f}m >= {self.track_length}m')

        if self.state == LANE_FOLLOW_RIGHT:
            if self._obstacle_within_trigger():
                self._transition(LANE_CHANGE_LEFT, 'obstacle detected in right lane')

        elif self.state == LANE_CHANGE_LEFT:
            if self.has_estimate and self.robot_y >= (self.lane_width - self.settle_tolerance):
                self._transition(LANE_FOLLOW_LEFT, f'settled in left lane (y={self.robot_y:.2f}m)')

        elif self.state == LANE_FOLLOW_LEFT:
            if self._obstacle_within_trigger():
                self._transition(LANE_CHANGE_RIGHT, 'obstacle detected in left lane')

        elif self.state == LANE_CHANGE_RIGHT:
            if self.has_estimate and self.robot_y <= self.settle_tolerance:
                self._transition(LANE_FOLLOW_RIGHT, f'settled in right lane (y={self.robot_y:.2f}m)')

        msg = MissionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = self.state
        msg.description = STATE_NAMES.get(self.state, 'UNKNOWN')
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
