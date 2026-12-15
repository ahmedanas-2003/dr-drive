"""Motion controller node: Stanley lane following + smooth lane change from SSOT config/."""

import math
import os
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
import yaml

from amr_interfaces.msg import LaneDetection, MissionState, ObstacleArray

IDLE = 0
LANE_FOLLOW_RIGHT = 1
LANE_FOLLOW_LEFT = 2
LANE_CHANGE_LEFT = 3
LANE_CHANGE_RIGHT = 4
OBSTACLE_STOP = 5
FINISHED = 6
FAULT = 7


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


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


class MotionControllerNode(Node):
    """Reads perception, state estimate, and mission state; publishes clamped /cmd_vel."""

    def __init__(self):
        super().__init__('motion_controller_node')

        self.declare_parameter('config_dir', '')
        cfg_dir = _resolve_config_dir(str(self.get_parameter('config_dir').value))

        with open(os.path.join(cfg_dir, 'control_gains.yaml'), 'r', encoding='utf-8') as f:
            ctrl = yaml.safe_load(f)['control']
        with open(os.path.join(cfg_dir, 'robot_params.yaml'), 'r', encoding='utf-8') as f:
            amr = yaml.safe_load(f)['amr']
        with open(os.path.join(cfg_dir, 'lane_geometry.yaml'), 'r', encoding='utf-8') as f:
            track = yaml.safe_load(f)['track']

        self.k_cross_track = float(ctrl['lateral']['k_cross_track'])
        self.k_heading = float(ctrl['lateral']['k_heading'])
        self.k_soft = float(ctrl['lateral']['k_soft'])
        self.v_target = float(ctrl['speed_pid']['v_target'])
        self.max_yaw_rate = float(ctrl['lane_change']['max_yaw_rate'])

        self.v_max = min(float(ctrl['limits']['max_linear']), float(amr['v_max']))
        self.omega_max = min(float(ctrl['limits']['max_angular']), float(amr['omega_max']))
        self.lane_width = float(track['lane_width'])

        self.lane: Optional[LaneDetection] = None
        self.lane_rx_time_s: float = 0.0
        self.obstacles: Optional[ObstacleArray] = None
        self.robot_y: float = 0.0
        self.robot_yaw: float = 0.0
        self.has_state: bool = False
        self.mission_state: int = IDLE

        self.create_subscription(LaneDetection, '/perception/lane', self.on_lane, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles', self.on_obstacles, 10)
        self.create_subscription(Odometry, '/state_estimate', self.on_state, 10)
        self.create_subscription(MissionState, '/mission/state', self.on_mission, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info(
            f'motion_controller_node started (v_target={self.v_target}m/s, '
            f'v_max={self.v_max}m/s, omega_max={self.omega_max}rad/s)'
        )

    def on_lane(self, msg: LaneDetection) -> None:
        self.lane = msg
        self.lane_rx_time_s = self.get_clock().now().nanoseconds * 1e-9

    def on_obstacles(self, msg: ObstacleArray) -> None:
        self.obstacles = msg

    def on_state(self, msg: Odometry) -> None:
        self.robot_y = float(msg.pose.pose.position.y)
        self.robot_yaw = _quat_to_yaw(msg.pose.pose.orientation)
        self.has_state = True

    def on_mission(self, msg: MissionState) -> None:
        self.mission_state = int(msg.state)

    def _lane_change_omega(self, target_y: float) -> float:
        y_err = target_y - self.robot_y
        # Desired heading pointing smoothly toward the target lane center.
        desired_yaw = _clamp(math.atan2(y_err, 0.55), -0.45, 0.45)
        yaw_err = _wrap_angle(desired_yaw - self.robot_yaw)
        return _clamp(2.2 * yaw_err, -self.max_yaw_rate, self.max_yaw_rate)

    def control_loop(self) -> None:
        cmd = Twist()

        if self.mission_state in (LANE_FOLLOW_RIGHT, LANE_FOLLOW_LEFT):
            v = _clamp(self.v_target, 0.0, self.v_max)
            now_s = self.get_clock().now().nanoseconds * 1e-9
            lane_fresh = (self.lane is not None) and ((now_s - self.lane_rx_time_s) < 0.5)

            if lane_fresh:
                # Positive lateral_offset / heading_error => lane is to the right => steer right (omega < 0).
                omega = -(
                    self.k_heading * float(self.lane.heading_error)
                    + math.atan2(self.k_cross_track * float(self.lane.lateral_offset), v + self.k_soft)
                )
            elif self.has_state:
                # Fallback if camera momentarily loses tape: hold target lane y & zero yaw via /state_estimate.
                target_y = self.lane_width if self.mission_state == LANE_FOLLOW_LEFT else 0.0
                omega = self._lane_change_omega(target_y)
            else:
                omega = 0.0

            cmd.linear.x = v
            cmd.angular.z = _clamp(omega, -self.omega_max, self.omega_max)

        elif self.mission_state == LANE_CHANGE_LEFT:
            cmd.linear.x = _clamp(self.v_target * 0.85, 0.0, self.v_max)
            cmd.angular.z = _clamp(self._lane_change_omega(self.lane_width), -self.omega_max, self.omega_max)

        elif self.mission_state == LANE_CHANGE_RIGHT:
            cmd.linear.x = _clamp(self.v_target * 0.85, 0.0, self.v_max)
            cmd.angular.z = _clamp(self._lane_change_omega(0.0), -self.omega_max, self.omega_max)

        # IDLE, OBSTACLE_STOP, FINISHED, FAULT => zero Twist()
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
