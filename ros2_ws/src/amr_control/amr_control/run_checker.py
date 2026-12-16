"""
Score one run: time for 10 m and whether the robot touched a line.

    ros2 run amr_control run_checker          # start it before the task launch

Uses /state_estimate (odometry + IMU, the same pose the controller uses) and
/mission/state. Times are from the first movement until 10 m along the track.
Line check: while following a lane, the robot's side (half width 0.1234 m) must
stay inside the tape (lane half width 0.20 m minus half tape 0.01 m), so the
centre may move at most 0.0666 m off the lane centre. During a lane change only
the two outer tapes are checked (the middle tape has to be crossed).
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

from amr_interfaces.msg import MissionState
from amr_control import mission_states as ms

LANE_WIDTH = 0.40
TAPE_HALF = 0.01
ROBOT_HALF_WIDTH = 0.1234   # wheel outer faces (URDF)
ROBOT_HALF_LENGTH = 0.13
TRACK = 10.0
MAX_OFFSET = LANE_WIDTH / 2 - TAPE_HALF - ROBOT_HALF_WIDTH


class RunChecker(Node):

    def __init__(self):
        super().__init__('run_checker')
        self.state = ms.IDLE
        self.start = None          # (t, x, y) at first movement
        self.t10 = None
        self.max_dev = {ms.LANE_FOLLOW_RIGHT: 0.0, ms.LANE_FOLLOW_LEFT: 0.0}
        self.min_outer_margin = float('inf')
        self.touches = 0
        self.touching = False
        self.v_max = 0.0
        self.create_subscription(Odometry, '/state_estimate', self.on_est, 50)
        self.create_subscription(MissionState, '/mission/state', self.on_state, 10)
        self.get_logger().info(f'waiting for the robot to move (line limit {MAX_OFFSET:.4f} m)')

    def on_state(self, msg):
        if msg.state != self.state:
            self.state = msg.state
            if self.state == ms.FINISHED:
                self.report()

    def on_est(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        v = msg.twist.twist.linear.x
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.start is None:
            if v > 0.02:
                self.start = (t, p.x, p.y)
                self.get_logger().info('robot moving: timing started')
            return
        x, y = p.x - self.start[1], p.y - self.start[2]
        self.v_max = max(self.v_max, v)
        if self.t10 is None and x >= TRACK:
            self.t10 = t - self.start[0]
            self.get_logger().info(f'10 m reached in {self.t10:.2f} s')

        touching = False
        if self.state in ms.FOLLOWING and x < TRACK:
            centre = 0.0 if self.state == ms.LANE_FOLLOW_RIGHT else LANE_WIDTH
            dev = abs(y - centre)
            self.max_dev[self.state] = max(self.max_dev[self.state], dev)
            touching = dev > MAX_OFFSET
        elif self.state in ms.CHANGING:
            half = ROBOT_HALF_WIDTH * abs(math.cos(yaw)) + ROBOT_HALF_LENGTH * abs(math.sin(yaw))
            left_margin = (1.5 * LANE_WIDTH - TAPE_HALF) - (y + half)
            right_margin = (y - half) - (-0.5 * LANE_WIDTH + TAPE_HALF)
            self.min_outer_margin = min(self.min_outer_margin, left_margin, right_margin)
            touching = min(left_margin, right_margin) < 0.0
        if touching and not self.touching:
            self.touches += 1
            self.get_logger().warn(f'LINE TOUCH at x={x:.2f} m (state {ms.NAMES[self.state]})')
        self.touching = touching

    def report(self):
        t10 = f'{self.t10:.2f} s' if self.t10 is not None else 'not reached'
        outer = ('n/a (no lane change)' if math.isinf(self.min_outer_margin)
                 else f'{self.min_outer_margin * 100:.1f} cm')
        lines = [
            '================ RUN RESULT (odometry estimate) ================',
            f'time for 10 m         : {t10}',
            f'top speed             : {self.v_max:.2f} m/s',
            f'max offset right lane : {self.max_dev[ms.LANE_FOLLOW_RIGHT] * 100:.1f} cm'
            f'  (line at {MAX_OFFSET * 100:.1f} cm)',
            f'max offset left lane  : {self.max_dev[ms.LANE_FOLLOW_LEFT] * 100:.1f} cm',
            f'min gap to outer tape : {outer} during lane changes',
            f'line touches          : {self.touches}',
            '=================================================================',
        ]
        for line in lines:
            self.get_logger().info(line)


def main():
    rclpy.init()
    node = RunChecker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.report()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
