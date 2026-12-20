"""
MotionController: the decision the motion_controller_node makes every 50 ms, without ROS.

Kept separate from the node so the same code runs in the unit tests, the offline
simulation (task_sim.py) and on the robot.
"""

from amr_control.control_law import lane_follow_command, lane_change_command, SpeedPI
from amr_control import mission_states as ms


class MotionController:

    def __init__(self, p, dt):
        self.p = p
        self.dt = dt
        self.speed_pi = SpeedPI(p['kp'], p['ki'], p['v_max'])
        self.prev_mission = ms.IDLE
        self.plan = None                 # (x0, y0, shift) of the current lane change

    def step(self, mission, lane, lane_age, pose, pose_age, speed):
        """
        Return (v, omega).

        lane  : (lateral_offset, heading_error, confidence) from amr_perception, or None;
                converted here to the control sign convention with lane_offset_sign / heading_sign
        pose  : (x, y, yaw) from /state_estimate or None; speed: forward speed or None
        """
        p = self.p
        if lane is not None:
            lane = (p['lane_offset_sign'] * lane[0], p['lane_heading_sign'] * lane[1], lane[2])
        # A new lane change starts when we move from following into a changing state:
        # remember where it starts (including entry yaw0 to prevent odom-offset drift);
        # the path shifts one lane width left or right.
        if mission in ms.CHANGING and self.prev_mission in ms.FOLLOWING:
            shift = p['lane_width'] if mission == ms.LANE_CHANGE_LEFT else -p['lane_width']
            self.plan = (pose[0], pose[1], shift, pose[2]) if pose is not None else None
        self.prev_mission = mission

        v, w = 0.0, 0.0                                   # default: stopped
        if mission in ms.DRIVING:
            fresh = pose_age is not None and pose_age <= p['pose_timeout']
            v_ref = p['v_target']
            if mission in ms.CHANGING:
                v_ref = v_ref * p.get('lane_change_speed_scale', 1.0)
            v_cmd = self.speed_pi.update(v_ref, speed if fresh else None, self.dt)
            if mission in ms.FOLLOWING and lane is not None:
                v, w = lane_follow_command(lane[0], lane[1], lane[2], lane_age, p, v_cmd)
            elif mission in ms.CHANGING and self.plan is not None:
                v, w = lane_change_command(pose, self.plan, pose_age, p, v_cmd)

        if v == 0.0:
            self.speed_pi.reset()                         # anti-windup while stopped
        return v, w
