"""Control law for lane keeping: pure functions, no ROS.

Sign conventions (HANDBOOK 10.1 + our choice for heading_error):
  e_y   = lateral_offset, metres, + when the robot is RIGHT of the lane centre
  e_psi = heading_error, radians, + when the lane points to the LEFT of the robot nose
  omega = angular.z, rad/s, + = turn LEFT (ROS convention)
So a positive e_y or e_psi must give a positive omega.
"""

import math


def stanley_omega(e_y, e_psi, v, k_heading, k_cross_track, k_soft):
    """Turn rate (rad/s) from the Stanley law, for a straight lane.

    e_psi term : turn until parallel to the lane.
    atan term  : turn toward the centre; bounded to +/-90 deg, and gentler
                 at higher speed (divided by v); k_soft avoids dividing by 0.
    """
    correction = math.atan2(k_cross_track * e_y, k_soft + abs(v))
    return k_heading * (e_psi + correction)


def clamp(value, low, high):
    """Keep value inside [low, high]."""
    return max(low, min(high, value))


def limit_cmd(v, omega, v_max, omega_max):
    """Apply HANDBOOK 10.5: 0 <= v <= v_max, -omega_max <= omega <= omega_max."""
    return clamp(v, 0.0, v_max), clamp(omega, -omega_max, omega_max)
