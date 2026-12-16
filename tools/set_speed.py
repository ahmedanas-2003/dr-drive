"""Set the race speed in one command and keep the related limits consistent.

    python3 ~/dr-drive/tools/set_speed.py 0.75

Changes: control_gains.yaml speed_pid.v_target and limits.max_linear,
robot_params.yaml v_max (v + 0.10 headroom for the speed PI), and raises
obstacle_detection.yaml detect_distance_m if the lane-change trigger needs it.
Restart the launch afterwards (no rebuild needed).
"""
import math
import re
import sys
from pathlib import Path

cfg = Path(__file__).resolve().parent.parent / 'config'
v = float(sys.argv[1])
if not 0.2 <= v <= 2.0:
    sys.exit('speed must be between 0.2 and 2.0 m/s')
limit = round(v + 0.10, 2)


def set_key(path, key, value):
    text = path.read_text()
    new, n = re.subn(rf'^(\s*{key}:\s*)[-0-9.]+', rf'\g<1>{value}', text, count=1, flags=re.M)
    if n != 1:
        sys.exit(f'{key} not found in {path.name}')
    path.write_text(new)


set_key(cfg / 'control_gains.yaml', 'v_target', v)
set_key(cfg / 'control_gains.yaml', 'max_linear', limit)
set_key(cfg / 'robot_params.yaml', 'v_max', limit)

# lane-change length and trigger from control_gains.yaml (same as config_loader.py)
gains = (cfg / 'control_gains.yaml').read_text()


def get(key):
    return float(re.search(rf'^\s*{key}:\s*([-0-9.]+)', gains, re.M).group(1))


yaw = get('max_yaw_rate')
length = max(get('length'), math.sqrt(v * 0.40 * (10 * math.sqrt(3) / 3) / (0.8 * yaw)))
reaction = get('confirm_count') * get('reading_period') + get('detection_delay')
trigger = max(get('trigger_distance'), length + v * reaction + get('clearance'))
detect = round(max(2.5, trigger + 0.3), 2)
set_key(cfg / 'obstacle_detection.yaml', 'detect_distance_m', detect)
print(f'speed {v} m/s | limits {limit} m/s | lane change {length:.2f} m long, '
      f'starts {trigger:.2f} m before the box | obstacle detect {detect} m')
if detect > 3.0:
    print('WARNING: the HC-SR04 must see the box from more than 3 m - check it on hardware')
