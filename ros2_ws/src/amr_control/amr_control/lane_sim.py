"""Offline Task-1 simulation: does the controller bring the robot back to the lane centre?

No ROS, no Gazebo. A differential-drive robot (unicycle model) on a straight 10 m lane,
driven by control_law.lane_follow_command with the gains from config/.
Run:  python3 -m amr_control.lane_sim ~/dr-drive/config
"""

import math
import sys

from amr_control.config_loader import load_control_params, _read
from amr_control.control_law import lane_follow_command

DT = 0.05            # s, same 20 Hz as motion_controller_node
DELAY_STEPS = 2      # camera + processing delay: 2 x 0.05 = 0.1 s
TRACK = 10.0         # m


def simulate(p, y0, theta0=0.0):
    """Return lists x, y (m) of the robot centre. y > 0 = left of lane centre."""
    x, y, th = 0.0, y0, theta0
    xs, ys = [x], [y]
    history = []                       # delayed measurements
    while x < TRACK:
        e_y = -y                       # lateral_offset: + when robot is RIGHT (y < 0)
        e_psi = -th                    # lane direction (0) minus robot heading
        history.append((e_y, e_psi))
        m_ey, m_epsi = history[max(0, len(history) - 1 - DELAY_STEPS)]
        v, w = lane_follow_command(m_ey, m_epsi, 1.0, 0.0, p)
        x += v * math.cos(th) * DT     # unicycle kinematics
        y += v * math.sin(th) * DT
        th += w * DT
        xs.append(x)
        ys.append(y)
    return xs, ys


def report(name, xs, ys, half_width, lane_width):
    clearance = lane_width / 2 - half_width          # free space between body and tape
    worst = max(abs(v) for v in ys)
    settle = next((xs[i] for i in range(len(ys)) if all(abs(v) < 0.01 for v in ys[i:])), None)
    touch = worst > clearance
    print(f'{name:28s} worst |y| {worst*100:5.1f} cm  '
          f'settles (<1 cm) at {settle if settle is None else round(settle, 2)} m  '
          f'tape touch: {"YES" if touch else "no"}')


def main():
    config_dir = sys.argv[1] if len(sys.argv) > 1 else 'config'
    p = load_control_params(config_dir)
    robot = _read(config_dir, 'robot_params.yaml')['amr']
    half_width = robot['track_width'] / 2
    print(f'Robot width {robot["track_width"]} m, lane {p["lane_width"]} m -> '
          f'{(p["lane_width"]/2 - half_width)*100:.0f} cm free on each side\n')

    runs = []
    for y0 in (-0.03, -0.06):                                   # start 3 / 6 cm right
        for k_ct in (0.5, p['k_cross_track'], 2.0, 4.0):
            q = dict(p, k_cross_track=k_ct)
            xs, ys = simulate(q, y0)
            name = f'start {-y0*100:.0f} cm right, k_ct={k_ct}'
            report(name, xs, ys, half_width, p['lane_width'])
            runs.append((name, xs, ys))

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(9, 4))
        for name, xs, ys in runs:
            ax.plot(xs, [v * 100 for v in ys], label=name)
        free = (p['lane_width'] / 2 - half_width) * 100
        ax.axhline(free, color='k', ls='--', lw=0.8)
        ax.axhline(-free, color='k', ls='--', lw=0.8, label='body touches tape')
        ax.set_xlabel('distance along lane (m)')
        ax.set_ylabel('robot centre from lane centre (cm), + = left')
        ax.legend(fontsize=7)
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig('lane_sim.png', dpi=120)
        print('\nPlot saved to lane_sim.png')
    except ImportError:
        print('\n(matplotlib not installed: no plot, the table above is enough)')


if __name__ == '__main__':
    main()
