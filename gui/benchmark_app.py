#!/usr/bin/env python3
"""AMR-LNS Native Desktop Benchmark App (PyQt5 + ROS 2).

Minimal TA benchmarking window displaying only:
  - Timer until end of line (seconds & milliseconds to 2 decimal places: 00.00 s)
  - Max lateral offset record (cm)
  - Max angle deviation record (deg)
  - Line-touch flag (CLEAN / LINE TOUCHED)
  - Simple Start Task 1 / Start Task 2 buttons (+ Stop)
"""

from __future__ import annotations

import math
import os
import signal
import sys
import threading
import time

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from benchmark_metrics import BenchmarkMetrics, load_ssot_config  # noqa: E402
from sim_manager import SimProcessManager  # noqa: E402

import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402

from amr_interfaces.msg import LaneDetection, MissionState  # noqa: E402

from PyQt5.QtCore import Qt, QTimer  # noqa: E402
from PyQt5.QtWidgets import (  # noqa: E402
    QApplication,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


def yaw_from_quaternion(q) -> float:
    """Extract planar yaw (rad) from a ROS quaternion."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class BenchmarkRosNode(Node):
    """Subscribes to state estimation, lane perception, and mission FSM."""

    def __init__(self, metrics: BenchmarkMetrics):
        super().__init__('amr_benchmark_app')
        self.metrics = metrics
        self.create_subscription(Odometry, '/state_estimate', self._on_state, 20)
        self.create_subscription(LaneDetection, '/perception/lane', self._on_lane, 10)
        self.create_subscription(MissionState, '/mission/state', self._on_mission, 10)

    def _on_state(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        v = float(msg.twist.twist.linear.x)
        t_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t_sec <= 0.0:
            t_sec = time.time()
        self.metrics.update_state_estimate(t_sec, float(pos.x), float(pos.y), yaw, v)

    def _on_lane(self, msg: LaneDetection) -> None:
        self.metrics.update_lane(
            float(msg.lateral_offset),
            float(msg.heading_error),
            float(msg.confidence),
        )

    def _on_mission(self, msg: MissionState) -> None:
        self.metrics.update_mission_state(int(msg.state))


STYLESHEET = """
QWidget {
    background-color: #0d1117;
    color: #e6edf3;
    font-family: "Segoe UI", "Ubuntu", sans-serif;
}
QFrame#card {
    background-color: #161b22;
    border: 1px solid #30363d;
    border-radius: 10px;
}
QLabel#title {
    font-size: 18px;
    font-weight: 700;
    color: #e6edf3;
}
QLabel#caption {
    font-size: 11px;
    font-weight: 700;
    color: #8b949e;
    letter-spacing: 1px;
}
QLabel#timerValue {
    font-family: "Ubuntu Mono", "DejaVu Sans Mono", monospace;
    font-size: 46px;
    font-weight: 800;
    color: #38bdf8;
}
QLabel#timerFinished {
    font-family: "Ubuntu Mono", "DejaVu Sans Mono", monospace;
    font-size: 46px;
    font-weight: 800;
    color: #22c55e;
}
QLabel#metricValue {
    font-family: "Ubuntu Mono", "DejaVu Sans Mono", monospace;
    font-size: 28px;
    font-weight: 700;
    color: #e6edf3;
}
QLabel#flagClean {
    background-color: #11301f;
    border: 2px solid #22c55e;
    border-radius: 10px;
    color: #4ade80;
    font-size: 18px;
    font-weight: 800;
    padding: 14px;
}
QLabel#flagTouched {
    background-color: #3b1318;
    border: 2px solid #ef4444;
    border-radius: 10px;
    color: #fca5a5;
    font-size: 18px;
    font-weight: 800;
    padding: 14px;
}
QPushButton#task1Btn {
    background-color: #15803d;
    color: #ffffff;
    border: none;
    border-radius: 8px;
    font-size: 15px;
    font-weight: 700;
    padding: 14px 18px;
}
QPushButton#task1Btn:hover { background-color: #16a34a; }
QPushButton#task2Btn {
    background-color: #0284c7;
    color: #ffffff;
    border: none;
    border-radius: 8px;
    font-size: 15px;
    font-weight: 700;
    padding: 14px 18px;
}
QPushButton#task2Btn:hover { background-color: #0ea5e9; }
QPushButton#stopBtn {
    background-color: #21262d;
    color: #fca5a5;
    border: 1px solid #ef4444;
    border-radius: 8px;
    font-size: 13px;
    font-weight: 700;
    padding: 10px 16px;
}
QPushButton#stopBtn:hover { background-color: #3b1318; }
"""


class BenchmarkWindow(QWidget):
    """Minimal native PyQt5 benchmark window."""

    def __init__(self, metrics: BenchmarkMetrics, sim_manager: SimProcessManager):
        super().__init__()
        self.metrics = metrics
        self.sim_manager = sim_manager

        self.setWindowTitle('AMR-LNS Benchmark')
        self.setMinimumWidth(480)
        self.setStyleSheet(STYLESHEET)

        root = QVBoxLayout(self)
        root.setContentsMargins(18, 18, 18, 18)
        root.setSpacing(14)

        # Header
        title = QLabel('AMR-LNS Benchmark')
        title.setObjectName('title')
        title.setAlignment(Qt.AlignCenter)
        root.addWidget(title)

        # Task buttons
        btn_row = QHBoxLayout()
        btn_row.setSpacing(10)

        self.btn_task1 = QPushButton('Start Task 1')
        self.btn_task1.setObjectName('task1Btn')
        self.btn_task1.clicked.connect(lambda: self._start_task('task1'))

        self.btn_task2 = QPushButton('Start Task 2')
        self.btn_task2.setObjectName('task2Btn')
        self.btn_task2.clicked.connect(lambda: self._start_task('task2'))

        btn_row.addWidget(self.btn_task1)
        btn_row.addWidget(self.btn_task2)
        root.addLayout(btn_row)

        # Timer Card
        timer_card = QFrame()
        timer_card.setObjectName('card')
        timer_layout = QVBoxLayout(timer_card)
        timer_layout.setContentsMargins(16, 14, 16, 14)

        timer_cap = QLabel('TIME TO END OF LINE')
        timer_cap.setObjectName('caption')
        timer_cap.setAlignment(Qt.AlignCenter)

        self.lbl_timer = QLabel('00.00 s')
        self.lbl_timer.setObjectName('timerValue')
        self.lbl_timer.setAlignment(Qt.AlignCenter)

        timer_layout.addWidget(timer_cap)
        timer_layout.addWidget(self.lbl_timer)
        root.addWidget(timer_card)

        # Records Grid: Max Lateral Offset + Max Angle Deviation
        grid = QGridLayout()
        grid.setSpacing(12)

        lat_card, self.lbl_max_lat = self._make_metric_card('MAX LATERAL OFFSET', '0.00 cm')
        ang_card, self.lbl_max_ang = self._make_metric_card('MAX ANGLE DEVIATION', '0.00 °')

        grid.addWidget(lat_card, 0, 0)
        grid.addWidget(ang_card, 0, 1)
        root.addLayout(grid)

        # Line-Touch Flag Banner
        self.lbl_flag = QLabel('NO LINE TOUCH')
        self.lbl_flag.setObjectName('flagClean')
        self.lbl_flag.setAlignment(Qt.AlignCenter)
        root.addWidget(self.lbl_flag)

        # Stop Simulation Button
        self.btn_stop = QPushButton('Stop Simulation')
        self.btn_stop.setObjectName('stopBtn')
        self.btn_stop.clicked.connect(self._stop_sim)
        root.addWidget(self.btn_stop)

        # 20 Hz UI refresh timer
        self._ui_timer = QTimer(self)
        self._ui_timer.timeout.connect(self._refresh)
        self._ui_timer.start(50)

    def _make_metric_card(self, caption_text: str, initial_val: str):
        card = QFrame()
        card.setObjectName('card')
        layout = QVBoxLayout(card)
        layout.setContentsMargins(14, 12, 14, 12)
        layout.setSpacing(6)

        cap = QLabel(caption_text)
        cap.setObjectName('caption')
        cap.setAlignment(Qt.AlignCenter)

        val = QLabel(initial_val)
        val.setObjectName('metricValue')
        val.setAlignment(Qt.AlignCenter)

        layout.addWidget(cap)
        layout.addWidget(val)
        return card, val

    def _start_task(self, task: str) -> None:
        try:
            self.metrics.reset(task=task)
            self.sim_manager.start(task)
            self._refresh()
        except Exception as exc:  # noqa: BLE001
            QMessageBox.critical(self, 'Launch Error', str(exc))

    def _stop_sim(self) -> None:
        self.sim_manager.stop()

    def _refresh(self) -> None:
        snap = self.metrics.snapshot()

        # Timer (2 decimal places: 00.00 s)
        self.lbl_timer.setText(f"{snap['time_s']:05.2f} s")
        target_timer_name = 'timerFinished' if snap['completed'] else 'timerValue'
        if self.lbl_timer.objectName() != target_timer_name:
            self.lbl_timer.setObjectName(target_timer_name)
            self.lbl_timer.style().unpolish(self.lbl_timer)
            self.lbl_timer.style().polish(self.lbl_timer)

        # Max lateral offset & max angle deviation
        self.lbl_max_lat.setText(f"{snap['max_lateral_offset_cm']:.2f} cm")
        self.lbl_max_ang.setText(f"{snap['max_angle_dev_deg']:.2f} °")

        # Line-touch flag
        if snap['line_touched']:
            self.lbl_flag.setText(f"LINE TOUCHED  (Touches: {snap['line_touches']})")
            target_flag_name = 'flagTouched'
        else:
            self.lbl_flag.setText('NO LINE TOUCH')
            target_flag_name = 'flagClean'

        if self.lbl_flag.objectName() != target_flag_name:
            self.lbl_flag.setObjectName(target_flag_name)
            self.lbl_flag.style().unpolish(self.lbl_flag)
            self.lbl_flag.style().polish(self.lbl_flag)

    def closeEvent(self, event) -> None:  # noqa: N802
        self.sim_manager.stop()
        super().closeEvent(event)


def main() -> None:
    config = load_ssot_config()
    metrics = BenchmarkMetrics(config)
    sim_manager = SimProcessManager()

    rclpy.init(args=sys.argv)
    ros_node = BenchmarkRosNode(metrics)
    ros_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
    ros_thread.start()

    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    window = BenchmarkWindow(metrics, sim_manager)
    window.show()

    try:
        exit_code = app.exec_()
    finally:
        sim_manager.stop()
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == '__main__':
    main()
