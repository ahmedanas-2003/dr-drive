"""Unit tests for the 2D EKF in amr_localization.localization_node."""

import math

import pytest

from amr_localization.localization_node import Ekf2D, wrap_angle


def _make_ekf():
    return Ekf2D(
        p0_diag=[0.01, 0.01, 0.01, 0.05, 0.05],
        q_diag=[0.005, 0.005, 0.002, 0.10, 0.10],
        r_odom_v=0.02,
        r_odom_omega=0.15,
        r_imu_omega=0.005,
    )


def test_straight_10m_drive():
    ekf = _make_ekf()
    dt = 0.02  # 50 Hz
    v_true = 0.5  # m/s -> 20 s = 10 m
    steps = int(20.0 / dt)

    for _ in range(steps):
        ekf.predict(dt)
        ekf.update_odom(v_true, 0.0)
        ekf.update_imu_omega(0.0)

    assert ekf.x[0] == pytest.approx(10.0, abs=0.05)
    assert ekf.x[1] == pytest.approx(0.0, abs=0.02)
    assert ekf.x[2] == pytest.approx(0.0, abs=0.01)


def test_in_place_90_deg_turn():
    ekf = _make_ekf()
    dt = 0.02
    omega_true = math.pi / 4.0  # 45 deg/s -> 2 s = 90 deg
    steps = int(2.0 / dt)

    for _ in range(steps):
        ekf.predict(dt)
        ekf.update_odom(0.0, omega_true)
        ekf.update_imu_omega(omega_true)

    assert ekf.x[0] == pytest.approx(0.0, abs=0.02)
    assert ekf.x[1] == pytest.approx(0.0, abs=0.02)
    assert ekf.x[2] == pytest.approx(math.pi / 2.0, abs=0.05)


def test_wheel_slip_corrected_by_imu_gyro():
    ekf = _make_ekf()
    dt = 0.02
    # Wheels report fake turn rate (slip = 0.4 rad/s), IMU says robot is going straight (0.0 rad/s).
    for _ in range(250):  # 5 seconds
        ekf.predict(dt)
        ekf.update_odom(0.5, 0.4)
        ekf.update_imu_omega(0.0)

    # Without IMU, 0.4 rad/s * 5 s = 2.0 rad drift; with IMU fusion, heading stays near 0.
    assert abs(ekf.x[2]) < 0.15


def test_wrap_angle():
    assert wrap_angle(3.0 * math.pi) == pytest.approx(math.pi, abs=1e-6) or wrap_angle(
        3.0 * math.pi
    ) == pytest.approx(-math.pi, abs=1e-6)
    assert wrap_angle(-2.5 * math.pi) == pytest.approx(-0.5 * math.pi, abs=1e-6)
