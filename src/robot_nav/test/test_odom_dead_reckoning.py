# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure unit tests for wheel-odometry dead reckoning (no ROS graph, no sim ground truth)."""

import math

import numpy as np
import pytest

from robot_nav.odom_dead_reckoning import (
    DeadReckoner,
    odom_quaternion_xyzw,
    wheel_jacobian,
    yaw_from_quaternion,
)
from robot_nav.omni_base_controller import body_to_wheel


def _q_trajectory(vx, vy, wz, duration_s=2.0, steps=200):
    """Return (stamps, wheel_angle_vectors) for a constant body twist."""
    w_rad = np.asarray(body_to_wheel(vx, vy, wz), dtype=float)
    dt = duration_s / float(steps)
    stamps = [i * dt for i in range(steps + 1)]
    q = np.cumsum(np.vstack([np.zeros(3), np.tile(w_rad * dt, (steps, 1))]), axis=0)
    return stamps, q


def test_inverse_jacobian_inverts_public_body_to_wheel():
    m_inv = np.linalg.inv(wheel_jacobian())
    for vx, vy, wz in ((0.2, 0.0, 0.0), (0.0, -0.15, 0.0),
                       (0.1, 0.12, 0.4), (-0.3, 0.05, -0.5)):
        w = np.asarray(body_to_wheel(vx, vy, wz), dtype=float)
        v_back = m_inv @ w
        assert np.allclose(v_back, (vx, vy, wz), atol=1e-12)


def test_step_first_call_and_time_gaps_reanchor_without_jump():
    r = DeadReckoner()
    assert r.step((0.0, 0.0, 0.0), 1.0) == (0.0, 0.0, 0.0)
    # Non-increasing stamp: re-anchor, no integration.
    assert r.step((5.0, 5.0, 5.0), 1.0) == (0.0, 0.0, 0.0)
    # Large dt gap (> max_dt_s=0.5): re-anchor, no integration.
    assert r.step((5.0, 5.0, 5.0), 2.0) == (0.0, 0.0, 0.0)
    # Next normal small step integrates from new anchor only.
    out = r.step((5.1, 5.0, 5.0), 2.1)
    assert out[0] != 0.0


def test_step_integrates_forward_drive_exactly():
    stamps, q = _q_trajectory(0.2, 0.0, 0.0, duration_s=2.0, steps=100)
    r = DeadReckoner()
    out = None
    for t, row in zip(stamps, q):
        out = r.step(row, t)
    assert math.isclose(out[0], 0.4, abs_tol=1e-9)
    assert math.isclose(out[1], 0.0, abs_tol=1e-9)
    assert math.isclose(out[2], 0.0, abs_tol=1e-9)
    assert math.isclose(r.total_distance, 0.4, abs_tol=1e-9)


def test_step_integrates_holonomic_lateral_drive():
    stamps, q = _q_trajectory(0.0, 0.1, 0.0, duration_s=2.0, steps=100)
    r = DeadReckoner()
    out = None
    for t, row in zip(stamps, q):
        out = r.step(row, t)
    assert math.isclose(out[1], 0.2, abs_tol=1e-9), f'lateral y={out[1]}'
    assert math.isclose(out[0], 0.0, abs_tol=1e-9)


def test_step_integrates_pure_yaw_and_quaternion_roundtrip():
    stamps, q = _q_trajectory(0.0, 0.0, 0.5, duration_s=2.0, steps=100)
    r = DeadReckoner()
    out = None
    for t, row in zip(stamps, q):
        out = r.step(row, t)
    assert math.isclose(out[2], 1.0, abs_tol=1e-9)
    quat = odom_quaternion_xyzw(out[2])
    assert math.isclose(sum(v * v for v in quat), 1.0, abs_tol=1e-12)
    assert math.isclose(yaw_from_quaternion(quat), out[2], abs_tol=1e-12)


def test_step_rotates_body_motion_by_accumulated_yaw():
    r = DeadReckoner()
    # Turn to +pi/2 first via exact angular step, then drive +vx in body frame.
    wz = 0.5
    dq_yaw = (np.asarray(body_to_wheel(0.0, 0.0, wz)) * (math.pi / wz / 2.0))
    r.integrate_dq(dq_yaw, math.pi / wz)
    assert math.isclose(r.yaw, math.pi / 2.0, abs_tol=1e-9)
    x0, y0, _ = r.x, r.y, r.yaw
    dq_fwd = np.asarray(body_to_wheel(0.2, 0.0, 0.0)) * 1.0
    r.integrate_dq(dq_fwd, 1.0)
    # After +90 deg yaw, body +x points along world +y.
    assert math.isclose(r.y - y0, 0.2, abs_tol=1e-9)
    assert math.isclose(r.x - x0, 0.0, abs_tol=1e-8)


def test_step_ignores_wheel_reset_wrap_jump():
    r = DeadReckoner()
    r.step((0.0, 0.0, 0.0), 0.0)
    r2 = DeadReckoner()
    r2.step((0.0, 0.0, 0.0), 0.0)
    w = np.asarray(body_to_wheel(0.2, 0.0, 0.0))
    p1 = r2.step(w * 0.1, 0.1)
    # Huge jump (-40 rad) beyond max_wheel_dq_rad=25 re-anchors.
    q_jump = np.asarray(r2._prev_q) - 40.0
    p2 = r2.step(q_jump, 0.2)
    assert p2 == p1
    del r


def test_step_rejects_bad_shape_and_nonfinite_values():
    r = DeadReckoner()
    with pytest.raises(ValueError):
        r.step((1.0, 2.0), 0.1)
    with pytest.raises(ValueError):
        r.step((float('nan'), 0.0, 0.0), 0.1)
    with pytest.raises(ValueError):
        r.integrate_dq((0.1, 0.1, 0.1), 0.0)
    with pytest.raises(ValueError):
        r.integrate_dq((float('inf'), 0.1, 0.1), 0.1)


def test_odometry_uses_measured_wheels_not_ground_truth_under_slip():
    """If wheels slip (lose 30% travel), odometry reflects 70% not ground truth."""
    r = DeadReckoner()
    r.step((0.0, 0.0, 0.0), 0.0)
    w = np.asarray(body_to_wheel(0.2, 0.0, 0.0))
    ground_truth_x = 0.0
    for i in range(1, 101):
        dt = 0.02
        ground_truth_x += 0.2 * dt  # ground-truth base moves full 0.4 m
        # Only 70% of wheel angle is realised into measured encoders/slip model.
        q_meas = w * (i * dt) * 0.7
        out = r.step(q_meas, i * dt)
    assert math.isclose(ground_truth_x, 0.4, abs_tol=1e-9)
    assert math.isclose(out[0], 0.7 * 0.4, abs_tol=1e-6)
    assert abs(out[0] - ground_truth_x) > 0.1


def test_odom_quaternion_xyzw_is_normalized_for_large_yaw():
    for yaw in (-12.7, -3.14, 0.0, 2.9, 31.4):
        q = odom_quaternion_xyzw(yaw)
        assert math.isclose(sum(v * v for v in q), 1.0, abs_tol=1e-12)
        expected = math.atan2(math.sin(yaw), math.cos(yaw))
        assert math.isclose(yaw_from_quaternion(q), expected, abs_tol=1e-12)


def test_rate_aware_wheel_jump_guard_integrates_long_stall():
    """Rate-aware guard integrates long-stall wheel travel, reanchors short jumps."""
    r = DeadReckoner(
        max_dt_s=30.0, max_wheel_dq_rad=25.0,
        max_wheel_dq_rate_rad_s=20.0)
    r.step((0.0, 0.0, 0.0), 0.0)
    # 10 s of 0.2 m/s forward travel: wheel delta ~40 rad (> old 25 rad cap)
    # with rate ~4 rad/s < 20 rad/s -> integrated, zero reanchors.
    w = np.asarray(body_to_wheel(0.2, 0.0, 0.0))
    x, y, yaw = r.step(w * 10.0, 10.0)
    assert r.reanchor_count == 0
    assert math.isclose(x, 2.0, abs_tol=1e-9), (x, y, yaw)

    # A short-sample reset jump (40 rad in 20 ms) still re-anchors at 25 rad.
    r2 = DeadReckoner(
        max_dt_s=30.0, max_wheel_dq_rad=25.0,
        max_wheel_dq_rate_rad_s=20.0)
    r2.step((0.0, 0.0, 0.0), 0.0)
    assert r2.step((40.0, 0.0, 0.0), 0.02) == (0.0, 0.0, 0.0)
    assert r2.reanchor_count == 1
