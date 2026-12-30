# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""PR2 — the omni inverse kinematics from ``/cmd_vel`` to wheel speeds (RULING 5).

``robot_nav.omni_base_controller.body_to_wheel`` is a pure function (no graph),
tested here against the LeRobot ``lekiwi.py`` ``_body_to_wheel_raw`` matrix
(mount angles 60/180/300 deg, ``base_radius=0.125``, ``wheel_radius=0.05``) and
against the calibrated sign constants.  The sign is a *sim-calibrated fact*
(``base.xacro``: the URDF/MJCF joint-axis convention is opposite the driver's),
so these tests pin the matrix and the convention, not a re-derivation.  The
sign is **split by column** -- translational (vx/vy) at ``WHEEL_SIGN=-1.0``,
rotational (wz) at ``WZ_SIGN=-1.0`` (both columns are negated by the joint-axis
convention, so both constants agree at -1.0); both constants are pinned here.

The pure-function half needs no ROS; the matrix it uses is also cross-checked
here against an independent NumPy computation of ``K`` so a typo in the
hand-written constants cannot pass.
"""

import math

import numpy as np
import pytest

from robot_nav.omni_base_controller import (
    BASE_RADIUS,
    body_to_wheel,
    body_velocity_from_poses,
    brake_twist,
    ramp_velocity,
    WHEEL_RADIUS,
    WHEEL_SIGN,
    wrap_pi,
    WZ_SIGN,
)


def _lekiwi_matrix():
    """Independently reconstruct the LeRobot K matrix (60/180/300 deg mounts)."""
    return np.array([
        [-math.sin(math.radians(60.0)), math.cos(math.radians(60.0)), BASE_RADIUS],
        [-math.sin(math.radians(180.0)), math.cos(math.radians(180.0)), BASE_RADIUS],
        [-math.sin(math.radians(300.0)), math.cos(math.radians(300.0)), BASE_RADIUS],
    ])


def test_geometry_constants_match_the_urdf_sources():
    """The wheel/base radii are the LeRobot-sourced values from base.xacro."""
    assert WHEEL_RADIUS == 0.05
    assert BASE_RADIUS == 0.125


def test_pure_vx_splits_left_right_and_zeroes_the_back_wheel():
    """Pure +vx: the back wheel's rolling direction is perpendicular, so it is 0.

    The back wheel's mount angle is 180 deg, so its rolling direction d =
    (-sin 180, cos 180) = (0, -1) -- purely along y, hence no vx projection.
    The left/right wheels (60/300 deg) carry the +vx (opposite signs, the omni
    pair).
    """
    left, back, right = body_to_wheel(0.3, 0.0, 0.0, wheel_sign=1.0)
    assert abs(back) < 1e-9, back
    assert abs(left + right) < 1e-9, (left, right)
    assert left < 0.0 < right
    # Magnitude: 0.866*0.3 / 0.05.
    expected = 0.8660254037844386 * 0.3 / 0.05
    assert abs(right - expected) < 1e-9, (right, expected)
    assert abs(left + expected) < 1e-9, (left, expected)


def test_pure_vy_drives_all_three_wheels():
    """Pure +vy projects on every wheel (all mount directions have a +y part)."""
    left, back, right = body_to_wheel(0.0, 0.2, 0.0, wheel_sign=1.0)
    # back: -1.0 * 0.2 / 0.05 = -4.0; left/right: 0.5 * 0.2 / 0.05 = +2.0.
    assert abs(back - (-0.2 / 0.05)) < 1e-9, back
    assert abs(left - (0.5 * 0.2 / 0.05)) < 1e-9, left
    assert abs(right - (0.5 * 0.2 / 0.05)) < 1e-9, right


def test_pure_wz_turns_every_wheel_equally():
    """Pure +wz adds the same wheel speed to every wheel.

    Each wheel gets ``WZ_SIGN * base_radius*wz / wheel_radius`` -- the wz
    column carries its own sign, so ``wheel_sign`` is irrelevant to it.
    """
    left, back, right = body_to_wheel(0.0, 0.0, 0.6, wheel_sign=1.0)
    expected = WZ_SIGN * BASE_RADIUS * 0.6 / WHEEL_RADIUS
    for value in (left, back, right):
        assert abs(value - expected) < 1e-9, (value, expected)


def test_matrix_matches_an_independent_reconstruction():
    """The module's matrix equals an independently built LeRobot K.

    With ``wheel_sign=1.0`` the translational (vx/vy) columns are the raw
    LeRobot result while the rotational (wz) column still carries
    :data:`WZ_SIGN`.
    """
    k = _lekiwi_matrix()
    for vx, vy, wz in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0),
                       (0.3, -0.2, 0.4), (-0.11, 0.07, -0.9)):
        expected = (k[:, :2] @ np.array([vx, vy]) + WZ_SIGN * k[:, 2] * wz) / WHEEL_RADIUS
        got = np.array(body_to_wheel(vx, vy, wz, wheel_sign=1.0))
        np.testing.assert_allclose(got, expected, atol=1e-9)


def test_calibrated_sign_is_unified_negative_one():
    """The shipped signs are each -1.0: vx/vy AND wz are negated.

    The calibrated value happens to be a **unified -1.0** but the structure is
    still **split by column**: ``WHEEL_SIGN = -1.0`` negates the translational
    columns (``base.xacro``: the URDF/MJCF joint-axis convention is opposite
    the LeRobot driver's), and ``WZ_SIGN = -1.0`` negates the wz column (the
    same joint-axis convention).  Both are sim-calibrated facts -- probe-verified
    in isolated sim and through the ROS path; a change here means re-running
    that calibration (and measuring yaw incrementally, not by wrapping the total
    ``end - start`` once: a >pi rotation aliases the sign, the #125 phantom).
    """
    assert WHEEL_SIGN == -1.0, 'translational columns are negated'
    assert WZ_SIGN == -1.0, 'rotational column is negated too'
    vx, vy, wz = 0.3, -0.1, 0.2
    k = _lekiwi_matrix()
    raw_matrix = (k @ np.array([vx, vy, wz])) / WHEEL_RADIUS
    np.testing.assert_allclose(np.array(body_to_wheel(vx, vy, wz)),
                               -raw_matrix, atol=1e-12)
    np.testing.assert_allclose(
        np.array(body_to_wheel(vx, vy, 0.0)),
        -(k[:, :2] @ np.array([vx, vy])) / WHEEL_RADIUS, atol=1e-12)
    np.testing.assert_allclose(
        np.array(body_to_wheel(0.0, 0.0, wz)),
        -(k[:, 2] * wz) / WHEEL_RADIUS, atol=1e-12)


def test_default_pure_wz_rotates_negative():
    """Under the DEFAULT sign, pure +wz yields NEGATIVE wheel speeds.

    ``WZ_SIGN = -1.0`` negates the wz column (the joint-axis convention is
    opposite the driver's), so every wheel is driven
    -base_radius*wz/wheel_radius -- which is what makes pure ``+wz`` rotate the
    base ``+yaw`` in sim (probe-verified; see #125).
    """
    expected = BASE_RADIUS * 0.6 / WHEEL_RADIUS
    for value in body_to_wheel(0.0, 0.0, 0.6):
        assert value < 0.0, value
        assert abs(value + expected) < 1e-12, (value, expected)


def test_default_pure_vx_still_negates_the_translation():
    """Under the DEFAULT sign, pure +vx is the NEGATED translational result.

    The unified global -1.0 negates the vx/vy columns (``WHEEL_SIGN = -1.0``,
    unchanged by #125), so the default is the negated raw matrix for a purely
    translational twist.
    """
    raw = np.array(body_to_wheel(0.3, 0.0, 0.0, wheel_sign=1.0))
    default = np.array(body_to_wheel(0.3, 0.0, 0.0))
    np.testing.assert_allclose(default, -raw, atol=1e-12)


def test_zero_twist_is_zero_wheels():
    """A zero Twist commands zero wheels (the timeout guard's target state)."""
    assert body_to_wheel(0.0, 0.0, 0.0) == (0.0, 0.0, 0.0)


def test_scaling_is_linear_in_the_twist():
    """The map is linear: doubling the Twist doubles every wheel speed."""
    single = np.array(body_to_wheel(0.1, 0.05, 0.2))
    double = np.array(body_to_wheel(0.2, 0.1, 0.4))
    np.testing.assert_allclose(double, 2.0 * single, atol=1e-12)


# -- Issue #141: the cmd_vel acceleration ramp --------------------------------
#
# ``ramp_velocity`` is the pure core of the #141 fix: the commanded body Twist
# is slewed toward the target at ``max_accel`` / ``max_angular_accel`` instead of
# stepping there in one tick (a step tips the tall chassis in the shipped ROS
# loop).  These tests pin the slew rate, the no-overshoot snap, the symmetric
# deceleration and the degenerate-input guards -- no ROS graph needed.


def test_ramp_reaches_a_step_target_in_three_ticks_with_no_overshoot():
    """A 0 -> 0.20 m/s step at 4.0 m/s^2 / dt=0.02 ramps 0.08, 0.16, 0.20.

    The per-tick budget is ``max_accel*dt = 0.08`` m/s, so the target is met on
    the third tick and then *snaps* exactly onto it (0.24 would be an
    overshoot).
    """
    cur = (0.0, 0.0, 0.0)
    target = (0.20, 0.0, 0.0)
    for expected in (0.08, 0.16, 0.20):
        cur = ramp_velocity(cur, target, 4.0, 2.0, 0.02)
        assert cur == pytest.approx((expected, 0.0, 0.0))
    # One more tick on-target: no creep past it.
    assert ramp_velocity(cur, target, 4.0, 2.0, 0.02) == pytest.approx(target)


def test_ramp_decelerates_symmetrically_toward_zero():
    """Ramping 0.20 -> 0 uses the same per-tick limit (no instant jump)."""
    cur = (0.20, 0.0, 0.0)
    target = (0.0, 0.0, 0.0)
    cur = ramp_velocity(cur, target, 4.0, 2.0, 0.02)
    assert cur == pytest.approx((0.12, 0.0, 0.0))
    cur = ramp_velocity(cur, target, 4.0, 2.0, 0.02)
    assert cur == pytest.approx((0.04, 0.0, 0.0))
    cur = ramp_velocity(cur, target, 4.0, 2.0, 0.02)
    assert cur == pytest.approx((0.0, 0.0, 0.0))  # |delta| < step -> snap


def test_ramp_zero_target_stays_zero():
    """No command in, no motion out."""
    assert ramp_velocity(
        (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 4.0, 2.0, 0.02) == (0.0, 0.0, 0.0)


def test_ramp_target_already_reached_is_a_fixed_point():
    """Once on target the ramp is idempotent."""
    cur = (0.20, -0.05, 0.3)
    assert ramp_velocity(cur, cur, 4.0, 2.0, 0.02) == pytest.approx(cur)


def test_ramp_uses_per_axis_limits():
    """Linear axes use ``max_accel``; the wz axis uses ``max_angular_accel``."""
    out = ramp_velocity(
        (0.0, 0.0, 0.0), (1.0, -1.0, 1.0), 4.0, 2.0, 0.02)
    assert out == pytest.approx((0.08, -0.08, 0.04))


def test_ramp_nonpositive_dt_returns_current_unchanged():
    """A degenerate ``dt`` (0 or negative) cannot jump or NaN the state."""
    cur = (0.13, -0.02, 0.4)
    assert ramp_velocity(cur, (1.0, 1.0, 1.0), 4.0, 2.0, 0.0) == cur
    assert ramp_velocity(cur, (1.0, 1.0, 1.0), 4.0, 2.0, -0.02) == cur


def test_ramp_result_is_finite_for_finite_inputs():
    """The ramp never emits NaN/inf for a finite command."""
    out = ramp_velocity(
        (0.0, 0.0, 0.0), (0.20, 0.10, -0.5), 4.0, 2.0, 0.02)
    assert all(math.isfinite(v) for v in out)


def test_wrap_pi_and_body_velocity_from_odom_poses():
    """Odom pose differences rotate into the body frame at current yaw."""
    assert wrap_pi(math.pi + 0.1) == pytest.approx(-math.pi + 0.1)
    assert body_velocity_from_poses(
        (0.0, 0.0, 0.0), (0.1, 0.0, 0.0), 0.5) == pytest.approx((0.2, 0.0, 0.0))
    # Facing +y (yaw pi/2), world +y motion is body +x.
    assert body_velocity_from_poses(
        (0.0, 0.0, math.pi / 2.0), (0.0, 0.1, math.pi / 2.0),
        0.5) == pytest.approx((0.2, 0.0, 0.0))
    assert body_velocity_from_poses(
        (0.0, 0.0, 0.0), (0.0, 0.0, 0.05), 0.5) == pytest.approx(
            (0.0, 0.0, 0.1))
    assert body_velocity_from_poses(
        (0.0, 0.0, 0.0), (0.1, 0.0, 0.0), 0.0) == (0.0, 0.0, 0.0)


def test_brake_twist_engages_opposes_clips_and_uses_hysteresis():
    """Zero-command brake opposes measured motion with deadband hysteresis."""
    assert brake_twist((0.0, 0.0, 0.0)) == ((0.0, 0.0, 0.0), False)
    target, engaged = brake_twist((0.1, -0.04, 0.2))
    assert engaged is True
    assert target == pytest.approx((-0.05, 0.02, -0.1))
    # Clipped to bounded brake caps.
    target, engaged = brake_twist((2.0, -2.0, 2.0))
    assert engaged is True
    assert target == pytest.approx((-0.15, 0.15, -0.30))
    # Below enter threshold when idle -> no brake.
    assert brake_twist((0.004, 0.0, 0.0), engaged=False)[1] is False
    # Already braking -> stays on until below exit threshold.
    assert brake_twist((0.004, 0.0, 0.0), engaged=True) == (
        pytest.approx((-0.002, 0.0, 0.0)), True)
    assert brake_twist((0.002, 0.0, 0.0), engaged=True) == ((0.0, 0.0, 0.0), False)
    # Non-finite velocity fails safe to zero target.
    assert brake_twist((float('nan'), 0.0, 0.0)) == ((0.0, 0.0, 0.0), False)
