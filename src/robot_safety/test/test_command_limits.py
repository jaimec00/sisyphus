# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for command-boundary rate and force limiter (#189)."""

import math

import pytest
from robot_safety.command_limits import (
    CommandBoundaryGuard, default_command_guard, JAW_EFFORT_LEVER_M,
)
from robot_safety.limits import SafetyLimits
from robot_safety.state import MotionAxis


def test_column_steps_respect_limits_velocity_cap_and_never_overshoot():
    limits = SafetyLimits.defaults()
    guard = default_command_guard(limits)
    cap = limits.motion.velocity_cap(MotionAxis.COLUMN)
    prev = 0.0
    max_steps = int(math.ceil(0.40 / (cap * 0.1))) + 5
    for _ in range(max_steps):
        nxt = guard.step_column_position(prev, 0.40, 0.1)
        assert abs(nxt - prev) <= cap * 0.1 + 1e-12
        assert 0.0 <= nxt <= 0.40
        prev = nxt
        if prev == pytest.approx(0.40):
            break
    assert prev == pytest.approx(0.40)
    # Clock jump cannot create a large jump (max_step_dt_s window bound):
    jumped = guard.step_column_position(0.0, 0.40, 10.0)
    assert abs(jumped) <= cap * guard.max_step_dt_s + 1e-12
    # Reverse motion also rate-limited:
    down = guard.step_column_position(0.30, 0.10, 0.1)
    assert 0.30 - down <= cap * 0.1 + 1e-12 and down >= 0.10


def test_jaw_steps_bounded_by_arm_cap_over_lever():
    limits = SafetyLimits.defaults()
    guard = default_command_guard(limits)
    dt = 0.05
    rad_step = (limits.motion.velocity_cap(MotionAxis.ARM)
                / JAW_EFFORT_LEVER_M) * dt
    nxt = guard.step_jaw_position(-1.5, 0.0, dt)
    assert nxt == pytest.approx(-1.5 + rad_step)
    assert guard.step_jaw_position(0.0, -1.5, dt) == pytest.approx(-rad_step)


def test_force_estimate_and_over_force_threshold():
    guard = default_command_guard()
    assert guard.max_gripper_force == pytest.approx(40.0)
    tau_for_45n = 45.0 * JAW_EFFORT_LEVER_M
    assert guard.estimate_jaw_force_n(tau_for_45n) == pytest.approx(45.0)
    assert guard.estimate_jaw_force_n(-tau_for_45n) == pytest.approx(45.0)
    assert guard.gripper_over_force(tau_for_45n) is True
    assert guard.gripper_over_force(20.0 * JAW_EFFORT_LEVER_M) is False
    with pytest.raises(ValueError):
        guard.estimate_jaw_force_n(float('nan'))


def test_clamp_base_twist_caps_linear_and_angular():
    guard = default_command_guard()
    cap = SafetyLimits.defaults().motion.velocity_cap(MotionAxis.BASE)
    vx, vy, wz = guard.clamp_base_twist(1.2, 0.0, 99.0, base_radius_m=0.20)
    assert math.hypot(vx, vy) == pytest.approx(cap)
    assert vy == 0.0 and vx > 0.0
    assert abs(wz) == pytest.approx(cap / 0.20)
    # Within-cap twist passes unchanged:
    assert guard.clamp_base_twist(0.2, -0.1, 0.3) == (0.2, -0.1, 0.3)
    with pytest.raises(TypeError):
        CommandBoundaryGuard('not limits')
