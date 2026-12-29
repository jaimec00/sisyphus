# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for command watchdog and safe reset/trip target semantics."""

import pytest

from robot_hardware_sts3215.mapping import default_robot_mapping, plan_bus_writes
from robot_hardware_sts3215.protocol import decode_value, OperatingMode
from robot_hardware_sts3215.safety import (
    CommandWatchdog,
    safe_reset_targets,
    safe_trip_targets,
    WATCHDOG_HOLD,
    WATCHDOG_INIT,
    WATCHDOG_RUN,
    WATCHDOG_TRIPPED,
)


def test_watchdog_blocks_motion_until_first_command():
    wd = CommandWatchdog(timeout_s=0.2)
    assert wd.state == WATCHDOG_INIT
    d0 = wd.evaluate(0.0)
    d100 = wd.evaluate(100.0)
    assert not d0.allowed and not d100.allowed
    assert not d0.tripped and d0.reason


def test_watchdog_deadline_boundary_is_exact():
    wd = CommandWatchdog(timeout_s=0.2)
    assert wd.feed_command(10.0) is True
    assert wd.state == WATCHDOG_RUN
    assert wd.evaluate(10.1).allowed is True
    assert wd.evaluate(10.2 - 1e-6).allowed is True
    at_deadline = wd.evaluate(10.2)
    assert at_deadline.allowed is False and at_deadline.tripped is True
    assert wd.state == WATCHDOG_TRIPPED


def test_watchdog_trip_is_latched_against_late_commands_and_comm_success():
    wd = CommandWatchdog(timeout_s=0.2)
    wd.feed_command(0.0)
    assert wd.evaluate(0.3).tripped is True
    assert wd.feed_command(0.4) is False  # late motion command cannot unlatch
    wd.record_comm_success()
    d = wd.evaluate(0.5)
    assert d.allowed is False and d.tripped is True


def test_watchdog_reset_hold_returns_measured_and_requires_fresh_command():
    wd = CommandWatchdog(timeout_s=0.2)
    wd.feed_command(0.0)
    wd.evaluate(0.5)
    assert wd.state == WATCHDOG_TRIPPED

    measured = {'left_shoulder_pan': 0.37, 'column_lift': 0.412}
    snapshot = dict(measured)
    targets = wd.reset_hold(measured, 1.0)
    assert targets == measured and targets is not measured
    targets['left_shoulder_pan'] = 999.0
    assert measured == snapshot  # input mapping untouched
    assert wd.state == WATCHDOG_HOLD
    assert wd.evaluate(1.05).allowed is False  # hold never auto-resumes motion

    assert wd.feed_command(1.1) is True  # fresh command after reset resumes
    assert wd.evaluate(1.2).allowed is True


def test_safe_reset_targets_never_seed_and_validate_inputs():
    measured = {'j1': 0.431, 'j2': -0.287}
    out = safe_reset_targets(measured)
    assert out == measured and out is not measured
    assert out['j1'] != 0.0 and out['j2'] != 0.0
    with pytest.raises(ValueError):
        safe_reset_targets({})
    with pytest.raises(ValueError):
        safe_reset_targets({'j1': float('nan')})


def test_watchdog_backwards_clock_jump_trips():
    wd = CommandWatchdog(timeout_s=1.0)
    wd.feed_command(5.0)
    d = wd.evaluate(4.9)
    assert d.allowed is False and d.tripped is True
    wd2 = CommandWatchdog(timeout_s=1.0)
    wd2.feed_command(5.0)
    assert wd2.feed_command(4.0) is False and wd2.state == WATCHDOG_TRIPPED


def test_watchdog_comm_failure_streak_and_success_reset():
    wd = CommandWatchdog(timeout_s=5.0, max_comm_errors=3)
    wd.feed_command(0.0)
    assert wd.record_comm_failure(0.01) is False
    assert wd.record_comm_failure(0.02) is False
    wd.record_comm_success()
    assert wd.comm_error_count == 0
    assert wd.record_comm_failure(0.03) is False
    assert wd.record_comm_failure(0.04) is False
    assert wd.record_comm_failure(0.05) is True
    assert wd.state == WATCHDOG_TRIPPED
    wd.record_comm_success()
    assert wd.evaluate(0.06).allowed is False


def _measured_for_position_joints(specs):
    return {
        s.joint_name: 0.5 * (s.soft_min + s.soft_max)
        for s in specs if not s.is_mimic and s.mode != OperatingMode.VELOCITY
    }


def test_safe_trip_targets_zero_wheels_and_hold_measured_others():
    specs = default_robot_mapping()
    measured = _measured_for_position_joints(specs)
    measured['base_left_wheel'] = 5.0  # last wheel velocity must NOT be reused
    trip = safe_trip_targets(specs, measured)
    assert len(trip) == 16  # 16 physical joints, zero mimics
    for s in specs:
        if s.is_mimic:
            assert s.joint_name not in trip
        elif s.mode == OperatingMode.VELOCITY:
            assert trip[s.joint_name] == 0.0
        else:
            assert trip[s.joint_name] == measured[s.joint_name]

    # Out-of-soft-limit measured value is clamped so the hold command is legal.
    arm = next(s for s in specs if s.joint_name == 'left_shoulder_pan')
    m2 = dict(measured)
    m2['left_shoulder_pan'] = arm.soft_max + 0.03
    assert safe_trip_targets(specs, m2)['left_shoulder_pan'] == arm.soft_max


def test_safe_trip_targets_refuses_missing_position_but_allows_zero_wheel():
    specs = default_robot_mapping()
    measured = _measured_for_position_joints(specs)
    del measured['column_lift']
    with pytest.raises(ValueError):
        safe_trip_targets(specs, measured)
    # Wheels do not need measured positions to command zero velocity.
    wheels_only = safe_trip_targets(
        [s for s in specs if s.mode == OperatingMode.VELOCITY], {})
    assert wheels_only == {
        'base_left_wheel': 0.0, 'base_back_wheel': 0.0, 'base_right_wheel': 0.0}


def test_trip_targets_feed_plan_bus_writes_cleanly():
    specs = default_robot_mapping()
    measured = _measured_for_position_joints(specs)
    trip = safe_trip_targets(specs, measured)
    # Column STEP hold = target equal to measured -> zero relative steps.
    batches = plan_bus_writes(trip, specs, measured_positions=measured)
    col_batches = [
        b for b in batches
        if any(sid == 34 for sid, _ in b.items)]
    assert len(col_batches) == 1
    col_item = next(it for it in col_batches[0].items if it[0] == 34)
    assert decode_value(col_item[1], sign_bit=15) == 0


def test_watchdog_invalid_configuration_and_nan_time_rejected():
    with pytest.raises(ValueError):
        CommandWatchdog(timeout_s=0.0)
    with pytest.raises(ValueError):
        CommandWatchdog(max_comm_errors=0)
    wd = CommandWatchdog()
    with pytest.raises(ValueError):
        wd.evaluate(float('nan'))
