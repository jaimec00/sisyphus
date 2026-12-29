# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for joint/mimic mapping, multi-turn column math and homing."""

from dataclasses import replace
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest

from robot_hardware_sts3215.mapping import (
    clamp_target,
    ColumnHomingMachine,
    ColumnScrewModel,
    default_robot_mapping,
    HOMING_BACKOFF,
    HOMING_FAULT,
    HOMING_HOMED,
    HOMING_SEEK_FAST,
    HOMING_SEEK_SLOW,
    JointBusSpec,
    MAX_STEP_CHUNK_M,
    MultiTurnTracker,
    plan_bus_writes,
    revolute_angle_to_steps,
    steps_to_revolute_angle,
    unwrap_single_turn_delta,
    validate_mapping,
)
from robot_hardware_sts3215.protocol import (
    checksum,
    decode_value,
    OperatingMode,
    rad_s_to_velocity_steps,
)


def _urdf_dir() -> Path:
    return Path(get_package_share_directory('robot_description')) / 'urdf'


def test_default_mapping_covers_ros2_control_joints_exactly():
    root = ET.parse(_urdf_dir() / 'ros2_control.xacro').getroot()
    jnodes = [el for el in root.iter()
              if el.tag == 'joint' and 'name' in el.attrib]
    assert len(jnodes) == 18
    cmd_names = {
        el.attrib['name'] for el in jnodes
        if any(c.tag == 'command_interface' for c in el)}
    assert len(cmd_names) == 16

    specs = default_robot_mapping()
    by_name = {s.joint_name: s for s in specs}
    assert len(specs) == 18
    assert set(by_name) == {el.attrib['name'] for el in jnodes}
    assert {n for n, s in by_name.items() if not s.is_mimic} == cmd_names
    mimics = {n for n, s in by_name.items() if s.is_mimic}
    assert mimics == {'left_gripper_mirror', 'right_gripper_mirror'}
    for name in mimics:
        assert by_name[name].servo_id is None


def test_mimic_multipliers_match_gripper_xacro_tag():
    text = (_urdf_dir() / 'gripper.xacro').read_text()
    assert '<mimic joint="${name}_gripper" multiplier="-1"/>' in text
    specs = {s.joint_name: s for s in default_robot_mapping()}
    for side in ('left', 'right'):
        m = specs[f'{side}_gripper_mirror']
        assert m.mimic_of == f'{side}_gripper'
        assert m.mimic_multiplier == -1.0
        assert specs[m.mimic_of].is_mimic is False
        assert specs[m.mimic_of].bus == m.bus


def test_modes_buses_and_strict_soft_limits():
    specs = default_robot_mapping()
    wheels = [s for s in specs if s.joint_kind == 'continuous_wheel']
    assert len(wheels) == 3
    assert all(s.mode == OperatingMode.VELOCITY for s in wheels)
    col = next(s for s in specs if s.joint_name == 'column_lift')
    assert col.mode == OperatingMode.STEP and col.joint_kind == 'prismatic'
    assert col.hard_max == 0.45 and col.soft_max == 0.445
    for s in specs:
        assert s.hard_min < s.soft_min <= s.soft_max < s.hard_max

    left_ids = sorted(s.servo_id for s in specs
                      if s.bus == 'left_arm' and not s.is_mimic)
    right_ids = sorted(s.servo_id for s in specs
                       if s.bus == 'right_arm' and not s.is_mimic)
    base_ids = sorted(s.servo_id for s in specs
                      if s.bus == 'base_column' and not s.is_mimic)
    assert left_ids == [11, 12, 13, 14, 15, 16]
    assert right_ids == [21, 22, 23, 24, 25, 26]
    assert base_ids == [31, 32, 33, 34]


def _full_commands(specs):
    cmds = {}
    for s in specs:
        if s.joint_kind == 'continuous_wheel':
            cmds[s.joint_name] = 1.0
        elif s.joint_kind == 'prismatic':
            cmds[s.joint_name] = 0.42
        else:
            cmds[s.joint_name] = (0.4 if not s.is_mimic else 1.4)
    # Non-realistic out-of-range values on mimics must still never write a servo.
    cmds['left_gripper_mirror'] = 99.0
    cmds['right_gripper_mirror'] = -99.0
    return cmds


def test_plan_bus_writes_full_18_commands_writes_only_16_servos_once():
    specs = default_robot_mapping()
    cmds = _full_commands(specs)
    batches = plan_bus_writes(
        cmds, specs, measured_positions={'column_lift': 0.40})

    pairs = []
    for b in batches:
        pkt = b.to_packet()
        assert pkt[2] == 254 and pkt[4] == 0x83
        assert pkt[3] + 4 == len(pkt)
        assert checksum(pkt[2:-1]) == pkt[-1]
        for sid, data in b.items:
            pairs.append((b.bus, sid))
            assert len(data) == b.data_size

    physical_pairs = {
        (s.bus, s.servo_id) for s in specs if not s.is_mimic}
    assert len(pairs) == len(set(pairs)) == 16
    assert set(pairs) == physical_pairs


def test_plan_bus_writes_rejects_unknown_and_nonfinite_commands():
    specs = default_robot_mapping()
    with pytest.raises(ValueError):
        plan_bus_writes({'not_a_joint': 0.1}, specs)
    with pytest.raises(ValueError):
        plan_bus_writes({'left_shoulder_pan': float('nan')}, specs)
    with pytest.raises(ValueError):
        plan_bus_writes({'base_left_wheel': float('inf')}, specs)


def test_mimic_commands_emit_zero_bus_writes_and_single_drive_per_gripper():
    specs = default_robot_mapping()
    assert plan_bus_writes({'left_gripper_mirror': 0.5}, specs) == []
    batches = plan_bus_writes(
        {'left_gripper': -0.2, 'left_gripper_mirror': -0.2}, specs)
    items = [it for b in batches for it in b.items]
    assert len(items) == 1 and items[0][0] == 16  # left_gripper physical ID


def test_position_and_velocity_commands_clamp_to_soft_limits():
    specs = default_robot_mapping()
    wheel_spec = next(s for s in specs if s.joint_name == 'base_left_wheel')
    arm_spec = next(s for s in specs if s.joint_name == 'left_shoulder_pan')

    b_wheel = plan_bus_writes({'base_left_wheel': 999.0}, specs)[0]
    raw_speed = decode_value(b_wheel.items[0][1], sign_bit=15)
    assert raw_speed == rad_s_to_velocity_steps(wheel_spec.direction * wheel_spec.soft_max)

    b_arm = plan_bus_writes({'left_shoulder_pan': -99.0}, specs)[0]
    steps = decode_value(b_arm.items[0][1], sign_bit=15)
    assert steps == revolute_angle_to_steps(arm_spec, arm_spec.soft_min)


def test_plan_bus_writes_is_deterministic_under_dict_insertion_order():
    specs = default_robot_mapping()
    cmds1 = {'base_left_wheel': 0.5, 'left_shoulder_pan': 0.2,
             'left_gripper': -0.3, 'right_elbow_flex': 0.7}
    cmds2 = dict(reversed(list(cmds1.items())))
    b1 = plan_bus_writes(cmds1, specs)
    b2 = plan_bus_writes(cmds2, specs)
    assert b1 == b2
    assert [b.to_packet() for b in b1] == [b.to_packet() for b in b2]


def test_step_column_requires_measured_and_bounds_relative_chunk():
    specs = default_robot_mapping()
    with pytest.raises(ValueError):
        plan_bus_writes({'column_lift': 0.5}, specs)
    with pytest.raises(ValueError):
        plan_bus_writes({'column_lift': 0.5}, specs,
                        measured_positions={'column_lift': float('nan')})

    col = next(s for s in specs if s.joint_name == 'column_lift')
    steps_per_m = 4096.0 / col.lead_m_per_rev
    b_up = plan_bus_writes(
        {'column_lift': 0.5}, specs, measured_positions={'column_lift': 0.3})[0]
    s_up = decode_value(b_up.items[0][1], sign_bit=15)
    assert s_up == int(round(MAX_STEP_CHUNK_M * steps_per_m))

    b_down = plan_bus_writes(
        {'column_lift': 0.1}, specs, measured_positions={'column_lift': 0.3})[0]
    s_down = decode_value(b_down.items[0][1], sign_bit=15)
    assert s_down == -s_up

    b_hold = plan_bus_writes(
        {'column_lift': 0.3}, specs, measured_positions={'column_lift': 0.3})[0]
    assert decode_value(b_hold.items[0][1], sign_bit=15) == 0


def test_column_screw_lead_math_and_revolution_counts():
    m = ColumnScrewModel()
    assert m.steps_per_metre == 819200.0
    assert m.revolutions_for_stroke(0.6) == 120.0
    assert m.revolutions_for_stroke(1.2) == 240.0
    assert m.delta_m_to_steps(0.6) == 491520
    assert abs(m.steps_to_delta_m(491520) - 0.6) < 1e-12

    m4 = ColumnScrewModel(lead_m_per_rev=0.004)
    assert m4.revolutions_for_stroke(0.6) == 150.0
    mneg = ColumnScrewModel(direction=-1.0)
    assert mneg.delta_m_to_steps(0.01) == -m.delta_m_to_steps(0.01)
    assert mneg.steps_to_delta_m(mneg.delta_m_to_steps(0.02)) == pytest.approx(0.02)


def test_revolute_steps_roundtrip_and_direction_sign():
    spec = next(s for s in default_robot_mapping()
                if s.joint_name == 'left_elbow_flex')
    half_step_rad = 3.141592653589793 / 4096.0
    for angle in (-1.2, -0.3, 0.0, 0.45, 1.7):
        steps = revolute_angle_to_steps(spec, angle)
        assert abs(steps_to_revolute_angle(spec, steps) - angle) <= half_step_rad + 1e-12
    inv = replace(spec, direction=-1.0)
    assert revolute_angle_to_steps(inv, 0.5) < spec.zero_servo_steps
    assert steps_to_revolute_angle(
        inv, revolute_angle_to_steps(inv, 0.5)) == pytest.approx(
            0.5, abs=half_step_rad)


def test_unwrap_single_turn_delta_wrap_boundaries():
    assert unwrap_single_turn_delta(4095, 0) == (1, True)
    assert unwrap_single_turn_delta(0, 4095) == (-1, True)
    assert unwrap_single_turn_delta(4094, 2) == (4, True)
    assert unwrap_single_turn_delta(100, 90) == (-10, False)
    assert unwrap_single_turn_delta(2, 4094) == (-4, True)


def test_multi_turn_tracker_120_revs_and_turn_count_reset_reanchor():
    tr = MultiTurnTracker()
    first = tr.update(0)
    assert first == 0 and tr.position_steps == 0
    for i in range(1, 961):  # 960 * 512 = 120 * 4096 steps = 120 revolutions
        tr.update((i * 512) % 4096)
    assert tr.position_steps == 120 * 4096

    tr2 = MultiTurnTracker()
    tr2.update(100)
    tr2.update(130)
    before = tr2.position_steps
    assert before == 30
    # Servo turn-count reset jumps raw reading without moving shaft much.
    tr2.reanchor(15)
    assert tr2.position_steps == 30
    tr2.update(25)
    assert tr2.position_steps == 40


def test_validate_mapping_and_spec_invariants_enforced():
    base = default_robot_mapping()
    with pytest.raises(ValueError):
        JointBusSpec('bad', 'bus', 1, OperatingMode.POSITION, 'revolute',
                     hard_min=0.0, hard_max=1.0, soft_min=0.0, soft_max=0.5)
    dup = list(base)
    dup.append(replace(base[0]))  # same joint_name and same bus/id
    with pytest.raises(ValueError):
        validate_mapping(dup)
    # Same numeric servo ID on different serial buses is legal.
    cross = [
        replace(base[0], joint_name='j_a', bus='bus_a', servo_id=7),
        replace(base[1], joint_name='j_b', bus='bus_b', servo_id=7),
    ]
    validate_mapping(cross)
    bad_mimic = list(base)
    idx = next(i for i, s in enumerate(bad_mimic) if s.is_mimic)
    bad_mimic[idx] = replace(bad_mimic[idx], mimic_of='missing_joint')
    with pytest.raises(ValueError):
        validate_mapping(bad_mimic)
    assert clamp_target(base[0], 100.0) == base[0].soft_max


def _simulate_homing_to_finish(h, pos, switch_fn, max_s=40.0, dt=0.05):
    t = 0.0
    v = h.start(t, pos, switch_fn(pos))
    visited = {h.state}
    while t < max_s and not h.is_homed and h.state != HOMING_FAULT:
        t += dt
        v = h.update(t, pos, switch_fn(pos))
        if h.state == HOMING_SEEK_SLOW:
            assert abs(v) <= h.slow_speed_mps + 1e-12
        pos += v * dt
        visited.add(h.state)
    return t, pos, v, visited


def test_homing_happy_path_seeks_backs_off_approaches_and_stops():
    h = ColumnHomingMachine(switch_dir=-1.0)
    t, pos, v, visited = _simulate_homing_to_finish(
        h, 0.30, lambda p: p <= 0.002)
    assert h.is_homed and h.state == HOMING_HOMED
    assert {HOMING_SEEK_FAST, HOMING_BACKOFF, HOMING_SEEK_SLOW}.issubset(visited)
    assert v == 0.0
    assert h.homed_position_m is not None
    assert abs(h.homed_position_m - 0.002) < 0.01
    edge = h.homed_position_m
    assert h.update(t + 5.0, pos - 0.2, False) == 0.0
    assert h.homed_position_m == edge


def test_homing_starting_pressed_backs_off_then_completes():
    h = ColumnHomingMachine(switch_dir=-1.0)
    v0 = h.start(0.0, 0.001, True)
    assert h.state == HOMING_BACKOFF
    assert v0 == pytest.approx(h.slow_speed_mps)  # + away from min switch
    # Simulate positions consistently after start's initial velocity command.
    pos = 0.001 + v0 * 0.05
    t = 0.05
    while t < 30.0 and not h.is_homed and h.state != HOMING_FAULT:
        sw = pos <= 0.002
        t += 0.05
        v = h.update(t, pos, sw)
        pos += v * 0.05
    assert h.is_homed and h.state == HOMING_HOMED


def test_homing_unreachable_switch_timeout_faults_with_zero_velocity():
    h = ColumnHomingMachine(switch_dir=-1.0, phase_timeout_s=5.0,
                            total_timeout_s=20.0)
    h.start(0.0, 0.30, False)
    v = 1.0
    t = 0.0
    while t < 8.0 and h.state != HOMING_FAULT:
        t += 1.0
        v = h.update(t, 0.30 - 0.01 * t, False)
    assert h.state == HOMING_FAULT and v == 0.0
    assert h.fault_reason and not h.is_homed and h.homed_position_m is None
    assert h.update(t + 1.0, 0.1, True) == 0.0


def test_homing_stuck_switch_after_backoff_travel_faults():
    h = ColumnHomingMachine(switch_dir=-1.0, backoff_m=0.01)
    h.start(0.0, 0.001, True)
    # Switch stays pressed even as carriage moves away 0.012 m (> backoff_m).
    v = h.update(0.2, 0.001 + 0.012, True)
    assert h.state == HOMING_FAULT and v == 0.0


def test_homing_backwards_clock_and_nan_position_fault():
    h1 = ColumnHomingMachine()
    h1.start(10.0, 0.3, False)
    assert h1.update(5.0, 0.29, False) == 0.0 and h1.state == HOMING_FAULT

    h2 = ColumnHomingMachine()
    h2.start(0.0, 0.3, False)
    assert h2.update(0.1, float('nan'), False) == 0.0
    assert h2.state == HOMING_FAULT
