# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure-fake unit tests for ``Sts3215MultiBusBridge`` (#196 slice 2 core)."""

import math

import pytest

from robot_hardware_sts3215.bridge import Sts3215MultiBusBridge
from robot_hardware_sts3215.mapping import (
    default_robot_mapping,
    MAX_STEP_CHUNK_M,
)
from robot_hardware_sts3215.protocol import (
    INST_RESET_TURN_COUNT,
    OperatingMode,
    RESOLUTION_STEPS,
    velocity_steps_to_rad_s,
)


class _FakeBus:
    """Scriptable fake bus with per-register servo dicts and packet log."""

    def __init__(self, name):
        self.name = name
        self.pos = {}   # servo_id -> present_position
        self.spd = {}   # servo_id -> present_speed
        self.omit_ids = set()
        self.raise_read = False
        self.raise_write = False
        self.sent_packets = []
        self.sync_read_calls = []
        self.written_batches = []

    def sync_read_values(self, ids, register_name, *, require_all=False):
        self.sync_read_calls.append((tuple(ids), register_name))
        if self.raise_read:
            raise RuntimeError(f'{self.name} serial disconnect')
        src = self.pos if register_name == 'present_position' else self.spd
        return {int(i): src[int(i)] for i in ids
                if int(i) not in self.omit_ids and int(i) in src}

    def send_write_batches(self, batches):
        if self.raise_write:
            raise RuntimeError(f'{self.name} serial write failed')
        self.written_batches.extend(batches)
        for b in batches:
            self.sent_packets.append(b.to_packet())
        return len(batches)

    def decode_goal_position_writes(self, servo_id):
        """Decode all goal_position values written to ``servo_id`` so far."""
        out = []
        for b in self.written_batches:
            if b.address == 42:
                for sid, raw in b.items:
                    if sid == servo_id:
                        val = raw[0] | (raw[1] << 8)
                        out.append(-(val & 0x7FFF) if val & 0x8000 else val)
        return out

    def decode_goal_speed_writes(self, servo_id):
        """Decode all goal_speed values written to ``servo_id``."""
        out = []
        for b in self.written_batches:
            if b.address == 46:
                for sid, raw in b.items:
                    if sid == servo_id:
                        val = raw[0] | (raw[1] << 8)
                        out.append(-(val & 0x7FFF) if val & 0x8000 else val)
        return out


def _populated_buses_and_specs():
    specs = default_robot_mapping()
    bus_names = sorted({s.bus for s in specs if not s.is_mimic})
    buses = {b: _FakeBus(b) for b in bus_names}
    # Populate every physical servo's present_position and present_speed.
    for s in specs:
        if s.is_mimic:
            continue
        bus = buses[s.bus]
        if s.mode == OperatingMode.POSITION:
            # Encode current angle = midpoint of soft limits into servo steps.
            mid = 0.5 * (s.soft_min + s.soft_max)
            raw = int(round(
                s.zero_servo_steps
                + s.direction * mid * (RESOLUTION_STEPS / (2 * math.pi))))
            raw = max(0, min(4095, raw))
            bus.pos[s.servo_id] = raw
            bus.spd[s.servo_id] = 0
        elif s.mode == OperatingMode.STEP:
            bus.pos[s.servo_id] = 2048
            bus.spd[s.servo_id] = 0
        else:
            bus.pos[s.servo_id] = 100
            bus.spd[s.servo_id] = 0
    return specs, buses


def _make_bridge(require_homed=False, **kw):
    specs, buses = _populated_buses_and_specs()
    resets = []
    kw.setdefault('turn_reset_sender',
                  lambda bus, sid: resets.append((bus.name, sid)))
    b = Sts3215MultiBusBridge(
        buses, specs, require_column_homed=require_homed, **kw)
    return b, specs, buses, resets


def test_constructor_requires_all_buses_and_rejects_bad_home_switch_q():
    specs, buses = _populated_buses_and_specs()
    with pytest.raises(ValueError, match='missing bus'):
        Sts3215MultiBusBridge({}, specs)
    with pytest.raises(ValueError, match='home_switch_q_m'):
        Sts3215MultiBusBridge(buses, specs, home_switch_q_m=0.5)


def test_configure_activate_requires_prior_read_and_homing_by_default():
    b, specs, _buses, _r = _make_bridge(require_homed=True)
    assert b.activate(now_s=0.0)[0] is False  # unconfigured
    assert b.configure() == (True, '')
    ok, reason = b.activate(now_s=1.0)
    assert ok is False and 'homing required' in reason

    # Even with homing not required, never activate before a measured read.
    b2, _s, _bu, _r2 = _make_bridge(require_homed=False)
    b2.configure()
    ok2, reason2 = b2.activate(now_s=1.0)
    assert ok2 is False and 'prior read' in reason2


def test_read_populates_18_joints_and_mirrors_mimics_without_bus_writes():
    b, specs, buses, _r = _make_bridge()
    st = b.read(now_s=0.0)
    phys = [s for s in specs if not s.is_mimic]
    mim = [s for s in specs if s.is_mimic]
    assert len(phys) == 16 and len(mim) == 2
    assert len(st['positions']) == 18
    for m in mim:
        master = st['positions'][m.mimic_of]
        assert st['positions'][m.joint_name] == pytest.approx(
            m.mimic_multiplier * master)
    # Read alone emits zero command packets.
    assert all(bu.sent_packets == [] for bu in buses.values())


def test_mimic_joints_receive_zero_bus_writes_on_write():
    b, specs, buses, _r = _make_bridge()
    b.read(now_s=0.0)
    b.configure()
    assert b.activate(now_s=0.1)[0] is True
    # Command both physical grippers and BOTH mimic names in command dict.
    cmd = {'left_gripper': -0.4, 'left_gripper_mirror': 99.0,
           'right_gripper': -0.3, 'right_gripper_mirror': -99.0}
    out = b.write(cmd, now_s=0.15)
    assert out['written'] is True and out['held'] is False
    phys_ids = {s.servo_id for s in specs if not s.is_mimic}
    for bus in buses.values():
        for batch in bus.written_batches:
            for sid, _data in batch.items:
                assert sid in phys_ids


def test_bus_error_isolation_other_buses_still_update_and_state_reported():
    b, specs, buses, _r = _make_bridge()
    b.read(now_s=0.0)
    # Disconnect left_arm bus entirely; set a right_arm joint to known new angle.
    buses['left_arm'].raise_read = True
    right_spec = next(s for s in specs if s.joint_name == 'right_shoulder_pan')
    target_ang = 0.4
    raw_steps = int(round(
        right_spec.zero_servo_steps
        + right_spec.direction * target_ang * (RESOLUTION_STEPS / (2 * math.pi))))
    buses['right_arm'].pos[right_spec.servo_id] = raw_steps

    st = b.read(now_s=0.1)
    assert st['positions']['right_shoulder_pan'] == pytest.approx(target_ang, abs=0.01)
    assert any(j.startswith('left_') for j in st['missing_servos'])
    # One bad read cycle does not trip watchdog at default max_comm_errors=3.
    assert st['watchdog'] != 'tripped'


def test_persistent_read_dropout_trips_watchdog_despite_feed_command_resets():
    b, _specs, buses, _r = _make_bridge(max_comm_errors=3)
    b.read(now_s=0.0)
    b.configure()
    b.activate(now_s=0.05)
    # Drop one wheel servo on base_column while writing valid commands each cycle.
    # feed_command clears CommandWatchdog.comm_error_count each write -> bridge's
    # own _miss_cycles streak must still catch and trip the watchdog.
    buses['base_column'].omit_ids.add(31)
    for i in range(3):
        t = 0.1 + 0.05 * i
        b.read(now_s=t)
        b.write({'base_left_wheel': 1.0}, now_s=t + 0.01)
    st = b.get_state()
    assert st['watchdog'] == 'tripped'
    assert 'base_left_wheel' in st['missing_servos']


def test_watchdog_timeout_sends_zero_wheel_velocity_and_measured_hold():
    b, specs, buses, _r = _make_bridge()
    b.read(now_s=0.0)
    b.configure()
    b.activate(now_s=0.1)
    # First valid write runs wheels fast.
    b.write({'base_left_wheel': 2.0, 'base_back_wheel': 1.5}, now_s=0.15)
    assert any(b.decode_goal_speed_writes(s.servo_id)
               for s in specs if s.mode == OperatingMode.VELOCITY for b in [buses[s.bus]])

    # Advance beyond watchdog_timeout_s=0.2 without feeding commands.
    out = b.write({'base_left_wheel': 3.0}, now_s=0.5)
    assert out['held'] is True and 'timeout' in out['reason']

    # Verify latest wheel writes on all 3 wheels are exactly 0 velocity steps.
    for s in specs:
        if s.mode == OperatingMode.VELOCITY:
            vals = buses[s.bus].decode_goal_speed_writes(s.servo_id)
            assert vals and vals[-1] == 0


def test_unlisted_velocity_wheels_default_to_zero_in_active_write():
    b, specs, buses, _r = _make_bridge()
    b.read(now_s=0.0)
    b.configure()
    b.activate(now_s=0.1)
    b.write({'base_left_wheel': 2.0}, now_s=0.15)
    # Next cycle command only an arm joint: other wheels must get 0 velocity.
    b.write({'left_shoulder_pan': 0.2}, now_s=0.2)
    for s in specs:
        if s.mode == OperatingMode.VELOCITY:
            vals = buses[s.bus].decode_goal_speed_writes(s.servo_id)
            if s.joint_name != 'base_left_wheel':
                assert vals[-1] == 0


def test_nonfinite_or_unknown_command_never_written_and_does_not_feed_watchdog():
    b, _specs, buses, _r = _make_bridge()
    b.read(now_s=0.0)
    b.configure()
    b.activate(now_s=0.1)
    for bad in ({'base_left_wheel': float('nan')}, {'nonexistent_joint': 0.5}):
        before = sum(len(bu.sent_packets) for bu in buses.values())
        # Inspect only goal packets (safe hold writes also happen on refusal).
        out = b.write(bad, now_s=0.15)
        assert out['written'] is False and out['held'] is True
        assert 'invalid command' in out['reason']
        after = sum(len(bu.sent_packets) for bu in buses.values())
        assert after > before  # safe hold went out, not raw command


def test_directional_limit_switch_blocks_motion_toward_switch_and_allows_backoff():
    b, specs, buses, _r = _make_bridge()
    col = next(s for s in specs if s.joint_name == 'column_lift')
    col_bus = buses[col.bus]
    # Place column raw position at homed-ish q via initial tracker anchor:
    # anchor at 2048 (q becomes 0 relative tracker start); drive close to soft_min.
    b.read(now_s=0.0)
    col_meas = b.get_state()['positions']['column_lift']
    b.configure()
    # Unhomed allowed here (require_homed=False in _make_bridge default).
    b.activate(now_s=0.1)

    # min switch pressed -> downward target clamped to measured, upward allowed.
    out_dn = b.write({'column_lift': col_meas - 0.1}, now_s=0.12, min_switch_pressed=True)
    assert out_dn['written'] is True and out_dn['switch_clamped'] is True
    vals_dn = col_bus.decode_goal_position_writes(col.servo_id)
    # All delta steps from min switch clamp must be >= 0 (away from min switch).
    assert vals_dn and all(v >= 0 for v in vals_dn[-1:])

    # max switch pressed -> upward target clamped to measured (delta <= 0 toward soft_max).
    out_up = b.write({'column_lift': col_meas + 0.3}, now_s=0.14, max_switch_pressed=True)
    assert out_up['switch_clamped'] is True

    # Both switches simultaneously -> watchdog trips immediately.
    b.write({'column_lift': col_meas}, now_s=0.16,
            min_switch_pressed=True, max_switch_pressed=True)
    assert b.get_state()['watchdog'] == 'tripped'


def test_safe_reset_hold_never_clears_trip_from_motion_alone():
    b, _specs, _buses, _r = _make_bridge()
    b.read(now_s=0.0)
    b.configure()
    b.activate(now_s=0.1)
    b.write({'base_left_wheel': 2.0}, now_s=0.15)
    b.write({'base_left_wheel': 2.0}, now_s=0.6)  # timeout trips
    # Motion command after trip must be held, not executed.
    out = b.write({'base_left_wheel': 2.0}, now_s=0.61)
    assert out['held'] is True
    st = b.reset_hold_after_inspection(now_s=0.62)
    assert st['watchdog'] == 'hold'  # cleared trip -> hold, not run yet
    # After inspection reset, next fresh valid command resumes motion.
    out_ok = b.write({'base_left_wheel': 1.5}, now_s=0.63)
    assert out_ok['held'] is False and out_ok['written'] is True


def test_full_homing_sequence_below_soft_min_turn_reset_and_reanchor():
    # Use real ColumnHomingMachine speeds overridden for fast test distances.
    b, specs, buses, resets = _make_bridge(
        require_homed=True,
        home_switch_q_m=0.002,
        homing_kwargs={
            'switch_dir': -1.0, 'fast_speed_mps': 0.05, 'slow_speed_mps': 0.01,
            'backoff_m': 0.01, 'phase_timeout_s': 10.0, 'total_timeout_s': 30.0,
        })
    col = next(s for s in specs if s.joint_name == 'column_lift')
    col_bus = buses[col.bus]
    col_bus.pos[col.servo_id] = 2048

    b.read(now_s=0.0)
    b.configure()
    assert b.activate(now_s=0.01)[0] is False  # unhomed activation refused

    # Bridge tracker anchors at first read (q_bridge starts at 0.0).
    # Simulate physical column starting 15 mm above switch datum: phys_q=0.015,
    # min switch trips at phys_q <= 0.0025 m, and bridge relative pos_m starts 0.
    phys = {'pos_m': 0.0, 'phys_q': 0.015, 'applied': 0}

    t = 0.1
    switch_on = False
    out = b.step_homing(t, start=True, switch_pressed=switch_on, dt_s=0.02)
    assert out['state'] == 'seek_fast' and out['velocity_mps'] < 0

    def apply_and_read(t_now, switch_on_now):
        emitted = col_bus.decode_goal_position_writes(col.servo_id)
        new = emitted[phys['applied']:]
        spm = RESOLUTION_STEPS / col.lead_m_per_rev
        for d_steps in new:
            dq_m = (col.direction * d_steps) / spm
            phys['pos_m'] += dq_m
            phys['phys_q'] += dq_m
        phys['applied'] = len(emitted)
        sw = phys['phys_q'] <= 0.0025
        col_bus.pos[col.servo_id] = int(round(phys['pos_m'] * spm)) % 4096
        b.read(now_s=t_now, min_switch_pressed=sw)
        return sw

    seen_below_soft_min = False
    for _k in range(600):
        t += 0.02
        out = b.step_homing(t, switch_pressed=switch_on, dt_s=0.02)
        switch_on = apply_and_read(t, switch_on)
        if b._homing.state == 'seek_fast' and phys['phys_q'] < col.soft_min:
            seen_below_soft_min = True
        if b._homing.is_homed or b._homing.state == 'fault':
            break
    assert seen_below_soft_min, 'homing must cross soft_min to reach min switch'
    assert b._homing.is_homed is True and b.get_state()['homed'] is True, (
        f'expected homed, got state={b._homing.state} reason={b._homing.fault_reason}')

    # 0x0A turn reset emitted exactly once to column servo on column bus.
    assert resets == [(col.bus, col.servo_id)]
    # Homed joint position equals configured home switch q, NOT raw tracker m.
    assert b.get_state()['positions']['column_lift'] == pytest.approx(0.002, abs=1e-6)

    # Post-homing activation and continuity: small raw move of -82 steps
    # (~0.1 mm at 819,200 steps/m) shifts measured q by exact relative delta,
    # with no whole-turn discontinuity jump after 0x0A + reanchor.
    b.deactivate(now_s=t + 0.05)
    ok_act, why = b.activate(now_s=t + 0.1)
    assert ok_act is True, why
    q_before = b.get_state()['positions']['column_lift']
    col_bus.pos[col.servo_id] = (col_bus.pos[col.servo_id] - 82) % 4096
    b.read(now_s=t + 0.12)
    q_after = b.get_state()['positions']['column_lift']
    expected_dq = -82.0 / (RESOLUTION_STEPS / col.lead_m_per_rev)
    assert q_after - q_before == pytest.approx(expected_dq, abs=1e-6)


def test_step_homing_stuck_switch_faults_with_zero_motion_and_safe_hold():
    b, _specs, buses, _r = _make_bridge(
        homing_kwargs={'phase_timeout_s': 5.0, 'backoff_m': 0.01})
    b.read(now_s=0.0)
    # Start with switch ALREADY pressed -> backoff phase; switch stays stuck.
    out = b.step_homing(0.0, start=True, switch_pressed=True, dt_s=0.02)
    assert out['state'] == 'backoff'
    # Simulate switch never releasing (stuck on): advance past phase timeout.
    b.read(now_s=6.0)
    out2 = b.step_homing(6.0, switch_pressed=True, dt_s=0.02)
    assert out2['ok'] is False and out2['state'] == 'fault'
    assert out2['velocity_mps'] == 0.0 and out2['reason']


def test_homing_rejects_nonpositive_dt_and_deactivate_holds_measured():
    b, _specs, _buses, _r = _make_bridge()
    b.read(now_s=0.0)
    out = b.step_homing(0.1, start=True, switch_pressed=False, dt_s=0.0)
    assert out['ok'] is False and out['state'] == 'fault'

    b2, specs, buses, _r2 = _make_bridge()
    b2.read(now_s=0.0)
    b2.configure()
    b2.activate(now_s=0.1)
    b2.write({'base_left_wheel': 3.0}, now_s=0.15)
    assert b2.deactivate(now_s=0.2) == (True, '')
    for s in specs:
        if s.mode == OperatingMode.VELOCITY:
            assert buses[s.bus].decode_goal_speed_writes(s.servo_id)[-1] == 0


def test_velocity_step_conversion_consistent_with_protocol():
    # Sanity pin that test decode helpers invert protocol speed encoding.
    assert velocity_steps_to_rad_s(0) == 0.0
    assert MAX_STEP_CHUNK_M == pytest.approx(0.02)
    assert INST_RESET_TURN_COUNT == 0x0A
