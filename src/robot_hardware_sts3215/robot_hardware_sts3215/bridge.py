# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure multi-bus controller-cycle bridge for STS3215 joints (#196 slice 2 core).

Implements the ROS-free state machine a thin ``ros2_control`` ``SystemInterface``
(or Python hardware node) calls from ``on_configure`` / ``on_activate`` /
``on_deactivate`` / ``read`` / ``write``:

- ``read`` sync-reads ``present_position`` (56) and ``present_speed`` (58) per
  bus with **bus error isolation** (one disconnected USB/serial bus never
  prevents reading the other two), integrates multi-turn position for
  ``STEP`` column and continuous ``VELOCITY`` wheels via ``MultiTurnTracker``,
  and mirrors ``<mimic multiplier=...>`` joints in software with **zero bus
  writes** to mimic joints.
- Read-side serial dropouts are counted in a dedicated per-servo
  ``_miss_cycles`` streak and trip the shared ``CommandWatchdog`` via
  ``_trip`` once ``max_comm_errors`` consecutive cycles miss a servo. This is
  separate from ``CommandWatchdog.comm_error_count`` because
  ``CommandWatchdog.feed_command`` clears ``comm_error_count`` on every motion
  command, which would otherwise mask persistent read dropouts.
- ``write`` feeds the watchdog only for valid finite commands on an active
  bridge; on watchdog trip / inactive state / non-finite command it sends
  **safe hold targets** (wheels ``0.0`` rad/s velocity, position/STEP joints
  hold measured positions) and never jumps to seed poses. Velocity joints
  absent from ``commands`` default to ``0.0`` so stopping updates to one
  wheel never leaves it spinning at its last command.
- Limit switches: normal ``write`` clamps motion **toward** a pressed switch
  to the measured position (allowing backoff away from the switch, and
  ``soft_min``/``soft_max`` clamping nudges off switch edges). Simultaneous
  min+max switch assertion is treated as wiring fault and trips the watchdog.
  Homing (``step_homing``) deliberately approaches the min switch located
  **between ``soft_min`` and the mechanical endstop**, so its bounded relative
  ``STEP`` writes bypass ``plan_bus_writes`` soft-limit clamping while keeping
  ``MAX_STEP_CHUNK_M`` and 16-bit protocol magnitude bounds.

Column homing completion latches ``home_switch_q_m`` (default ``0.002 m`` per
``hardware-bom.md`` stack-up), issues Feetech turn-count reset ``0x0A``
(``build_reset_turn_count`` — never ``0x06``) and calls
``MultiTurnTracker.reanchor`` so accumulated joint metres stay continuous.
"""

from __future__ import annotations

import math
import time

from robot_hardware_sts3215.driver import Sts3215BusError
from robot_hardware_sts3215.mapping import (
    BusWriteBatch,
    clamp_target,
    ColumnHomingMachine,
    default_robot_mapping,
    HOMING_FAULT,
    MAX_STEP_CHUNK_M,
    MultiTurnTracker,
    plan_bus_writes,
    steps_to_revolute_angle,
    validate_mapping,
)
from robot_hardware_sts3215.protocol import (
    build_reset_turn_count,
    encode_value,
    get_register,
    OperatingMode,
    RESOLUTION_STEPS,
    velocity_steps_to_rad_s,
)
from robot_hardware_sts3215.safety import CommandWatchdog

__all__ = [
    'Sts3215MultiBusBridge',
]

_GOAL_POSITION_ADDR = get_register('goal_position').address  # 42


def _default_turn_reset_sender(bus, servo_id: int) -> None:
    """Write ``0x0A`` turn-count reset packet to a ``Sts3215Bus`` transport."""
    transport = getattr(bus, 'write_raw', None)
    pkt = build_reset_turn_count(int(servo_id))
    if callable(transport):
        transport(pkt)
    else:
        bus._transport.write(pkt)


class Sts3215MultiBusBridge:
    """Multi-bus STS3215 read/write/homing/watchdog bridge (pure Python)."""

    def __init__(self, buses: dict, specs=None, *,
                 monotonic=time.monotonic,
                 watchdog_timeout_s: float = 0.2,
                 max_comm_errors: int = 3,
                 require_column_homed: bool = True,
                 home_switch_q_m: float = 0.002,
                 homing_kwargs: dict | None = None,
                 turn_reset_sender=None) -> None:
        """Validate mapping/buses and initialise trackers, homing and watchdog."""
        seq = tuple(default_robot_mapping() if specs is None else specs)
        validate_mapping(seq)
        self._specs = {s.joint_name: s for s in seq}
        self._physical = [s for s in seq if not s.is_mimic]
        self._mimics = [s for s in seq if s.is_mimic]
        required_buses = {s.bus for s in self._physical}
        missing_buses = sorted(required_buses - set(buses))
        if missing_buses:
            raise ValueError(f'missing bus instances for buses: {missing_buses}')
        self._buses = dict(buses)

        self._mono = monotonic
        self._watchdog = CommandWatchdog(
            timeout_s=float(watchdog_timeout_s),
            max_comm_errors=int(max_comm_errors))
        self._trackers = {
            s.joint_name: MultiTurnTracker(direction=s.direction)
            for s in self._physical
            if s.mode in (OperatingMode.STEP, OperatingMode.VELOCITY)
        }
        self._step_offsets_m = {
            s.joint_name: 0.0 for s in self._physical
            if s.mode == OperatingMode.STEP
        }
        self._step_joints = sorted(self._step_offsets_m)
        for sj in self._step_joints:
            ss = self._specs[sj]
            if not (ss.hard_min < float(home_switch_q_m) < ss.soft_min):
                raise ValueError(
                    f'home_switch_q_m {home_switch_q_m} must sit strictly '
                    f'between hard_min {ss.hard_min} and soft_min {ss.soft_min}')

        hk = dict(homing_kwargs) if homing_kwargs else {}
        self._homing = ColumnHomingMachine(**hk)
        self._was_homed = False
        self._require_column_homed = bool(require_column_homed)
        self._home_switch_q_m = float(home_switch_q_m)
        self._turn_reset_sender = (
            turn_reset_sender if turn_reset_sender is not None
            else _default_turn_reset_sender)

        self.state = 'unconfigured'
        self._measured: dict[str, float] = {}
        self._velocities: dict[str, float] = {}
        self._raw_positions: dict[str, int] = {}
        self._miss_cycles: dict[str, int] = {}
        self.missing_servos: tuple[str, ...] = ()
        self._last_read_t: float | None = None

    # -- lifecycle ---------------------------------------------------------

    def configure(self) -> tuple[bool, str]:
        """Move from ``unconfigured`` to ``inactive``."""
        if self.state != 'unconfigured':
            return False, f'cannot configure from state {self.state!r}'
        self.state = 'inactive'
        return True, ''

    def activate(self, now_s: float | None = None) -> tuple[bool, str]:
        """Enter ``active`` in measured-position hold (needs prior ``read``)."""
        if self.state != 'inactive':
            return False, f'cannot activate from state {self.state!r}'
        if (self._require_column_homed and self._step_joints
                and not self._homing.is_homed):
            return False, 'column homing required before activate (not homed)'
        now = self._now(now_s)
        physical_hold = self._holdable_positions()
        if not physical_hold:
            return False, 'activate requires at least one prior read() measurement'
        self._watchdog.reset_hold(physical_hold, now)
        self.state = 'active'
        return True, ''

    def deactivate(self, now_s: float | None = None) -> tuple[bool, str]:
        """Write safe hold targets and move to ``inactive`` (never seed jump)."""
        self._write_safe_hold(self._now(now_s))
        self.state = 'inactive'
        return True, ''

    def reset_hold_after_inspection(self, now_s: float | None = None) -> dict:
        """Clear a latched watchdog trip into measured hold after inspection.

        Explicit operator action only: motion commands alone never clear a
        tripped watchdog. Leaves watchdog in ``hold`` until the next fresh
        valid ``write`` command calls ``feed_command`` to resume motion.
        """
        now = self._now(now_s)
        hold = self._holdable_positions()
        if not hold:
            raise ValueError('no measured positions available for reset hold')
        self._watchdog.reset_hold(hold, now)
        self._miss_cycles = dict.fromkeys(self._miss_cycles, 0)
        self._write_safe_hold(now)
        return self.get_state()

    # -- sensing -----------------------------------------------------------

    def read(self, now_s: float | None = None, *,
             min_switch_pressed: bool = False,
             max_switch_pressed: bool = False) -> dict:
        """Sync-read physical servos per bus, update joint/mimic state, watchdog.

        Bus-level exceptions and missing individual servo replies isolate to
        the affected bus/servos: other buses still update their measurements.
        Returns :meth:`get_state` snapshot.
        """
        now = self._now(now_s)
        by_bus_ids: dict[str, list[int]] = {}
        for s in self._physical:
            by_bus_ids.setdefault(s.bus, []).append(s.servo_id)

        pos_by_bus: dict[str, dict[int, int]] = {}
        spd_by_bus: dict[str, dict[int, int]] = {}
        for bname in sorted(by_bus_ids):
            ids = by_bus_ids[bname]
            bus = self._buses[bname]
            try:
                pos_by_bus[bname] = bus.sync_read_values(
                    ids, 'present_position', require_all=False)
                spd_by_bus[bname] = bus.sync_read_values(
                    ids, 'present_speed', require_all=False)
            except Exception:  # noqa: BLE001 - isolate serial/USB bus fault
                pos_by_bus[bname] = {}
                spd_by_bus[bname] = {}

        dt_read = (now - self._last_read_t
                   if self._last_read_t is not None else 0.0)
        missing = []
        for s in self._physical:
            rp = pos_by_bus[s.bus].get(s.servo_id)
            rv = spd_by_bus[s.bus].get(s.servo_id)
            if rp is None or rv is None:
                missing.append(s.joint_name)
                self._miss_cycles[s.joint_name] = (
                    self._miss_cycles.get(s.joint_name, 0) + 1)
                continue
            self._miss_cycles[s.joint_name] = 0
            self._raw_positions[s.joint_name] = int(rp)
            prev_q = self._measured.get(s.joint_name)
            q = self._position_from_raw(s, int(rp))
            self._measured[s.joint_name] = q
            if s.mode == OperatingMode.STEP:
                self._velocities[s.joint_name] = (
                    (q - prev_q) / dt_read
                    if prev_q is not None and dt_read > 0.0 else 0.0)
            else:
                # Inverse of rad_s_to_velocity_steps(direction * target).
                self._velocities[s.joint_name] = (
                    velocity_steps_to_rad_s(rv) * s.direction)

        for m in self._mimics:
            master_pos = self._measured.get(m.mimic_of)
            master_vel = self._velocities.get(m.mimic_of)
            if master_pos is not None:
                self._measured[m.joint_name] = m.mimic_multiplier * master_pos
            if master_vel is not None:
                self._velocities[m.joint_name] = m.mimic_multiplier * master_vel

        self.missing_servos = tuple(sorted(missing))
        over = [j for j, c in self._miss_cycles.items()
                if c >= self._watchdog.max_comm_errors]
        if over and self._watchdog.state != 'tripped':
            self._watchdog._trip(
                f'read sync dropout persisted {self._watchdog.max_comm_errors} '
                f'cycles for joints {sorted(over)[:4]}')

        if min_switch_pressed and max_switch_pressed:
            self._watchdog._trip(
                'both min and max column limit switches active simultaneously')
        self._last_read_t = now
        return self.get_state()

    def get_state(self) -> dict:
        """Return fresh snapshot of lifecycle, measurements, watchdog, homing."""
        return {
            'state': self.state,
            'positions': dict(self._measured),
            'velocities': dict(self._velocities),
            'watchdog': self._watchdog.state,
            'reason': self._watchdog.reason,
            'homed': self._homing.is_homed,
            'homing_state': self._homing.state,
            'missing_servos': tuple(self.missing_servos),
        }

    # -- commanding --------------------------------------------------------

    def write(self, commands: dict[str, float], now_s: float | None = None, *,
              min_switch_pressed: bool = False,
              max_switch_pressed: bool = False) -> dict:
        """Write one controller command cycle through watchdog and soft limits.

        On any non-active state, watchdog refusal, non-finite/unknown command,
        or simultaneous switch fault, sends safe hold targets instead of the
        requested motion (never raises on execution/transport faults).
        """
        now = self._now(now_s)
        if min_switch_pressed and max_switch_pressed:
            self._watchdog._trip(
                'both min and max column limit switches active simultaneously')

        if self.state != 'active':
            failed = self._write_safe_hold(now)
            return {'written': False, 'held': True, 'failed_buses': failed,
                    'switch_clamped': False,
                    'reason': f'bridge state {self.state!r} is not active'}

        dec = self._watchdog.evaluate(now)
        # WATCHDOG_HOLD/INIT report allowed=False with tripped=False: a fresh
        # valid write is exactly what feed_command turns into RUN. Only latched
        # trips or deadline timeouts (tripped=True) block here; feed_command
        # below is also guarded against race trips.
        if not dec.allowed and dec.tripped:
            failed = self._write_safe_hold(now)
            return {'written': True, 'held': True, 'failed_buses': failed,
                    'switch_clamped': False,
                    'reason': dec.reason or 'watchdog tripped'}

        # Validate raw caller dict first: non-finite or unknown names must not
        # write partial batches or feed the watchdog.
        try:
            plan_bus_writes(commands, self._specs, measured_positions=self._measured)
        except ValueError as exc:
            failed = self._write_safe_hold(now)
            return {'written': False, 'held': True, 'failed_buses': failed,
                    'switch_clamped': False, 'reason': f'invalid command: {exc}'}

        effective: dict[str, float] = {}
        for s in self._physical:
            if s.joint_name in commands:
                effective[s.joint_name] = float(commands[s.joint_name])
            elif s.mode == OperatingMode.VELOCITY:
                effective[s.joint_name] = 0.0
            elif s.joint_name in self._measured:
                effective[s.joint_name] = float(self._measured[s.joint_name])

        switch_clamped = False
        for sj in self._step_joints:
            if sj not in effective or sj not in self._measured:
                continue
            meas_q = self._measured[sj]
            t = effective[sj]
            if min_switch_pressed and t < meas_q:
                effective[sj] = meas_q
                switch_clamped = True
            if max_switch_pressed and t > meas_q:
                effective[sj] = meas_q
                switch_clamped = True

        if not self._watchdog.feed_command(now):
            failed = self._write_safe_hold(now)
            return {'written': True, 'held': True, 'failed_buses': failed,
                    'switch_clamped': switch_clamped,
                    'reason': self._watchdog.reason or 'watchdog tripped on command'}

        try:
            batches = plan_bus_writes(
                effective, self._specs, measured_positions=self._measured)
        except ValueError as exc:
            failed = self._write_safe_hold(now)
            return {'written': False, 'held': True, 'failed_buses': failed,
                    'switch_clamped': switch_clamped,
                    'reason': f'command planning refused: {exc}'}
        sent, failed_buses = self._send_batches(batches)
        if failed_buses:
            self._watchdog.record_comm_failure(now)
        return {'written': True, 'held': False, 'failed_buses': failed_buses,
                'switch_clamped': switch_clamped, 'batches': sent, 'reason': ''}

    # -- homing ------------------------------------------------------------

    def step_homing(self, now_s: float | None = None, *, start: bool = False,
                    switch_pressed: bool = False, dt_s: float = 0.02) -> dict:
        """Advance column homing one tick and emit bounded relative STEP write.

        Homing intentionally approaches the physical min switch between
        ``soft_min`` and mechanical endstop, so relative step deltas are bounded
        by ``MAX_STEP_CHUNK_M`` and int16 range directly rather than clamped to
        ``soft_min`` (which would stall before reaching the switch). On homing
        completion emits ``0x0A`` turn-count reset and reanchors tracker.
        """
        now = self._now(now_s)
        if not self._step_joints:
            return {'ok': False, 'state': self._homing.state, 'velocity_mps': 0.0,
                    'reason': 'no STEP column joint configured'}
        cj = 'column_lift' if 'column_lift' in self._step_joints else self._step_joints[0]
        spec = self._specs[cj]
        if cj not in self._measured:
            return {'ok': False, 'state': self._homing.state, 'velocity_mps': 0.0,
                    'reason': f'measured {cj} position unavailable (call read first)'}
        meas = self._measured[cj]
        v = (self._homing.start(now, meas, bool(switch_pressed)) if start
             else self._homing.update(now, meas, bool(switch_pressed)))

        if self._homing.state == HOMING_FAULT:
            self._write_safe_hold(now)
            return {'ok': False, 'state': self._homing.state, 'velocity_mps': 0.0,
                    'reason': self._homing.fault_reason}

        if not self._was_homed and self._homing.is_homed:
            self._was_homed = True
            self._turn_reset_sender(self._buses[spec.bus], spec.servo_id)
            if cj in self._raw_positions:
                self._trackers[cj].reanchor(self._raw_positions[cj])
            self._step_offsets_m[cj] = meas - self._home_switch_q_m
            self._measured[cj] = self._home_switch_q_m
            return {'ok': True, 'state': self._homing.state, 'velocity_mps': 0.0,
                    'reason': ''}

        if self._homing.is_homed:
            return {'ok': True, 'state': self._homing.state, 'velocity_mps': 0.0,
                    'reason': ''}

        dt = float(dt_s)
        if not math.isfinite(dt) or dt <= 0.0:
            self._homing.state = HOMING_FAULT
            self._homing.fault_reason = f'non-positive homing dt_s {dt_s!r}'
            self._write_safe_hold(now)
            return {'ok': False, 'state': HOMING_FAULT, 'velocity_mps': 0.0,
                    'reason': self._homing.fault_reason}
        delta_m = max(-MAX_STEP_CHUNK_M, min(MAX_STEP_CHUNK_M, float(v) * dt))
        spm = RESOLUTION_STEPS / spec.lead_m_per_rev
        steps = int(round(spec.direction * delta_m * spm))
        steps = max(-32767, min(32767, steps))
        data = encode_value(steps, 2, sign_bit=15)
        batch = BusWriteBatch(spec.bus, _GOAL_POSITION_ADDR, 2, ((spec.servo_id, data),))
        try:
            self._buses[spec.bus].send_write_batches([batch])
        except Exception as exc:  # noqa: BLE001 - transport failure stops homing
            self._homing.state = HOMING_FAULT
            self._homing.fault_reason = f'homing bus write failed: {exc}'
            self._write_safe_hold(now)
            return {'ok': False, 'state': HOMING_FAULT, 'velocity_mps': 0.0,
                    'reason': self._homing.fault_reason}
        return {'ok': True, 'state': self._homing.state, 'velocity_mps': float(v),
                'reason': ''}

    # -- internals ---------------------------------------------------------

    def _now(self, now_s) -> float:
        v = float(self._mono()) if now_s is None else float(now_s)
        if not math.isfinite(v):
            raise ValueError(f'now_s must be finite, got {now_s!r}')
        return v

    def _position_from_raw(self, spec, raw_pos: int) -> float:
        if spec.joint_name in self._trackers:
            self._trackers[spec.joint_name].update(raw_pos)
        trk = self._trackers.get(spec.joint_name)
        if spec.mode == OperatingMode.STEP:
            spm = RESOLUTION_STEPS / spec.lead_m_per_rev
            tracker_m = (trk.position_steps if trk is not None else 0) / spm
            return tracker_m - self._step_offsets_m[spec.joint_name]
        if spec.mode == OperatingMode.POSITION:
            return steps_to_revolute_angle(spec, raw_pos)
        if spec.mode == OperatingMode.VELOCITY:
            steps = trk.position_steps if trk is not None else 0
            return steps * (2.0 * math.pi / RESOLUTION_STEPS)
        return steps_to_revolute_angle(spec, raw_pos)

    def _holdable_positions(self) -> dict[str, float]:
        """Return physical measured positions that are present and finite."""
        out = {}
        for s in self._physical:
            v = self._measured.get(s.joint_name)
            if v is not None and math.isfinite(v):
                out[s.joint_name] = float(v)
        return out

    def _safe_hold_commands(self) -> dict[str, float]:
        """Safe per-joint hold: wheels 0 rad/s, positions measured (if known)."""
        out: dict[str, float] = {}
        for s in self._physical:
            if s.mode == OperatingMode.VELOCITY:
                out[s.joint_name] = 0.0
            else:
                v = self._measured.get(s.joint_name)
                if v is not None and math.isfinite(v):
                    out[s.joint_name] = clamp_target(s, v)
        return out

    def _write_safe_hold(self, now_s: float) -> list[str]:
        """Best-effort safe hold write across all buses (never raises)."""
        try:
            batches = plan_bus_writes(
                self._safe_hold_commands(), self._specs,
                measured_positions=self._measured)
        except Exception:  # noqa: BLE001 - emergency hold must never throw
            return ['planning_failed']
        _sent, failed = self._send_batches(batches)
        return failed

    def _send_batches(self, batches) -> tuple[int, list[str]]:
        """Dispatch batches grouped by bus; isolate per-bus write errors."""
        by_bus: dict[str, list[BusWriteBatch]] = {}
        for b in batches:
            by_bus.setdefault(b.bus, []).append(b)
        sent = 0
        failed = []
        for bname in sorted(by_bus):
            try:
                sent += int(self._buses[bname].send_write_batches(by_bus[bname]))
            except (Sts3215BusError, OSError, RuntimeError, ValueError):
                failed.append(bname)
            except Exception:  # noqa: BLE001 - serial driver-specific errors
                failed.append(bname)
        return sent, failed
