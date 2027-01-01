# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Joint/mimic/bus mapping, multi-turn ball-screw column math and homing model.

Matches ``ros2_control.xacro``: 16 joints declare a ``<command_interface>``
(3 omniwheels in velocity mode, column lift, 10 arm revolute joints and 2
driven gripper joints) and 2 gripper mirror joints are ``<mimic multiplier="-1">``
state-only joints with **no physical servo** of their own (SO-101 linkage).

Default bus/servo-ID layout follows the 3-bus plan in ``hardware-bom.md``:
left arm bus IDs 11..16, right arm bus IDs 21..26, base+column bus IDs 31..34.
Servo IDs are configurable bench parameters (kits ship overlapping IDs and
must be re-ID'd one servo at a time before chaining).

Column drive note (issue #185 / #196): single-turn position mode spans one
motor revolution = one screw lead, far less than column travel. The selected
first-body drivetrain keeps the STS3215 but uses a 20 mm lead SFS1620 ball
screw (hardware-bom.md v1.2): one motor revolution is 20 mm of travel, so the
0.45 m stroke is 22.5 motor revolutions and the 45 rpm servo gives 15 mm/s
no-load. ``column_lift`` therefore defaults to Feetech ``STEP`` operating
mode (mode 3, relative signed step moves of at most ``MAX_STEP_CHUNK_M`` per
command), paired with homing on a hardware limit switch, soft limits strictly
inside hard endstops, and a fail-safe normally-closed brake on the screw.
The 20 mm lead is a purchased-part decision still to be confirmed by measuring
the delivered screw on the bench before flashing ``lead_m_per_rev``.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from robot_hardware_sts3215.protocol import (
    build_sync_write,
    encode_value,
    OperatingMode,
    rad_s_to_velocity_steps,
    RESOLUTION_STEPS,
)

__all__ = [
    'BusWriteBatch',
    'ColumnHomingMachine',
    'ColumnScrewModel',
    'HOMING_BACKOFF',
    'HOMING_FAULT',
    'HOMING_HOMED',
    'HOMING_IDLE',
    'HOMING_SEEK_FAST',
    'HOMING_SEEK_SLOW',
    'JointBusSpec',
    'MAX_STEP_CHUNK_M',
    'MultiTurnTracker',
    'clamp_target',
    'default_robot_mapping',
    'plan_bus_writes',
    'revolute_angle_to_steps',
    'steps_to_revolute_angle',
    'unwrap_single_turn_delta',
    'validate_mapping',
]

MAX_STEP_CHUNK_M = 0.02

HOMING_IDLE = 'idle'
HOMING_SEEK_FAST = 'seek_fast'
HOMING_BACKOFF = 'backoff'
HOMING_SEEK_SLOW = 'seek_slow'
HOMING_HOMED = 'homed'
HOMING_FAULT = 'fault'

_GOAL_POSITION_ADDR = 42
_GOAL_SPEED_ADDR = 46


@dataclass(frozen=True)
class JointBusSpec:
    """One URDF joint's physical servo mapping or mimic relationship."""

    joint_name: str
    bus: str
    servo_id: int | None
    mode: OperatingMode
    joint_kind: str
    direction: float = 1.0
    zero_servo_steps: int = 2048
    hard_min: float = 0.0
    hard_max: float = 1.0
    soft_min: float = 0.0
    soft_max: float = 1.0
    lead_m_per_rev: float = 0.020
    mimic_of: str | None = None
    mimic_multiplier: float = -1.0

    def __post_init__(self) -> None:
        """Validate IDs, mimic symmetry, direction and strict soft limits."""
        if not self.joint_name or not self.bus:
            raise ValueError('joint_name and bus must be non-empty')
        if not math.isfinite(self.direction) or self.direction == 0.0:
            raise ValueError(f'direction must be finite nonzero, got {self.direction}')
        if self.servo_id is None:
            if self.mimic_of is None:
                raise ValueError(
                    f'{self.joint_name}: servo_id None requires mimic_of')
            if self.mimic_multiplier == 0.0:
                raise ValueError(f'{self.joint_name}: zero mimic_multiplier')
        else:
            if self.mimic_of is not None:
                raise ValueError(
                    f'{self.joint_name}: physical servo cannot also be mimic')
            sid = self.servo_id
            if int(sid) != sid or not (0 <= sid <= 253):
                raise ValueError(f'{self.joint_name}: invalid servo_id {sid}')
        if not (self.hard_min < self.soft_min <= self.soft_max < self.hard_max):
            raise ValueError(
                f'{self.joint_name}: soft [{self.soft_min}, {self.soft_max}] '
                f'must sit strictly inside hard [{self.hard_min}, '
                f'{self.hard_max}]')
        if self.lead_m_per_rev <= 0.0:
            raise ValueError('lead_m_per_rev must be positive')

    @property
    def is_mimic(self) -> bool:
        """Return True when this joint has no physical servo of its own."""
        return self.servo_id is None


@dataclass(frozen=True)
class BusWriteBatch:
    """One contiguous SYNC WRITE group on one serial bus and register."""

    bus: str
    address: int
    data_size: int
    items: tuple[tuple[int, bytes], ...]

    def to_packet(self) -> bytes:
        """Serialize this batch as a protocol-v1 SYNC WRITE packet."""
        return build_sync_write(self.address, self.data_size, self.items)


def clamp_target(spec: JointBusSpec, value: float) -> float:
    """Clamp a joint command into ``[soft_min, soft_max]`` (rejects NaN/inf)."""
    v = float(value)
    if not math.isfinite(v):
        raise ValueError(f'{spec.joint_name}: non-finite command {value!r}')
    return min(spec.soft_max, max(spec.soft_min, v))


def revolute_angle_to_steps(spec: JointBusSpec, angle_rad: float) -> int:
    """Convert revolute joint angle (rad) to signed servo position steps."""
    angle = float(angle_rad)
    if not math.isfinite(angle):
        raise ValueError(f'non-finite angle {angle_rad!r}')
    delta = spec.direction * angle * (RESOLUTION_STEPS / (2.0 * math.pi))
    return int(spec.zero_servo_steps + round(delta))


def steps_to_revolute_angle(spec: JointBusSpec, steps: float) -> float:
    """Convert servo position steps back to revolute joint angle (rad)."""
    delta_steps = float(steps) - float(spec.zero_servo_steps)
    return (delta_steps / float(RESOLUTION_STEPS)) * (2.0 * math.pi) / spec.direction


def validate_mapping(specs) -> None:
    """Validate joint-name, per-bus servo-ID uniqueness and mimic targets."""
    seq = tuple(specs.values()) if isinstance(specs, dict) else tuple(specs)
    names = [s.joint_name for s in seq]
    if len(set(names)) != len(names):
        raise ValueError('duplicate joint_name entries in mapping')
    by_name = {s.joint_name: s for s in seq}
    seen_bus_ids = set()
    for s in seq:
        if s.servo_id is not None:
            key = (s.bus, s.servo_id)
            if key in seen_bus_ids:
                raise ValueError(f'duplicate servo ID on bus {s.bus}: {s.servo_id}')
            seen_bus_ids.add(key)
        if s.mimic_of is not None:
            if s.mimic_of not in by_name:
                raise ValueError(f'{s.joint_name}: mimic_of {s.mimic_of!r} missing')
            master = by_name[s.mimic_of]
            if master.is_mimic:
                raise ValueError(f'{s.joint_name}: mimic_of cannot be a mimic')
            if master.bus != s.bus:
                raise ValueError(f'{s.joint_name}: mimic across different buses')


def plan_bus_writes(
        commands_by_joint, specs, measured_positions=None) -> list[BusWriteBatch]:
    """Plan SYNC WRITE batches for physical servos only, clamped and encoded.

    Rules:
    - unknown joint names raise ``ValueError`` (typos never silently dropped);
    - mimic-only joints are skipped (only the 16 physical servos get writes);
    - non-finite commands raise ``ValueError`` before anything is written;
    - position/velocity commands clamp to ``soft_min``/``soft_max`` first;
    - ``STEP`` mode joints (column) require their measured position in
      ``measured_positions`` and command a bounded relative step delta
      (never an absolute single-turn angle); batch items are sorted by
      ``servo_id`` so emitted bytes are deterministic.
    """
    spec_map = specs if isinstance(specs, dict) else {s.joint_name: s for s in specs}
    validate_mapping(spec_map)
    unknown = sorted(set(commands_by_joint) - set(spec_map))
    if unknown:
        raise ValueError(f'commands contain unknown joints: {unknown}')

    groups: dict[tuple[str, int, int], list[tuple[int, bytes]]] = {}
    for jname in sorted(commands_by_joint):
        spec = spec_map[jname]
        target = clamp_target(spec, commands_by_joint[jname])
        if spec.is_mimic:
            continue
        if spec.mode == OperatingMode.VELOCITY:
            steps = rad_s_to_velocity_steps(spec.direction * target)
            data = encode_value(steps, 2, sign_bit=15)
            key = (spec.bus, _GOAL_SPEED_ADDR, 2)
        elif spec.mode == OperatingMode.POSITION:
            if spec.joint_kind != 'revolute':
                raise ValueError(
                    f'{jname}: POSITION mapping supports revolute kind here')
            steps = revolute_angle_to_steps(spec, target)
            data = encode_value(steps, 2, sign_bit=15)
            key = (spec.bus, _GOAL_POSITION_ADDR, 2)
        elif spec.mode == OperatingMode.STEP:
            if measured_positions is None or jname not in measured_positions:
                raise ValueError(
                    f'{jname}: STEP mode requires measured_positions[{jname!r}]')
            meas = float(measured_positions[jname])
            if not math.isfinite(meas):
                raise ValueError(f'{jname}: non-finite measured position')
            delta_m = target - meas
            chunk_m = max(-MAX_STEP_CHUNK_M, min(MAX_STEP_CHUNK_M, delta_m))
            steps_per_m = RESOLUTION_STEPS / spec.lead_m_per_rev
            steps = int(round(spec.direction * chunk_m * steps_per_m))
            steps = max(-32767, min(32767, steps))
            data = encode_value(steps, 2, sign_bit=15)
            key = (spec.bus, _GOAL_POSITION_ADDR, 2)
        else:
            raise ValueError(f'{jname}: unsupported mode {spec.mode!r}')
        groups.setdefault(key, []).append((spec.servo_id, data))

    batches = []
    for bus, addr, size in sorted(groups):
        items = tuple(sorted(groups[(bus, addr, size)], key=lambda it: it[0]))
        batches.append(BusWriteBatch(bus, addr, size, items))
    return batches


@dataclass(frozen=True)
class ColumnScrewModel:
    """Linear travel <-> screw rotation conversion for a ball-screw column."""

    lead_m_per_rev: float = 0.020
    steps_per_rev: int = RESOLUTION_STEPS
    direction: float = 1.0

    def __post_init__(self) -> None:
        """Validate positive lead and resolution and nonzero direction."""
        if self.lead_m_per_rev <= 0.0 or self.steps_per_rev <= 0:
            raise ValueError('lead_m_per_rev and steps_per_rev must be positive')
        if self.direction not in (-1.0, 1.0):
            raise ValueError('direction must be +1.0 or -1.0')

    @property
    def steps_per_metre(self) -> float:
        """Return encoder steps per metre of column travel."""
        return float(self.steps_per_rev) / float(self.lead_m_per_rev)

    def delta_m_to_steps(self, delta_m: float) -> int:
        """Convert column displacement in metres to signed screw steps."""
        return int(round(self.direction * float(delta_m) * self.steps_per_metre))

    def steps_to_delta_m(self, steps: float) -> float:
        """Convert signed screw steps to column displacement in metres."""
        return float(steps) / (self.direction * self.steps_per_metre)

    def revolutions_for_stroke(self, stroke_m: float) -> float:
        """Return screw revolutions required for a column stroke in metres."""
        return float(stroke_m) / float(self.lead_m_per_rev)


def unwrap_single_turn_delta(
        prev_raw: int, curr_raw: int,
        resolution: int = RESOLUTION_STEPS) -> tuple[int, bool]:
    """Return ``(signed_delta_steps, wrapped)`` across one encoder wrap point.

    Uses shortest circular difference on ``0..resolution-1``: a step count
    equal to exactly half a revolution is mapped to negative direction
    (inherently ambiguous at half a turn per sample; callers must sample
    faster than half a revolution per period).
    """
    res = int(resolution)
    if res <= 0:
        raise ValueError('resolution must be positive')
    a = int(prev_raw) % res
    b = int(curr_raw) % res
    diff = b - a
    delta = (diff % res)
    if delta >= res // 2 and delta != 0:
        delta -= res
    return int(delta), delta != diff


class MultiTurnTracker:
    """Accumulate unwrapped motor steps from single-turn position readings."""

    def __init__(self, resolution: int = RESOLUTION_STEPS,
                 direction: float = 1.0) -> None:
        """Initialise an unanchored tracker at zero accumulated steps."""
        if resolution <= 0:
            raise ValueError('resolution must be positive')
        self._resolution = int(resolution)
        self._direction = float(direction)
        self._prev: int | None = None
        self._total = 0

    @property
    def position_steps(self) -> int:
        """Return accumulated signed steps relative to anchor/reanchor."""
        return self._total

    def update(self, raw_position: int) -> int:
        """Integrate one new raw single-turn reading; return total steps."""
        raw = int(raw_position) % self._resolution
        if self._prev is None:
            self._prev = raw
            return self._total
        delta, _wrapped = unwrap_single_turn_delta(
            self._prev, raw, self._resolution)
        self._total += int(round(self._direction * delta))
        self._prev = raw
        return self._total

    def reanchor(self, raw_position: int) -> None:
        """Re-anchor wrap reference without integrating a discontinuity jump.

        Use after a turn-count reset (``0x0A``) or power-cycle where the
        servo's raw position jumps by whole turns: accumulated ``_total``
        stays continuous and only subsequent small deltas integrate.
        """
        self._prev = int(raw_position) % self._resolution


class ColumnHomingMachine:
    """Pure homing state machine for a limit-switch-referenced ball-screw lift.

    Velocity commands returned are in **column metres per second** (+/- in
    joint travel direction). Normal operation soft limits apply *after*
    homing; homing deliberately approaches the physical min limit switch
    (located between soft_min and the mechanical endstop), then backs off
    and approaches slowly to record the repeatable switch edge position.
    Any timeout, backwards clock, non-finite position or stuck switch enters
    ``fault`` and commands zero velocity immediately (never drives into a
    hard stop on a stuck/missing switch).
    """

    def __init__(self, *, switch_dir: float = -1.0,
                 fast_speed_mps: float = 0.012,
                 slow_speed_mps: float = 0.004,
                 backoff_m: float = 0.01,
                 phase_timeout_s: float = 60.0,
                 total_timeout_s: float = 180.0,
                 max_seek_travel_m: float = 0.60) -> None:
        """Configure switch approach direction, speeds and safety deadlines."""
        if switch_dir not in (-1.0, 1.0):
            raise ValueError('switch_dir must be +1.0 or -1.0')
        for name, val in (('fast_speed_mps', fast_speed_mps),
                          ('slow_speed_mps', slow_speed_mps),
                          ('backoff_m', backoff_m),
                          ('phase_timeout_s', phase_timeout_s),
                          ('total_timeout_s', total_timeout_s),
                          ('max_seek_travel_m', max_seek_travel_m)):
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f'{name} must be positive and finite')
        if slow_speed_mps >= fast_speed_mps:
            raise ValueError('slow_speed_mps must be below fast_speed_mps')
        self.switch_dir = float(switch_dir)
        self.fast_speed_mps = float(fast_speed_mps)
        self.slow_speed_mps = float(slow_speed_mps)
        self.backoff_m = float(backoff_m)
        self.phase_timeout_s = float(phase_timeout_s)
        self.total_timeout_s = float(total_timeout_s)
        self.max_seek_travel_m = float(max_seek_travel_m)
        self.state = HOMING_IDLE
        self.fault_reason = ''
        self._homed_m: float | None = None
        self._start_t = 0.0
        self._phase_t = 0.0
        self._start_m = 0.0
        self._phase_m = 0.0

    @property
    def homed_position_m(self) -> float | None:
        """Return measured switch-edge position once HOMED, else None."""
        return self._homed_m if self.state == HOMING_HOMED else None

    @property
    def is_homed(self) -> bool:
        """Return True only in the HOMED state."""
        return self.state == HOMING_HOMED

    def _enter(self, state: str, now_s: float, measured_m: float) -> None:
        self.state = state
        self._phase_t = float(now_s)
        self._phase_m = float(measured_m)

    def _trip_fault(self, reason: str) -> float:
        self.state = HOMING_FAULT
        self.fault_reason = reason
        self._homed_m = None
        return 0.0

    def start(self, now_s: float, measured_m: float,
              switch_pressed: bool) -> float:
        """Begin homing from current position; return initial velocity m/s."""
        now = float(now_s)
        m = float(measured_m)
        self.fault_reason = ''
        self._homed_m = None
        if not math.isfinite(now) or not math.isfinite(m):
            return self._trip_fault('non-finite start time or position')
        self._start_t = now
        self._enter(HOMING_BACKOFF if switch_pressed else HOMING_SEEK_FAST,
                    now, m)
        self._start_m = m
        if switch_pressed:
            return -self.switch_dir * self.slow_speed_mps
        return self.switch_dir * self.fast_speed_mps

    def update(self, now_s: float, measured_m: float,
               switch_pressed: bool) -> float:
        """Advance homing one control tick; return velocity command (m/s)."""
        if self.state in (HOMING_IDLE, HOMING_HOMED, HOMING_FAULT):
            return 0.0
        now = float(now_s)
        m = float(measured_m)
        if not math.isfinite(now) or not math.isfinite(m):
            return self._trip_fault('non-finite time or position')
        if now < self._phase_t:
            return self._trip_fault('clock moved backwards during homing')
        if now - self._start_t > self.total_timeout_s:
            return self._trip_fault('total homing timeout exceeded')
        if now - self._phase_t > self.phase_timeout_s:
            return self._trip_fault(f'phase timeout in state {self.state}')

        if self.state == HOMING_SEEK_FAST:
            if switch_pressed:
                self._enter(HOMING_BACKOFF, now, m)
                return -self.switch_dir * self.slow_speed_mps
            if abs(m - self._start_m) > self.max_seek_travel_m:
                return self._trip_fault('seek travel exceeded without switch')
            return self.switch_dir * self.fast_speed_mps

        if self.state == HOMING_BACKOFF:
            away = (m - self._phase_m) * (-self.switch_dir)
            if switch_pressed and away >= self.backoff_m:
                return self._trip_fault(
                    'limit switch still pressed after full backoff travel')
            if not switch_pressed and away >= 0.3 * self.backoff_m:
                self._enter(HOMING_SEEK_SLOW, now, m)
                return self.switch_dir * self.slow_speed_mps
            return -self.switch_dir * self.slow_speed_mps

        if self.state == HOMING_SEEK_SLOW:
            if switch_pressed:
                self._enter(HOMING_HOMED, now, m)
                self._homed_m = m
                return 0.0
            return self.switch_dir * self.slow_speed_mps

        return self._trip_fault(f'unknown homing state {self.state!r}')


_ARM_JOINT_TABLE = (
    ('shoulder_pan', 0, -2.1, 2.1),
    ('shoulder_lift', 1, -0.1, 3.45),
    ('elbow_flex', 2, -0.2, 3.14159),
    ('wrist_flex', 3, -1.8, 1.8),
    ('wrist_roll', 4, -3.14159, 3.14159),
    ('gripper', 5, -1.5, 0.0),
)


def _arm_soft_limits(suffix: str, lower: float, upper: float) -> tuple[float, float]:
    """Compute soft limits strictly inside hard limits for one arm joint."""
    if suffix == 'gripper':
        return -1.45, -0.025
    return lower + 0.05, upper - 0.05


def default_robot_mapping() -> tuple[JointBusSpec, ...]:
    """Build the default 18-joint mapping (16 physical servos + 2 mimics).

    Joint names and command/mimic roles match ``ros2_control.xacro`` and
    ``gripper.xacro`` (``<side>_gripper_mirror`` mimics ``<side>_gripper``
    with multiplier ``-1``). Soft limits sit strictly inside hard limits.
    """
    out: list[JointBusSpec] = [
        JointBusSpec('base_left_wheel', 'base_column', 31,
                     OperatingMode.VELOCITY, 'continuous_wheel',
                     hard_min=-10.0, hard_max=10.0, soft_min=-6.0, soft_max=6.0),
        JointBusSpec('base_back_wheel', 'base_column', 32,
                     OperatingMode.VELOCITY, 'continuous_wheel',
                     hard_min=-10.0, hard_max=10.0, soft_min=-6.0, soft_max=6.0),
        JointBusSpec('base_right_wheel', 'base_column', 33,
                     OperatingMode.VELOCITY, 'continuous_wheel',
                     hard_min=-10.0, hard_max=10.0, soft_min=-6.0, soft_max=6.0),
        JointBusSpec('column_lift', 'base_column', 34,
                     OperatingMode.STEP, 'prismatic',
                     hard_min=0.0, hard_max=0.45, soft_min=0.005, soft_max=0.445),
    ]
    for side, bus, base_id in (('left', 'left_arm', 11), ('right', 'right_arm', 21)):
        for suffix, offset, lower, upper in _ARM_JOINT_TABLE:
            s_low, s_high = _arm_soft_limits(suffix, lower, upper)
            out.append(JointBusSpec(
                f'{side}_{suffix}', bus, base_id + offset,
                OperatingMode.POSITION, 'revolute',
                hard_min=lower, hard_max=upper, soft_min=s_low, soft_max=s_high))
        out.append(JointBusSpec(
            f'{side}_gripper_mirror', bus, None,
            OperatingMode.POSITION, 'revolute',
            hard_min=0.0, hard_max=1.5, soft_min=0.025, soft_max=1.45,
            mimic_of=f'{side}_gripper', mimic_multiplier=-1.0))
    validate_mapping(out)
    return tuple(out)
