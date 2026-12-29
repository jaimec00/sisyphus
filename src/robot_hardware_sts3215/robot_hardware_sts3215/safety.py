# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Hardware safety non-negotiables: command watchdog and safe reset/hold.

Pure, deterministic and rclpy-free. These classes never touch hardware or
timers themselves; ``now_s`` is supplied by the caller's monotonic clock.

Rules enforced:
- no motion is allowed before a first fresh command (starts in ``init``);
- no command/update within ``timeout_s`` (default 0.2 s) trips the watchdog;
- repeated serial communication failures trip independently of the timer;
- a trip is latched: late or repeated commands do NOT clear a trip;
- safe reset / recovery returns **measured positions** as hold targets and
  moves to ``hold`` state (``allowed=False``) -- it never jumps to a seed pose
  and never auto-resumes motion until a fresh command arrives after reset;
- trip outputs command zero velocity on wheel joints and hold measured
  position on position/step joints (raising if a position joint lacks a
  measured position -- never substituting seed/zero for an unknown pose).
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from robot_hardware_sts3215.mapping import clamp_target
from robot_hardware_sts3215.protocol import OperatingMode

__all__ = [
    'CommandWatchdog',
    'WATCHDOG_HOLD',
    'WATCHDOG_INIT',
    'WATCHDOG_RUN',
    'WATCHDOG_TRIPPED',
    'WatchdogDecision',
    'safe_reset_targets',
    'safe_trip_targets',
]

WATCHDOG_INIT = 'init'
WATCHDOG_HOLD = 'hold'
WATCHDOG_RUN = 'run'
WATCHDOG_TRIPPED = 'tripped'


@dataclass(frozen=True)
class WatchdogDecision:
    """Outcome of evaluating watchdog state at one instant."""

    allowed: bool
    tripped: bool
    reason: str


def safe_reset_targets(measured_positions: dict) -> dict[str, float]:
    """Return measured positions as reset hold targets (never seed poses).

    Copies measured floats into a fresh dict without mutating the caller's
    mapping. Raises ``ValueError`` on empty or non-finite measurements so a
    reset cannot fabricate a position it never measured.
    """
    if not measured_positions:
        raise ValueError('safe_reset_targets requires non-empty measurements')
    out: dict[str, float] = {}
    for name, value in measured_positions.items():
        v = float(value)
        if not math.isfinite(v):
            raise ValueError(f'non-finite measured position for {name}: {value!r}')
        out[str(name)] = v
    return out


def safe_trip_targets(specs, measured_positions=None) -> dict[str, float]:
    """Build safe watchdog-trip command targets per physical joint.

    Wheel joints (``OperatingMode.VELOCITY``) get ``0.0`` velocity (never left
    driving on last Twist). Position and STEP joints hold their measured
    position clamped to soft limits; a position joint missing from
    ``measured_positions`` raises ``ValueError`` rather than defaulting to
    seed or zero. Mimic joints are omitted (no physical servo).
    """
    measured = measured_positions or {}
    seq = specs.values() if isinstance(specs, dict) else specs
    out: dict[str, float] = {}
    for spec in seq:
        if spec.is_mimic:
            continue
        if spec.mode == OperatingMode.VELOCITY:
            out[spec.joint_name] = 0.0
        else:
            if spec.joint_name not in measured:
                raise ValueError(
                    f'trip hold for {spec.joint_name} lacks measured position')
            out[spec.joint_name] = clamp_target(
                spec, measured[spec.joint_name])
    return out


class CommandWatchdog:
    """Latched command-deadline and serial-failure-streak watchdog."""

    def __init__(self, *, timeout_s: float = 0.2,
                 max_comm_errors: int = 3) -> None:
        """Configure fresh-command deadline and max consecutive comm errors."""
        if not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ValueError('timeout_s must be positive and finite')
        if int(max_comm_errors) < 1 or int(max_comm_errors) != max_comm_errors:
            raise ValueError('max_comm_errors must be a positive integer')
        self.timeout_s = float(timeout_s)
        self.max_comm_errors = int(max_comm_errors)
        self.state = WATCHDOG_INIT
        self.reason = 'awaiting first command'
        self.comm_error_count = 0
        self._last_command_t: float | None = None

    def _trip(self, reason: str) -> None:
        self.state = WATCHDOG_TRIPPED
        self.reason = reason

    def feed_command(self, now_s: float) -> bool:
        """Record a fresh valid controller command; return True if accepted.

        A latched trip is never cleared by incoming motion commands; use
        ``reset_hold`` first to establish a safe measured-position hold.
        """
        now = float(now_s)
        if not math.isfinite(now):
            raise ValueError(f'now_s must be finite, got {now_s!r}')
        if self.state == WATCHDOG_TRIPPED:
            return False
        if self._last_command_t is not None and now < self._last_command_t:
            self._trip('monotonic clock moved backwards')
            return False
        self._last_command_t = now
        self.comm_error_count = 0
        self.state = WATCHDOG_RUN
        self.reason = ''
        return True

    def record_comm_failure(self, now_s: float) -> bool:
        """Count one serial comm failure; trip if streak limit reached."""
        float(now_s)  # Validate convertible time argument from caller clock.
        if self.state == WATCHDOG_TRIPPED:
            return True
        self.comm_error_count += 1
        if self.comm_error_count >= self.max_comm_errors:
            self._trip(
                f'serial comm failures reached {self.comm_error_count} '
                f'(limit {self.max_comm_errors})')
            return True
        return False

    def record_comm_success(self) -> None:
        """Reset consecutive comm failure streak (never clears a latched trip)."""
        self.comm_error_count = 0

    def evaluate(self, now_s: float) -> WatchdogDecision:
        """Evaluate watchdog at ``now_s``; return allow/trip decision."""
        now = float(now_s)
        if not math.isfinite(now):
            raise ValueError(f'now_s must be finite, got {now_s!r}')
        if self.state == WATCHDOG_TRIPPED:
            return WatchdogDecision(False, True, self.reason)
        if self.state in (WATCHDOG_INIT, WATCHDOG_HOLD):
            return WatchdogDecision(False, False, self.reason)
        if self._last_command_t is None:
            return WatchdogDecision(False, False, 'awaiting first command')
        if now < self._last_command_t:
            self._trip('monotonic clock moved backwards')
            return WatchdogDecision(False, True, self.reason)
        elapsed = now - self._last_command_t
        # 1 ns tolerance absorbs binary float subtraction at exact deadlines
        # (e.g. 10.2 - 10.0 == 0.1999999999999993 in IEEE-754).
        if elapsed >= self.timeout_s - 1e-9:
            self._trip(f'command timeout ({elapsed:.3f}s >= {self.timeout_s:.3f}s)')
            return WatchdogDecision(False, True, self.reason)
        return WatchdogDecision(True, False, '')

    def reset_hold(self, measured_positions: dict, now_s: float) -> dict[str, float]:
        """Safe reset: hold measured positions and remain disallowed to move.

        Returns the measured hold targets, clears comm error streak and
        leaves the watchdog in ``hold`` (``evaluate`` keeps ``allowed=False``)
        until a subsequent fresh ``feed_command`` call arrives.
        """
        now = float(now_s)
        if not math.isfinite(now):
            raise ValueError(f'now_s must be finite, got {now_s!r}')
        targets = safe_reset_targets(measured_positions)
        self.comm_error_count = 0
        self._last_command_t = now
        self.state = WATCHDOG_HOLD
        self.reason = 'safe reset holding measured positions'
        return targets
