# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Command-boundary velocity/force limiter for direct controller commands (#189).

Pure Python, ``rclpy``-free and ROS-graph free. ``SafetyLayer`` gates a skill
*before* dispatch against measured telemetry; :class:`CommandBoundaryGuard`
is the matching command-boundary half for raw joint/column ``Float64MultiArray``
commands, which otherwise step a position controller straight to target with no
rate envelope of their own.

All speed and force caps come from ``MotionLimits`` (``limits.yaml`` single
source) — never hard-coded m/s or N defaults. Jaw linear-speed cap is derived
from ``MotionAxis.ARM`` cap divided by ``jaw_lever_m`` (documented pad lever).
"""

from dataclasses import dataclass
import math

from robot_safety.limits import MotionLimits, SafetyLimits
from robot_safety.state import MotionAxis

__all__ = [
    'CommandBoundaryGuard', 'JAW_EFFORT_LEVER_M', 'default_command_guard',
]

#: Fingertip pad lever arm from jaw pivot to pad midpoint (m), matching the
#: gripper kinematics table (0.0962 m). Converts joint torque/effort in N*m to
#: an *estimated* jaw normal force F = |tau| / r. In sim /joint_states effort
#: is actuator effort N*m; on STS3215 hardware calibrated current->torque is
#: required before claiming Newton force (see README.md).
JAW_EFFORT_LEVER_M = 0.0962


def _finite(value, name: str) -> float:
    v = float(value)
    if not math.isfinite(v):
        raise ValueError(f'{name} must be finite, got {value!r}')
    return v


def _clamp_to_target(prev: float, target: float, max_delta: float) -> float:
    if max_delta <= 0.0:
        return float(prev)
    d = target - prev
    if d > max_delta:
        d = max_delta
    elif d < -max_delta:
        d = -max_delta
    return float(prev + d)


@dataclass(frozen=True)
class CommandBoundaryGuard:
    """Rate/force limiter applied right before publishing controller targets."""

    motion: MotionLimits
    jaw_lever_m: float = JAW_EFFORT_LEVER_M
    max_step_dt_s: float = 0.25

    def __post_init__(self) -> None:
        if not isinstance(self.motion, MotionLimits):
            raise TypeError('CommandBoundaryGuard.motion must be MotionLimits')
        lever = _finite(self.jaw_lever_m, 'jaw_lever_m')
        if lever <= 0.0:
            raise ValueError('jaw_lever_m must be positive')
        mdt = _finite(self.max_step_dt_s, 'max_step_dt_s')
        if mdt <= 0.0:
            raise ValueError('max_step_dt_s must be positive')
        object.__setattr__(self, 'jaw_lever_m', lever)
        object.__setattr__(self, 'max_step_dt_s', mdt)

    @property
    def max_gripper_force(self) -> float:
        """Return configured jaw normal force ceiling (N)."""
        return self.motion.max_gripper_force

    def step_column_position(self, prev_cmd_m: float, target_m: float,
                             dt_s: float) -> float:
        """Return next column position command bounded by column speed cap."""
        prev = _finite(prev_cmd_m, 'prev_cmd_m')
        tgt = _finite(target_m, 'target_m')
        dt = min(max(0.0, _finite(dt_s, 'dt_s')), self.max_step_dt_s)
        max_step = self.motion.velocity_cap(MotionAxis.COLUMN) * dt
        return _clamp_to_target(prev, tgt, max_step)

    def step_jaw_position(self, prev_cmd_rad: float, target_rad: float,
                          dt_s: float) -> float:
        """Return next jaw position command bounded by pad-speed cap."""
        prev = _finite(prev_cmd_rad, 'prev_cmd_rad')
        tgt = _finite(target_rad, 'target_rad')
        dt = min(max(0.0, _finite(dt_s, 'dt_s')), self.max_step_dt_s)
        rad_s_cap = self.motion.velocity_cap(MotionAxis.ARM) / self.jaw_lever_m
        return _clamp_to_target(prev, tgt, rad_s_cap * dt)

    def estimate_jaw_force_n(self, jaw_effort_nm: float) -> float:
        """Return estimated normal jaw force (N) from joint effort (N*m)."""
        tau = _finite(jaw_effort_nm, 'jaw_effort_nm')
        return abs(tau) / self.jaw_lever_m

    def gripper_over_force(self, jaw_effort_nm: float) -> bool:
        """Return True iff estimated jaw force exceeds configured max_force."""
        return self.estimate_jaw_force_n(jaw_effort_nm) > self.motion.max_gripper_force

    def clamp_base_twist(self, vx_mps: float, vy_mps: float, wz_rad_s: float,
                         *, base_radius_m: float = 0.125
                         ) -> tuple[float, float, float]:
        """Return base ``(vx, vy, wz)`` clamped to base velocity cap envelope.

        Linear ``(vx, vy)`` magnitude is scaled uniformly to ``base`` m/s cap so
        heading is preserved; angular ``wz`` is capped at ``cap / base_radius``
        (wheel-contact radius conversion, documented, never from limits.yaml
        edits).
        """
        vx = _finite(vx_mps, 'vx_mps')
        vy = _finite(vy_mps, 'vy_mps')
        wz = _finite(wz_rad_s, 'wz_rad_s')
        r = _finite(base_radius_m, 'base_radius_m')
        if r <= 0.0:
            raise ValueError('base_radius_m must be positive')
        cap = self.motion.velocity_cap(MotionAxis.BASE)
        lin = math.hypot(vx, vy)
        if lin > cap and lin > 1e-12:
            s = cap / lin
            vx *= s
            vy *= s
        wz_cap = cap / r
        wz = max(-wz_cap, min(wz_cap, wz))
        return (float(vx), float(vy), float(wz))


def default_command_guard(limits: SafetyLimits | None = None) -> CommandBoundaryGuard:
    """Build a CommandBoundaryGuard from limits.yaml defaults (or given limits)."""
    cfg = SafetyLimits.defaults() if limits is None else limits
    if not isinstance(cfg, SafetyLimits):
        raise TypeError('limits must be SafetyLimits')
    return CommandBoundaryGuard(cfg.motion)
