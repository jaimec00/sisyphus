# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pre-flight / motion-safety localization divergence guard (issue #195).

Pure, rclpy-free cross-check between two **independent** pose estimates (for
example wheel-encoder odometry vs AMCL / landmark / external localization) and
a step-plausibility check on raw odometry deltas so a corrupt wheel encoder
reading cannot drive the base blind.

Semantics:
- comparing a source with itself is refused as tautological;
- any single divergent sample refuses motion immediately (``allowed=False``),
  even before it is persistent enough to latch;
- divergence persisting for at least ``min_dwell_s`` AND at least
  ``min_samples`` consecutive checks latches ``tripped=True``: subsequent clean
  samples STILL refuse motion until ``reset_after_inspection()`` is called;
- non-finite poses/stamps and non-positive ``dt_s`` fail closed (refuse motion).
"""

from __future__ import annotations

from dataclasses import dataclass
import math

__all__ = [
    'GuardDecision',
    'LocalizationDivergenceGuard',
]


@dataclass(frozen=True)
class GuardDecision:
    """Decision of a localization guard check (``allowed=False`` blocks motion)."""

    allowed: bool
    diverged: bool
    reason: str
    xy_error_m: float = 0.0
    yaw_error_rad: float = 0.0


def _wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _pose_finite(pose_xy_yaw) -> bool:
    try:
        vals = tuple(float(v) for v in pose_xy_yaw)
    except (TypeError, ValueError):
        return False
    return len(vals) == 3 and all(math.isfinite(v) for v in vals)


class LocalizationDivergenceGuard:
    """Cross-check two localization sources and gate motion on divergence."""

    def __init__(self, *, max_xy_divergence_m: float = 0.15,
                 max_yaw_divergence_rad: float = math.radians(20.0),
                 min_dwell_s: float = 0.3, min_samples: int = 3,
                 max_odom_speed_mps: float = 1.5,
                 max_odom_yaw_rate_rads: float = 3.0) -> None:
        """Validate and store divergence, dwell and odometry plausibility limits."""
        if max_xy_divergence_m <= 0.0 or max_yaw_divergence_rad <= 0.0:
            raise ValueError('divergence thresholds must be positive')
        if min_dwell_s < 0.0:
            raise ValueError('min_dwell_s must be >= 0')
        if int(min_samples) < 1 or int(min_samples) != min_samples:
            raise ValueError('min_samples must be a positive integer')
        if max_odom_speed_mps <= 0.0 or max_odom_yaw_rate_rads <= 0.0:
            raise ValueError('odometry rate limits must be positive')
        self.max_xy_divergence_m = float(max_xy_divergence_m)
        self.max_yaw_divergence_rad = float(max_yaw_divergence_rad)
        self.min_dwell_s = float(min_dwell_s)
        self.min_samples = int(min_samples)
        self.max_odom_speed_mps = float(max_odom_speed_mps)
        self.max_odom_yaw_rate_rads = float(max_odom_yaw_rate_rads)
        self.tripped = False
        self._trip_reason = ''
        self._breach_count = 0
        self._breach_first_t: float | None = None

    def reset_after_inspection(self) -> None:
        """Clear a latched trip and breach streak after operator inspection."""
        self.tripped = False
        self._trip_reason = ''
        self._breach_count = 0
        self._breach_first_t = None

    def _latch(self, reason: str) -> None:
        self.tripped = True
        self._trip_reason = reason

    def check_pair(self, *, primary_xy_yaw, reference_xy_yaw, stamp_s: float,
                   primary_source: str, reference_source: str) -> GuardDecision:
        """Compare two localization poses at ``stamp_s``; return motion decision.

        ``primary_xy_yaw`` and ``reference_xy_yaw`` are ``(x, y, yaw_rad)``
        tuples expressed in a common frame from the named independent sources.
        """
        now = float(stamp_s)
        bad_input = (
            not math.isfinite(now)
            or not _pose_finite(primary_xy_yaw)
            or not _pose_finite(reference_xy_yaw)
        )
        if bad_input:
            return GuardDecision(
                False, True,
                'non-finite localization pose or timestamp; refusing blind motion')

        p_src = str(primary_source).strip().lower()
        r_src = str(reference_source).strip().lower()
        if not p_src or not r_src or p_src == r_src:
            return GuardDecision(
                False, True,
                f'cross-check requires two distinct independent sources '
                f'(got {primary_source!r} vs {reference_source!r})')

        if self.tripped:
            return GuardDecision(
                False, True,
                f'localization guard tripped ({self._trip_reason}); '
                'explicit reset required')

        px, py, pyaw = (float(v) for v in primary_xy_yaw)
        rx, ry, ryaw = (float(v) for v in reference_xy_yaw)
        xy_err = math.hypot(px - rx, py - ry)
        yaw_err = abs(_wrap_pi(pyaw - ryaw))
        over = (xy_err > self.max_xy_divergence_m
                or yaw_err > self.max_yaw_divergence_rad)

        if not over:
            self._breach_count = 0
            self._breach_first_t = None
            return GuardDecision(True, False, '', xy_err, yaw_err)

        # Divergent sample: refuse immediately; track persistence for latch.
        self._breach_count += 1
        if self._breach_first_t is None:
            self._breach_first_t = now
        dwell = max(0.0, now - self._breach_first_t)
        detail = f'xy diverged {xy_err:.3f} m, yaw {yaw_err:.3f} rad'
        if (self._breach_count >= self.min_samples
                and dwell >= self.min_dwell_s):
            self._latch(detail)
            return GuardDecision(False, True, f'latched divergence: {detail}', xy_err, yaw_err)
        return GuardDecision(
            False, True,
            f'transient divergence above bound: {detail}', xy_err, yaw_err)

    def check_odom_step(self, *, prev_xy_yaw, cur_xy_yaw, dt_s: float) -> GuardDecision:
        """Check one odometry step delta is physically plausible.

        Refuses (``allowed=False``) non-positive ``dt_s``, non-finite poses, or
        implied linear/angular speeds above configured plausibility caps
        (catches wheel-encoder glitches / jump discontinuities).
        """
        if not math.isfinite(float(dt_s)) or float(dt_s) <= 0.0:
            return GuardDecision(
                False, True, f'non-positive or non-finite dt_s {dt_s!r} in odometry step')
        if not _pose_finite(prev_xy_yaw) or not _pose_finite(cur_xy_yaw):
            return GuardDecision(
                False, True, 'non-finite odometry pose in step check')
        dt = float(dt_s)
        p0 = [float(v) for v in prev_xy_yaw]
        p1 = [float(v) for v in cur_xy_yaw]
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        dyaw = abs(_wrap_pi(p1[2] - p0[2]))
        speed = dist / dt
        yrate = dyaw / dt
        if speed > self.max_odom_speed_mps:
            return GuardDecision(
                False, True,
                f'odometry step implies implausible speed {speed:.3f} m/s '
                f'(cap {self.max_odom_speed_mps:.3f})', dist, dyaw)
        if yrate > self.max_odom_yaw_rate_rads:
            return GuardDecision(
                False, True,
                f'odometry step implies implausible yaw rate {yrate:.3f} rad/s '
                f'(cap {self.max_odom_yaw_rate_rads:.3f})', dist, dyaw)
        return GuardDecision(True, False, '', dist, dyaw)
