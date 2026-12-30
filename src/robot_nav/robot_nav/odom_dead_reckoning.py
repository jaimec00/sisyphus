# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Wheel-odometry dead reckoning from measured omniwheel angles (rclpy-free).

Pure kinematics counterpart to ``omni_base_controller.body_to_wheel``: builds
the calibrated ``3x3`` wheel-angular-velocity map ``M`` directly by evaluating
public ``body_to_wheel`` on the unit basis vectors (so wheel radius and the
calibrated ``WHEEL_SIGN``/``WZ_SIGN`` conventions are shared by construction),
inverts it once, and integrates wheel-angle deltas through exact SE(2) motion
with a constant body twist.

Unlike ``ground_truth_odom`` (which queries the simulator's ``GetBodyState``
ground-truth pose), this class only ever sees measured wheel angles and a
monotonic message timestamp. Wheel-slip and noise therefore produce honest
odometry drift (which tests can measure), and wheel/clock reset jumps are
re-anchored rather than integrated as huge fake motions.
"""

import math

import numpy as np

from robot_nav.omni_base_controller import body_to_wheel

__all__ = [
    'DeadReckoner',
    'WHEEL_JOINT_NAMES',
    'odom_quaternion_xyzw',
    'wheel_jacobian',
    'yaw_from_quaternion',
]

#: Wheel joint order matching ``body_to_wheel`` rows (left, back, right).
WHEEL_JOINT_NAMES = ('base_left_wheel', 'base_back_wheel', 'base_right_wheel')


def wheel_jacobian():
    """Return ``3x3`` matrix mapping ``(vx, vy, wz)`` -> wheel rad/s."""
    columns = (
        np.asarray(body_to_wheel(1.0, 0.0, 0.0), dtype=float),
        np.asarray(body_to_wheel(0.0, 1.0, 0.0), dtype=float),
        np.asarray(body_to_wheel(0.0, 0.0, 1.0), dtype=float),
    )
    return np.column_stack(columns)


def odom_quaternion_xyzw(yaw: float) -> tuple[float, float, float, float]:
    """ROS-order ``(x, y, z, w)`` quaternion for planar yaw about ``+z``."""
    half = float(yaw) / 2.0
    return (0.0, 0.0, math.sin(half), math.cos(half))


def yaw_from_quaternion(q_xyzw) -> float:
    """Planar yaw in radians from a ROS ``(x, y, z, w)`` quaternion."""
    x, y, z, w = (float(v) for v in q_xyzw)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class DeadReckoner:
    """Stateful wheel-angle integrator producing planar ``(x, y, yaw)`` odom."""

    def __init__(self, *, max_dt_s: float = 0.5,
                 max_wheel_dq_rad: float = 25.0,
                 max_wheel_dq_rate_rad_s: float = 0.0) -> None:
        if (max_dt_s <= 0.0 or max_wheel_dq_rad <= 0.0
                or max_wheel_dq_rate_rad_s < 0.0):
            raise ValueError(
                'max_dt_s and max_wheel_dq_rad must be positive; '
                'max_wheel_dq_rate_rad_s must be non-negative')
        self._m_inv = np.linalg.inv(wheel_jacobian())
        self._max_dt_s = float(max_dt_s)
        self._max_wheel_dq_rad = float(max_wheel_dq_rad)
        #: Optional rate-aware wheel-jump guard (rad/s). 0 (default) keeps the
        #: fixed ``max_wheel_dq_rad`` cap on every sample (unit-pinned). When
        #: > 0, a stall gap of ``dt`` seconds may legitimately accumulate up to
        #: ``rate * dt`` wheel rotation, so the cap is
        #: ``max(max_wheel_dq_rad, rate * dt)`` -- short-sample reset/wrap
        #: jumps still re-anchor at ``max_wheel_dq_rad`` while long CPU-stall
        #: intervals integrate their exact measured wheel delta.
        self._max_wheel_dq_rate_rad_s = float(max_wheel_dq_rate_rad_s)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.total_distance = 0.0
        #: Non-initial re-anchor count (diagnostic only; never changes math).
        self.reanchor_count = 0
        self._prev_q = None
        self._prev_stamp = None

    def integrate_dq(self, dq_wheel_rad, dt_s: float) -> tuple[float, float, float]:
        """Integrate wheel-angle deltas ``dq_wheel_rad`` over ``dt_s`` seconds."""
        if dt_s <= 0.0 or not math.isfinite(float(dt_s)):
            raise ValueError(f'dt_s must be positive and finite, got {dt_s!r}')
        dq = np.asarray(dq_wheel_rad, dtype=float)
        if dq.shape != (3,) or not np.all(np.isfinite(dq)):
            raise ValueError(f'dq_wheel_rad must be 3 finite values, got {dq_wheel_rad!r}')

        vx, vy, wz = (float(v) for v in (self._m_inv @ (dq / float(dt_s))))
        dt = float(dt_s)
        theta = wz * dt
        if abs(wz) < 1e-9:
            dx_b, dy_b = vx * dt, vy * dt
        else:
            a = math.sin(theta) / wz
            b = (1.0 - math.cos(theta)) / wz
            dx_b = vx * a - vy * b
            dy_b = vx * b + vy * a

        cy = math.cos(self.yaw)
        sy = math.sin(self.yaw)
        self.x += cy * dx_b - sy * dy_b
        self.y += sy * dx_b + cy * dy_b
        self.yaw = _wrap_pi(self.yaw + theta)
        self.total_distance += math.hypot(dx_b, dy_b)
        return (self.x, self.y, self.yaw)

    def step(self, wheel_q, stamp_s: float) -> tuple[float, float, float]:
        """Feed measured wheel angles (left, back, right rad) and stamp (s).

        Re-anchors (integrates nothing) on the first sample, non-increasing
        timestamps, timestamp gaps above ``max_dt_s``, or wheel-angle jumps
        larger than ``max_wheel_dq_rad`` (sim reset / joint-wrap discontinuity).
        """
        q = np.asarray(wheel_q, dtype=float)
        if q.shape != (3,) or not np.all(np.isfinite(q)):
            raise ValueError(f'wheel_q must be 3 finite values, got {wheel_q!r}')
        stamp = float(stamp_s)
        if not math.isfinite(stamp):
            raise ValueError(f'stamp_s must be finite, got {stamp_s!r}')

        if self._prev_q is None or self._prev_stamp is None:
            self._prev_q, self._prev_stamp = q.copy(), stamp
            return (self.x, self.y, self.yaw)

        dt = stamp - self._prev_stamp
        dq = q - self._prev_q
        dq_limit = self._max_wheel_dq_rad
        if self._max_wheel_dq_rate_rad_s > 0.0 and dt > 0.0:
            dq_limit = max(dq_limit, self._max_wheel_dq_rate_rad_s * dt)
        if (dt <= 0.0 or dt > self._max_dt_s
                or np.any(np.abs(dq) > dq_limit)):
            self.reanchor_count += 1
            self._prev_q, self._prev_stamp = q.copy(), stamp
            return (self.x, self.y, self.yaw)

        self._prev_q, self._prev_stamp = q.copy(), stamp
        return self.integrate_dq(dq, dt)
