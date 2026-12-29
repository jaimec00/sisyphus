# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure named-surface hand-off target planner for ``pick_and_place`` (#192).

Computes an object-centre target pose ``((x, y, z), (qx, qy, qz, qw))`` on a
named support surface's footprint — at ``support.top_z + rest_half_height_m``
(the ``R-C3`` resting centre-height convention used by ``pick_and_place``) and
inset from pad edges by ``interior_margin_m`` — and selects the first candidate
accepted by an injected reach/planning-scene check.

Pure module: imports no ``rclpy``, no ROS messages and no MoveIt runtime. The
action node supplies ``check_pose(pose_pair, support_top_z) -> (ok, reason)``
that runs real IK/reach and planning-scene collision verification. Failure
returns ``(None, reason)`` (matching ``pick_and_place.resolve_target``), never
raises for an unplaceable footprint.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from robot_moveit.scene_geometry import BOX, CYLINDER, spec_for_label

__all__ = [
    'SupportFootprint',
    'support_footprint_from_object',
    'compute_handoff_pose',
]


@dataclass(frozen=True)
class SupportFootprint:
    """Axis-aligned (optionally yaw-rotated) support surface in world frame."""

    name: str
    center_x: float
    center_y: float
    top_z: float
    size_x: float
    size_y: float
    yaw_rad: float = 0.0

    def __post_init__(self) -> None:
        """Validate non-blank name, positive extents and finite geometry."""
        if not str(self.name).strip():
            raise ValueError('support name must be non-blank')
        vals = (self.center_x, self.center_y, self.top_z, self.yaw_rad)
        if not all(math.isfinite(float(v)) for v in vals):
            raise ValueError(f'support pose/yaw must be finite: {vals!r}')
        if (not math.isfinite(float(self.size_x)) or self.size_x <= 0.0
                or not math.isfinite(float(self.size_y)) or self.size_y <= 0.0):
            raise ValueError(
                f'support sizes must be positive finite, got '
                f'{self.size_x!r} x {self.size_y!r}')

    def local_to_world_xy(self, u: float, v: float) -> tuple[float, float]:
        """Map support-local offset ``(u, v)`` to world ``(x, y)`` via ``yaw_rad``."""
        c, s = math.cos(self.yaw_rad), math.sin(self.yaw_rad)
        x = self.center_x + float(u) * c - float(v) * s
        y = self.center_y + float(u) * s + float(v) * c
        return float(x), float(y)

    def world_to_local_xy(self, x: float, y: float) -> tuple[float, float]:
        """Map world ``(x, y)`` into support-local ``(u, v)`` (exact inverse)."""
        dx, dy = float(x) - self.center_x, float(y) - self.center_y
        c, s = math.cos(self.yaw_rad), math.sin(self.yaw_rad)
        return float(dx * c + dy * s), float(-dx * s + dy * c)


def support_footprint_from_object(
        name: str, label: str, center_xyz, yaw_rad: float = 0.0) -> SupportFootprint:
    """Build a ``SupportFootprint`` from an object's label and world centre.

    Uses ``scene_geometry.spec_for_label(label)`` estimated extents (top at
    ``center_z + height/2`` for boxes and cylinders). Estimated geometry is
    flagged by ``spec_for_label`` — the caller's log can say it is estimated.
    """
    spec = spec_for_label(label)
    cx, cy, cz = (float(v) for v in center_xyz)
    if spec.kind == BOX:
        wx, wy, wz = spec.dimensions
        top_z = cz + float(wz) / 2.0
    elif spec.kind == CYLINDER:
        radius, height = spec.dimensions[0], spec.dimensions[1]
        wx = wy = 2.0 * float(radius)
        top_z = cz + float(height) / 2.0
    else:
        raise ValueError(f'unsupported shape kind {spec.kind!r} for {label!r}')
    return SupportFootprint(
        name=str(name), center_x=cx, center_y=cy, top_z=top_z,
        size_x=float(wx), size_y=float(wy), yaw_rad=float(yaw_rad))


def _unit_quaternion_xyzw(q_xyzw) -> tuple[float, float, float, float]:
    vals = tuple(float(v) for v in q_xyzw)
    if len(vals) != 4 or not all(math.isfinite(v) for v in vals):
        raise ValueError(f'quaternion must be 4 finite numbers, got {q_xyzw!r}')
    norm = math.sqrt(sum(v * v for v in vals))
    if norm < 1e-12:
        raise ValueError('quaternion norm must be non-zero (all-zero refused)')
    return tuple(v / norm for v in vals)  # type: ignore[return-value]


def compute_handoff_pose(
        footprint: SupportFootprint, *,
        rest_half_height_m: float,
        interior_margin_m: float = 0.08,
        orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
        prefer_xy=None,
        avoid_positions_xy=(),
        avoid_radius_m: float = 0.06,
        grid_divisions: int = 5,
        check_pose=None):
    """Return ``(pose_pair, error)`` for the first valid hand-off candidate.

    ``pose_pair`` is ``((x, y, z), (qx, qy, qz, qw))`` with ``z`` equal to
    ``footprint.top_z + rest_half_height_m`` so the lower loop's support height
    ``target_z - REST_HALF_HEIGHT_M`` reproduces ``footprint.top_z``.

    Candidates are a ``grid_divisions x grid_divisions`` grid over the inset
    local square/rectangle ``[-u_lim, u_lim] x [-v_lim, v_lim]`` (odd
    ``grid_divisions`` includes exact centre ``(0, 0)``), ordered by distance
    from ``prefer_xy`` (default footprint centre) with deterministic
    ``(x, y)`` tie-break, skipping candidates closer than ``avoid_radius_m``
    to ``avoid_positions_xy`` and calling ``check_pose`` when supplied.
    """
    if not isinstance(footprint, SupportFootprint):
        raise TypeError('footprint must be a SupportFootprint')
    rh = float(rest_half_height_m)
    if not math.isfinite(rh) or rh <= 0.0:
        raise ValueError(f'rest_half_height_m must be positive finite, got {rh!r}')
    margin = float(interior_margin_m)
    if not math.isfinite(margin) or margin < 0.0:
        raise ValueError(f'interior_margin_m must be >= 0 finite, got {margin!r}')
    div = int(grid_divisions)
    if div != grid_divisions or div < 1 or div % 2 == 0:
        raise ValueError(f'grid_divisions must be a positive odd integer, got {grid_divisions!r}')
    ar = float(avoid_radius_m)
    if not math.isfinite(ar) or ar < 0.0:
        raise ValueError(f'avoid_radius_m must be >= 0 finite, got {avoid_radius_m!r}')
    quat = _unit_quaternion_xyzw(orientation_xyzw)

    u_lim = footprint.size_x / 2.0 - margin
    v_lim = footprint.size_y / 2.0 - margin
    if u_lim <= 0.0 or v_lim <= 0.0:
        return None, (
            f'support {footprint.name!r} footprint '
            f'{footprint.size_x:.3f}x{footprint.size_y:.3f} m too small for '
            f'interior margin {margin:.3f} m (usable half extents '
            f'{u_lim:.3f}x{v_lim:.3f} m <= 0)')

    z_rest = footprint.top_z + rh
    pref = (footprint.center_x, footprint.center_y) if prefer_xy is None else (
        float(prefer_xy[0]), float(prefer_xy[1]))
    if not (math.isfinite(pref[0]) and math.isfinite(pref[1])):
        raise ValueError(f'prefer_xy must be finite, got {prefer_xy!r}')

    avoids = []
    for ap in avoid_positions_xy:
        ax, ay = float(ap[0]), float(ap[1])
        if math.isfinite(ax) and math.isfinite(ay):
            avoids.append((ax, ay))

    local_pts = []
    for i in range(div):
        u = -u_lim if div == 1 else -u_lim + (2.0 * u_lim * i) / (div - 1)
        for j in range(div):
            v = -v_lim if div == 1 else -v_lim + (2.0 * v_lim * j) / (div - 1)
            local_pts.append((float(u), float(v)))

    world_cands = []
    for u, v in local_pts:
        wx, wy = footprint.local_to_world_xy(u, v)
        world_cands.append(((wx, wy, z_rest), (u, v)))
    world_cands.sort(
        key=lambda item: (math.hypot(item[0][0] - pref[0], item[0][1] - pref[1]),
                          item[0][0], item[0][1]))

    tried = 0
    skipped_avoid = 0
    last_reason = 'no candidates checked'
    for pos, (u, v) in world_cands:
        if avoids and any(
                math.hypot(pos[0] - ax, pos[1] - ay) < ar for ax, ay in avoids):
            skipped_avoid += 1
            continue
        pose_pair = (pos, quat)
        if check_pose is None:
            return pose_pair, ''
        tried += 1
        ok, why = check_pose(pose_pair, footprint.top_z)
        if ok:
            return pose_pair, ''
        last_reason = str(why or 'refused by reach/clearance check')

    return None, (
        f'no valid hand-off pose on support {footprint.name!r} '
        f'({tried} checked by reach/clearance, {skipped_avoid} skipped near '
        f'{len(avoids)} existing objects; usable half extents '
        f'{u_lim:.3f}x{v_lim:.3f} m at top z {footprint.top_z:.4f} m): '
        f'{last_reason}')
