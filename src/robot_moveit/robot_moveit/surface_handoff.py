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
    'quaternion_yaw_xyzw',
    'plan_surface_handoff',
    'handoff_clearance_reason',
    'handoff_reach_reason',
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


def quaternion_yaw_xyzw(q_xyzw) -> float:
    """Return the world-frame yaw (rad) of a ROS ``(x, y, z, w)`` quaternion."""
    qx, qy, qz, qw = _unit_quaternion_xyzw(q_xyzw)
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    return float(math.atan2(siny, cosy))


def _rotation_matrix_xyzw(q_xyzw):
    qx, qy, qz, qw = _unit_quaternion_xyzw(q_xyzw)
    return (
        (1.0 - 2.0 * (qy * qy + qz * qz),
         2.0 * (qx * qy - qz * qw),
         2.0 * (qx * qz + qy * qw)),
        (2.0 * (qx * qy + qz * qw),
         1.0 - 2.0 * (qx * qx + qz * qz),
         2.0 * (qy * qz - qx * qw)),
        (2.0 * (qx * qz - qy * qw),
         2.0 * (qy * qz + qx * qw),
         1.0 - 2.0 * (qx * qx + qy * qy)),
    )


def _box_dims_from_spec(label):
    spec = spec_for_label(label)
    if spec.kind == BOX:
        return tuple(float(v) for v in spec.dimensions[:3])
    if spec.kind == CYLINDER:
        radius, height = (float(spec.dimensions[0]),
                          float(spec.dimensions[1]))
        return (2.0 * radius, 2.0 * radius, height)
    raise ValueError(f'unsupported shape kind {spec.kind!r} for {label!r}')


def _pose_aabb(position_xyz, orientation_xyzw, dims_xyz):
    """Return world AABB ``(min_xyz, max_xyz)`` for a box-like pose."""
    px, py, pz = (float(v) for v in position_xyz)
    hx, hy, hz = (float(v) / 2.0 for v in dims_xyz)
    r = _rotation_matrix_xyzw(orientation_xyzw)
    ex = abs(r[0][0]) * hx + abs(r[0][1]) * hy + abs(r[0][2]) * hz
    ey = abs(r[1][0]) * hx + abs(r[1][1]) * hy + abs(r[1][2]) * hz
    ez = abs(r[2][0]) * hx + abs(r[2][1]) * hy + abs(r[2][2]) * hz
    return ((px - ex, py - ey, pz - ez), (px + ex, py + ey, pz + ez))


def _object_pose_tuple(obj):
    pose = obj.pose
    return ((float(pose.position.x), float(pose.position.y),
             float(pose.position.z)),
            (float(pose.orientation.x), float(pose.orientation.y),
             float(pose.orientation.z), float(pose.orientation.w)))


def handoff_clearance_reason(
        document, pose_pair, *, picked_object_id, support_object_id,
        base_xy=None, base_clearance_radius_m=0.16, clearance_m=0.005):
    """Return a refusal reason for world-scene collision/base clearance, or ``None``.

    Uses the same ``scene_geometry`` primitive dimensions the planning-scene
    bridge lays into MoveIt (``world_to_scene.scene_objects``): the candidate
    object's oriented AABB is checked for positive clearance against every
    other world object except the chosen support surface and the picked object
    itself, and its horizontal footprint must clear the robot base keep-out
    radius around ``base_xy``. Pure; no ROS or MoveIt runtime.
    """
    picked = document.find_object(picked_object_id)
    if picked is None:
        return f'unknown picked object {picked_object_id!r}'
    dims = _box_dims_from_spec(picked.label)
    cmin, cmax = _pose_aabb(pose_pair[0], pose_pair[1], dims)
    margin = float(clearance_m)
    if margin < 0.0 or not math.isfinite(margin):
        raise ValueError('clearance_m must be >= 0 finite')
    for obj in document.objects:
        if obj.object_id in (picked_object_id, support_object_id):
            continue
        other_pos, other_quat = _object_pose_tuple(obj)
        omin, omax = _pose_aabb(
            other_pos, other_quat, _box_dims_from_spec(obj.label))
        if all(cmin[i] < omax[i] + margin and cmax[i] > omin[i] - margin
               for i in range(3)):
            return (f'candidate pose overlaps world object {obj.object_id!r} '
                    f'(clearance {margin:.3f} m)')
    if base_xy is not None:
        bx, by = float(base_xy[0]), float(base_xy[1])
        radius = float(base_clearance_radius_m)
        if radius < 0.0 or not math.isfinite(radius):
            raise ValueError('base_clearance_radius_m must be >= 0 finite')
        dx = max(cmin[0] - bx, 0.0, bx - cmax[0])
        dy = max(cmin[1] - by, 0.0, by - cmax[1])
        if math.hypot(dx, dy) < radius:
            return (f'candidate pose within base keep-out radius '
                    f'{radius:.3f} m of base ({bx:.3f}, {by:.3f})')
    return None


def handoff_reach_reason(position_xyz, shoulder_xyz,
                         reach_radius_m=0.85):
    """Return a refusal reason when a hand-off point is outside the reach sphere."""
    if shoulder_xyz is None:
        return 'arm shoulder position unavailable for reach check'
    radius = float(reach_radius_m)
    if radius <= 0.0 or not math.isfinite(radius):
        raise ValueError('reach_radius_m must be positive finite')
    dist = math.dist(tuple(float(v) for v in position_xyz),
                     tuple(float(v) for v in shoulder_xyz))
    if dist > radius:
        return (f'candidate pose {dist:.3f} m from shoulder exceeds reach '
                f'radius {radius:.3f} m')
    return None


def plan_surface_handoff(
        document, support_name, *, picked_object_id, rest_half_height_m,
        orientation_xyzw=None, prefer_xy=None, interior_margin_m=0.08,
        avoid_radius_m=0.06, grid_divisions=5, check_pose=None):
    """Plan a hand-off target on a named non-graspable support object.

    The support object's label/extents come from ``scene_geometry`` via
    :func:`support_footprint_from_object`; its ``yaw`` comes from the object
    pose.  Candidate orientation defaults to the picked object's current world
    orientation so a carried part keeps its upright pose.  Candidates near the
    picked object (within ``avoid_radius_m``) and other world objects are
    skipped so the hand-off is a real carry, not an in-place drop.  Returns
    ``(pose_pair, '')`` or ``(None, reason)``.
    """
    support = document.find_object(support_name)
    if support is None:
        return None, f'unknown support object {support_name!r}'
    if support.graspable:
        return None, (f'object {support_name!r} is graspable; a hand-off '
                      'surface must be a static (non-graspable) support')
    picked = document.find_object(picked_object_id)
    if picked is None:
        return None, f'unknown picked object {picked_object_id!r}'
    support_pos, support_quat = _object_pose_tuple(support)
    footprint = support_footprint_from_object(
        support_name, support.label, support_pos,
        yaw_rad=quaternion_yaw_xyzw(support_quat))
    if orientation_xyzw is None:
        orientation_xyzw = _object_pose_tuple(picked)[1]
    pick_pos, _pick_quat = _object_pose_tuple(picked)
    avoid = [(pick_pos[0], pick_pos[1])]
    for obj in document.objects:
        if obj.object_id in (support_name, picked_object_id):
            continue
        opos, _ = _object_pose_tuple(obj)
        avoid.append((opos[0], opos[1]))
    return compute_handoff_pose(
        footprint,
        rest_half_height_m=rest_half_height_m,
        interior_margin_m=interior_margin_m,
        orientation_xyzw=orientation_xyzw,
        prefer_xy=prefer_xy,
        avoid_positions_xy=avoid,
        avoid_radius_m=avoid_radius_m,
        grid_divisions=grid_divisions,
        check_pose=check_pose)
