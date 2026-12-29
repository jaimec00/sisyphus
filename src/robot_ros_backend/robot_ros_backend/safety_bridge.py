# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Dynamic world safety gate and telemetry helpers on the ROS path (#189).

Pure Python and ``rclpy``-free. Builds ``WorldFurnitureGuard`` keep-out volumes
from live ``robot_world`` snapshots via ``gateway.get_world_summary()`` and the
single-source physical dimensions table ``PHYSICAL_GEOMS_BY_LABEL`` (no
hand-duplicated sizes), merged with ``limits.yaml`` explicit forbidden
``keep_out_boxes`` (``below_floor``). Every ``filter`` call refreshes geometry
from the world store so moved/added furniture updates safety volumes too, and
runs the shared ``SafetyLayer`` policy entry point.
"""

from types import SimpleNamespace

from robot_description.world_bodies import (
    BOX, CYLINDER, PHYSICAL_GEOMS_BY_LABEL,
)
from robot_safety.collision import KeepOutBoxGuard
from robot_safety.events import SafetyEvent, SafetyEventKind
from robot_safety.layer import SafetyLayer
from robot_safety.limits import SafetyLimits
from robot_safety.state import SafetyState
from robot_safety.world_guard import WorldFurnitureGuard
from robot_skills import Point, Pose, Quaternion

__all__ = [
    'DynamicWorldSafetyGate', 'safety_state_for_observation', 'world_sizes_by_label',
]


def world_sizes_by_label(geoms=None) -> dict:
    """Convert physical geom half-extents to ``world_guard`` full-size entries."""
    table = PHYSICAL_GEOMS_BY_LABEL if geoms is None else geoms
    out = {}
    for label, g in table.items():
        dims = tuple(float(v) for v in g.dims)
        if g.kind == BOX:
            if len(dims) != 3:
                raise ValueError(f'BOX {label} needs 3 half-extents, got {dims}')
            out[label] = (2.0 * dims[0], 2.0 * dims[1], 2.0 * dims[2])
        elif g.kind == CYLINDER:
            if len(dims) != 2:
                raise ValueError(f'CYLINDER {label} needs (r, half_h), got {dims}')
            # world_guard 2-tuple format is (radius, full_height):
            out[label] = (dims[0], 2.0 * dims[1])
        else:
            raise ValueError(f'unknown geom kind {g.kind!r} for {label}')
    return out


def safety_state_for_observation(obs, raw_state) -> SafetyState:
    """Build ``SafetyState`` from observation + optional gateway telemetry keys.

    Optional ``raw_state`` keys ``velocities``, ``gripper_forces`` and
    ``estop_engaged`` are passed through to ``SafetyState`` validation; absent
    keys stay absent (never fabricated zeros). Invalid/non-finite telemetry
    raises from ``SafetyState`` so callers fail closed.
    """
    raw = raw_state if isinstance(raw_state, dict) else {}
    return SafetyState(
        observation=obs,
        estop_engaged=bool(raw.get('estop_engaged', False)),
        velocities=dict(raw.get('velocities') or {}),
        gripper_forces=dict(raw.get('gripper_forces') or {}))


def _as_skill_pose(pose) -> Pose:
    if isinstance(pose, Pose):
        return pose
    if hasattr(pose, 'position') and hasattr(pose, 'orientation'):
        p, q = pose.position, pose.orientation
        return Pose(position=Point(float(p.x), float(p.y), float(p.z)),
                    orientation=Quaternion(
                        float(q.x), float(q.y), float(q.z), float(q.w)))
    vals = tuple(float(v) for v in pose)
    if len(vals) == 7:
        return Pose(position=Point(vals[0], vals[1], vals[2]),
                    orientation=Quaternion(vals[3], vals[4], vals[5], vals[6]))
    if len(vals) == 3:
        return Pose.from_xyz(vals[0], vals[1], vals[2])
    raise ValueError(f'unsupported pose value {pose!r}')


def _obj_namespace(obj_dict: dict) -> SimpleNamespace:
    return SimpleNamespace(
        object_id=str(obj_dict.get('object_id', 'object')),
        label=str(obj_dict.get('label', '')),
        graspable=bool(obj_dict.get('graspable', True)),
        pose=obj_dict['pose'])


class CompositeCollisionGuard:
    """Run several collision guards in order, returning first abort event."""

    def __init__(self, guards) -> None:
        """Store validated non-empty sequence of ``check``-compatible guards."""
        g = tuple(guards)
        if not g or any(not callable(getattr(x, 'check', None)) for x in g):
            raise ValueError('guards must be a non-empty sequence with check()')
        self._guards = g

    def check(self, skill, state):
        """Return first non-None ``SafetyEvent`` from sub-guards, else ``None``."""
        for g in self._guards:
            event = g.check(skill, state)
            if event is not None:
                return event
        return None


class DynamicWorldSafetyGate:
    """``SafetyLayer``-compatible gate with world-tracked furniture keep-outs."""

    def __init__(self, gateway, *, limits: SafetyLimits | None = None,
                 base_radius_m: float = 0.20, base_clearance_m: float = 0.03,
                 map_margin_m: float = 0.5, sizes_by_label: dict | None = None,
                 map_bounds: tuple | None = None) -> None:
        """Store gateway and policy envelope (lazy world read on first filter)."""
        if not callable(getattr(gateway, 'get_world_summary', None)):
            raise TypeError('gateway must provide callable get_world_summary()')
        cfg = SafetyLimits.defaults() if limits is None else limits
        if not isinstance(cfg, SafetyLimits):
            raise TypeError('limits must be SafetyLimits')
        for name, val in (('base_radius_m', base_radius_m),
                          ('map_margin_m', map_margin_m)):
            v = float(val)
            if v <= 0.0:
                raise ValueError(f'{name} must be positive, got {val!r}')
        if float(base_clearance_m) < 0.0:
            raise ValueError('base_clearance_m must be non-negative')
        self._gateway = gateway
        self._limits = cfg
        self._base_radius_m = float(base_radius_m)
        self._base_clearance_m = float(base_clearance_m)
        self._map_margin_m = float(map_margin_m)
        self._map_bounds = (tuple(float(v) for v in map_bounds)
                            if map_bounds is not None else None)
        self._sizes = (dict(sizes_by_label) if sizes_by_label is not None
                       else world_sizes_by_label())
        self._last_good_guard = None

    @property
    def limits(self) -> SafetyLimits:
        """Return shared ``SafetyLimits`` used by the gate."""
        return self._limits

    def _build_guard(self, objs_info, locations_map):
        objs = [_obj_namespace(o) for o in objs_info]
        map_bounds = self._map_bounds
        if map_bounds is None and locations_map:
            xs = [p.position.x for p in locations_map.values()]
            ys = [p.position.y for p in locations_map.values()]
            m = self._map_margin_m
            map_bounds = (min(xs) - m, max(xs) + m, min(ys) - m, max(ys) + m)
        # Only XY-bounded extra boxes may enter base-disc XY clearance checks:
        # unbounded-XY half-spaces such as below_floor (z_max=-0.02) have
        # distance 0 at every (x, y) and would refuse every navigate_to goal.
        # KeepOutBoxGuard below still enforces below_floor on Cartesian targets.
        xy_boxes = tuple(
            b for b in self._limits.keep_out_boxes
            if (b.x_min is not None or b.x_max is not None
                or b.y_min is not None or b.y_max is not None))
        return WorldFurnitureGuard.from_world_objects(
            objs, self._sizes, locations=locations_map,
            extra_boxes=xy_boxes,
            base_radius_m=self._base_radius_m,
            base_clearance_m=self._base_clearance_m,
            map_bounds=map_bounds)

    def filter(self, skill, state):  # noqa: A003 - mirrors SafetyLayer contract
        """Return ``ClampedCall`` or ``SafetyEvent`` with fresh world geometry."""
        guard = None
        try:
            objs_info, _loc_names = self._gateway.get_world_summary()
        except Exception as exc:  # noqa: BLE001 - fail closed or last known
            if self._last_good_guard is None:
                return SafetyEvent(
                    kind=SafetyEventKind.COLLISION_RISK,
                    detail=('dynamic world safety geometry unavailable '
                            f'(no prior snapshot): {type(exc).__name__}: {exc}'))
            guard = self._last_good_guard
        else:
            try:
                loc_poses_raw = {}
                loc_fn = getattr(self._gateway, 'location_poses', None)
                if callable(loc_fn):
                    loc_poses_raw = dict(loc_fn() or {})
                locations_map = {
                    str(k): _as_skill_pose(v)
                    for k, v in loc_poses_raw.items() if v is not None
                }
                guard = self._build_guard(objs_info, locations_map)
            except Exception as exc:  # noqa: BLE001 - refuse unsafe blind motion
                if self._last_good_guard is None:
                    return SafetyEvent(
                        kind=SafetyEventKind.COLLISION_RISK,
                        detail=f'dynamic world keep-out build failed: {exc}')
                guard = self._last_good_guard
            self._last_good_guard = guard
        guards = [guard]
        if self._limits.keep_out_boxes:
            guards.append(KeepOutBoxGuard.from_limits(self._limits))
        return SafetyLayer(
            limits=self._limits,
            collision_guard=CompositeCollisionGuard(guards)).filter(skill, state)
