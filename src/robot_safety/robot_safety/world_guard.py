# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Dynamic world-furniture keep-out and base-goal collision guard (#189).

Builds collision keep-out volumes dynamically from a `robot_world` scene
snapshot (`WorldObject`-like items with `object_id`, `label`, `pose`,
`graspable`) using caller-supplied geometry dimensions (`scene_geometry`
`GEOMETRY_BY_LABEL` passed by the adapter — `robot_safety` never imports
`robot_moveit`, so dimensions are single-source, never hand-duplicated here)
plus explicit forbidden `KeepOutBox` zones.

Two physically separate checks so furniture does not block placement *on* it:
- ``navigate_to`` base goals: destination checked against map bounds
  (optional) and 2D base-disc clearance (`base_radius_m + base_clearance_m`)
  from furniture XY footprints. Path feasibility is left to Nav2's planner
  and costmap — refusing on a straight chord crossing furniture would wrongly
  veto valid obstacle-avoiding routes.
- Cartesian (`target_pose`) and `Grasp` skills: delegated to
  `SweptSegmentKeepOutGuard` (endpoint + straight swept segment check from
  live gripper poses) against solid furniture bodies (`z_min..top_z`, so a
  rest pose *above* the support top surface is clear) plus explicit boxes.

Pure Python, `rclpy`-free; `CollisionGuard` protocol compatible (`check`
aborts with `SafetyEvent` or returns `None`, never clamps or rewrites).
"""

from __future__ import annotations

import math
from typing import Mapping

from robot_safety.collision import SweptSegmentKeepOutGuard
from robot_safety.events import SafetyEvent, SafetyEventKind
from robot_safety.limits import KeepOutBox
from robot_safety.state import SafetyState
from robot_skills import NavigateTo, Pose, Skill

__all__ = [
    'DEFAULT_FURNITURE_LABELS',
    'DEFAULT_OBJECT_SIZE_M',
    'WorldFurnitureGuard',
]

#: Labels treated as solid support/furniture even when flagged graspable.
DEFAULT_FURNITURE_LABELS = (
    'counter', 'table', 'sofa', 'shelf', 'cabinet', 'chair', 'bin', 'drum',
)

#: Fallback full-extent box for an unmapped furniture label (5 cm cube, matches
#: ``scene_geometry`` default philosophy; caller injects real size table).
DEFAULT_OBJECT_SIZE_M = (0.05, 0.05, 0.05)


def _xyz_from_pose(pose) -> tuple[float, float, float]:
    if isinstance(pose, Pose):
        p = pose.position
        return (float(p.x), float(p.y), float(p.z))
    if hasattr(pose, 'position'):
        p = pose.position
        return (float(p.x), float(p.y), float(p.z))
    if isinstance(pose, tuple) and len(pose) == 2 and isinstance(pose[0], (tuple, list)):
        p = pose[0]
        return (float(p[0]), float(p[1]), float(p[2]))
    vals = tuple(float(v) for v in pose)
    if len(vals) < 3:
        raise ValueError(f'pose needs at least 3 xyz values: {pose!r}')
    return (vals[0], vals[1], vals[2])


def _dims_from_size_entry(size_entry, default_size) -> tuple[float, float, float]:
    entry = default_size if size_entry is None else size_entry
    if (isinstance(entry, (tuple, list)) and len(entry) == 2
            and isinstance(entry[0], str)):
        kind, dims = entry[0], entry[1]
    else:
        kind, dims = None, entry
    vals = tuple(float(v) for v in dims)
    if len(vals) == 2:
        radius, height = vals
        wx = wy = 2.0 * radius  # conservative circumscribed square for cylinder
        wz = height
    elif len(vals) == 3:
        wx, wy, wz = vals
    else:
        raise ValueError(f'size dims must be 2 (radius,h) or 3 (wx,wy,wz): {dims!r}')
    if not all(math.isfinite(v) and v > 0.0 for v in (wx, wy, wz)):
        raise ValueError(f'box dimensions must be positive finite: {(wx, wy, wz)!r}')
    del kind
    return (wx, wy, wz)


def _closest_xy(x: float, y: float, box: KeepOutBox) -> float:
    xlo = box.x_min if box.x_min is not None else -math.inf
    xhi = box.x_max if box.x_max is not None else math.inf
    ylo = box.y_min if box.y_min is not None else -math.inf
    yhi = box.y_max if box.y_max is not None else math.inf
    cx = min(max(x, xlo), xhi)
    cy = min(max(y, ylo), yhi)
    return math.hypot(x - cx, y - cy)


class WorldFurnitureGuard:
    """`CollisionGuard` combining dynamic world boxes with base-disc checks."""

    def __init__(self, cartesian_boxes, *, base_boxes=(),
                 locations: Mapping | None = None,
                 base_radius_m: float = 0.125,
                 base_clearance_m: float = 0.03,
                 map_bounds: tuple[float, float, float, float] | None = None,
                 arm_margin_m: float = 0.0) -> None:
        """Store validated boxes, location map and base-disc clearance radii."""
        for b in tuple(cartesian_boxes) + tuple(base_boxes):
            if not isinstance(b, KeepOutBox):
                raise TypeError(f'expected KeepOutBox, got {type(b).__name__}')
        self._base_radius = float(base_radius_m)
        self._base_clearance = float(base_clearance_m)
        self._base_radius_total = self._base_radius + self._base_clearance
        if not (math.isfinite(self._base_radius) and self._base_radius > 0.0):
            raise ValueError('base_radius_m must be positive finite')
        if not (math.isfinite(self._base_clearance) and self._base_clearance >= 0.0):
            raise ValueError('base_clearance_m must be finite and >= 0')
        if map_bounds is not None:
            mb = tuple(float(v) for v in map_bounds)
            if (len(mb) != 4 or not all(math.isfinite(v) for v in mb)
                    or mb[0] >= mb[1] or mb[2] >= mb[3]):
                raise ValueError(
                    f'map_bounds must be (x_min<x_max, y_min<y_max) finite: '
                    f'{map_bounds!r}')
            self._map_bounds = mb
        else:
            self._map_bounds = None

        loc_map = {} if locations is None else dict(locations)
        cleaned_locs: dict[str, tuple[float, float]] = {}
        for name, pose in loc_map.items():
            key = str(name).strip()
            if not key:
                raise ValueError('location name must be non-blank')
            xyz = _xyz_from_pose(pose)
            cleaned_locs[key] = (xyz[0], xyz[1])
        self._locations_xy = cleaned_locs
        self._base_boxes = tuple(base_boxes)
        self._cartesian_guard = SweptSegmentKeepOutGuard(
            boxes=tuple(cartesian_boxes), locations={}, margin=float(arm_margin_m))

    @classmethod
    def from_world_objects(cls, objects, sizes_by_label: Mapping, *,
                           locations: Mapping | None = None,
                           extra_boxes=(),
                           furniture_labels=DEFAULT_FURNITURE_LABELS,
                           default_size=DEFAULT_OBJECT_SIZE_M,
                           include_non_graspable: bool = True,
                           base_radius_m: float = 0.125,
                           base_clearance_m: float = 0.03,
                           map_bounds: tuple[float, float, float, float] | None = None,
                           arm_margin_m: float = 0.0) -> WorldFurnitureGuard:
        """Build guard from a `robot_world` object snapshot + size table.

        Furniture = objects whose `label` is in `furniture_labels` OR (when
        `include_non_graspable`) `graspable` is False. Rebuild a fresh guard
        when world objects move or change so safety geometry tracks the world.
        """
        flabels = set(furniture_labels)
        furniture_boxes: list[KeepOutBox] = []
        for obj in objects:
            label = str(getattr(obj, 'label', ''))
            graspable = bool(getattr(obj, 'graspable', True))
            if label not in flabels and not (include_non_graspable and not graspable):
                continue
            oid = str(getattr(obj, 'object_id', 'object'))
            clean_id = ''.join(ch if ch.isalnum() or ch == '_' else '_' for ch in oid)
            cx, cy, cz = _xyz_from_pose(obj.pose)
            if not all(math.isfinite(v) for v in (cx, cy, cz)):
                raise ValueError(f'furniture {oid!r} has non-finite pose')
            wx, wy, wz = _dims_from_size_entry(
                sizes_by_label.get(label), default_size)
            furniture_boxes.append(KeepOutBox(
                label=f'furniture_{clean_id}',
                x_min=cx - wx / 2.0, x_max=cx + wx / 2.0,
                y_min=cy - wy / 2.0, y_max=cy + wy / 2.0,
                z_min=cz - wz / 2.0, z_max=cz + wz / 2.0))

        extra = tuple(extra_boxes)
        for b in extra:
            if not isinstance(b, KeepOutBox):
                raise TypeError(f'extra_boxes must be KeepOutBox, got {type(b).__name__}')
        # Cartesian checks avoid furniture bodies + explicit forbidden zones;
        # base footprint checks use furniture XY footprints + bounded XY zones.
        cartesian = tuple(furniture_boxes) + extra
        base_boxes = tuple(furniture_boxes) + extra
        return cls(
            cartesian, base_boxes=base_boxes, locations=locations,
            base_radius_m=base_radius_m, base_clearance_m=base_clearance_m,
            map_bounds=map_bounds, arm_margin_m=arm_margin_m)

    def check(self, skill: Skill, state: SafetyState) -> SafetyEvent | None:
        """Return a `COLLISION_RISK` abort event or `None` (total, never rewrites)."""
        if isinstance(skill, NavigateTo):
            return self._check_navigate(skill)
        return self._cartesian_guard.check(skill, state)

    def _check_navigate(self, skill: NavigateTo) -> SafetyEvent | None:
        xy = self._locations_xy.get(skill.location)
        if xy is None:
            # Unknown location refusal belongs to the backend (D17) — never
            # invent a destination coordinate in the safety guard.
            return None
        x, y = xy
        if not (math.isfinite(x) and math.isfinite(y)):
            return SafetyEvent(
                kind=SafetyEventKind.COLLISION_RISK,
                detail=(f'navigate_to destination {skill.location!r} has '
                        'non-finite coordinates; refusing blind motion'))
        if self._map_bounds is not None:
            x0, x1, y0, y1 = self._map_bounds
            if x < x0 or x > x1 or y < y0 or y > y1:
                return SafetyEvent(
                    kind=SafetyEventKind.COLLISION_RISK,
                    detail=(
                        f'navigate_to destination {skill.location!r} at '
                        f'({x:.3f}, {y:.3f}) m outside map bounds '
                        f'[{x0:.3f}, {x1:.3f}]x[{y0:.3f}, {y1:.3f}] m'),
                    limit=self._map_bounds[1])
        for box in self._base_boxes:
            # Only boxes with at least one finite XY bound can be XY-tested;
            # pure z-only boxes (below_floor) have xlo=-inf/xhi=inf (dist=0 in
            # x when inside) which _closest_xy handles without special cases.
            dist = _closest_xy(x, y, box)
            if dist <= self._base_radius_total:
                return SafetyEvent(
                    kind=SafetyEventKind.COLLISION_RISK,
                    detail=(
                        f'navigate_to destination {skill.location!r} at '
                        f'({x:.3f}, {y:.3f}) m base disc clearance {dist:.3f} m '
                        f'is inside keep-out {box.label!r} required radius '
                        f'{self._base_radius_total:.3f} m'),
                    offending_value=float(dist),
                    limit=self._base_radius_total)
        return None
