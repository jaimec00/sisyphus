# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The collision-guard seam, plus stub geometry crude enough to be honest.

Real collision checking needs a robot model, meshes and swept volumes -- a
later feature, and one that will want MoveIt rather than anything written here
(CLAUDE.md invariant 5: reuse, don't reinvent).  What this module fixes now is
the *shape* of the seam, so that landing real geometry is an implementation of
an existing protocol rather than a redesign of the layer.

:class:`CollisionGuard` is a :class:`typing.Protocol`, not an ABC: a MoveIt- or
MuJoCo-backed checker will already be somebody else's class, and demanding it
inherit from us to be usable would be the wrong tax.

Guards **abort**; they never rewrite.  Clamping is only sound for a scalar
where "less of it" is strictly safer (the column height).  A 6-DoF goal has no
such ordering -- nudging a ``Place`` out of a keep-out region would put the mug
down somewhere the brain did not ask for, which is worse than refusing.
"""

from dataclasses import dataclass, field
import math
from typing import Mapping, Protocol, runtime_checkable

from robot_safety.events import SafetyEvent, SafetyEventKind
from robot_safety.limits import KeepOutBox, SafetyConfigError, SafetyLimits
from robot_safety.policy import policy_for
from robot_safety.state import SafetyState
from robot_skills import Grasp, NavigateTo, Point, Pose, Side, Skill

__all__ = [
    'CollisionGuard', 'KeepOutBoxGuard', 'NullCollisionGuard',
    'segment_intersects_box', 'SweptSegmentKeepOutGuard', 'target_pose',
]


def target_pose(skill: Skill) -> Pose | None:
    """Return the Cartesian target a skill commands, or ``None`` if it has none.

    Which skills those are is read from :data:`~robot_safety.policy.SKILL_POLICIES`
    rather than from an ``isinstance`` chain here, so a skill added upstream
    cannot acquire "no geometry to check" by default: it has no policy at all,
    and the gate refuses it before any guard is asked.
    """
    policy = policy_for(skill)
    if policy is None or not policy.has_cartesian_target:
        return None
    return skill.pose


@runtime_checkable
class CollisionGuard(Protocol):
    """Anything that can veto a skill on geometric grounds.

    Two obligations on an implementor, both enforced by the layer:

    1. **Abort, never rewrite.**  Return an event with no ``clamped_value``.
       Nudging a 6-DoF goal out of the way would put the object somewhere
       nobody asked for, which is worse than refusing; a returned clamp record
       raises ``ValueError`` out of ``SafetyLayer.filter``.  Returning anything
       that is not a :class:`SafetyEvent` or ``None`` raises ``TypeError``.
    2. **Be total.**  ``check`` is called on *every* skill the gate accepts so
       far, including ones with no Cartesian target, and it must answer rather
       than raise.  An exception is not caught: it propagates out of ``filter``
       and no motion follows.  That is the right failure -- a guard that
       crashed checked nothing -- but it is an outage, not a refusal, so a
       guard that cannot decide should return ``None`` (clear) or an event
       (abort) on purpose rather than by accident.
    """

    def check(self, skill: Skill, state: SafetyState) -> SafetyEvent | None:
        """Return a :class:`SafetyEvent` to abort the skill, or ``None`` if clear."""


@dataclass(frozen=True)
class NullCollisionGuard:
    """The permissive default: every skill is geometrically clear.

    The honest default for a package that has no robot model yet.  It is a
    named class rather than an ``if guard is None`` branch so that "nothing is
    checking geometry here" is visible in a caller's construction site.
    """

    def check(self, skill: Skill, state: SafetyState) -> SafetyEvent | None:
        """Return ``None``: this guard never objects."""
        return None


@dataclass(frozen=True)
class KeepOutBoxGuard:
    """Abort any skill whose target pose falls inside a configured region.

    Stub geometry, and deliberately so: it knows nothing about the robot's
    body, its path or its swept volume, only about where the *goal* is.  That
    is still enough to stop a target below the floor or inside the stove, and
    it makes the seam a working part rather than a declared one.
    """

    boxes: tuple[KeepOutBox, ...] = ()

    def __post_init__(self) -> None:
        boxes = tuple(self.boxes)
        for box in boxes:
            if not isinstance(box, KeepOutBox):
                raise TypeError(
                    'KeepOutBoxGuard.boxes must contain KeepOutBox values, '
                    f'got {type(box).__name__}')
        object.__setattr__(self, 'boxes', boxes)

    @classmethod
    def from_limits(cls, limits: SafetyLimits) -> 'KeepOutBoxGuard':
        """Build a guard from the ``keep_out_boxes`` section of a limit set.

        Refuses a limit set with no regions configured: a guard built from
        config that vetoes nothing is the dead parameter this seam exists to
        avoid, reached by configuration instead of by design.  Wiring one in
        and getting silence is worse than not wiring one in at all.  An
        intentionally empty guard stays expressible as ``KeepOutBoxGuard(())``.
        """
        if not limits.keep_out_boxes:
            raise SafetyConfigError(
                'keep_out_boxes: no regions configured, so KeepOutBoxGuard would check '
                'nothing; configure a region or use NullCollisionGuard deliberately')
        return cls(boxes=limits.keep_out_boxes)

    def check(self, skill: Skill, state: SafetyState) -> SafetyEvent | None:
        """Return a ``COLLISION_RISK`` event if the target is inside a region."""
        pose = target_pose(skill)
        if pose is None:
            return None
        position = pose.position
        for box in self.boxes:
            if box.contains(position):
                return SafetyEvent(
                    kind=SafetyEventKind.COLLISION_RISK,
                    detail=(
                        f'{skill.name} target ({position.x:g}, {position.y:g}, '
                        f'{position.z:g}) m lies inside keep-out region {box.label!r}'),
                    side=getattr(skill, 'side', None),
                )
        return None


def _box_interval(box: KeepOutBox, axis: str, margin: float) -> tuple[float, float]:
    lo = getattr(box, f'{axis}_min')
    hi = getattr(box, f'{axis}_max')
    low = -math.inf if lo is None else float(lo) - margin
    high = math.inf if hi is None else float(hi) + margin
    return low, high


def segment_intersects_box(
        start: Point, end: Point, box: KeepOutBox, margin: float = 0.0) -> bool:
    """Return True iff segment ``start``->``end`` touches/inters ``box``.

    Uses Liang-Barsky slab clipping in 3D; ``None`` bounds are unbounded
    (half-spaces never overflow on far coordinates). Boundary touch counts
    as intersection (safety margins are not clearances). ``margin >= 0``
    inflates the box on bounded sides for clearance padding. Pure.
    """
    if not isinstance(start, Point) or not isinstance(end, Point):
        raise TypeError('start and end must be Point instances')
    if not isinstance(box, KeepOutBox):
        raise TypeError(f'box must be a KeepOutBox, got {type(box).__name__}')
    if not math.isfinite(float(margin)) or float(margin) < 0.0:
        raise ValueError(f'margin must be finite and >= 0, got {margin!r}')
    margin = float(margin)
    t_min, t_max = 0.0, 1.0
    for axis in ('x', 'y', 'z'):
        low, high = _box_interval(box, axis, margin)
        p = float(getattr(start, axis))
        d = float(getattr(end, axis)) - p
        if abs(d) < 1e-12:
            if p < low or p > high:
                return False
            continue
        ta = (low - p) / d
        tb = (high - p) / d
        enter, exit_ = (ta, tb) if ta <= tb else (tb, ta)
        t_min = max(t_min, enter)
        t_max = min(t_max, exit_)
        if t_min - t_max > 1e-12:
            return False
    return True


def _skill_side(skill: Skill) -> Side | None:
    side = getattr(skill, 'side', None)
    return side if isinstance(side, Side) else None


def _gripper_starts(observation, side) -> tuple[Point, ...]:
    grippers = observation.robot.grippers
    if isinstance(side, Side):
        chosen = tuple(g.pose.position for g in grippers if g.side == side)
    else:
        # Side unspecified (backend picks): check every candidate gripper.
        chosen = tuple(g.pose.position for g in grippers)
    if not chosen:
        return (observation.robot.pose.position,)
    return chosen


@dataclass(frozen=True)
class SweptSegmentKeepOutGuard:
    """Keep-out guard checking destinations AND straight-line paths.

    Extends ``KeepOutBoxGuard``'s point-only check in three honest ways:

    * checks straight-line path segments (gripper->goal for Cartesian skills),
      not only the endpoint, so a move whose endpoints are clear cannot tunnel
      through a keep-out region;
    * optionally checks ``navigate_to`` named destinations via a ``locations``
      map (``location_name -> Pose`` from the world model), from the live base
      pose to the named location;
    * checks ``grasp`` target objects (``state.observation`` object poses),
      which ``target_pose`` alone skips because ``Grasp`` has no ``pose``.

    ``margin`` pads boxes outward for clearance. A location name absent from
    ``locations`` or an ``object_id`` absent from observations returns
    ``None`` (unknown-goal refusal belongs to the backend, per D17; this guard
    never fabricates a location coordinate). Pure Python, no ROS graph.
    """

    boxes: tuple[KeepOutBox, ...] = ()
    locations: Mapping[str, Pose] = field(default_factory=dict)
    margin: float = 0.0

    def __post_init__(self) -> None:
        boxes = tuple(self.boxes)
        for box in boxes:
            if not isinstance(box, KeepOutBox):
                raise TypeError(f'box must be a KeepOutBox, got {type(box).__name__}')
        object.__setattr__(self, 'boxes', boxes)
        locations = dict(self.locations)
        for key, pose in locations.items():
            if not isinstance(pose, Pose):
                raise TypeError(f'locations[{key!r}] must be a Pose')
        object.__setattr__(self, 'locations', locations)
        if not math.isfinite(float(self.margin)) or float(self.margin) < 0.0:
            raise ValueError(f'margin must be finite and >= 0, got {self.margin!r}')
        object.__setattr__(self, 'margin', float(self.margin))

    def _point_box(self, point: Point) -> KeepOutBox | None:
        for box in self.boxes:
            if segment_intersects_box(point, point, box, self.margin):
                return box
        return None

    def _segment_box(self, starts, end: Point):
        for start in starts:
            for box in self.boxes:
                if segment_intersects_box(start, end, box, self.margin):
                    return box, start
        return None

    @staticmethod
    def _fmt(point: Point) -> str:
        return f'({point.x:g}, {point.y:g}, {point.z:g})'

    def check(self, skill: Skill, state: SafetyState) -> SafetyEvent | None:
        """Return a ``COLLISION_RISK`` abort event or ``None`` (total)."""
        observation = state.observation
        pose = target_pose(skill)
        if pose is not None:
            target = pose.position
            box = self._point_box(target)
            if box is not None:
                return SafetyEvent(
                    kind=SafetyEventKind.COLLISION_RISK,
                    detail=(f'{skill.name} target {self._fmt(target)} lies '
                            f'inside keep-out region {box.label!r}'),
                    side=_skill_side(skill),
                )
            hit = self._segment_box(
                _gripper_starts(observation, _skill_side(skill)), target)
            if hit is not None:
                box, start = hit
                return SafetyEvent(
                    kind=SafetyEventKind.COLLISION_RISK,
                    detail=(f'{skill.name} path from {self._fmt(start)} to '
                            f'{self._fmt(target)} crosses keep-out region '
                            f'{box.label!r}'),
                    side=_skill_side(skill),
                )
            return None
        if isinstance(skill, NavigateTo):
            loc_pose = self.locations.get(skill.location)
            if loc_pose is None:
                return None
            target = loc_pose.position
            box = self._point_box(target)
            if box is not None:
                return SafetyEvent(
                    kind=SafetyEventKind.COLLISION_RISK,
                    detail=(f'navigate_to destination {skill.location!r} at '
                            f'{self._fmt(target)} lies inside keep-out region '
                            f'{box.label!r}'),
                )
            start = observation.robot.pose.position
            hit = self._segment_box((start,), target)
            if hit is not None:
                box, seg_start = hit
                return SafetyEvent(
                    kind=SafetyEventKind.COLLISION_RISK,
                    detail=(f'navigate_to path from {self._fmt(seg_start)} to '
                            f'{skill.location!r} crosses keep-out region '
                            f'{box.label!r}'),
                )
            return None
        if isinstance(skill, Grasp):
            obj = observation.find_object(skill.object_id)
            if obj is None:
                return None
            target = obj.pose.position
            box = self._point_box(target)
            if box is not None:
                return SafetyEvent(
                    kind=SafetyEventKind.COLLISION_RISK,
                    detail=(f'grasp object {skill.object_id!r} at '
                            f'{self._fmt(target)} lies inside keep-out '
                            f'region {box.label!r}'),
                    side=_skill_side(skill),
                )
            hit = self._segment_box(
                _gripper_starts(observation, _skill_side(skill)), target)
            if hit is not None:
                box, start = hit
                return SafetyEvent(
                    kind=SafetyEventKind.COLLISION_RISK,
                    detail=(f'grasp path to object {skill.object_id!r} from '
                            f'{self._fmt(start)} crosses keep-out region '
                            f'{box.label!r}'),
                    side=_skill_side(skill),
                )
        return None
