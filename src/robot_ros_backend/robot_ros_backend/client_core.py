# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure gateway-injected ``RosRobotBackend`` (``RobotBackend`` ABC over ROS skills).

No ``rclpy`` imports appear anywhere in this module (even lazily): the class
implements ``robot_backends.RobotBackend`` against a small injected gateway
seam so all dispatch, side policy, failure-code mapping and observation
invariants run as fast unit tests without a ROS graph. A thin rclpy adapter
implements the gateway seam on a live ROS graph in a follow-up PR.

Gateway seam (duck-typed):
- ``read_state() -> dict`` with keys:
  - ``'base_pose'``: ``Pose`` or 7-tuple ``(x, y, z, qx, qy, qz, qw)``
  - ``'column_height'``: float metres
  - ``'jaws'``: ``{side_value: jaw_angle_rad}`` for ``'left'`` and ``'right'``
  - ``'gripper_poses'``: ``{side_value: Pose or 7-tuple}`` for both sides
  - optional ``'grasped'``: ``{side_value: bool}`` sensed load flag
  - optional ``'held_objects'``: ``{side_value: object_id | None}``
- ``get_world_summary() -> (list[dict], list[str])`` returning object dicts
  ``{'object_id', 'label', 'pose' (Pose or 7-tuple), optional 'graspable'}``
  and semantic location names.
- ``navigate_to_location(location, timeout_s) -> (ok, reason)``
- ``cartesian_goal(side_value, pose, timeout_s) -> (ok, reason)``
- ``set_gripper(side_value, open_bool, timeout_s) -> (ok, reason)``
- ``extend_column(height_m, timeout_s) -> (ok, reason)``
- optional ``safe_hold_reset() -> (ok, reason) | None`` (real-hardware safe
  reset: stop/hold measured positions, never jump to a seed pose).
- optional ``pick_and_place(*, object_id, pose, side_value, timeout_s)
  -> (ok, reason)`` used only when ``grasp_place_enabled=True``.

Side policy (issue #192): ``supported_sides`` defaults to ``(Side.RIGHT,)``
because the ROS ``pick_and_place``/``cartesian_goal`` grasp track is right-arm
only today. ``side=None`` resolves deterministically to ``preferred_side``
(``Side.RIGHT`` by default) — never a silent left-first choice that fails.
"""

from __future__ import annotations

import math

from robot_backends import RobotBackend
from robot_ros_backend.pick_place_skill import RosPickAndPlaceCall
from robot_ros_backend.safety_bridge import safety_state_for_observation
from robot_safety.events import SafetyEvent
from robot_skills import (
    CloseGripper,
    ExtendColumn,
    FailureCode,
    Grasp,
    GripperObservation,
    GripperState,
    MoveGripper,
    NavigateTo,
    Observation,
    OpenGripper,
    Place,
    Point,
    Pose,
    Quaternion,
    RobotState,
    SceneObject,
    Side,
    Skill,
    SkillResult,
)

__all__ = ['RosRobotBackend']


def _pose_from_xyz_quat(value) -> Pose:
    """Convert a ``Pose`` or ``(x, y, z, qx, qy, qz, qw)`` 7-tuple to ``Pose``."""
    if isinstance(value, Pose):
        return value
    vals = tuple(float(v) for v in value)
    if len(vals) != 7 or not all(math.isfinite(v) for v in vals):
        raise ValueError(f'expected 7 finite pose numbers, got {value!r}')
    x, y, z, qx, qy, qz, qw = vals
    return Pose(position=Point(x, y, z),
                orientation=Quaternion(qx, qy, qz, qw))


class RosRobotBackend(RobotBackend):
    """``RobotBackend`` implementation driving the ROS action/service track."""

    def __init__(self, gateway, *,
                 supported_sides: tuple[Side, ...] = (Side.RIGHT,),
                 preferred_side: Side = Side.RIGHT,
                 column_limits: tuple[float, float] = (0.0, 0.45),
                 jaw_open_threshold_rad: float = -0.8,
                 location_timeout_s: float = 120.0,
                 cartesian_timeout_s: float = 30.0,
                 jaw_timeout_s: float = 15.0,
                 column_timeout_s: float = 30.0,
                 grasp_place_timeout_s: float = 180.0,
                 grasp_place_enabled: bool = False,
                 safety_gate=None) -> None:
        """Store gateway seam and validated side/column/timeout policy."""
        supported = tuple(supported_sides)
        if not supported or any(not isinstance(s, Side) for s in supported):
            raise ValueError('supported_sides must be a non-empty tuple of Side')
        if preferred_side not in supported:
            raise ValueError('preferred_side must belong to supported_sides')
        lo, hi = float(column_limits[0]), float(column_limits[1])
        if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
            raise ValueError('column_limits must be finite with min < max')
        self._gateway = gateway
        self._supported_sides = supported
        self._preferred_side = preferred_side
        self._column_min = lo
        self._column_max = hi
        self._jaw_open_threshold_rad = float(jaw_open_threshold_rad)
        self._location_timeout_s = float(location_timeout_s)
        self._cartesian_timeout_s = float(cartesian_timeout_s)
        self._jaw_timeout_s = float(jaw_timeout_s)
        self._column_timeout_s = float(column_timeout_s)
        self._grasp_place_timeout_s = float(grasp_place_timeout_s)
        self._grasp_place_enabled = bool(grasp_place_enabled)
        if safety_gate is not None and not callable(getattr(safety_gate, 'filter', None)):
            raise TypeError('safety_gate must implement filter(skill, state)')
        self._safety_gate = safety_gate
        self._last_observation: Observation | None = None

    # -- RobotBackend ABC ---------------------------------------------------

    def reset(self) -> Observation:
        """Safe hardware reset: hold/stop current state, then return observation.

        Unlike simulated reset, real hardware ``reset`` never teleports the
        robot or world back to seed poses (#196). It delegates only to the
        gateway's ``safe_hold_reset`` hook when present, then observes.
        """
        hook = getattr(self._gateway, 'safe_hold_reset', None)
        if callable(hook):
            hook()
        return self.get_observation()

    def get_observation(self) -> Observation:
        """Build a consistent snapshot from gateway telemetry and world store.

        Enforces ``Observation`` held-object consistency: ``held_object_id``
        is only set on a gripper when ``grasped`` is True and the named object
        exists in the perceived list, and each object names that same holder
        in ``held_by``. If the gateway read fails and an earlier observation
        exists, returns the last known observation rather than raising.
        """
        try:
            state = self._gateway.read_state()
            objects_info, locations = self._gateway.get_world_summary()
        except Exception as exc:
            if self._last_observation is not None:
                return self._last_observation
            raise RuntimeError(f'gateway observation read failed: {exc}') from exc

        oid_set = {str(o['object_id']) for o in objects_info}
        jaw_map = state.get('jaws') or {}
        grasp_map = state.get('grasped') or {}
        held_map = state.get('held_objects') or {}
        grip_poses = state.get('gripper_poses') or {}
        base_pose = _pose_from_xyz_quat(state['base_pose'])

        grippers = []
        holder_of: dict[str, Side] = {}
        held_for_side: dict[Side, str | None] = {}
        for side in (Side.LEFT, Side.RIGHT):
            sv = side.value
            jaw_angle = float(jaw_map[sv])
            grasped = bool(grasp_map.get(sv, False))
            candidate_id = held_map.get(sv)
            held_id = None
            if (grasped and candidate_id is not None
                    and str(candidate_id) in oid_set
                    and str(candidate_id) not in holder_of):
                held_id = str(candidate_id)
                holder_of[held_id] = side
            held_for_side[side] = held_id
            gp = grip_poses.get(sv, base_pose)
            state_enum = (GripperState.OPEN
                          if jaw_angle <= self._jaw_open_threshold_rad
                          else GripperState.CLOSED)
            grippers.append(GripperObservation(
                side=side, state=state_enum, pose=_pose_from_xyz_quat(gp),
                held_object_id=held_id, grasped=grasped))

        objects = []
        for o in objects_info:
            oid = str(o['object_id'])
            objects.append(SceneObject(
                object_id=oid,
                label=str(o.get('label', oid)),
                pose=_pose_from_xyz_quat(o['pose']),
                graspable=bool(o.get('graspable', True)),
                held_by=holder_of.get(oid)))

        obs = Observation(
            robot=RobotState(
                pose=base_pose,
                column_height=float(state['column_height']),
                grippers=tuple(grippers),
                location=state.get('location')),
            objects=tuple(objects),
            known_locations=tuple(str(x) for x in locations))
        self._last_observation = obs
        return obs

    def execute(self, skill: Skill) -> SkillResult:
        """Execute one skill and return an attributable ``SkillResult`` (total).

        Never raises for skill execution/transport failures; only raises
        ``TypeError`` when ``skill`` is not a ``Skill`` (programming error).
        """
        if not isinstance(skill, Skill):
            raise TypeError(f'expected a Skill, got {type(skill).__name__}')
        try:
            if self._safety_gate is not None:
                gated_skill, refusal = self._safety_filter_outcome(skill)
                if refusal is not None:
                    return SkillResult.failure(
                        skill, self._safe_observation(), FailureCode.REJECTED,
                        refusal)
                skill = gated_skill
            return self._execute_skill(skill)
        except Exception as exc:  # noqa: BLE001 - backend ABC is total
            return SkillResult.failure(
                skill, self._safe_observation(), FailureCode.REJECTED,
                f'{type(exc).__name__}: {exc}')

    def pick_and_place(self, object_id, *, target_pose=None,
                       target_location=None, side=None) -> SkillResult:
        """Run the atomic ROS ``PickAndPlace`` chore via ``gateway.pick_and_place``.

        Atomic semantics match ``PickAndPlace.action`` (grab ``object_id`` then
        place at exactly one of ``target_pose`` / ``target_location``) — kept
        separate from ``Grasp``/``Place`` primitives and independent of the
        ``grasp_place_enabled`` flag. Deterministic side policy: ``side=None``
        resolves to ``preferred_side`` (``right`` by default); unsupported
        explicit side is refused with ``UNSUPPORTED_SKILL`` before any gateway
        call. Total over execution/transport errors (returns failed
        ``SkillResult``, never raises).
        """
        call = RosPickAndPlaceCall(
            object_id=object_id, target_pose=target_pose,
            target_location=target_location, side=side)
        obs = self._safe_observation()
        if not str(call.object_id).strip():
            return SkillResult.failure(
                call, obs, FailureCode.REJECTED,
                'pick_and_place requires a non-blank object_id')
        has_pose = call.target_pose is not None
        has_loc = bool(call.target_location and str(call.target_location).strip())
        if has_pose == has_loc:
            return SkillResult.failure(
                call, obs, FailureCode.REJECTED,
                'pick_and_place requires exactly one of target_pose or target_location')
        requested_side = call.side if call.side is not None else self._preferred_side
        if call.side is not None and not self._side_supported(call.side):
            return self._unsupported_side_result(call, call.side)
        hook = getattr(self._gateway, 'pick_and_place', None)
        if not callable(hook):
            return SkillResult.failure(
                call, self._safe_observation(), FailureCode.UNSUPPORTED_SKILL,
                'gateway does not provide pick_and_place bridge')
        if self._safety_gate is not None:
            gate_skill = (Place(call.target_pose, side=requested_side)
                          if has_pose else NavigateTo(str(call.target_location)))
            _g, refusal = self._safety_filter_outcome(gate_skill)
            if refusal is not None:
                return SkillResult.failure(
                    call, self._safe_observation(), FailureCode.REJECTED, refusal)
        try:
            ok, reason = hook(
                object_id=str(call.object_id), pose=call.target_pose,
                target_location=str(call.target_location or ''),
                side_value=requested_side.value,
                timeout_s=float(self._grasp_place_timeout_s))
        except Exception as exc:  # noqa: BLE001 - chore bridge is total
            return SkillResult.failure(
                call, self._safe_observation(), FailureCode.REJECTED,
                f'{type(exc).__name__}: {exc}')
        return self._finish(call, bool(ok), str(reason or ''), FailureCode.REJECTED)

    # -- dispatch helpers ---------------------------------------------------

    def _safe_observation(self) -> Observation:
        """Return current/last/fallback observation for result reporting."""
        try:
            return self.get_observation()
        except Exception:  # noqa: BLE001 - failure reporting must not raise
            if self._last_observation is not None:
                return self._last_observation
            return Observation(robot=RobotState(
                pose=Pose(), column_height=0.0,
                grippers=tuple(
                    GripperObservation(side=s, state=GripperState.OPEN, pose=Pose())
                    for s in (Side.LEFT, Side.RIGHT))))

    def _side_supported(self, side: Side) -> bool:
        return side in self._supported_sides

    def _unsupported_side_result(self, skill: Skill,
                                 side: Side) -> SkillResult:
        supported_txt = ', '.join(s.value for s in self._supported_sides)
        return SkillResult.failure(
            skill, self._safe_observation(), FailureCode.UNSUPPORTED_SKILL,
            f'side {side.value!r} is not supported on the ROS track '
            f'(supported sides: {supported_txt}; no silent left-first fallback)')

    def _finish(self, skill: Skill, ok: bool, reason: str,
                fail_code: FailureCode) -> SkillResult:
        obs = self.get_observation() if ok else self._safe_observation()
        if ok:
            return SkillResult.ok(skill, obs, reason=reason or None)
        return SkillResult.failure(
            skill, obs, fail_code, reason or 'ROS command failed')

    def _safety_filter_outcome(self, skill: Skill):
        """Run shared safety gate before any gateway motion call.

        Returns ``(skill_to_run, None)`` when accepted (passing the possibly
        clamped skill through) or ``(None, reason)`` when refused — never
        executes a refused skill and fails closed on malformed safety state.
        """
        obs = self._safe_observation()
        try:
            raw = self._gateway.read_state()
        except Exception:  # noqa: BLE001 - telemetry outage -> empty readings
            raw = {}
        state = safety_state_for_observation(obs, raw)
        verdict = self._safety_gate.filter(skill, state)
        if isinstance(verdict, SafetyEvent):
            return None, (
                f'safety gate refused ({verdict.kind.value}): {verdict.detail}')
        return verdict.skill, None

    def _execute_skill(self, skill: Skill) -> SkillResult:
        if isinstance(skill, NavigateTo):
            ok, reason = self._gateway.navigate_to_location(
                skill.location, self._location_timeout_s)
            low = (reason or '').lower()
            code = (FailureCode.UNKNOWN_LOCATION
                    if 'unknown' in low and 'location' in low
                    else FailureCode.REJECTED)
            return self._finish(skill, bool(ok), str(reason or ''), code)

        if isinstance(skill, MoveGripper):
            if not self._side_supported(skill.side):
                return self._unsupported_side_result(skill, skill.side)
            ok, reason = self._gateway.cartesian_goal(
                skill.side.value, skill.pose, self._cartesian_timeout_s)
            low = (reason or '').lower()
            code = (FailureCode.OUT_OF_REACH
                    if any(k in low for k in ('reach', 'ik', 'no arm configuration'))
                    else FailureCode.REJECTED)
            return self._finish(skill, bool(ok), str(reason or ''), code)

        if isinstance(skill, OpenGripper) or isinstance(skill, CloseGripper):
            if not self._side_supported(skill.side):
                return self._unsupported_side_result(skill, skill.side)
            open_bool = isinstance(skill, OpenGripper)
            ok, reason = self._gateway.set_gripper(
                skill.side.value, open_bool, self._jaw_timeout_s)
            return self._finish(
                skill, bool(ok), str(reason or ''), FailureCode.REJECTED)

        if isinstance(skill, ExtendColumn):
            h = float(skill.height)
            if not (self._column_min <= h <= self._column_max):
                return SkillResult.failure(
                    skill, self._safe_observation(), FailureCode.OUT_OF_RANGE,
                    f'column height {h:.3f} m outside limits '
                    f'[{self._column_min:.3f}, {self._column_max:.3f}] m')
            ok, reason = self._gateway.extend_column(h, self._column_timeout_s)
            return self._finish(
                skill, bool(ok), str(reason or ''), FailureCode.REJECTED)

        if isinstance(skill, Grasp) or isinstance(skill, Place):
            requested_side = skill.side if skill.side is not None else self._preferred_side
            if (skill.side is not None
                    and not self._side_supported(skill.side)):
                return self._unsupported_side_result(skill, skill.side)
            if not self._grasp_place_enabled:
                side_note = (f'requested side {skill.side.value}'
                             if skill.side is not None
                             else f'side=None resolved to {requested_side.value}')
                return SkillResult.failure(
                    skill, self._safe_observation(),
                    FailureCode.UNSUPPORTED_SKILL,
                    f'grasp/place bridge disabled by default on RosRobotBackend '
                    f'({side_note}; explicit pick_and_place bridge required)')
            target_pose = None
            object_id = ''
            if isinstance(skill, Grasp):
                object_id = skill.object_id
            else:
                target_pose = skill.pose
            hook = getattr(self._gateway, 'pick_and_place', None)
            if not callable(hook):
                return SkillResult.failure(
                    skill, self._safe_observation(),
                    FailureCode.UNSUPPORTED_SKILL,
                    'gateway does not provide pick_and_place bridge')
            ok, reason = hook(
                object_id=object_id, pose=target_pose,
                side_value=requested_side.value,
                timeout_s=self._grasp_place_timeout_s)
            return self._finish(
                skill, bool(ok), str(reason or ''), FailureCode.REJECTED)

        return SkillResult.failure(
            skill, self._safe_observation(), FailureCode.UNSUPPORTED_SKILL,
            f'unsupported skill type {type(skill).__name__}')
