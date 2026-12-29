# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Non-registered ``Skill`` value object for the atomic ``pick_and_place`` call (#190).

``PickAndPlace.action`` is one atomic chore (grab ``object_id``, place at
``target_pose`` OR ``target_location``). ``SKILL_TYPES`` deliberately keeps the
seven primitive skills, so this value object carries ``register=False`` and is
never added to ``SKILL_TYPES`` — it exists solely so ``SkillResult`` can report
a schema-stamped ``skill`` dict (``'skill': 'pick_and_place'``) for the atomic
chore bridge exposed by ``RosRobotBackend.pick_and_place`` and the
``robot_mcp`` ``pick_and_place`` tool.

Pure Python: imports only ``robot_skills`` types (no ``rclpy``, no ROS messages).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, ClassVar, Mapping, Self

from robot_skills import JsonDict, Pose, Side, Skill

__all__ = ['RosPickAndPlaceCall']


@dataclass(frozen=True)
class RosPickAndPlaceCall(Skill, register=False):
    """Atomic pick-and-place request value (`object_id` + one target)."""

    name: ClassVar[str] = 'pick_and_place'

    object_id: str
    target_pose: Pose | None = None
    target_location: str | None = None
    side: Side | None = None

    def __post_init__(self) -> None:
        """Coerce string scalars and check field value types (soft semantics)."""
        object.__setattr__(self, 'object_id', str(self.object_id or ''))
        loc = self.target_location
        object.__setattr__(
            self, 'target_location',
            None if loc is None else str(loc))
        if self.target_pose is not None and not isinstance(self.target_pose, Pose):
            raise TypeError(
                f'target_pose must be Pose or None, got {type(self.target_pose).__name__}')
        side = self.side
        if side is not None and not isinstance(side, Side):
            object.__setattr__(self, 'side', Side(side))

    def _payload(self) -> JsonDict:
        """Return JSON-safe argument dict (no ``skill`` key)."""
        return {
            'object_id': self.object_id,
            'target_pose': (
                None if self.target_pose is None else self.target_pose.to_dict()),
            'target_location': self.target_location,
            'side': None if self.side is None else self.side.value,
        }

    @classmethod
    def _from_payload(cls, data: Mapping[str, Any]) -> Self:
        """Rebuild from payload dict (``target_pose`` is ``Pose`` dict or None)."""
        tp = data.get('target_pose')
        return cls(
            object_id=str(data.get('object_id') or ''),
            target_pose=None if tp is None else Pose.from_dict(tp),
            target_location=data.get('target_location'),
            side=data.get('side'))
