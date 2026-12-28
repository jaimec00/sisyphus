# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Server-side chore guards for the MCP skill boundary (spec: chore guards).

Pure Python (stdlib only, no ROS, no MCP imports): a small state machine the
``SkillToolRouter`` calls inside its existing serialization lock.

Vocabulary
----------
* **Task window.** A run of skill calls separated by less than ``task_idle_s``
  seconds of wall time; ``reset_task()`` (called on ``reset``) also ends one.
  Within a window there is a wall-clock timeout (``task_timeout_s``) and a
  maximum number of allowed skill attempts (``max_skills``) -- refusals and
  clamped/rejected attempts that reached the gate count toward it, so an agent
  cannot hammer an impossible command outside the budget.
* **Stuck.** ``stuck_repeat_limit`` consecutive executions of the *same* skill
  arguments yielding the *same* physical observation (robot and object poses
  rounded to 0.1 mm) trip a latch: the next ``before_skill`` refuses with a
  ``stuck`` reason. Executed results are never rewritten; only further
  repetition is refused, and ``get_observation`` never affects the streak.

Refusals use ``(FailureCode.REJECTED, reason)`` and return as ordinary
``SkillResult`` failures on the wire (D18, no new message fields).
"""

import json
import time

from robot_skills import FailureCode

__all__ = ['ChoreGuard', 'observation_progress_key']

#: Decimal places kept for pose floats in the stuck digest (0.1 mm at 4 dp).
STATE_ROUND_DIGITS = 4


def _round_floats(value, digits):
    if isinstance(value, float):
        return round(value, digits)
    if isinstance(value, dict):
        return {k: _round_floats(v, digits) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_round_floats(v, digits) for v in value]
    return value


def observation_progress_key(observation):
    """Return a canonical physical-state digest of an ``Observation``.

    Only ``robot`` and ``objects`` are compared (poses, column, gripper state
    and held_by), never bookkeeping fields, with floats rounded to 0.1 mm so
    simulator numerical micro-chatter does not masquerade as progress.
    """
    data = observation.to_dict()
    physical = {'robot': data.get('robot'), 'objects': data.get('objects')}
    return json.dumps(_round_floats(physical, STATE_ROUND_DIGITS),
                      sort_keys=True, separators=(',', ':'))


class ChoreGuard:
    """Stateful per-server chore budget, timeout and stuck guard."""

    def __init__(self, *, max_skills=200, task_timeout_s=600.0,
                 stuck_repeat_limit=6, task_idle_s=120.0, monotonic=None):
        for name, value in (('max_skills', max_skills),
                            ('task_timeout_s', task_timeout_s),
                            ('stuck_repeat_limit', stuck_repeat_limit),
                            ('task_idle_s', task_idle_s)):
            if value <= 0:
                raise ValueError(f'{name} must be positive, got {value!r}')
        self._max_skills = int(max_skills)
        self._task_timeout_s = float(task_timeout_s)
        self._stuck_limit = int(stuck_repeat_limit)
        self._task_idle_s = float(task_idle_s)
        self._monotonic = time.monotonic if monotonic is None else monotonic
        self.reset_task()

    def reset_task(self):
        """Clear all per-task budgets, timers and the stuck latch."""
        self._task_start = None
        self._last_skill_time = None
        self._skills = 0
        self._streak_sig = None
        self._streak_obs = None
        self._streak_count = 0
        self._stuck_reason = None

    def _roll_window(self, now):
        if (self._task_start is None or self._last_skill_time is not None
                and now - self._last_skill_time > self._task_idle_s):
            self.reset_task()
            self._task_start = now

    def before_skill(self, skill):
        """Return ``None`` to allow, or ``(FailureCode, reason)`` to refuse."""
        now = self._monotonic()
        self._roll_window(now)
        if now - self._task_start > self._task_timeout_s:
            return (FailureCode.REJECTED,
                    f'task wall timeout: {now - self._task_start:.1f}s exceeded '
                    f'{self._task_timeout_s:.1f}s budget')
        if self._skills >= self._max_skills:
            return (FailureCode.REJECTED,
                    f'max steps exceeded: {self._skills} of '
                    f'{self._max_skills} skill calls already used in task')
        if self._stuck_reason is not None:
            return (FailureCode.REJECTED, self._stuck_reason)
        return None

    def after_skill(self, skill, observation):
        """Record one executed gate attempt and update the stuck streak."""
        now = self._monotonic()
        self._last_skill_time = now
        self._skills += 1
        sig = json.dumps(skill.to_dict(), sort_keys=True)
        obs_key = observation_progress_key(observation)
        if sig == self._streak_sig and obs_key == self._streak_obs:
            self._streak_count += 1
        else:
            self._streak_sig = sig
            self._streak_obs = obs_key
            self._streak_count = 1
        if (self._streak_count >= self._stuck_limit
                and self._stuck_reason is None):
            self._stuck_reason = (
                f'stuck: {self._streak_count} consecutive identical '
                f'{skill.name} calls with no physical state change')
