# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Tests for server-side chore guards (`ChoreGuard` + MCP router integration).

Pure guard unit tests use an injected fake monotonic clock (no real sleeps);
MCP integration tests drive `Client(build_server(...))` over the SDK's own
in-process transport with a recording `MockBackend` so a refused call is
proven never to reach the robot.
"""

from types import SimpleNamespace

from mcp.client import Client
from mcp_fixtures import payload
import pytest
from robot_backends import MockBackend
from robot_mcp import build_server
from robot_mcp.guards import ChoreGuard, observation_progress_key
from robot_skills import CloseGripper, ExtendColumn, FailureCode, NavigateTo


class _RecordingMock(MockBackend):
    """MockBackend recording every execute and reset that reached it."""

    def __init__(self):
        super().__init__()
        self.executed = []
        self.resets = 0

    def execute(self, skill):
        self.executed.append(skill)
        return super().execute(skill)

    def reset(self):
        self.resets += 1
        return super().reset()


def _obs(pos_x=0.0):
    return SimpleNamespace(to_dict=lambda: {
        'schema_version': 1, 'known_locations': [],
        'robot': {'pose': {'x': pos_x}, 'gripper': 'closed'},
        'objects': [{'id': 'mug_1', 'pose': {'x': pos_x}}],
    })


def _skill(h=0.3):
    return ExtendColumn(height=h)


def test_guard_enforces_max_skill_budget_and_counts_refused_attempts():
    guard = ChoreGuard(max_skills=3, task_timeout_s=1000.0,
                       stuck_repeat_limit=50, task_idle_s=100.0,
                       monotonic=lambda: 0.0)
    for i in range(3):
        assert guard.before_skill(_skill(0.2 + 0.05 * i)) is None
        # Even non-moving outcomes count toward the skill budget.
        guard.after_skill(_skill(0.2 + 0.05 * i), _obs(pos_x=i * 0.1))
    refusal = guard.before_skill(_skill(0.4))
    assert refusal is not None
    code, reason = refusal
    assert code is FailureCode.REJECTED
    assert 'max steps' in reason


def test_guard_enforces_wall_timeout_on_fake_clock():
    now = [0.0]
    guard = ChoreGuard(max_skills=50, task_timeout_s=10.0,
                       stuck_repeat_limit=50, task_idle_s=500.0,
                       monotonic=lambda: now[0])
    assert guard.before_skill(_skill(0.2)) is None
    guard.after_skill(_skill(0.2), _obs(0.0))
    now[0] = 10.5
    refusal = guard.before_skill(_skill(0.3))
    assert refusal is not None and 'wall timeout' in refusal[1]


def test_guard_idle_gap_and_reset_open_fresh_windows():
    now = [0.0]
    guard = ChoreGuard(max_skills=2, task_timeout_s=500.0,
                       stuck_repeat_limit=50, task_idle_s=30.0,
                       monotonic=lambda: now[0])
    for h in (0.2, 0.3):
        assert guard.before_skill(_skill(h)) is None
        guard.after_skill(_skill(h), _obs(h))
    assert guard.before_skill(_skill(0.4)) is not None

    now[0] += 31.0  # beyond 30 s idle, still inside 500 s wall timeout
    assert guard.before_skill(_skill(0.4)) is None
    guard.after_skill(_skill(0.4), _obs(0.4))
    guard.after_skill(_skill(0.5), _obs(0.5))
    assert guard.before_skill(_skill(0.6)) is not None

    guard.reset_task()
    assert guard.before_skill(_skill(0.6)) is None


def test_guard_stuck_latch_ignores_micro_jitter_but_not_real_motion():
    guard = ChoreGuard(max_skills=50, task_timeout_s=500.0,
                       stuck_repeat_limit=3, task_idle_s=100.0,
                       monotonic=lambda: 0.0)
    skill = NavigateTo(location='charger')
    for i in range(3):
        assert guard.before_skill(skill) is None
        # 0.00001 m chatter rounds away at 0.1 mm precision -> still stuck.
        guard.after_skill(skill, _obs(pos_x=0.00001 * i))
    refusal = guard.before_skill(skill)
    assert refusal is not None and 'stuck' in refusal[1]

    # A different observation would have reset the streak before 3rd call:
    guard2 = ChoreGuard(max_skills=50, task_timeout_s=500.0,
                        stuck_repeat_limit=3, task_idle_s=100.0,
                        monotonic=lambda: 0.0)
    for pos in (0.0, 0.0, 0.05, 0.0, 0.0):
        guard2.before_skill(skill)
        guard2.after_skill(skill, _obs(pos))
    assert guard2.before_skill(skill) is None


def test_guard_rejects_nonpositive_limits_and_digest_ignores_metadata():
    for kwargs in ({'max_skills': 0}, {'task_timeout_s': 0},
                   {'stuck_repeat_limit': 0}, {'task_idle_s': -1}):
        with pytest.raises(ValueError):
            ChoreGuard(**kwargs)
    a = _obs(0.1).to_dict()
    b = dict(a, schema_version=999, stamp=12345.6)
    b['robot'] = dict(a['robot'], extra_clock=99)
    # Top-level metadata ignored; robot subfields are physical and included.
    assert observation_progress_key(SimpleNamespace(to_dict=lambda: a)) != (
        observation_progress_key(SimpleNamespace(to_dict=lambda: b)))


@pytest.mark.anyio
async def test_mcp_max_steps_budget_stops_calls_before_backend():
    backend = _RecordingMock()
    server = build_server(backend, max_skills_per_task=3)
    async with Client(server) as client:
        for h in (0.2, 0.25, 0.3):
            res = payload(await client.call_tool('extend_column', {'height': h}))
            assert res['status'] == 'ok'
        fourth = payload(await client.call_tool('extend_column', {'height': 0.35}))

    assert fourth['status'] == 'failed'
    assert fourth['code'] == 'rejected'
    assert 'max steps' in fourth['reason']
    assert len(backend.executed) == 3


@pytest.mark.anyio
async def test_mcp_stuck_loop_stops_repeats_and_observation_does_not_reset():
    backend = _RecordingMock()
    # Warm up jaws closed BEFORE building server so every MCP close call below
    # starts from identical physical state (streak starts at call 1).
    backend.execute(CloseGripper(side='right'))
    backend.executed.clear()
    server = build_server(backend, stuck_repeat_limit=3)
    async with Client(server) as client:
        for _ in range(3):
            ok = payload(await client.call_tool(
                'close_gripper', {'side': 'right'}))
            assert ok['status'] == 'ok'
            # Reading observation in between must NOT clear stuck progress.
            obs = payload(await client.call_tool('get_observation', {}))
            assert 'robot' in obs
        fourth = payload(await client.call_tool(
            'close_gripper', {'side': 'right'}))

    assert fourth['status'] == 'failed'
    assert fourth['code'] == 'rejected'
    assert 'stuck' in fourth['reason']
    assert len(backend.executed) == 3


@pytest.mark.anyio
async def test_mcp_wall_timeout_refuses_motion_without_touching_backend():
    now = [0.0]
    backend = _RecordingMock()
    server = build_server(backend, task_timeout_s=10.0, monotonic=lambda: now[0])
    async with Client(server) as client:
        first = payload(await client.call_tool('extend_column', {'height': 0.2}))
        assert first['status'] == 'ok'
        now[0] += 11.0
        later = payload(await client.call_tool('extend_column', {'height': 0.3}))

    assert later['status'] == 'failed'
    assert 'wall timeout' in later['reason']
    assert len(backend.executed) == 1


@pytest.mark.anyio
async def test_mcp_reset_disabled_returns_tool_error_and_session_survives():
    backend = _RecordingMock()
    server = build_server(backend, allow_reset=False)
    async with Client(server) as client:
        denied = await client.call_tool('reset', {})
        body = payload(denied)
        assert body['error'] == 'reset_disabled'
        after = payload(await client.call_tool('extend_column', {'height': 0.2}))

    assert denied.is_error is True
    assert backend.resets == 0
    assert after['status'] == 'ok'
    assert len(backend.executed) == 1


@pytest.mark.anyio
async def test_mcp_reset_clears_budget_and_defaults_allow_normal_chores():
    backend = _RecordingMock()
    server = build_server(backend, max_skills_per_task=2)
    async with Client(server) as client:
        for h in (0.2, 0.3):
            assert payload(await client.call_tool(
                'extend_column', {'height': h}))['status'] == 'ok'
        blocked = payload(await client.call_tool('extend_column', {'height': 0.4}))
        assert blocked['status'] == 'failed'
        obs = payload(await client.call_tool('reset', {}))
        assert 'robot' in obs
        fresh = payload(await client.call_tool('extend_column', {'height': 0.5}))
        assert fresh['status'] == 'ok'
    assert len(backend.executed) == 3
