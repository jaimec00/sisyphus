# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for the fixed `pick_and_place` MCP tool (#190 atomic chore bridge)."""

from mcp.client import Client
from mcp_fixtures import payload
import pytest
from robot_backends import MockBackend
from robot_mcp import build_server, tools
from robot_ros_backend.pick_place_skill import RosPickAndPlaceCall
from robot_skills import SkillResult


class _PickPlaceMock(MockBackend):
    """MockBackend with a recording pick_and_place bridge method."""

    def __init__(self):
        super().__init__()
        self.pp_calls = []

    def pick_and_place(self, object_id, *, target_pose=None,
                       target_location=None, side=None):
        self.pp_calls.append((object_id, target_pose, target_location, side))
        call = RosPickAndPlaceCall(
            object_id=object_id, target_pose=target_pose,
            target_location=target_location, side=side)
        return SkillResult.ok(call, self.get_observation(), reason='fake chore ok')


def test_catalogue_and_schema_closed_object_for_pick_place():
    assert tools.PICK_PLACE_TOOL in tools.FIXED_TOOL_NAMES
    tool = next(t for t in tools.TOOLS if t.name == tools.PICK_PLACE_TOOL)
    schema = tool.input_schema
    assert set(schema) == {'type', 'properties', 'required', 'additionalProperties'}
    assert schema['additionalProperties'] is False
    assert 'object_id' in schema['required']
    pose_schema = schema['properties']['pose']
    assert pose_schema['type'] == 'object'
    assert pose_schema['additionalProperties'] is False
    assert set(pose_schema) == {
        'type', 'properties', 'required', 'additionalProperties'}


@pytest.mark.anyio
async def test_mcp_pick_place_tool_invokes_backend_and_returns_skill_result():
    backend = _PickPlaceMock()
    async with Client(build_server(backend)) as client:
        res = await client.call_tool('pick_and_place', {
            'object_id': 'remote_1',
            'pose': {'x': 0.15, 'y': -0.25578, 'z': 0.66773,
                     'qx': 0.702334, 'qy': -0.082016,
                     'qz': -0.082016, 'qw': 0.702334},
            'side': 'right',
        })
        body = payload(res)
    assert res.is_error is False
    assert body['status'] == 'ok'
    assert body['skill']['skill'] == 'pick_and_place'
    assert len(backend.pp_calls) == 1
    oid, tp, loc, side = backend.pp_calls[0]
    assert oid == 'remote_1' and loc is None and side.value == 'right'
    assert tp.position.x == pytest.approx(0.15)
    assert tp.position.z == pytest.approx(0.66773)


@pytest.mark.anyio
async def test_safety_layer_blocks_unsafe_pick_place_pose_before_backend():
    backend = _PickPlaceMock()
    async with Client(build_server(backend)) as client:
        res = await client.call_tool('pick_and_place', {
            'object_id': 'remote_1',
            # Below the floor keep-out (`below_floor` z_max -0.02 in limits.yaml).
            'pose': {'x': 0.3, 'y': 0.0, 'z': -0.5},
        })
        body = payload(res)
    assert body['status'] == 'failed'
    assert body['code'] is not None
    assert 'safety layer' in (body['reason'] or '').lower()
    assert backend.pp_calls == []  # never reached backend


@pytest.mark.anyio
async def test_invalid_pick_place_arguments_refused_without_backend_call():
    bad_payloads = [
        {'object_id': '', 'target_location': 'table'},
        {'object_id': 'remote_1'},  # neither target
        {'object_id': 'remote_1', 'target_location': ''},
        {'object_id': 'remote_1', 'target_location': 'table',
         'pose': {'x': 0.1, 'y': 0.1, 'z': 0.6}},  # both targets
        {'object_id': 'remote_1', 'target_location': 'table', 'bogus': 1},
        {'object_id': 'remote_1', 'target_location': 'table', 'side': 'middle'},
    ]
    backend = _PickPlaceMock()
    async with Client(build_server(backend)) as client:
        for args in bad_payloads:
            res = await client.call_tool('pick_and_place', args)
            body = payload(res)
            assert res.is_error is True
            assert body['error'] == 'InvalidArguments', body
    assert backend.pp_calls == []


@pytest.mark.anyio
async def test_backend_without_bridge_returns_unsupported_and_session_survives():
    backend = MockBackend()
    async with Client(build_server(backend)) as client:
        res = await client.call_tool('pick_and_place', {
            'object_id': 'mug_1', 'target_location': 'kitchen'})
        body = payload(res)
        after = payload(await client.call_tool('get_observation', {}))
    assert body['status'] == 'failed'
    assert body['code'] == 'unsupported_skill'
    assert 'robot' in after


@pytest.mark.anyio
async def test_list_tools_over_mcp_exposes_pick_and_place_with_schema():
    async with Client(build_server()) as client:
        listed = await client.list_tools()
    by_name = {t.name: t for t in listed.tools}
    assert tools.PICK_PLACE_TOOL in by_name
    assert by_name[tools.PICK_PLACE_TOOL].input_schema['required'] == ['object_id']
