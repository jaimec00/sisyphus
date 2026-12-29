# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for ``RosRobotBackend.pick_and_place`` atomic chore bridge (#190)."""

import json

from robot_ros_backend.client_core import RosRobotBackend
from robot_ros_backend.pick_place_skill import RosPickAndPlaceCall
from robot_skills import FailureCode, Pose, Side


class _FakeGateway:
    def __init__(self, ok=True, reason='pick-and-place ok', raises=False):
        self.ok = ok
        self.reason = reason
        self.raises = raises
        self.calls = []
        self.has_hook = True

    def read_state(self):
        return {
            'base_pose': (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            'column_height': 0.3,
            'jaws': {'left': -1.4, 'right': -1.4},
            'gripper_poses': {
                'left': (0.2, 0.2, 0.6, 0.0, 0.0, 0.0, 1.0),
                'right': (0.2, -0.2, 0.6, 0.0, 0.0, 0.0, 1.0)},
        }

    def get_world_summary(self):
        return (
            [{'object_id': 'remote_1', 'label': 'remote',
              'pose': (0.25, -0.25, 0.66, 0.0, 0.0, 0.0, 1.0), 'graspable': True}],
            ['charger', 'kitchen', 'table'])

    def pick_and_place(self, **kwargs):
        self.calls.append(kwargs)
        if self.raises:
            raise RuntimeError(self.reason)
        return self.ok, self.reason


def test_pose_target_happy_path_defaults_side_right_and_json_safe():
    gw = _FakeGateway()
    backend = RosRobotBackend(gw)  # default grasp_place_enabled=False must NOT block this
    tp = Pose.from_xyz(0.15, -0.25578, 0.66773)
    res = backend.pick_and_place('remote_1', target_pose=tp)
    assert res.succeeded is True and res.code is None
    assert len(gw.calls) == 1
    call = gw.calls[0]
    assert call['object_id'] == 'remote_1'
    assert call['pose'] == tp and call['side_value'] == 'right'
    assert call.get('target_location') in ('', None)
    assert isinstance(call['timeout_s'], float) and call['timeout_s'] > 0.0
    wire = json.loads(json.dumps(res.to_dict()))
    assert wire['skill']['skill'] == 'pick_and_place'
    assert wire['skill']['object_id'] == 'remote_1'
    assert wire['status'] == 'ok'


def test_target_location_happy_path_passes_location_and_no_pose():
    gw = _FakeGateway()
    backend = RosRobotBackend(gw)
    res = backend.pick_and_place('remote_1', target_location='kitchen')
    assert res.succeeded is True
    call = gw.calls[0]
    assert call['object_id'] == 'remote_1'
    assert call['pose'] is None and call['target_location'] == 'kitchen'


def test_explicit_unsupported_left_side_refused_before_gateway():
    for side in ('left', Side.LEFT):
        gw = _FakeGateway()
        backend = RosRobotBackend(gw)
        res = backend.pick_and_place(
            'remote_1', target_location='table', side=side)
        assert res.succeeded is False
        assert res.code is FailureCode.UNSUPPORTED_SKILL
        assert gw.calls == []


def test_configured_left_support_allows_left_and_left_default():
    gw = _FakeGateway()
    backend = RosRobotBackend(
        gw, supported_sides=(Side.LEFT, Side.RIGHT), preferred_side=Side.LEFT)
    res = backend.pick_and_place('remote_1', target_location='table', side='left')
    assert res.succeeded is True and gw.calls[-1]['side_value'] == 'left'
    res2 = backend.pick_and_place('remote_1', target_location='table', side=None)
    assert res2.succeeded is True and gw.calls[-1]['side_value'] == 'left'


def test_blank_object_id_rejected_before_gateway():
    for bad_id in ('', '   ', None):
        gw = _FakeGateway()
        backend = RosRobotBackend(gw)
        res = backend.pick_and_place(bad_id, target_location='table')
        assert res.succeeded is False and res.code is FailureCode.REJECTED
        assert res.reason and 'object_id' in res.reason
        assert gw.calls == []


def test_both_or_neither_target_rejected_before_gateway():
    tp = Pose.from_xyz(0.15, -0.25, 0.67)
    gw = _FakeGateway()
    backend = RosRobotBackend(gw)
    res1 = backend.pick_and_place('remote_1', target_pose=tp, target_location='table')
    res2 = backend.pick_and_place('remote_1')
    res3 = backend.pick_and_place('remote_1', target_location='   ')
    for res in (res1, res2, res3):
        assert res.succeeded is False and res.code is FailureCode.REJECTED
    assert gw.calls == []


def test_gateway_refusal_and_exception_become_failed_skill_results():
    gw_fail = _FakeGateway(ok=False, reason='carry leg stalled')
    res = RosRobotBackend(gw_fail).pick_and_place(
        'remote_1', target_location='table')
    assert res.succeeded is False and res.code is FailureCode.REJECTED
    assert 'carry leg stalled' in res.reason

    gw_raise = _FakeGateway(raises=True, reason='dds transport blew up')
    res2 = RosRobotBackend(gw_raise).pick_and_place(
        'remote_1', target_location='table')
    assert res2.succeeded is False and res2.code is FailureCode.REJECTED
    assert 'dds transport blew up' in res2.reason


def test_gateway_without_pick_and_place_hook_reports_unsupported_skill():
    gw = _FakeGateway()
    plain_gw = type('NoPPGateway', (), {
        'read_state': gw.read_state,
        'get_world_summary': gw.get_world_summary,
    })()
    res = RosRobotBackend(plain_gw).pick_and_place(
        'remote_1', target_location='table')
    assert res.succeeded is False and res.code is FailureCode.UNSUPPORTED_SKILL


def test_result_observation_from_live_gateway_and_call_roundtrip():
    gw = _FakeGateway()
    backend = RosRobotBackend(gw)
    res = backend.pick_and_place('remote_1', target_location='kitchen')
    assert res.observation.find_object('remote_1') is not None
    call = RosPickAndPlaceCall(
        object_id='remote_1', target_location='kitchen', side=Side.RIGHT)
    rebuilt = RosPickAndPlaceCall._from_payload(call._payload())
    assert rebuilt == call
