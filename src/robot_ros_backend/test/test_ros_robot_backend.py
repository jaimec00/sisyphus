# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for pure gateway-injected ``RosRobotBackend`` (no ROS graph)."""

import ast
from pathlib import Path

import pytest

from robot_backends import RobotBackend
from robot_ros_backend import RosRobotBackend
from robot_skills import (
    CloseGripper,
    ExtendColumn,
    FailureCode,
    Grasp,
    MoveGripper,
    NavigateTo,
    Observation,
    OpenGripper,
    Place,
    Pose,
    Side,
    SkillStatus,
)


class _FakeGateway:
    """Scripted gateway double recording every call made by the backend."""

    def __init__(self):
        self.calls = []
        self.nav_result = (True, 'arrived')
        self.cart_result = (True, 'executed')
        self.grip_result = (True, 'jaw moved')
        self.col_result = (True, 'column moved')
        self.pp_result = (True, 'placed')
        self.fail_read = False
        self.held_objects = {}
        self.grasped = {'left': False, 'right': False}
        self.safe_reset_calls = 0
        self._state = {
            'base_pose': (0.1, -0.2, 0.0, 0.0, 0.0, 0.0, 1.0),
            'column_height': 0.31,
            'jaws': {'left': -1.5, 'right': -0.1},
            'gripper_poses': {
                'left': (0.3, 0.2, 0.6, 0.0, 0.0, 0.0, 1.0),
                'right': (0.3, -0.2, 0.6, 0.0, 0.0, 0.0, 1.0),
            },
        }

    def read_state(self):
        if self.fail_read:
            raise RuntimeError('simulated telemetry read outage')
        s = dict(self._state)
        s['held_objects'] = dict(self.held_objects)
        s['grasped'] = dict(self.grasped)
        return s

    def get_world_summary(self):
        if self.fail_read:
            raise RuntimeError('simulated world summary outage')
        objs = [
            {'object_id': 'mug_1', 'label': 'mug',
             'pose': (0.4, 0.1, 0.7, 0.0, 0.0, 0.0, 1.0), 'graspable': True},
        ]
        return objs, ['kitchen', 'table']

    def navigate_to_location(self, location, timeout_s):
        self.calls.append(('nav', location, timeout_s))
        return self.nav_result

    def cartesian_goal(self, side_value, pose, timeout_s):
        self.calls.append(('cart', side_value, pose, timeout_s))
        return self.cart_result

    def set_gripper(self, side_value, open_bool, timeout_s):
        self.calls.append(('grip', side_value, open_bool, timeout_s))
        return self.grip_result

    def extend_column(self, height_m, timeout_s):
        self.calls.append(('col', height_m, timeout_s))
        return self.col_result

    def safe_hold_reset(self):
        self.safe_reset_calls += 1
        return True, 'holding measured'

    def pick_and_place(self, *, object_id, pose, side_value, timeout_s):
        self.calls.append(('pp', object_id, pose, side_value, timeout_s))
        return self.pp_result


def _make(gw=None, **kw):
    gw = gw if gw is not None else _FakeGateway()
    return RosRobotBackend(gw, **kw), gw


def test_implements_robot_backend_abc_and_returns_observation():
    backend, _gw = _make()
    assert isinstance(backend, RobotBackend)
    obs = backend.get_observation()
    assert isinstance(obs, Observation)
    assert obs.robot.column_height == 0.31
    assert obs.known_locations == ('kitchen', 'table')
    assert obs.find_object('mug_1') is not None
    assert obs.robot.pose.position.x == 0.1
    assert obs.robot.gripper(Side.LEFT).state.value == 'open'
    assert obs.robot.gripper(Side.RIGHT).state.value == 'closed'


def test_safe_reset_uses_hold_hook_and_never_jumps_to_seed():
    backend, gw = _make()
    obs = backend.reset()
    assert gw.safe_reset_calls == 1
    assert isinstance(obs, Observation)
    assert [c for c in gw.calls if c[0] in ('nav', 'cart', 'col')] == []


def test_execute_rejects_non_skill_programming_error_with_typeerror():
    backend, _gw = _make()
    with pytest.raises(TypeError):
        backend.execute('navigate_to kitchen')


def test_navigate_success_and_unknown_location_and_generic_failure():
    backend, gw = _make()
    ok = backend.execute(NavigateTo('kitchen'))
    assert ok.status is SkillStatus.OK and ok.code is None
    assert ('nav', 'kitchen', backend._location_timeout_s) in gw.calls

    gw.nav_result = (False, 'unknown location nowhere in world')
    fail = backend.execute(NavigateTo('nowhere'))
    assert fail.status is SkillStatus.FAILED
    assert fail.code is FailureCode.UNKNOWN_LOCATION
    assert fail.code.is_backend_refusal and fail.reason

    gw.nav_result = (False, 'Nav2 goal aborted')
    fail2 = backend.execute(NavigateTo('kitchen'))
    assert fail2.code is FailureCode.REJECTED


def test_move_gripper_right_executes_and_maps_out_of_reach():
    backend, gw = _make()
    pose = Pose.from_xyz(0.4, -0.2, 0.65)
    res = backend.execute(MoveGripper(Side.RIGHT, pose))
    assert res.status is SkillStatus.OK
    assert gw.calls[-1] == ('cart', 'right', pose, backend._cartesian_timeout_s)

    gw.cart_result = (False, 'no arm configuration reaches pose within IK tolerance')
    fail = backend.execute(MoveGripper(Side.RIGHT, pose))
    assert fail.code is FailureCode.OUT_OF_REACH


def test_left_side_skills_refused_without_touching_gateway():
    backend, gw = _make()
    for sk in (MoveGripper(Side.LEFT, Pose.from_xyz(0.3, 0.2, 0.6)),
               OpenGripper(Side.LEFT), CloseGripper(Side.LEFT)):
        res = backend.execute(sk)
        assert res.status is SkillStatus.FAILED
        assert res.code is FailureCode.UNSUPPORTED_SKILL
        assert 'left' in res.reason and 'right' in res.reason
    assert gw.calls == []  # refusal happened before any gateway command


def test_gripper_skills_right_open_and_close_call_gateway():
    backend, gw = _make()
    assert backend.execute(OpenGripper(Side.RIGHT)).succeeded
    assert gw.calls[-1][0:3] == ('grip', 'right', True)
    assert backend.execute(CloseGripper(Side.RIGHT)).succeeded
    assert gw.calls[-1][0:3] == ('grip', 'right', False)


def test_extend_column_in_range_executes_and_out_of_range_refused_locally():
    backend, gw = _make()
    # Default local defence-in-depth limits match reconciled 0.00-0.45 m URDF (#185).
    assert backend._column_min == 0.0 and backend._column_max == 0.45
    assert backend.execute(ExtendColumn(0.45)).succeeded
    assert gw.calls[-1][0] == 'col' and gw.calls[-1][1] == 0.45

    n_before = len(gw.calls)
    for bad_h in (0.46, 1.5):
        res = backend.execute(ExtendColumn(bad_h))
        assert res.code is FailureCode.OUT_OF_RANGE and not res.succeeded
    assert len(gw.calls) == n_before  # refused before gateway call

    # Explicit column_limits override still honoured by the caller.
    custom, cgw = _make(column_limits=(0.0, 0.9))
    assert custom.execute(ExtendColumn(0.6)).succeeded
    assert cgw.calls[-1][0] == 'col' and cgw.calls[-1][1] == 0.6


def test_grasp_and_place_default_disabled_and_side_none_is_right():
    backend, gw = _make()
    r1 = backend.execute(Grasp('mug_1'))
    assert r1.code is FailureCode.UNSUPPORTED_SKILL
    assert 'side=None resolved to right' in r1.reason
    assert gw.calls == []  # default never silently drives grasp/place


def test_grasp_and_place_explicit_left_refused_even_when_bridge_enabled():
    backend, gw = _make(grasp_place_enabled=True)
    res = backend.execute(Grasp('mug_1', side=Side.LEFT))
    assert res.code is FailureCode.UNSUPPORTED_SKILL
    assert gw.calls == []


def test_pick_and_place_bridge_when_enabled_uses_right_for_side_none():
    backend, gw = _make(grasp_place_enabled=True)
    pose = Pose.from_xyz(0.2, -0.3, 0.65)
    r_grasp = backend.execute(Grasp('mug_1'))
    assert r_grasp.succeeded
    assert gw.calls[-1][0] == 'pp' and gw.calls[-1][3] == 'right'

    r_place = backend.execute(Place(pose, side=None))
    assert r_place.succeeded
    assert gw.calls[-1] == (
        'pp', '', pose, 'right', backend._grasp_place_timeout_s)


def test_gateway_exception_becomes_failed_result_not_raised():
    backend, gw = _make()

    def _boom(location, timeout_s):
        raise RuntimeError('DDS transport exploded')

    gw.navigate_to_location = _boom
    res = backend.execute(NavigateTo('kitchen'))
    assert res.status is SkillStatus.FAILED and res.reason
    assert 'DDS transport exploded' in res.reason
    assert isinstance(res.observation, Observation)


def test_observation_falls_back_to_last_known_on_gateway_outage():
    backend, gw = _make()
    good = backend.get_observation()
    gw.fail_read = True
    again = backend.get_observation()
    assert again == good  # last known returned, no crash on outage

    # And execute failure reporting still returns a valid result.
    gw.nav_result = (False, 'nav failed')
    res = backend.execute(NavigateTo('kitchen'))
    assert res.status is SkillStatus.FAILED
    assert res.observation == good


def test_held_object_consistency_and_drop_clears_stale_held_id():
    backend, gw = _make()
    gw.grasped = {'left': False, 'right': True}
    gw.held_objects = {'left': None, 'right': 'mug_1'}
    obs1 = backend.get_observation()
    assert obs1.robot.gripper(Side.RIGHT).held_object_id == 'mug_1'
    assert obs1.find_object('mug_1').held_by is Side.RIGHT

    # Sensor reports jaws no longer loaded (dropped): held_object_id must clear
    # in same observation so constructor agreement check never fails.
    gw.grasped = {'left': False, 'right': False}
    obs2 = backend.get_observation()
    assert obs2.robot.gripper(Side.RIGHT).held_object_id is None
    assert obs2.find_object('mug_1').held_by is None


def test_custom_preferred_side_and_supported_sides_configuration():
    backend, gw = _make(supported_sides=(Side.LEFT, Side.RIGHT),
                        preferred_side=Side.LEFT, grasp_place_enabled=True)
    r = backend.execute(Grasp('mug_1'))
    assert r.succeeded and gw.calls[-1][3] == 'left'
    # Left now explicitly supported -> MoveGripper left passes to gateway.
    m = backend.execute(MoveGripper(Side.LEFT, Pose.from_xyz(0.2, 0.2, 0.6)))
    assert m.succeeded and gw.calls[-1][1] == 'left'


def test_gateway_world_summary_object_held_unknown_id_dropped_safely():
    backend, gw = _make()
    gw.grasped = {'left': False, 'right': True}
    gw.held_objects = {'left': None, 'right': 'not_in_world_object'}
    obs = backend.get_observation()
    assert obs.robot.gripper(Side.RIGHT).held_object_id is None
    assert obs.robot.gripper(Side.RIGHT).grasped is True


def test_client_core_ast_has_no_rclpy_or_rosidl_imports_even_lazily():
    import robot_ros_backend.client_core as mod
    src = Path(mod.__file__).read_text()
    tree = ast.parse(src)
    forbidden = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                root = alias.name.split('.')[0]
                if root in ('rclpy', 'rosidl'):
                    forbidden.append(alias.name)
        elif isinstance(node, ast.ImportFrom):
            root = (node.module or '').split('.')[0]
            if root in ('rclpy', 'rosidl'):
                forbidden.append(node.module)
    assert forbidden == []
