# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Issue #192 acceptance: named-surface hand-off succeeds without target_pose.

Brings up the real execution stack against ``surface_handoff_world.json``
(remote on a named static ``table_1`` support object) and drives the public
``pick_and_place`` action with ``use_target_pose=false`` and
``target_location='table_1'``.  The action node must resolve the support
object through ``surface_handoff`` (interior footprint candidates filtered by
reach + world/base clearance) and place the remote on that surface.
"""

import json
import math
import os
import shutil
import time

import pytest

from robot_moveit import grasp_sequence as gs
from robot_moveit import pick_and_place as pp
from test_moveit_execution import (
    _bring_up_stack,
    _BRINGUP_ATTEMPTS,
    _ExecutionStack,
    _is_transient_bringup_failure,
    _next_retry_domain_id,
    _unique_domain_id,
    STACK_READY_TIMEOUT_S,
)
from test_pick_and_place import (
    _body_state,
    _goal_message,
    _pose_matrix,
    _relative_delta,
    _upright_error_deg,
    _wait_for_action_server,
)

pytestmark = pytest.mark.nightly

DOMAIN_BASE = 176
ACTION_TIMEOUT_S = 480.0
STATUS_SUCCEEDED = 4
PLACE_TOLERANCE_M = 0.030
UPRIGHT_TOLERANCE_DEG = 15.0
ORIENTATION_TOLERANCE_DEG = 45.0
MIN_CARRY_DISPLACEMENT_M = 0.06
TABLE_ID = 'table_1'
TABLE_CENTER_XY = (0.57, -0.25578)
TABLE_HALF_EXTENT = 0.4
TABLE_TOP_Z = 0.62773
TABLE_INTERIOR_MARGIN_M = 0.08
REMOTE_REST_Z = TABLE_TOP_Z + pp.REST_HALF_HEIGHT_M


def _surface_fixture_path():
    """Return the installed named-surface hand-off fixture path."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('robot_moveit'), 'world',
                        'surface_handoff_world.json')


def _install_surface_fixture(path):
    """Copy the named-surface fixture to the live path the stack serves."""
    shutil.copyfile(_surface_fixture_path(), path)
    with open(path) as handle:
        payload = json.load(handle)
    ids = {obj['object_id'] for obj in payload['objects']}
    assert gs.OBJECT_ID in ids and TABLE_ID in ids
    return path


class _SurfaceStack(_ExecutionStack):
    """Execution stack launched against the named-surface hand-off fixture."""

    DOMAIN_BASE = DOMAIN_BASE
    WORLD_FILENAME = 'i192_surface_%s_%d.json'

    def _write_world(self, path):
        """Install the named-surface fixture as the live world-state file."""
        return _install_surface_fixture(path)


@pytest.fixture(scope='module')
def stack():
    """One ready named-surface stack, retried on fresh domains."""
    last_error = None
    for attempt in range(_BRINGUP_ATTEMPTS):
        domain_id = (_unique_domain_id(DOMAIN_BASE) if attempt == 0
                     else _next_retry_domain_id(
                         _unique_domain_id(DOMAIN_BASE)))
        try:
            running = _bring_up_stack(domain_id, _SurfaceStack)
        except Exception as exc:  # noqa: BLE001 - retry decision below
            last_error = exc
            if not _is_transient_bringup_failure(str(exc)):
                raise
            if attempt + 1 < _BRINGUP_ATTEMPTS:
                print('[i192-surface] bringup attempt %d/%d failed '
                      'transiently; relaunching on a fresh domain'
                      % (attempt + 1, _BRINGUP_ATTEMPTS))
            continue
        with running:
            yield running
        return
    raise AssertionError(
        'the surface-handoff stack never came up after %d attempts; last '
        'error:\n%s' % (_BRINGUP_ATTEMPTS, last_error))


def _distance_to_rect(x, y, cx, cy, half, margin):
    """Return distance from ``(x, y)`` to the inset interior rectangle."""
    half_in = half - margin
    dx = max(abs(x - cx) - half_in, 0.0)
    dy = max(abs(y - cy) - half_in, 0.0)
    return math.hypot(dx, dy)


@pytest.mark.nightly
def test_named_table_location_pick_and_place_succeeds(stack):
    """Public action resolves target_location='table_1' and places on it."""
    from mujoco_ros2_control.srv import GetBodyState
    from rclpy.action import ActionClient
    from robot_moveit_ros_interfaces.action import PickAndPlace

    sim_client = stack.client(GetBodyState, gs.SIM_GET_BODY_STATE)
    client = ActionClient(stack._node, PickAndPlace, pp.ACTION_NAME)
    _wait_for_action_server(stack, client, timeout=STACK_READY_TIMEOUT_S)

    goal = _goal_message(((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))
    goal.use_target_pose = False
    goal.target_location = TABLE_ID
    feedback = []

    def _on_feedback(message):
        feedback.append((message.feedback.stage, message.feedback.detail))

    send_future = client.send_goal_async(goal, feedback_callback=_on_feedback)
    deadline = time.monotonic() + 60.0
    while not send_future.done() and time.monotonic() < deadline:
        stack.spin_for(0.1)
    assert send_future.done(), 'pick_and_place goal was not sent in time'
    handle = send_future.result()
    assert handle is not None and handle.accepted, (
        'pick_and_place rejected target_location=%r; feedback=%r\n%s'
        % (TABLE_ID, feedback[-10:], stack.logs[-4000:]))

    started = time.monotonic()
    result_future = handle.get_result_async()
    while (time.monotonic() < started + ACTION_TIMEOUT_S
           and not result_future.done()):
        stack.spin_for(0.1)
    assert result_future.done(), (
        'named-surface pick_and_place did not finish within %.0fs; feedback '
        'tail: %r\n%s' % (ACTION_TIMEOUT_S, feedback[-12:],
                          stack.logs[-4000:]))
    wrapped = result_future.result()
    result = wrapped.result
    assert int(wrapped.status) == STATUS_SUCCEEDED, (
        'action failed (status %r): error=%r message=%r feedback=%r\n%s'
        % (wrapped.status, result.error, result.message, feedback[-12:],
           stack.logs[-4000:]))
    assert result.success and result.error == '', result.message
    assert result.jaws_stalled and result.pads_bearing and result.part_tracked
    assert result.object_at_target and result.gripper_open
    assert result.position_error_m <= PLACE_TOLERANCE_M
    assert result.orientation_error_deg <= ORIENTATION_TOLERANCE_DEG

    final_pose = _body_state(stack, sim_client, gs.OBJECT_ID)
    (fx, fy, fz), _fq = final_pose
    distance_to_interior = _distance_to_rect(
        fx, fy, TABLE_CENTER_XY[0], TABLE_CENTER_XY[1],
        TABLE_HALF_EXTENT, TABLE_INTERIOR_MARGIN_M)
    assert distance_to_interior <= PLACE_TOLERANCE_M, (
        'placed object (%s) is %.4f m outside the table interior margin '
        '(limit %.3f)' % (final_pose[0], distance_to_interior,
                          PLACE_TOLERANCE_M))
    assert abs(fz - REMOTE_REST_Z) <= PLACE_TOLERANCE_M, (
        'placed object z=%.5f is not resting on table top+half height (%.5f)'
        % (fz, REMOTE_REST_Z))
    from robot_world.storage import read_document
    fixture = read_document(_surface_fixture_path())
    source_pose = fixture.find_object(gs.OBJECT_ID).pose
    source_tuple = (
        (source_pose.position.x, source_pose.position.y, source_pose.position.z),
        (source_pose.orientation.x, source_pose.orientation.y,
         source_pose.orientation.z, source_pose.orientation.w))
    upright = _upright_error_deg(final_pose)
    orientation = _relative_delta(
        _pose_matrix(final_pose), _pose_matrix(source_tuple))[1]
    displacement = math.dist(final_pose[0], source_tuple[0])
    assert upright <= UPRIGHT_TOLERANCE_DEG, (
        'placed object upright error %.1f deg (limit %.0f)'
        % (upright, UPRIGHT_TOLERANCE_DEG))
    assert orientation <= ORIENTATION_TOLERANCE_DEG, (
        'placed object orientation error %.1f deg (limit %.0f)'
        % (orientation, ORIENTATION_TOLERANCE_DEG))
    assert displacement >= MIN_CARRY_DISPLACEMENT_M, (
        'placed object moved only %.4f m from start (need >= %.2f)'
        % (displacement, MIN_CARRY_DISPLACEMENT_M))
    placed = result.placed_pose
    assert math.dist(
        (placed.position.x, placed.position.y, placed.position.z),
        final_pose[0]) <= 0.01, 'result placed_pose disagrees with sim pose'
