# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Issue #149 PR-C acceptance: pick the ``remote`` up, place it at the target.

This is the acceptance test for the classical-track pick-and-place chore. It
brings up the **real** execution stack (``robot_moveit/moveit_execution.launch.py``:
MuJoCo sim + dfki-ric control stack + move_group + the planning-scene bridge +
``cartesian_goal`` + the ``pick_and_place`` action node) against the shipped
``remote`` fixture, and drives the **public ``pick_and_place`` action** as a
client -- the same seam the brain/real backend will use, not the library.

What is asserted, and where each fact is read from:

* **acceptance 1** -- the ``remote`` is grasped, lifted, carried and placed at
  the hand-off target ``(0.150, -0.25578, 0.66773)`` through the ROS 2 control
  stack: the action succeeds with every verdict true, and the test reads the
  sim's ``GetBodyState`` independently to check the final object pose is within
  0.030 m of the target, upright within 15 deg and within 45 deg orientation.
* **acceptance 2** -- during the carry the object tracks the gripper: the test
  samples ``GetBodyState`` for the object and the gripper's wrist-roll body
  while the action runs and measures eef-frame drift <= 0.025 m / 15 deg and a
  rise >= 0.03 m; after placement the gripper is open (independent
  ``/joint_states`` re-read: ``right_gripper`` <= -1.2 rad).
* **acceptance 3 (no attach)** -- the derived MJCF has no ``<equality>``, the
  remote is free-jointed, the live world's ``held_by`` stays ``None`` and the
  planner's own scene shows no attached objects.
* **hygiene** -- the planning scene is restored (the remote is mirrored again)
  after the action.

DDS hygiene (per-run domain in the 160-175 band, orphan reaping, ``/dev/shm``
sweep, fresh-domain retry) is inherited by subclassing ``_ExecutionStack``;
nothing about that plumbing is re-implemented here.
"""
import math
import os
import time

import numpy as np
import pytest

from robot_moveit import grasp_sequence as gs
from robot_moveit import pick_and_place as pp
from test_grasp_sequence import _install_fixture
from test_moveit_execution import (
    _bring_up_stack,
    _BRINGUP_ATTEMPTS,
    _ExecutionStack,
    _is_transient_bringup_failure,
    _next_retry_domain_id,
    _unique_domain_id,
    STACK_READY_TIMEOUT_S,
)

#: Domain band for this suite. 160-175: clear of the execution suite's 120-135
#: and the grasp suite's 140-155, so a concurrent run shares neither a domain
#: nor FastDDS's SHM port namespace.
PICK_PLACE_DOMAIN_BASE = 160

#: Acceptance bounds (R-C3 / R-C5; the same numbers the module under test uses,
#: asserted here independently from the sim).
PLACE_TOLERANCE_M = 0.030
UPRIGHT_TOLERANCE_DEG = 15.0
ORIENTATION_TOLERANCE_DEG = 45.0
MAX_CARRY_DRIFT_M = 0.025
MAX_CARRY_DRIFT_DEG = 15.0
MIN_CARRY_RISE_M = 0.03
MIN_CARRY_DISPLACEMENT_M = 0.06
OPEN_JAW_ANGLE_RAD = -1.2

#: The hand-off target (R-C3): the object centre in the world frame at its
#: resting height, with the fixture's upright orientation.
TARGET_POSITION = (0.150, -0.25578, 0.66773)
TARGET_ORIENTATION = (0.702334, -0.082016, -0.082016, 0.702334)
TARGET_POSE = (TARGET_POSITION, TARGET_ORIENTATION)

#: How long the action may take from goal to result (the full sequence is
#: ~130-250 s on this stack; generous so a loaded host does not false-fail).
ACTION_TIMEOUT_S = 480.0
#: Interval between the test's independent sim samples during the action.
SAMPLE_INTERVAL_S = 0.4

#: The assumed-success status of a completed action goal.
STATUS_SUCCEEDED = 4

#: The sim's derived MJCF (``mujoco.launch.py`` writes it at launch time).
DERIVED_MJCF = os.path.join(os.path.expanduser('~'), '.ros',
                            'sisyphus_derived_scene.xml')


def _fixture_path():
    """Return the installed share path of the shipped ``remote`` fixture."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('robot_moveit'), 'world',
                        'remote_pick_world.json')


def fixture_document():
    """Return the shipped fixture parsed as a ``robot_world`` document."""
    from robot_world.storage import read_document
    return read_document(_fixture_path())


def surface_fixture_document():
    """Return the shipped named-surface hand-off fixture document."""
    from ament_index_python.packages import get_package_share_directory
    from robot_world.storage import read_document
    path = os.path.join(get_package_share_directory('robot_moveit'), 'world',
                        'surface_handoff_world.json')
    return read_document(path)


class _PickPlaceStack(_ExecutionStack):
    """The execution stack, launched against the shipped ``remote`` fixture."""

    DOMAIN_BASE = PICK_PLACE_DOMAIN_BASE
    WORLD_FILENAME = 'i149_pick_place_%s_%d.json'

    def _write_world(self, path):
        """Install the ``remote`` fixture as the live world-state file."""
        return _install_fixture(path)


@pytest.fixture(scope='module')
def stack():
    """One *ready* pick-and-place stack for the module, retried on fresh domains."""
    last_error = None
    for attempt in range(_BRINGUP_ATTEMPTS):
        domain_id = (_unique_domain_id(PICK_PLACE_DOMAIN_BASE) if attempt == 0
                     else _next_retry_domain_id(
                         _unique_domain_id(PICK_PLACE_DOMAIN_BASE)))
        try:
            running = _bring_up_stack(domain_id, _PickPlaceStack)
        except Exception as exc:  # noqa: BLE001 - retry decision below
            last_error = exc
            if not _is_transient_bringup_failure(str(exc)):
                raise
            if attempt + 1 < _BRINGUP_ATTEMPTS:
                print('[i149-prc] bringup attempt %d/%d failed transiently; '
                      'relaunching on a fresh domain'
                      % (attempt + 1, _BRINGUP_ATTEMPTS))
            continue
        with running:
            yield running
        return
    raise AssertionError(
        'the pick-and-place stack never came up after %d attempts; last '
        'error:\n%s' % (_BRINGUP_ATTEMPTS, last_error))


# -- independent geometry (deliberately not the module's helpers) -----------

def _rotation_matrix(quaternion):
    """Return the 3x3 rotation matrix of ``(qx, qy, qz, qw)``."""
    qx, qy, qz, qw = quaternion
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),
         2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz),
         2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw),
         1 - 2 * (qx * qx + qy * qy)],
    ])


def _pose_matrix(pose):
    """Return the 4x4 matrix of a world ``((x, y, z), q)`` pose."""
    matrix = np.eye(4)
    matrix[:3, :3] = _rotation_matrix(pose[1])
    matrix[:3, 3] = pose[0]
    return matrix


def _relative_delta(reference, target):
    """Return ``(translation_m, rotation_deg)`` of ``target`` in ``reference``."""
    relative = np.linalg.inv(reference) @ target
    translation = float(np.linalg.norm(relative[:3, 3]))
    cosine = (float(np.trace(relative[:3, :3])) - 1.0) / 2.0
    angle = math.degrees(math.acos(max(-1.0, min(1.0, cosine))))
    return translation, angle


def _upright_error_deg(pose):
    """Return the angle (deg) between the part's local +y and world +z."""
    rotation = _rotation_matrix(pose[1])
    # Local +y is the rotation's second column; its world z component is [2, 1].
    return math.degrees(math.acos(max(-1.0, min(1.0, float(rotation[2, 1])))))


def _quaternion_multiply(first, second):
    """Return the Hamilton product of two ``(qx, qy, qz, qw)`` quaternions."""
    ax, ay, az, aw = first
    bx, by, bz, bw = second
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


# -- stack-facing helpers ----------------------------------------------------

def _body_state(stack, client, name):
    """Return a sim body's world pose via the sim's ``GetBodyState`` service."""
    from mujoco_ros2_control.srv import GetBodyState
    request = GetBodyState.Request()
    request.body_name = name
    response = stack.call(client, request, timeout=15.0)
    assert response.success, (
        'GetBodyState(%r) failed: %s' % (name, response.message))
    position = response.pose.position
    orientation = response.pose.orientation
    return ((float(position.x), float(position.y), float(position.z)),
            (float(orientation.x), float(orientation.y),
             float(orientation.z), float(orientation.w)))


def _scene_snapshot(stack, client):
    """Return ``(world_ids, attached_ids)`` from MoveIt's planning scene."""
    from moveit_msgs.msg import PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene
    request = GetPlanningScene.Request()
    request.components.components = (
        PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
    response = stack.call(client, request, timeout=60.0)
    scene = response.scene
    world = {obj.id for obj in scene.world.collision_objects}
    attached = {item.object.id
                for item in scene.robot_state.attached_collision_objects}
    return world, attached


def _wait_for_scene(stack, client, object_id, *, present=True, timeout=60.0):
    """Poll the planning scene until ``object_id`` (dis)appears; return the ids."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            world, attached = _scene_snapshot(stack, client)
        except Exception:  # noqa: BLE001 - service may still be starting
            stack.spin_for(0.3)
            continue
        if (object_id in world) == present:
            return world, attached
        stack.spin_for(0.3)
    return None, None


class _JawRecorder:
    """Record the right gripper's ``/joint_states`` angle independently."""

    def __init__(self, node):
        """Subscribe to ``/joint_states`` and keep the right jaw samples."""
        from sensor_msgs.msg import JointState
        self.samples = []
        name = '%s_gripper' % gs.SIDE

        def _on_joint_state(message):
            values = dict(zip(message.name, message.position))
            if name in values:
                self.samples.append((time.monotonic(), float(values[name])))

        self._subscription = node.create_subscription(
            JointState, '/joint_states', _on_joint_state, 50)


def _goal_message(target_pose):
    """Build the ``PickAndPlace.Goal`` driving the shipped remote to the target."""
    from robot_moveit_ros_interfaces.action import PickAndPlace
    goal = PickAndPlace.Goal()
    goal.object_id = gs.OBJECT_ID
    goal.use_target_pose = True
    (x, y, z), (qx, qy, qz, qw) = target_pose
    goal.target_pose.position.x = float(x)
    goal.target_pose.position.y = float(y)
    goal.target_pose.position.z = float(z)
    goal.target_pose.orientation.x = float(qx)
    goal.target_pose.orientation.y = float(qy)
    goal.target_pose.orientation.z = float(qz)
    goal.target_pose.orientation.w = float(qw)
    goal.target_location = ''
    goal.arm = gs.SIDE
    return goal


def _wait_for_action_server(stack, client, timeout=STACK_READY_TIMEOUT_S):
    """Spin until the ``pick_and_place`` action server is advertised."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        stack.spin_for(0.1)
        if client.server_is_ready():
            return
    raise AssertionError(
        'the pick_and_place action server never appeared within %.0fs; '
        'stack log tail:\n%s' % (timeout, stack.logs[-4000:]))


@pytest.fixture(scope='module')
def observation(stack):
    """Drive the public action once and return the result plus independent reads."""
    from mujoco_ros2_control.srv import GetBodyState
    from rclpy.action import ActionClient
    from robot_moveit_ros_interfaces.action import PickAndPlace
    from moveit_msgs.srv import GetPlanningScene

    record = {
        'fixture': fixture_document(),
        'world_path': stack._world_path,
        'target_pose': TARGET_POSE,
        'feedback': [],
        'stages': [],
        'samples': [],
    }
    scene_client = stack.client(
        GetPlanningScene, gs.PLANNING_SCENE_SERVICE)
    world_ids, attached_ids = _wait_for_scene(stack, scene_client, gs.OBJECT_ID)
    assert world_ids is not None, (
        'the planning scene never received %r from the fixture:\n%s'
        % (gs.OBJECT_ID, stack.logs[-2000:]))
    record['scene_ids_before'] = world_ids
    record['attached_before'] = attached_ids

    sim_client = stack.client(GetBodyState, gs.SIM_GET_BODY_STATE)
    recorder = _JawRecorder(stack._node)
    client = ActionClient(stack._node, PickAndPlace, pp.ACTION_NAME)
    _wait_for_action_server(stack, client)

    def _on_feedback(feedback_message):
        feedback = feedback_message.feedback
        record['feedback'].append((feedback.stage, feedback.detail))

    goal = _goal_message(record['target_pose'])
    started = time.monotonic()
    send_future = client.send_goal_async(goal, feedback_callback=_on_feedback)
    deadline = time.monotonic() + 60.0
    while not send_future.done() and time.monotonic() < deadline:
        stack.spin_for(0.1)
    assert send_future.done(), 'the action goal was not sent in time'
    goal_handle = send_future.result()
    assert goal_handle is not None and goal_handle.accepted, (
        'the pick_and_place action rejected the goal')
    result_future = goal_handle.get_result_async()

    last_sample = 0.0
    while (time.monotonic() < started + ACTION_TIMEOUT_S
           and not result_future.done()):
        stack.spin_for(0.1)
        now = time.monotonic()
        if now - last_sample >= SAMPLE_INTERVAL_S:
            last_sample = now
            try:
                object_pose = _body_state(stack, sim_client, gs.OBJECT_ID)
                gripper_pose = _body_state(
                    stack, sim_client, gs.GRIPPER_SIM_BODY % gs.SIDE)
            except Exception:  # noqa: BLE001 - a missed sample is not a failure
                continue
            record['samples'].append(
                (now - started, object_pose, gripper_pose))
    assert result_future.done(), (
        'the pick_and_place action did not finish within %.0fs; feedback '
        'tail: %r' % (ACTION_TIMEOUT_S, record['feedback'][-10:]))
    wrapped = result_future.result()
    record['status'] = int(wrapped.status)
    record['result'] = wrapped.result
    record['seconds'] = time.monotonic() - started
    # Feedback rides the action feedback channel and result the result
    # channel; all feedback comes from one publisher so once the terminal
    # 'done' feedback is received every earlier stage feedback is in too.
    # Wait until 'done' lands (bounded 3 s grace) instead of a blind 0.5 s.
    grace_deadline = time.monotonic() + 3.0
    while time.monotonic() < grace_deadline:
        stack.spin_for(0.05)
        if any(stage == 'done' for stage, _ in record['feedback']):
            break
    record['final_object'] = _body_state(stack, sim_client, gs.OBJECT_ID)
    record['start_object'] = (record['samples'][0][1]
                              if record['samples'] else None)
    record['jaw_angle'] = recorder.samples[-1][1] if recorder.samples else None
    record['jaw_samples'] = list(recorder.samples)
    world_after, attached_after = _wait_for_scene(
        stack, scene_client, gs.OBJECT_ID, present=True, timeout=60.0)
    record['scene_ids_after'] = world_after or set()
    record['attached_after'] = attached_after or set()

    # Read the object's pose back from robot_world via its D35 service (not
    # the file directly) to verify world store reflects the moved object.
    import json
    from robot_world import WorldDocument
    from robot_world_ros_interfaces.srv import GetWorld
    world_client = stack.client(GetWorld, pp.WORLD_SERVICE)
    world_response = stack.call(world_client, GetWorld.Request(), timeout=15.0)
    assert world_response is not None
    world_doc = WorldDocument.from_dict(json.loads(world_response.world_json))
    wobj = next((o for o in world_doc.objects
                 if o.object_id == gs.OBJECT_ID), None)
    record['world_object_pos_after'] = (
        (wobj.pose.position.x, wobj.pose.position.y, wobj.pose.position.z)
        if wobj is not None else None)
    for stage, _ in record['feedback']:
        record['stages'].append(stage)
    lines = stack.logs.splitlines()
    key = [line for line in lines
           if any(token in line for token in (
               'pick base goal', 'verdict ', 'trace after_', 'carry stop',
               'carry reached', 'lower stop', 'partial release',
               'stage wall times', 'grip-preserving move timing',
               'place settle'))]
    print('[i149-prc] sequence evidence:\n' + '\n'.join(key[-24:]))
    if not record['result'].success:
        interesting = [line for line in lines
                       if any(token in line for token in (
                           'pick_and_place', 'verdict', 'trace ', 'stage ',
                           'carry', 'lower', 'grip-preserving move', 'jaw ',
                           'close step', 'alignment ', 'settle'))]
        print('[i149-prc] stack log (filtered tail):\n'
              + '\n'.join(interesting[-200:]))
    crash_lines = [
        line.split('] ', 1)[-1].strip()[:170]
        for line in lines
        if any(tok in line for tok in (
            'process has died', 'exit code', 'ERROR', 'FATAL', 'bad_alloc'))
    ][-8:]
    trace_rows = [
        line.split('] ', 1)[-1].strip()[:170]
        for line in lines
        if any(tok in line for tok in (
            'trace after_', 'jaw close:', 'measured grip geometry',
            'lower stop', 'pre-release object'))][-10:]
    record['trace_lines'] = crash_lines + trace_rows
    return record


def _stage_report(result):
    """Return a readable dump of the sequencer's audit trail (for failures)."""
    return '\n'.join(
        '  %-24s %s %s' % (name, 'ok ' if ok else 'FAIL', detail)
        for name, ok, detail in result.stages)


@pytest.mark.nightly
def test_action_succeeds_with_every_verdict(observation):
    """Acceptance 1: the public action reports a complete, verified pick-place."""
    result = observation['result']
    assert observation['status'] == STATUS_SUCCEEDED, (
        'the action goal did not succeed (status %r): error=%r message=%r'
        % (observation['status'], result.error, result.message))
    assert result.success, (
        'the action reported failure: error=%r message=%r feedback=%r'
        % (result.error, result.message, observation['feedback'][-12:]))
    assert result.error == ''
    assert result.jaws_stalled, 'jaws_stalled_on_part verdict failed: %r' % (
        result.message,)
    assert result.pads_bearing, 'pad_bearing verdict failed: %r' % (
        result.message,)
    assert result.part_tracked, 'part_followed verdict failed: %r' % (
        result.message,)
    assert result.object_at_target, 'object_at_target verdict failed: %r' % (
        result.message,)
    assert result.gripper_open, 'gripper_open verdict failed: %r' % (
        result.message,)
    assert result.position_error_m <= PLACE_TOLERANCE_M, (
        'the action reported position error %.4f m (limit %.3f)'
        % (result.position_error_m, PLACE_TOLERANCE_M))
    assert result.orientation_error_deg <= ORIENTATION_TOLERANCE_DEG, (
        'the action reported orientation error %.1f deg (limit %.0f)'
        % (result.orientation_error_deg, ORIENTATION_TOLERANCE_DEG))
    assert result.jaw_angle <= OPEN_JAW_ANGLE_RAD, (
        'the action reported jaw angle %.4f rad (limit <= %.2f)'
        % (result.jaw_angle, OPEN_JAW_ANGLE_RAD))
    print('[i149-prc] action result: position error %.4f m, orientation %.1f '
          'deg, jaw %.4f rad, %.1f s; message: %s'
          % (result.position_error_m, result.orientation_error_deg,
             result.jaw_angle, observation['seconds'], result.message))


@pytest.mark.nightly
def test_placed_object_is_at_the_target_pose_in_the_sim(observation):
    """Acceptance 1/2: the sim's own object pose is at the hand-off target."""
    final_pose = observation['final_object']
    position_error = math.dist(final_pose[0], TARGET_POSITION)
    upright = _upright_error_deg(final_pose)
    orientation = _relative_delta(_pose_matrix(final_pose),
                                  _pose_matrix(TARGET_POSE))[1]
    height_error = abs(final_pose[0][2] - TARGET_POSITION[2])
    print('[i149-prc] sim final object pose: %s; position error %.4f m, upright '
          '%.1f deg, orientation %.1f deg, height error %.4f m'
          % (tuple(round(float(v), 5) for v in final_pose[0]), position_error,
             upright, orientation, height_error))
    assert position_error <= PLACE_TOLERANCE_M, (
        'the placed object is %.4f m from the target (limit %.3f m); pose %r; '
        'recent feedback: %r; trace_log: %r'
        % (position_error, PLACE_TOLERANCE_M, final_pose,
           [(s, str(d)[:90]) for s, d in observation['feedback'][-12:]],
           observation.get('trace_lines', [])))
    assert upright <= UPRIGHT_TOLERANCE_DEG, (
        'the placed object is %.1f deg off upright (limit %.0f deg)'
        % (upright, UPRIGHT_TOLERANCE_DEG))
    assert orientation <= ORIENTATION_TOLERANCE_DEG, (
        'the placed object is %.1f deg off the target orientation (limit %.0f '
        'deg)' % (orientation, ORIENTATION_TOLERANCE_DEG))
    assert height_error <= PLACE_TOLERANCE_M, (
        'the placed object rests %.4f m from the target height (limit %.3f m)'
        % (height_error, PLACE_TOLERANCE_M))
    # The action's reported pose must agree with this independent re-read.
    placed_message = observation['result'].placed_pose
    reported = ((placed_message.position.x, placed_message.position.y,
                 placed_message.position.z),
                (placed_message.orientation.x, placed_message.orientation.y,
                 placed_message.orientation.z, placed_message.orientation.w))
    assert math.dist(reported[0], final_pose[0]) <= 0.01, (
        'the action reported placed_pose %r but the sim now reads %r'
        % (reported, final_pose))


@pytest.mark.nightly
def test_gripper_is_open_after_placement(observation):
    """Acceptance 2: the jaws are open -- read independently from /joint_states."""
    angle = observation['jaw_angle']
    assert angle is not None, (
        'no right_gripper /joint_states sample was recorded')
    print('[i149-prc] independent right_gripper angle after placement: '
          '%.4f rad (action reported %.4f rad)'
          % (angle, observation['result'].jaw_angle))
    assert angle <= OPEN_JAW_ANGLE_RAD, (
        'the right_gripper jaw angle is %.4f rad after placement (need <= '
        '%.2f rad: the gripper is not open)' % (angle, OPEN_JAW_ANGLE_RAD))
    assert abs(angle - observation['result'].jaw_angle) <= 0.1, (
        'the action reported jaw angle %.4f rad but /joint_states reads %.4f'
        % (observation['result'].jaw_angle, angle))


@pytest.mark.nightly
def test_carry_tracking_is_measured_from_the_sim(observation):
    """Acceptance 2: during the carry the object tracked the gripper (no drop).

    Read from the test's own ``GetBodyState`` samples of the remote and the
    gripper's wrist-roll body taken while the action ran:
    * the object rose at least 0.03 m off its resting height (it was lifted),
    * while lifted (z >= start + 0.02 m) its pose in the gripper's frame stayed
      within 0.025 m / 15 deg of the first lifted sample (no drop/slip),
    * it travelled at least 0.06 m from its start position.
    """
    samples = observation['samples']
    start_pose = observation['start_object']
    assert start_pose is not None and len(samples) >= 3, (
        'too few sim samples to judge the carry: %d' % len(samples))
    start_z = start_pose[0][2]
    max_z = max(object_pose[0][2] for _, object_pose, _ in samples)
    rise = max_z - start_z
    lifted = [(elapsed, object_pose, gripper_pose)
              for elapsed, object_pose, gripper_pose in samples
              if object_pose[0][2] >= start_z + 0.02]
    assert lifted, (
        'the object was never sampled lifted (max z %.4f vs start %.4f)'
        % (max_z, start_z))
    first_relative = (np.linalg.inv(_pose_matrix(lifted[0][2]))
                      @ _pose_matrix(lifted[0][1]))
    reference = _relative_delta(np.eye(4), first_relative)
    max_drift_m = 0.0
    max_drift_deg = 0.0
    drift_trace = []
    for elapsed_s, object_pose, gripper_pose in lifted:
        relative = (np.linalg.inv(_pose_matrix(gripper_pose))
                    @ _pose_matrix(object_pose))
        delta_m, delta_deg = _relative_delta(first_relative, relative)
        max_drift_m = max(max_drift_m, delta_m)
        max_drift_deg = max(max_drift_deg, delta_deg)
        drift_trace.append((round(float(elapsed_s), 2),
                           round(float(object_pose[0][2]), 4),
                           round(float(delta_m), 4)))
    final_position = observation['final_object'][0]
    displacement = math.dist(final_position, start_pose[0])
    print('[i149-prc] independent carry: rise %.4f m, displacement %.4f m, '
          'eef-frame drift %.4f m / %.1f deg over %d lifted samples '
          '(reference length %.4f m / %.1f deg)'
          % (rise, displacement, max_drift_m, max_drift_deg, len(lifted),
             reference[0], reference[1]))
    assert rise >= MIN_CARRY_RISE_M, (
        'the object only rose %.4f m (need >= %.2f m)' % (rise, MIN_CARRY_RISE_M))
    assert max_drift_m <= MAX_CARRY_DRIFT_M, (
        'the object drifted %.4f m in the gripper frame while lifted (limit '
        '%.3f m); lifted_n=%d trace[(t_s,z_m,drift_m)]=%s'
        % (max_drift_m, MAX_CARRY_DRIFT_M, len(lifted), drift_trace))
    assert max_drift_deg <= MAX_CARRY_DRIFT_DEG, (
        'the object rotated %.1f deg in the gripper frame while lifted (limit '
        '%.0f deg)' % (max_drift_deg, MAX_CARRY_DRIFT_DEG))
    assert displacement >= MIN_CARRY_DISPLACEMENT_M, (
        'the object only moved %.4f m from its start (need >= %.2f m)'
        % (displacement, MIN_CARRY_DISPLACEMENT_M))


@pytest.mark.nightly
def test_action_publishes_stage_feedback(observation):
    """R-C4: feedback delivery contract holds on both success and abort runs.

    Stage/verdict outcomes are published via ``_stage``/``_verdict``/``_emit``
    and ``'done'`` is emitted after the cleanup ``finally``. When an earlier
    physical stage fails (already asserted by the physics tests sharing this
    ``observation``), later stages legitimately never run; the feedback
    contract then requires the failed stage's own feedback, every cleanup
    stage, ``'done'`` last, and no gaps in emitted leg index sequences.
    """
    stages = observation['stages']
    assert stages and stages[-1] == 'done', (
        'terminal done feedback missing or not last: %r' % stages[-8:])
    for expected in ('restore_scene', 'clear_goal_constraints', 'done'):
        assert expected in stages, (
            'no %r feedback was published; got %r' % (expected, stages))

    for failure_name in (observation['result'].error or '').split('; '):
        failure_name = failure_name.strip()
        if (failure_name and failure_name not in ('aborted', 'cleanup')
                and ':' not in failure_name):
            assert failure_name in stages, (
                'failed stage %r has no feedback message: %r'
                % (failure_name, stages))

    for prefix in ('lift_', 'carry_', 'lower_'):
        indices = sorted(
            int(stage[len(prefix):]) for stage in stages
            if stage.startswith(prefix) and stage[len(prefix):].isdigit())
        assert indices == list(range(len(indices))), (
            '%s feedback sequence has gaps (dropped messages): %r (all: %r)'
            % (prefix, indices, stages))

    if observation['result'].success:
        for expected in ('pre_grasp', 'align', 'lift_0',
                         'measure_after_carry', 'partial_release', 'open',
                         'measure_after_place', 'object_at_target',
                         'gripper_open'):
            assert expected in stages, (
                'no %r feedback was published; got %r' % (expected, stages))
        assert any(stage.startswith('carry_') for stage in stages), (
            'no carry_* feedback was published; got %r' % stages)
        assert any(stage.startswith('lower_') for stage in stages), (
            'no lower_* feedback was published; got %r' % stages)


def _feedback_harness(fail_at=None, fail_cleanups=()):
    """Build a sim-free sequencer with real ``_stage``/``_emit`` plumbing."""
    seq = object.__new__(pp.PickAndPlaceSequencer)
    emitted = []
    seq._feedback = lambda stage, detail: emitted.append((stage, detail))
    seq._log = lambda *args, **kwargs: None
    seq._spin = lambda seconds: None
    seq.set_object_id(gs.OBJECT_ID)

    def _maybe_fail(name, value=None):
        def _run(*args, **kwargs):
            if name == fail_at or name in fail_cleanups:
                raise RuntimeError('injected failure in %s' % name)
            return value
        return _run

    seq.set_goal_constraints = _maybe_fail('set_goal_constraints')
    seq.exclude_from_planning_scene = _maybe_fail('exclude_from_scene')
    seq._measure_pick_pose = _maybe_fail(
        'measure_pick_pose', (0.25, -0.25, 0.66))
    seq.move_to_world = _maybe_fail('move_to_world')
    seq.set_jaw = _maybe_fail('set_jaw')
    seq.align_pads_to_object = _maybe_fail(
        'align', ((0.25, -0.25, 0.66), (0.0, 0.0, 0.0, 1.0)), )
    seq.sync_object_pose_to_world = _maybe_fail('sync_world_pose')
    seq.restore_planning_scene = _maybe_fail('restore_scene')
    seq.clear_goal_constraints = _maybe_fail('clear_goal_constraints')
    return seq, emitted


def test_feedback_contract_reports_failed_stage_and_cleanup_on_abort():
    """An aborting stage still emits its feedback and 'done' is last."""
    seq, emitted = _feedback_harness(fail_at='align')
    result = seq.pick_and_place(TARGET_POSE, target_location='test_target')

    assert not result.success
    stages = [stage for stage, _ in emitted]
    assert stages == [
        'set_goal_constraints', 'exclude_from_scene', 'measure_pick_pose',
        'pre_grasp', 'open_jaws', 'pre_close', 'align', 'sync_world_pose',
        'restore_scene', 'clear_goal_constraints', 'done',
    ]
    align_details = [d for s, d in emitted if s == 'align']
    assert len(align_details) == 1 and align_details[0].startswith('failed:')


def test_feedback_contract_emits_done_even_when_cleanups_fail():
    """Failing cleanups in ``finally`` never swallow later cleanup or 'done'."""
    seq, emitted = _feedback_harness(
        fail_at='pre_grasp', fail_cleanups=('sync_world_pose', 'restore_scene'))
    result = seq.pick_and_place(TARGET_POSE, target_location='test_target')

    assert not result.success
    stages = [stage for stage, _ in emitted]
    assert 'lift_0' not in stages
    assert stages[-4:] == [
        'sync_world_pose', 'restore_scene',
        'clear_goal_constraints', 'done',
    ]
    by_stage = {}
    for stage, detail in emitted:
        by_stage.setdefault(stage, []).append(detail)
    assert by_stage['sync_world_pose'][0].startswith('failed:')
    assert by_stage['restore_scene'][0].startswith('failed:')
    assert 'failed:' not in by_stage['clear_goal_constraints'][0]


@pytest.mark.nightly
def test_no_attach_or_equality_in_the_pick_and_place_path(observation):
    """Acceptance 3: no attach-on-close anywhere -- read off run artifacts."""
    assert os.path.exists(DERIVED_MJCF), (
        'the derived MJCF %s was not materialized; acceptance 3 cannot be '
        'evidenced' % DERIVED_MJCF)
    with open(DERIVED_MJCF) as handle:
        mjcf = handle.read()
    assert '<equality' not in mjcf, (
        'the derived MJCF contains an <equality> element -- the sim is '
        'constraining something, so "held by friction" is not what this run '
        'shows')
    marker = 'name="%s"' % gs.OBJECT_ID
    assert marker in mjcf, (
        'the remote body %r is not in the derived MJCF; the fixture never '
        'reached the sim' % gs.OBJECT_ID)
    start = mjcf.index(marker)
    block = mjcf[start:mjcf.index('</body>', start)]
    assert '<freejoint' in block, (
        'the remote body in the derived MJCF is not free-jointed (%r)'
        % block[:200])
    assert '<weld' not in block and 'equality' not in block, (
        'the remote body carries a weld/equality link -- attach-on-close:'
        '\n%s' % block[:400])

    assert observation['fixture'].find_object(gs.OBJECT_ID).held_by is None, (
        'the fixture document itself already records the remote as held')
    live_path = observation['world_path']
    assert live_path and os.path.exists(live_path), (
        'the live world-state file %r is gone; the held_by evidence cannot be '
        'read' % live_path)
    from robot_world.storage import read_document
    live_object = read_document(live_path).find_object(gs.OBJECT_ID)
    assert live_object is not None, (
        'the live world file no longer contains the remote')
    assert live_object.held_by is None, (
        'the live world file records the remote as held_by=%r -- the '
        'pick-and-place path wrote the attach bookkeeping (D34) it must not'
        % live_object.held_by)
    assert not observation['attached_after'], (
        'MoveIt reports attached collision objects after the action: %r'
        % sorted(observation['attached_after']))


@pytest.mark.nightly
def test_planning_scene_is_restored_after_the_pick_and_place(observation):
    """R-C1: the exclusion is temporary -- the object is mirrored again after."""
    assert gs.OBJECT_ID in observation['scene_ids_after'], (
        'the planning scene never got %r back after the action; the exclusion '
        'was left in place (scene: %r)'
        % (gs.OBJECT_ID, sorted(observation['scene_ids_after'])))
    # World store pose must agree with the sim's resting object (not stale seed).
    wpos = observation['world_object_pos_after']
    sim_pos = observation['final_object'][0]
    assert wpos is not None, 'remote missing from world document after action'
    assert math.dist(wpos, sim_pos) <= 0.03, (
        'world store object pose %r does not match sim resting pose %r'
        % (wpos, sim_pos))
    assert 'sync_world_pose' in observation['stages'], (
        'sync_world_pose stage never emitted: %r' % observation['stages'][-8:])


# -- pure helpers (no robot, no graph) --------------------------------------

def test_validate_goal_requires_object_id_arm_and_exactly_one_target():
    """The goal-field validation mirrors cartesian_goal's explicit switch."""
    assert pp.validate_goal('', '', True, '') != ''
    assert pp.validate_goal('remote_1', 'left', True, '') != ''
    assert pp.validate_goal('remote_1', 'right', True, '') == ''
    assert pp.validate_goal('remote_1', '', False, '') != ''
    assert pp.validate_goal('remote_1', '', True, 'kitchen') != ''
    assert pp.validate_goal('remote_1', 'right', True, '') == ''
    assert pp.validate_goal('remote_1', '', True, '') == ''
    assert pp.validate_goal('remote_1', '', False, 'kitchen') == ''


def test_resolve_target_prefers_explicit_pose_and_resolves_locations():
    """use_target_pose wins; a named location resolves from the world document."""
    document = fixture_document()
    pose, error = pp.resolve_target(True, TARGET_POSE, 'kitchen', document)
    assert error == ''
    assert pose == TARGET_POSE
    pose, error = pp.resolve_target(False, None, 'kitchen', document)
    assert error == ''
    assert pose[0] == pytest.approx((2.0, 0.0, 0.0), abs=1e-9)
    assert pose[1] == pytest.approx((0.0, 0.0, 0.0, 1.0), abs=1e-9)
    pose, error = pp.resolve_target(False, None, 'kitchen', None)
    assert pose is None and 'world document is required' in error


def test_unknown_location_refusal_mirrors_semantic_nav_wording():
    """An unknown target_location lists the known locations (semantic_nav)."""
    document = fixture_document()
    pose, error = pp.resolve_target(False, None, 'nowhere', document)
    assert pose is None
    assert error == ("unknown location 'nowhere'; known locations: charger, "
                     + 'kitchen, living_room, table')


def test_resolve_surface_target_plans_reachable_handoff_on_named_table():
    """A non-graspable support object resolves to a reachable hand-off pose."""
    document = surface_fixture_document()
    calls = []

    def _check(pose_pair, top_z):
        calls.append((pose_pair, top_z))
        return True, ''

    pose, error = pp.resolve_surface_target(
        document, 'table_1', gs.OBJECT_ID, check_pose=_check)
    assert error == '' and pose is not None
    (x, y, z), quat = pose
    assert (x, y, z) == pytest.approx((0.25, -0.25578, 0.65273), abs=1e-9)
    assert quat == pytest.approx(
        (0.702334216930289, -0.08201614309950131,
         -0.08201614309950131, 0.702334216930289))
    assert len(calls) == 1 and calls[0][1] == pytest.approx(0.62773)
    # The chosen pose is a real carry (>= 0.06 m from the pick object).
    pick = document.find_object(gs.OBJECT_ID)
    assert math.dist((x, y, z), (pick.pose.position.x, pick.pose.position.y,
                                 pick.pose.position.z)) >= 0.06

    # A reach/clearance rejection advances to the next interior candidate.
    rejected = []

    def _reject_first(pose_pair, _top_z):
        rejected.append(pose_pair[0])
        return len(rejected) > 1, 'first rejected'

    pose2, error2 = pp.resolve_surface_target(
        document, 'table_1', gs.OBJECT_ID, check_pose=_reject_first)
    assert error2 == '' and pose2 is not None and len(rejected) == 2
    assert pose2 != pose

    none_pose, err = pp.resolve_surface_target(
        document, 'table_1', gs.OBJECT_ID,
        check_pose=lambda _p, _t: (False, 'out_of_reach'))
    assert none_pose is None and 'out_of_reach' in err
    none_pose, err = pp.resolve_surface_target(
        document, 'missing_table', gs.OBJECT_ID)
    assert none_pose is None and 'unknown support object' in err


def test_xy_step_stops_within_tolerance_and_clamps_to_step():
    """One measured carry leg: stop inside tolerance, otherwise clamp to step."""
    assert pp.xy_step((0.0, 0.0), (0.002, 0.0)) == (0.0, 0.0)
    dx, dy = pp.xy_step((0.0, 0.0), (0.10, 0.0))
    assert dx == pytest.approx(0.025, abs=1e-12)
    assert dy == pytest.approx(0.0, abs=1e-12)
    dx, dy = pp.xy_step((0.0, 0.0), (0.003, 0.004))
    assert (dx, dy) == pytest.approx((0.003, 0.004), abs=1e-12)
    dx, dy = pp.xy_step((0.10, 0.20), (0.10, 0.20))
    assert (dx, dy) == (0.0, 0.0)


def test_lower_step_clamps_to_remaining_and_respects_tip_floor():
    """The lower leg stops at the floor and never grazes the support top."""
    # Far above the floor: a full step.
    assert pp.lower_step(0.72, 0.67573) == pytest.approx(0.025, abs=1e-12)
    # Close to the floor: only the remaining distance.
    assert pp.lower_step(0.680, 0.67573) == pytest.approx(0.00427, abs=1e-9)
    # At/below the floor: stop.
    assert pp.lower_step(0.67573, 0.67573) == 0.0
    assert pp.lower_step(0.670, 0.67573) == 0.0
    # Fingertip clearance limits the step (support top 0.64273 + 5 mm).
    assert pp.lower_step(0.72, 0.67573, lowest_corner_z=0.65073,
                         support_top=0.64273) == pytest.approx(0.003, abs=1e-9)
    # Already below the clearance floor: stop (never lean into the support).
    assert pp.lower_step(0.72, 0.67573, lowest_corner_z=0.64373,
                         support_top=0.64273) == 0.0


def test_step_toward_interpolates_and_clamps():
    """step_toward is the generic straight-line waypoint helper."""
    assert pp.step_toward((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.1) == (
        0.0, 0.0, 0.0)
    assert pp.step_toward((0.0, 0.0, 0.0), (0.003, 0.0, 0.0), 0.1) == (
        pytest.approx((0.003, 0.0, 0.0), abs=1e-12))
    assert pp.step_toward((0.0, 0.0, 0.0), (0.0, 0.0, 0.10), 0.025) == (
        pytest.approx((0.0, 0.0, 0.025), abs=1e-12))


def test_release_command_walks_measured_angle_to_clear_in_small_steps():
    """The staged release steps from the measured pinch angle to a clear gap."""
    # One step from the pinch's measured angle (~-0.08 rad) is <= 0.01 rad.
    assert pp.release_command(-0.08) == pytest.approx(-0.09, abs=1e-12)
    assert pp.release_command(-0.08) - (-0.08) == pytest.approx(
        -pp.RELEASE_STEP_RAD, abs=1e-12)
    # The last step clamps to the clear angle and then stops.
    assert pp.release_command(
        pp.RELEASE_CLEAR_ANGLE + 0.004) == pp.RELEASE_CLEAR_ANGLE
    assert pp.release_command(pp.RELEASE_CLEAR_ANGLE) is None
    assert pp.release_command(-1.0) is None
    # A full walk never overshoots and fits inside RELEASE_MAX_STEPS.
    angle = -0.08
    steps = 0
    while True:
        command = pp.release_command(angle)
        if command is None:
            break
        assert angle - command <= pp.RELEASE_STEP_RAD + 1e-12
        assert command >= pp.RELEASE_CLEAR_ANGLE
        angle = command
        steps += 1
    assert steps <= pp.RELEASE_MAX_STEPS
    assert angle == pp.RELEASE_CLEAR_ANGLE
    # The clear angle leaves the pad faces well off the 0.020 m remote.
    assert gs._jaw_gap(pp.RELEASE_CLEAR_ANGLE) - gs.REMOTE_DIMS[2] >= 0.03
    # The lower stop is now at (not 8 mm above) the support.
    assert pp.PLACE_CLEARANCE_M <= 0.002


def test_placement_verdict_passes_at_target_and_reports_errors():
    """The target pose itself passes with zero errors and a human detail."""
    ok, detail = pp.placement_verdict(TARGET_POSE, TARGET_POSE)
    assert ok
    assert 'position error 0.0000 m' in detail
    assert 'upright 0.0 deg' in detail
    assert 'orientation 0.0 deg' in detail
    errors = pp.placement_errors(TARGET_POSE, TARGET_POSE)
    assert errors == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)


def test_placement_verdict_rejects_position_upright_and_orientation():
    """Each of the three R-C3 bounds rejects on its own."""
    # Position 4 cm off the target.
    far = ((TARGET_POSITION[0] - 0.04, TARGET_POSITION[1], TARGET_POSITION[2]),
           TARGET_ORIENTATION)
    ok, detail = pp.placement_verdict(far, TARGET_POSE)
    assert not ok and 'position error 0.0400 m' in detail
    # Flat rather than upright: the identity orientation points local +y along
    # world +y (90 deg off upright).
    flat = (TARGET_POSITION, (0.0, 0.0, 0.0, 1.0))
    ok, detail = pp.placement_verdict(flat, TARGET_POSE)
    assert not ok and 'upright 90.0 deg' in detail
    # Upright but yawed 90 deg about its own local +y: upright passes, the
    # full orientation error fails.
    root = math.sqrt(0.5)
    yawed = _quaternion_multiply(TARGET_ORIENTATION, (0.0, root, 0.0, root))
    upright_yawed = (TARGET_POSITION, yawed)
    position, orientation, upright = pp.placement_errors(
        upright_yawed, TARGET_POSE)
    assert upright <= UPRIGHT_TOLERANCE_DEG
    assert orientation == pytest.approx(90.0, abs=1e-6)
    ok, detail = pp.placement_verdict(upright_yawed, TARGET_POSE)
    assert not ok and 'orientation' in detail


def test_gripper_open_verdict_on_open_and_closed_jaw():
    """gripper_open passes at/below -1.2 rad and reports angle and gap."""
    ok, detail = pp.gripper_open_verdict(gs.OPEN_ANGLE)
    assert ok and 'jaw angle -1.5000 rad' in detail
    assert 'gap 0.2888' in detail
    ok, detail = pp.gripper_open_verdict(-1.2)
    assert ok
    ok, detail = pp.gripper_open_verdict(-0.05)
    assert not ok and 'jaw angle -0.0500 rad' in detail


def test_carry_verdict_uses_the_pc_displacement_bound():
    """part_followed passes at 0.07 m displacement (PR-C's 0.06 m) and fails 0.05."""
    drift = (0.005, 2.0)
    ok, detail = pp.carry_verdict((0.07, 0.04, drift, 20.0))
    assert ok and 'displacement 0.0700 m (need >= 0.06)' in detail
    ok, detail = pp.carry_verdict((0.05, 0.04, drift, 20.0))
    assert not ok and 'displacement 0.0500 m' in detail
    ok, _ = pp.carry_verdict((0.09, 0.02, drift, 20.0))
    assert not ok  # rise below 0.03 m
    ok, _ = pp.carry_verdict((0.09, 0.04, (0.030, 2.0), 20.0))
    assert not ok  # eef-frame drift above 0.025 m
    ok, _ = pp.carry_verdict((0.09, 0.04, (0.005, 20.0), 20.0))
    assert not ok  # eef-frame rotation above 15 deg
    ok, detail = pp.carry_verdict(None)
    assert not ok and 'no after-carry measurement' in detail


def test_failing_placement_verdicts_flip_pick_and_place_success():
    """A failing verdict flips PickAndPlaceResult.success (and is recorded)."""
    sequencer = object.__new__(pp.PickAndPlaceSequencer)
    sequencer._log = lambda message: None
    sequencer._feedback = lambda stage, detail: None

    failing = pp.PickAndPlaceResult()
    sequencer._verdict(
        failing, 'object_at_target', lambda: ((0.0, 0.0, 0.0), (0, 0, 0, 1)),
        lambda pose: pp.placement_verdict(pose, TARGET_POSE))
    assert not failing.success
    assert [stage[0] for stage in failing.failures] == ['object_at_target']
    assert failing.verdicts == {'object_at_target': False}

    passing = pp.PickAndPlaceResult()
    sequencer._verdict(
        passing, 'object_at_target', lambda: TARGET_POSE,
        lambda pose: pp.placement_verdict(pose, TARGET_POSE))
    assert passing.success
    assert passing.verdicts == {'object_at_target': True}

    closed = pp.PickAndPlaceResult()
    sequencer._verdict(closed, 'gripper_open', lambda: -0.05,
                       lambda angle: pp.gripper_open_verdict(angle))
    assert not closed.success
    assert closed.verdicts == {'gripper_open': False}


def test_target_rest_height_and_support_geometry_match_the_fixture():
    """The R-C3 target is the fixture's upright rest centre on the derived pad."""
    fixture = fixture_document()
    remote = fixture.find_object(gs.OBJECT_ID)
    assert remote is not None, 'the shipped fixture has no %r' % gs.OBJECT_ID
    orientation = (remote.pose.orientation.x, remote.pose.orientation.y,
                   remote.pose.orientation.z, remote.pose.orientation.w)
    assert orientation == pytest.approx(TARGET_ORIENTATION, abs=1e-5)
    # The fixture document is authored 15 mm low; the settled rest height is
    # the upright centre (GRASP_TARGET's z).
    assert remote.pose.position.z == pytest.approx(0.65273, abs=1e-5)
    assert TARGET_POSITION[2] == pytest.approx(gs.GRASP_TARGET[2], abs=1e-5)
    assert TARGET_POSITION[2] - remote.pose.position.z == pytest.approx(
        0.015, abs=1e-5)
    # 0.1027 m from the pick centre (R-C3).
    assert math.dist(TARGET_POSITION, gs.GRASP_TARGET) == pytest.approx(
        0.1027, abs=0.001)
    # The support top is the rest centre minus half the upright part's face
    # height; it matches the derived pad top (0.64273).
    assert pp.REST_HALF_HEIGHT_M == pytest.approx(0.025, abs=1e-9)
    assert (TARGET_POSITION[2] - pp.REST_HALF_HEIGHT_M) == pytest.approx(
        0.64273, abs=1e-5)


def test_pose_conversion_round_trips_through_the_action_message():
    """The pose tuple <-> geometry_msgs/Pose helpers are lossless."""
    message = pp.pose_message_from_tuple(TARGET_POSE)
    converted = pp.pose_tuple_from_message(message)
    assert converted[0] == pytest.approx(TARGET_POSITION, abs=1e-9)
    assert converted[1] == pytest.approx(TARGET_ORIENTATION, abs=1e-9)
    normalized = pp.normalized_pose(((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 0.0)))
    assert normalized == ((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0))
    normalized = pp.normalized_pose(((0.0, 0.0, 0.0), (2.0, 0.0, 0.0, 0.0)))
    assert normalized == ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))


def test_carry_to_stops_within_goal_reach_tolerance_without_tail_grinding():
    """Closed-loop carry stops within 12 mm stop band instead of chasing 2 mm."""
    from types import MethodType

    seq = object.__new__(pp.PickAndPlaceSequencer)
    seq._log = lambda *args, **kwargs: None
    seq._carry_history = []
    state = {'x': 0.0, 'y': 0.0}
    target = (0.125, 0.0)

    def _pad_mid():
        return (state['x'], state['y'], 0.66)

    def _move(goal, **kwargs):
        cur = _pad_mid()
        state['x'] = cur[0] + 0.8 * (goal[0] - cur[0])
        state['y'] = cur[1] + 0.8 * (goal[1] - cur[1])
        return 'moved'

    seq.object_world_point = lambda: (state['x'], state['y'], 0.66)
    seq.pad_midpoint_world = _pad_mid
    seq._move_preserving_grip = _move
    seq._stage = MethodType(gs.GraspSequencer._stage, seq)

    result = pp.PickAndPlaceResult()
    seq._carry_to(result, target)

    residual = math.hypot(state['x'] - target[0], state['y'] - target[1])
    carry_stages = [s[0] for s in result.stages if s[0].startswith('carry_')]
    assert 0.0 < residual <= pp.CARRY_GOAL_REACH_TOL_M + 1e-9, (
        'carry stopped outside its own stop band: residual %.5f m (legs %r)'
        % (residual, carry_stages))
    assert len(carry_stages) < pp.CARRY_MAX_LEGS
    indices = [int(n.split('_')[1]) for n in carry_stages]
    assert indices == list(range(len(indices)))


def test_sync_object_pose_to_world_writes_measured_pose_via_service():
    """Sends measured pose to update_object_pose and returns it on success."""
    from types import SimpleNamespace

    seq = object.__new__(pp.PickAndPlaceSequencer)
    seq._object_id = 'remote_1'
    measured = ((0.15, -0.25, 0.67), (0.0, 0.0, 0.0, 1.0))
    seq.object_world_pose = lambda: measured
    seen = {}
    fake_client = object()

    def _fake_client(srv_type, name):
        seen['srv_type'] = srv_type
        seen['name'] = name
        return fake_client

    def _fake_call(client, request):
        seen['request'] = request
        return SimpleNamespace(success=True, error='')

    seq._client = _fake_client
    seq._call = _fake_call

    result = seq.sync_object_pose_to_world()

    assert result == measured
    assert seen['srv_type'] is pp.UpdateObjectPose
    assert seen['name'] == pp.WORLD_UPDATE_POSE_SERVICE
    request = seen['request']
    assert request.object_id == 'remote_1'
    assert request.pose.position.x == 0.15
    assert request.pose.position.y == -0.25
    assert request.pose.position.z == 0.67
    assert request.pose.orientation.w == 1.0


def test_sync_object_pose_to_world_refusal_raises_sequence_error():
    """A refused store write raises SequenceError (stage records failure)."""
    from types import SimpleNamespace

    seq = object.__new__(pp.PickAndPlaceSequencer)
    seq._object_id = 'remote_1'
    seq.object_world_pose = lambda: ((0.15, -0.25, 0.67), (0.0, 0.0, 0.0, 1.0))
    seq._client = lambda srv_type, name: object()
    seq._call = lambda client, request: SimpleNamespace(
        success=False, error='store refused write')

    with pytest.raises(gs.SequenceError, match='store refused write'):
        seq.sync_object_pose_to_world()


def _lower_fake_seq(obj_pos, exc_to_raise=None, calls=None):
    import types
    seq = object.__new__(pp.PickAndPlaceSequencer)
    seq._lower_history = []
    seq._log = lambda *a, **k: None
    seq._feedback = lambda *a, **k: None
    seq.object_world_point = lambda: tuple(obj_pos)
    seq.pad_midpoint_world = lambda: (obj_pos[0], obj_pos[1], obj_pos[2] + 0.03)
    support_top = 0.64273
    seq._pad_lowest_corners = (
        lambda: [(0.7, support_top + pp.TIP_SUPPORT_CLEARANCE_M + 0.03)] * 2)
    made_calls = [] if calls is None else calls

    def _move(goal, **kw):
        made_calls.append(tuple(goal))
        if exc_to_raise is not None:
            raise exc_to_raise

    seq._move_preserving_grip = _move
    seq._stage = types.MethodType(pp.PickAndPlaceSequencer._stage, seq)
    seq.param_writes = []
    seq._set_parameters = lambda node, values: seq.param_writes.append(
        (node, dict(values)))
    return seq, made_calls


def test_lower_start_collision_already_at_target_releases_cleanly():
    """Near-target support margin refusal stops lowering without failed stage."""
    exc = gs.SequenceError(
        'goal (0.135, -0.25, 0.674) failed: status=2 plan rejected: '
        'start state in collision (error_code=-10, contacts=0)')
    target_xy = (0.150, -0.25578)
    # Measured like iter 10: XY err ~13 mm (<20), dz ~4 mm (<15) -> 3D <25 mm.
    seq, calls = _lower_fake_seq((0.1625, -0.2511, 0.67175), exc)
    result = pp.PickAndPlaceResult()
    target_pos = (0.150, -0.25578, 0.66773)
    pp.PickAndPlaceSequencer._lower_to(
        seq, result, target_xy, target_pos[2] + pp.PLACE_CLEARANCE_M, 0.64273)

    assert len(calls) == 1  # stopped right after first handled refusal
    assert result.stages, 'stage must still be recorded in audit trail'
    assert all(ok for _n, ok, _d in result.stages), result.stages
    assert result.failures == []  # no failed stage poisons action verdict
    assert result.stages[-1][0] == 'lower_0'


def test_lower_start_collision_far_or_non_collision_error_fails_closed():
    """Refusals not matching the safe window (or other errors) still fail."""
    target_xy = (0.150, -0.25578)
    target_pos = (0.150, -0.25578, 0.66773)
    floor_z = target_pos[2] + pp.PLACE_CLEARANCE_M
    sup = 0.64273

    # 1) start collision but object 10 cm off target -> must re-raise & fail.
    exc = gs.SequenceError('goal failed: status=2 start state in collision')
    seq, calls = _lower_fake_seq((0.25, -0.25578, 0.70), exc)
    r1 = pp.PickAndPlaceResult()
    with pytest.raises(gs.SequenceError):
        pp.PickAndPlaceSequencer._lower_to(seq, r1, target_xy, floor_z, sup)
    assert len(calls) == 1 and r1.failures  # failed stage recorded

    # 2) non-collision planning failure near target -> must re-raise too.
    exc2 = gs.SequenceError('goal failed: status=3 plan failed: timeout')
    seq2, calls2 = _lower_fake_seq((0.160, -0.252, 0.671), exc2)
    r2 = pp.PickAndPlaceResult()
    with pytest.raises(gs.SequenceError):
        pp.PickAndPlaceSequencer._lower_to(seq2, r2, target_xy, floor_z, sup)
    assert len(calls2) == 1 and r2.failures


def _lower_xy_fake(state_pos, track_fraction=1.0, dx_fraction=1.0):
    """Stateful fake sequencer for lower + XY-settle unit tests (pure Python)."""
    import types
    seq = object.__new__(pp.PickAndPlaceSequencer)
    seq._lower_history = []
    seq._log = lambda *a, **k: None
    seq._feedback = lambda *a, **k: None
    pos = list(state_pos)
    seq.object_world_point = lambda: tuple(pos)
    seq.pad_midpoint_world = lambda: (pos[0], pos[1], pos[2] + 0.03)
    seq._pad_lowest_corners = lambda: [(0.0, 0.66)] * 2
    goals = []

    def _move(goal, **kw):
        goals.append(tuple(goal))
        px, py, pz = pos[0], pos[1], pos[2] + 0.03
        pos[0] = px + (float(goal[0]) - px) * dx_fraction
        pos[1] = py + (float(goal[1]) - py) * dx_fraction
        pos[2] = pz + (float(goal[2]) - pz) * track_fraction - 0.03
        return 'moved'

    seq._move_preserving_grip = _move
    seq._stage = types.MethodType(pp.PickAndPlaceSequencer._stage, seq)
    seq.param_writes = []
    seq._set_parameters = lambda node, values: seq.param_writes.append(
        (node, dict(values)))
    return seq, pos, goals


def test_lower_xy_settle_closes_xy_at_constant_pad_z():
    """Residual 10 mm XY at rest height closes to <= 6 mm without downward push."""
    target_xy = (0.150, -0.25578)
    rest_z = 0.66773
    seq, pos, goals = _lower_xy_fake((0.140, -0.252, rest_z))
    result = pp.PickAndPlaceResult()

    seq._settle_lower_xy(result, target_xy, rest_z)

    xy_err = math.hypot(pos[0] - target_xy[0], pos[1] - target_xy[1])
    assert xy_err <= pp.LOWER_XY_STOP_TOL_M + 1e-12
    assert goals, 'settle leg must run when initial xy_err ~ 10 mm'
    for g in goals:
        assert math.isclose(g[2], rest_z + 0.03, abs_tol=1e-12)  # dz == 0 exact
    xy_stages = [s for s in result.stages if s[0].startswith('lower_xy_')]
    assert xy_stages and all(ok for _n, ok, _d in xy_stages)
    assert result.failures == []
    assert xy_stages[-1][0].startswith('lower_')  # keep lower_ stage prefix


def test_lower_xy_settle_stall_and_height_guards_are_bounded():
    """Stall stops after one nudge; object high above support never nudges XY."""
    target_xy = (0.150, -0.25578)
    rest_z = 0.66773
    floor_z = rest_z + pp.PLACE_CLEARANCE_M

    # 1) dx_fraction=0: no horizontal response -> stops on <1 mm gain guard.
    seq_s, pos_s, goals_s = _lower_xy_fake((0.135, -0.255, rest_z), dx_fraction=0.0)
    r_s = pp.PickAndPlaceResult()
    seq_s._settle_lower_xy(r_s, target_xy, rest_z)
    assert len(goals_s) == 1  # bounded single stall-check leg, no grinding loop
    assert r_s.failures == []

    # 2) Object still 5 cm above rest height -> full _lower_to never XY-nudges air.
    seq_h, _pos_h, goals_h = _lower_xy_fake((0.135, -0.255, rest_z + 0.05))
    r_h = pp.PickAndPlaceResult()
    # Simulate support stall in air so vertical loop stops fast without progress.
    seq_h._move_preserving_grip = lambda goal, **kw: goals_h.append(tuple(goal))
    pp.PickAndPlaceSequencer._lower_to(seq_h, r_h, target_xy, floor_z, 0.64273)
    assert not any(s[0].startswith('lower_xy_') for s in r_h.stages)


def test_lower_xy_settle_collision_window_stops_cleanly_or_fails_closed():
    """Near-target support margin on settle stops cleanly; far one fails closed."""
    target_xy = (0.150, -0.25578)
    rest_z = 0.66773
    exc = gs.SequenceError(
        'goal (0.14, -0.25, 0.68) failed: status=2 plan rejected: '
        'start state in collision (error_code=-10, contacts=0)')

    seq1, _p1, _g1 = _lower_xy_fake((0.135, -0.255, rest_z))

    def _raise_near(goal, **kw):
        raise exc

    seq1._move_preserving_grip = _raise_near
    r1 = pp.PickAndPlaceResult()
    seq1._settle_lower_xy(r1, target_xy, rest_z)
    assert len(r1.stages) == 1 and r1.stages[0][0] == 'lower_xy_0'
    assert r1.failures == []

    seq2, _p2, _g2 = _lower_xy_fake((0.175, -0.255, rest_z))
    seq2._move_preserving_grip = _raise_near
    r2 = pp.PickAndPlaceResult()
    with pytest.raises(gs.SequenceError):
        seq2._settle_lower_xy(r2, target_xy, rest_z)
    assert r2.failures


def test_carry_to_ik_ceiling_stops_cleanly_to_allow_lower_and_place():
    """NO_IK_SOLUTION carry ceiling stops carry without aborting or failing stages."""
    from types import MethodType

    seq = object.__new__(pp.PickAndPlaceSequencer)
    seq._log = lambda *args, **kwargs: None
    seq._carry_history = []
    state = {'x': 0.25, 'y': -0.25, 'calls': 0}

    seq.pad_midpoint_world = lambda: (state['x'], state['y'], 0.72)
    seq.object_world_point = lambda: (state['x'], state['y'], 0.72)
    seq._stage = MethodType(gs.GraspSequencer._stage, seq)

    def _move(goal, **kwargs):
        state['calls'] += 1
        if state['calls'] >= 3:
            raise gs.SequenceError(
                'goal (0.15, -0.25, 0.72) failed: status=3 no arm configuration '
                'puts the gripper within 0.02 m of (0.15, -0.25, 0.73)')
        state['x'] = goal[0]
        return 'ok'

    seq._move_preserving_grip = _move
    result = pp.PickAndPlaceResult()
    seq._carry_to(result, (0.15, -0.25))
    assert state['calls'] == 3  # third call hit ceiling and broke cleanly
    assert result.failures == []
    assert [s[0] for s in result.stages] == ['carry_0', 'carry_1']
    assert len(seq._carry_history) == 2


def test_lower_no_ik_ceiling_stops_cleanly_without_failed_stage():
    """NO_IK_SOLUTION local reach ceiling in lower loop breaks cleanly to release path."""
    exc = gs.SequenceError(
        'goal (0.1496, -0.2459, 0.677) failed: status=3 no arm configuration '
        'puts the gripper within 0.02 m of (0.15, -0.25, 0.68)')
    target_xy = (0.150, -0.25578)
    target_pos = (0.150, -0.25578, 0.66773)
    seq, calls = _lower_fake_seq((0.1605, -0.2289, 0.676), exc)
    result = pp.PickAndPlaceResult()
    pp.PickAndPlaceSequencer._lower_to(
        seq, result, target_xy, target_pos[2] + pp.PLACE_CLEARANCE_M, 0.64273)

    # Lower loop broke on first ceiling leg, and XY settle also stopped cleanly
    # on its first NO_IK_SOLUTION refusal -- zero failed stages anywhere.
    assert result.failures == [], result.stages
    assert all(ok for _n, ok, _d in result.stages)
    names = [s[0] for s in result.stages]
    assert names[0] == 'lower_0'
    assert all(n.startswith('lower_') for n in names)


def test_lower_xy_no_ik_ceiling_stops_cleanly():
    """NO_IK_SOLUTION during XY settle stops cleanly without failing stage."""
    rest_z = 0.66773
    exc = gs.SequenceError(
        'goal failed: status=3 no arm configuration puts the gripper within '
        '0.02 m of (0.15, -0.26, 0.70)')
    seq, _pos, goals = _lower_xy_fake((0.135, -0.255, rest_z))

    def _raise(goal, **kw):
        goals.append(tuple(goal))
        raise exc

    seq._move_preserving_grip = _raise
    result = pp.PickAndPlaceResult()
    seq._settle_lower_xy(result, (0.150, -0.25578), rest_z)
    assert len(goals) == 2  # 1 diagonal + 1 single-axis fallback, both NO_IK
    assert result.failures == []
    assert result.stages == [('lower_xy_0', True, 'None')]


def test_lower_xy_settle_runs_on_object_resting_below_nominal_rest_z():
    """Object resting on support below rest_z must still XY-settle (one-sided ceiling guard)."""
    rest_z = 0.66773
    obj_z_on_support = 0.65267  # physical support rest height (~15 mm below rest_z)
    target_xy = (0.150, -0.25578)
    # Initial y offset matching CI runs (-0.2302 vs target -0.25578).
    seq, pos, goals = _lower_xy_fake((0.1599, -0.2302, obj_z_on_support))
    # Keep object resting on physical support surface z (never sinks below it):
    orig_move = seq._move_preserving_grip
    pz_phys = obj_z_on_support

    def _move_on_support(goal, **kw):
        out = orig_move(goal, **kw)
        pos[2] = max(pz_phys, pos[2])
        return out

    seq._move_preserving_grip = _move_on_support
    result = pp.PickAndPlaceResult()
    seq._settle_lower_xy(result, target_xy, rest_z)

    assert goals, 'XY settle must run on support-resting object below rest_z'
    xy_err = math.hypot(pos[0] - target_xy[0], pos[1] - target_xy[1])
    assert xy_err <= pp.LOWER_XY_STOP_TOL_M + 1e-9
    assert result.failures == []
    # Also 3D placement error (including the -15 mm rest height delta vs target
    # rest_z) stays comfortably inside 0.030 m bound.
    dz = pos[2] - rest_z
    assert math.sqrt(xy_err ** 2 + dz ** 2) < 0.025


def test_settle_lower_xy_no_ik_diagonal_retries_axis_fallback():
    """NO_IK_SOLUTION on diagonal settle nudge retries single-axis fallback cleanly."""
    rest_z = 0.65267
    seq, pos, goals = _lower_xy_fake((0.158, -0.228, rest_z), track_fraction=1.0)
    # _lower_xy_fake pads are pos_z + 0.03; override pad height consistent:
    seq.pad_midpoint_world = lambda: (pos[0], pos[1], pos[2] + 0.015)
    target_xy = (0.150, -0.25578)
    call_info = {'n': 0, 'first_failed': False}
    seen_goals = []

    def _move(goal, **kw):
        call_info['n'] += 1
        seen_goals.append(tuple(goal))
        if call_info['n'] == 1:
            # First combined diagonal nudge misses; fallback must run and work.
            raise gs.SequenceError(
                'goal failed: status=3 no arm configuration puts the gripper within 0.02 m')
        pz = pos[2] + 0.015
        pos[0] = goal[0]
        pos[1] = goal[1]
        pos[2] = pz - 0.015
        return 'moved'

    seq._move_preserving_grip = _move
    result = pp.PickAndPlaceResult()
    seq._settle_lower_xy(result, target_xy, rest_z)

    # Fallback was attempted right after the failed diagonal on same pads:
    assert len(seen_goals) >= 2
    # First call was diagonal (both dx and dy nonzero in offset from start), second is single-axis:
    start_px, start_py = 0.158, -0.228
    assert abs(seen_goals[0][0] - start_px) > 1e-6 and abs(seen_goals[0][1] - start_py) > 1e-6
    assert (abs(seen_goals[1][0] - start_px) < 1e-9
            or abs(seen_goals[1][1] - start_py) < 1e-9)
    assert result.failures == []


def test_settle_lower_xy_no_ik_both_fail_stops_cleanly():
    """When both diagonal and single-axis fallback miss IK, settle stops cleanly."""
    rest_z = 0.65267
    seq, pos, goals = _lower_xy_fake((0.158, -0.228, rest_z))

    def _always_ik_fail(goal, **kw):
        goals.append(tuple(goal))
        raise gs.SequenceError(
            'goal failed: status=3 no arm configuration puts the gripper within 0.02 m')

    seq._move_preserving_grip = _always_ik_fail
    result = pp.PickAndPlaceResult()
    seq._settle_lower_xy(result, (0.150, -0.25578), rest_z)
    # Bounded: 1 diagonal + 1 single-axis fallback, then clean stop, zero failures.
    assert len(goals) == 2
    assert result.failures == []
    assert result.stages == [('lower_xy_0', True, 'None')]


def test_carry_measurement_method_present_on_sequencer():
    """Regression pin: _carry_to refactors must never drop _carry_measurement."""
    assert hasattr(pp.PickAndPlaceSequencer, '_carry_measurement')
    assert pp.CARRY_STEP_M == pytest.approx(0.025)
    assert pp.CARRY_MICRO_STEP_M == pytest.approx(0.018)


def test_pick_and_place_uses_proven_grasp_holds_flat_anchor_and_yaw_ramp():
    """Pin 14/14 grasp_holds align anchor plus bounded horizontal yaw ramp."""
    import inspect
    src = inspect.getsource(pp.PickAndPlaceSequencer.pick_and_place)
    assert 'self.align_pads_to_object(GRASP_TARGET, flat_jaw_anchor=True)' in src
    assert gs.GRIP_REFERENCE_JOINTS == (0.26, 1.025, 1.727, -0.527, -0.021)
    assert pp.PLACE_ANCHOR_YAW_RAMP_LEGS >= 1
    # Every ramp step changes anchor yaw by <= 4 deg (well inside 10 deg cone):
    per_step = abs(pp.PLACE_ANCHOR_YAW_RAD) / pp.PLACE_ANCHOR_YAW_RAMP_LEGS
    assert per_step <= math.radians(4.0)


def test_yaw_rotated_anchor_joints_pure_closed_form():
    """Pure q0 shift helper preserves q1..q4 and subtracts psi from q0."""
    psi = math.radians(-17.0)
    out = pp.yaw_rotated_anchor_joints(psi)
    assert len(out) == 5
    assert out[0] == pytest.approx(gs.GRIP_REFERENCE_JOINTS[0] - psi)
    assert out[1:] == pytest.approx(gs.GRIP_REFERENCE_JOINTS[1:])
    assert all(isinstance(v, float) for v in out)
    custom = pp.yaw_rotated_anchor_joints(0.0, base_joints=(0.5, 1.0, 1.5, -0.4, 0.1))
    assert custom == (0.5, 1.0, 1.5, -0.4, 0.1)
    assert custom[0] != pytest.approx(out[0])


def test_lower_uses_measured_prelift_rest_height_for_floor_when_available():
    """When object_pose_after_close is recorded, lower floor uses real rest + PLACE_CLEARANCE."""
    seq, pos, goals = _lower_xy_fake((0.150, -0.25578, 0.66), track_fraction=1.0)

    def _move_z_track(goal, **kw):
        goals.append(tuple(goal))
        pos[2] = goal[2] - (pos[2] + 0.03) + 0.0  # track vertical leg cleanly
        # Keep pos[2] descending to commanded goal minus pad offset:
        pos[2] = goal[2] - 0.03
        pos[0] = goal[0]
        pos[1] = goal[1]
        return 'moved'
    seq._move_preserving_grip = _move_z_track
    result = pp.PickAndPlaceResult()
    # Pre-lift measured physical rest centre on real pad = 0.65267:
    result.object_pose_after_close = ((0.150, -0.25578, 0.65267), (0.0, 0.0, 0.0, 1.0))
    target_xy = (0.150, -0.25578)
    nominal_floor = 0.66773 + pp.PLACE_CLEARANCE_M
    seq._lower_to(result, target_xy, nominal_floor, 0.64273)

    # Effective target floor = 0.65267 + 0.001 = 0.65367 -> object lowered below 0.656 m
    # (i.e. to ~1 mm above physical rest, NOT stopping high at nominal 0.66773!).
    assert pos[2] < 0.656
    assert pos[2] >= 0.65267 - 1e-6
    assert result.failures == []


def test_lower_and_settle_tighten_inner_ik_residual_and_restore_default():
    """Lower tightens inner goal residual to 0.010 and restores 0.02 default afterward."""
    seq, _pos, _goals = _lower_xy_fake((0.150, -0.25578, 0.6537), track_fraction=1.0)
    result = pp.PickAndPlaceResult()
    seq._lower_to(result, (0.150, -0.25578), 0.66873, 0.64273)
    # Collect goal_tolerance_m values written through real _set_parameters serializer:
    tol_writes = []
    for _node, vals in seq.param_writes:
        if 'goal_tolerance_m' in vals:
            tol_writes.append(vals['goal_tolerance_m'][1])
    assert 0.012 in tol_writes and 0.008 in tol_writes
    assert tol_writes[-1] == pytest.approx(0.02)
    res_writes = [vals['local_seed_max_residual_m'][1]
                  for _n, vals in seq.param_writes if 'local_seed_max_residual_m' in vals]
    assert res_writes[-1] == pytest.approx(0.02)


def test_lower_no_ik_ceiling_stops_vertical_loop_on_first_leg():
    """Vertical lower loop stops on first NO_IK ceiling without budget burn."""
    exc = gs.SequenceError(
        'goal failed: status=3 no arm configuration puts the gripper within 0.02 m')
    seq, _calls = _lower_fake_seq((0.167, -0.262, 0.7135), exc)
    result = pp.PickAndPlaceResult()
    target_pos = (0.150, -0.25578, 0.66773)
    pp.PickAndPlaceSequencer._lower_to(
        seq, result, (0.150, -0.25578), target_pos[2] + pp.PLACE_CLEARANCE_M, 0.64273)
    vert_stages = [st for st in result.stages if not st[0].startswith('lower_xy_')]
    assert len(vert_stages) == 1 and vert_stages[0][0] == 'lower_0'
    assert all(ok for _n, ok, _d in result.stages)
    assert result.failures == []


def test_retract_after_place_lifts_vertically_with_place_anchor_and_stops_on_ceiling():
    """Post-place stow lifts straight up with the placement yaw anchor."""
    expected_ref = pp.yaw_rotated_anchor_joints(pp.PLACE_ANCHOR_YAW_RAD)

    def _fake(fail_at=None):
        seq = object.__new__(pp.PickAndPlaceSequencer)
        seq._log = lambda *a, **k: None
        pads = [0.150, -0.25578, 0.680]
        seq.pad_midpoint_world = lambda: list(pads)
        goals = []
        calls = {'n': 0}

        def _move(goal, **kw):
            calls['n'] += 1
            goals.append((tuple(goal), kw.get('hold_ref_joints')))
            if fail_at is not None and calls['n'] == fail_at:
                raise gs.SequenceError(
                    'goal failed: status=3 no arm configuration puts the '
                    'gripper within 0.02 m')
            pads[0], pads[1], pads[2] = goal
            return 'ok'
        seq._move_preserving_grip = _move
        return seq, goals

    seq, goals = _fake()
    lifted = seq._retract_after_place()
    assert len(goals) == pp.RETRACT_AFTER_PLACE_MAX_LEGS
    assert lifted == pytest.approx(
        pp.RETRACT_AFTER_PLACE_MAX_LEGS * pp.RETRACT_AFTER_PLACE_STEP_M)
    assert goals[0][0][2] == pytest.approx(
        0.680 + pp.RETRACT_AFTER_PLACE_STEP_M)
    for index, (goal, ref) in enumerate(goals):
        assert goal[0] == pytest.approx(0.150)
        assert goal[1] == pytest.approx(-0.25578)
        assert goal[2] == pytest.approx(
            0.680 + (index + 1) * pp.RETRACT_AFTER_PLACE_STEP_M)
        assert ref == expected_ref

    # A local IK ceiling stops the best-effort stow without raising.
    seq, goals = _fake(fail_at=2)
    lifted = seq._retract_after_place()
    assert len(goals) == 2
    assert lifted == pytest.approx(1 * pp.RETRACT_AFTER_PLACE_STEP_M)
