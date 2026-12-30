# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Issue #155 acceptance: the pinch holds the `remote` through lift + carry.

This is the acceptance test for PR-B. It brings up the **real** execution stack
(``robot_moveit/moveit_execution.launch.py``: MuJoCo sim + dfki-ric control stack
+ move_group + the planning-scene bridge + ``cartesian_goal``) against the
shipped ``remote`` fixture, drives :class:`~robot_moveit.grasp_sequence.
GraspSequencer` through pre-grasp -> approach -> close -> dwell -> lift -> carry,
and reads the *sim* back to decide whether the grasp actually happened.

The three claims, and where each is checked:

* **acceptance 1** -- the jaws close on the remote at its known pose and it does
  not drop through the lift and carry (``test_grasp_holds_through_lift_and_carry``).
  A dropped object shows up two ways at once: its pose in the gripper frame
  changes, and its world height falls back to the support pad.
* **acceptance 2** -- the object tracks the gripper (R6): its pose in the
  gripper (eef) frame, captured after the close settles, is maintained through
  the lift and carry: the translation delta between the two relative poses is
  <= 25 mm and the rotation delta (``R_rel_close^-1 * R_rel_carry``) is <= 15
  deg. The object also actually travelled with the gripper (>= 0.10 m from its
  fixture pose) and is still lifted. The part's own world rotation is printed
  as a diagnostic only -- it is not R6's quantity (a gripper that turns while
  holding the part rigidly rotates the part in the world).
  The measured numbers are printed and asserted here; the manager's numbers are
  in R6.
* **acceptance 3** -- no attach-on-close anywhere in the path
  (``test_no_attach_or_equality_in_the_grasp_path``): the derived MJCF the sim
  loads has **no** ``<equality>`` and the remote is a **free-jointed** body, and
  the live world document's ``held_by`` is still empty after the grasp. Neither
  is an assertion about the node's intent -- both are read off artifacts the run
  produced.

Why the stack is reused rather than rebuilt
-------------------------------------------
All of the DDS hygiene this suite needs (per-run domain from the pid, orphan
reaping, ``/dev/shm`` sweeping, fresh-domain retry, the readiness ladder) is
already implemented and hardened in ``test_moveit_execution.py``. This module
**subclasses** its stack and overrides two class attributes -- the domain band
and the world fixture -- instead of copying it, so a fix to that hygiene lands in
both suites.

Reading the object's pose
-------------------------
Acceptance 1 and 2 are judged from the **sim** (R7), through
``mujoco_ros2_control``'s ``GetBodyState`` service, which returns the named
body's world pose. Reading the MoveIt planning scene instead would be circular:
the scene is exactly what the grasp path edits (R3's exclusion), and the world
document would only echo the fixture back.
"""
import json
import math
import os
import time

import pytest

from robot_moveit import grasp_sequence as gs
from test_moveit_execution import (
    _bring_up_stack,
    _BRINGUP_ATTEMPTS,
    _ExecutionStack,
    _is_transient_bringup_failure,
    _next_retry_domain_id,
    _unique_domain_id,
    STACK_READY_TIMEOUT_S,
)

#: Domain band for this suite. 140-155: clear of the execution suite's 120-135,
#: the bridge suite's fixed 119 and the nav/other suites' lower bands, so a
#: concurrent run of any of them shares neither a domain nor FastDDS's SHM port
#: namespace. The value actually used is ``base + (pid % 16)`` (R6 / the peer
#: suite's :func:`_unique_domain_id`).
GRASP_DOMAIN_BASE = 140

#: Acceptance 2's bounds (R6, the manager's numbers). ``MAX_RELATIVE_DRIFT_M``
#: was recalibrated 0.015 -> 0.025 m (ruling M30, 2026-12-18): the pre-data
#: 0.015 m bound sat inside the measured eef-frame drift distribution
#: (0.004-0.022 m over ~25 runs, median ~0.010 m), whose residual is
#: stochastic contact sag during the carry; all contact levers are measured
#: closed (M22-M29). 0.025 m still keeps the criterion meaningful against the
#: 0.10 m displacement bound. Rotation (15 deg) and displacement (0.10 m) are
#: unchanged.
MAX_RELATIVE_DRIFT_M = 0.025
MAX_RELATIVE_DRIFT_DEG = 15.0
MIN_OBJECT_DISPLACEMENT_M = 0.10

#: The sim's derived MJCF (written by ``mujoco.launch.py`` at launch time) --
#: the artifact acceptance 3's evidence is read from.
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


def _install_fixture(path):
    """Copy the shipped fixture to ``path`` (the live file the stack serves).

    The world service *writes back* to the file it is given, so the shipped
    artifact under ``share/`` cannot be used directly -- it would be mutated (and
    may not be writable). This is the same live-file pattern the execution suite
    uses for its own seed.
    """
    import shutil
    shutil.copyfile(_fixture_path(), path)
    with open(path) as handle:
        payload = json.load(handle)
    assert any(obj['object_id'] == gs.OBJECT_ID for obj in payload['objects']), (
        'the shipped fixture does not contain %r' % gs.OBJECT_ID)
    return path


class _GraspStack(_ExecutionStack):
    """The execution stack, launched against the shipped ``remote`` fixture."""

    DOMAIN_BASE = GRASP_DOMAIN_BASE
    WORLD_FILENAME = 'i155_grasp_%s_%d.json'

    def _write_world(self, path):
        """Install the ``remote`` fixture as the live world-state file."""
        return _install_fixture(path)


@pytest.fixture(scope='module')
def stack():
    """One *ready* grasp stack for the module, retried on fresh domains.

    Same contract as the execution suite's fixture (per-run domain, fresh-domain
    retry for a transient DDS-discovery failure, a genuine defect fails every
    attempt); only the stack class and its world fixture differ.
    """
    last_error = None
    for attempt in range(_BRINGUP_ATTEMPTS):
        domain_id = (_unique_domain_id(GRASP_DOMAIN_BASE) if attempt == 0
                     else _next_retry_domain_id(
                         _unique_domain_id(GRASP_DOMAIN_BASE)))
        try:
            running = _bring_up_stack(domain_id, _GraspStack)
        except Exception as exc:  # noqa: BLE001 - retry decision below
            last_error = exc
            if not _is_transient_bringup_failure(str(exc)):
                raise
            if attempt + 1 < _BRINGUP_ATTEMPTS:
                print('[i155-grasp] bringup attempt %d/%d failed transiently; '
                      'relaunching on a fresh domain'
                      % (attempt + 1, _BRINGUP_ATTEMPTS))
            continue
        with running:
            yield running
        return
    raise AssertionError(
        'the grasp stack never came up after %d attempts; last error:\n%s'
        % (_BRINGUP_ATTEMPTS, last_error))


@pytest.fixture(scope='module')
def observation(stack):
    """Run the capability once and return everything the tests assert on.

    The sequence is expensive (each constrained goal walks the whole FK grid)
    and the claims are about one physical grasp, so it runs exactly once and
    every test reads this record.
    """
    sequencer = gs.GraspSequencer(stack._node, stack.spin_for, log=print)
    record = {'sequencer': sequencer, 'fixture': fixture_document(),
              'world_path': stack._world_path, 'stack': stack}
    ids_before = sequencer.wait_for_scene_object(gs.OBJECT_ID)
    assert ids_before is not None, (
        'the planning scene never received %r from the fixture; the world '
        'service or the bridge did not come up:\n%s'
        % (gs.OBJECT_ID, stack.logs[-2000:]))
    record['scene_ids_before'] = ids_before
    record['sim_service_ready'] = _wait_for_sim_service(stack)
    started = time.monotonic()
    record['result'] = sequencer.grasp_and_carry()
    record['seconds'] = time.monotonic() - started
    after = sequencer.wait_for_scene_object(gs.OBJECT_ID)
    record['scene_ids_after'] = after if after is not None else set()
    if not record['result'].success:
        print(_collision_report(stack))
        print('[i155-grasp] joint states: %r'
              % {k: round(v, 4) for k, v in
                 sorted(sequencer.joint_state_snapshot().items())})
    return record


def _collision_report(stack):
    """Return the stack log's collision-adapter diagnostics (a test aid)."""
    lines = [line for line in stack.logs.splitlines()
             if 'CheckStartStateCollision' in line or 'Collision' in line
             or 'contact(s) detected' in line]
    return '[i155-grasp] collision diagnostics:\n' + '\n'.join(lines[-20:])


def _wait_for_sim_service(stack):
    """Return True once the sim's ``GetBodyState`` service is advertised.

    R7 asks for the exact runtime service name to be confirmed by a probe rather
    than assumed; this doubles as the readiness gate for the observation channel
    (the service appears with the sim plugin, which is up well before the first
    goal).
    """
    from mujoco_ros2_control.srv import GetBodyState
    client = stack._node.create_client(GetBodyState, gs.SIM_GET_BODY_STATE)
    deadline = time.monotonic() + STACK_READY_TIMEOUT_S
    while time.monotonic() < deadline:
        stack.spin_for(0.2)
        if client.service_is_ready():
            return True
    return False


def _stage_report(result):
    """Return a readable dump of the sequence's audit trail and stage times."""
    lines = ['  %-24s %s %s' % (name, 'ok ' if ok else 'FAIL', detail)
             for name, ok, detail in result.stages]
    lines.append('  stage wall times: %s' % gs.stage_timing_summary(result))
    return '\n'.join(lines)


@pytest.mark.nightly
def test_remote_is_in_the_planning_scene_before_the_grasp(observation):
    """The fixture reaches MoveIt: the object is a collision object in the scene.

    This is the precondition that makes the rest meaningful -- the grasp would be
    vacuous if the world service never served the remote, or the planning-scene
    bridge never mirrored it (the object is intentionally absent from the frozen
    seed, so it can only arrive through this fixture). The ``observation`` fixture
    already waits for it; this test states the claim.
    """
    ids = observation['scene_ids_before']
    assert gs.OBJECT_ID in ids, (
        'the planning scene never received %r from the fixture; got %r'
        % (gs.OBJECT_ID, sorted(ids)))


@pytest.mark.nightly
def test_sim_body_state_service_is_available(observation):
    """R7: the observation channel is the sim's ``GetBodyState`` service."""
    assert observation['sim_service_ready'], (
        'no %s service on the stack; acceptance 1/2 cannot be read from the sim'
        % gs.SIM_GET_BODY_STATE)


def _grasp_log_evidence(observation):
    """Return filtered stack log tail for failure messages only (lazy)."""
    stack = observation.get('stack')
    if stack is None:
        return '(stack logs unavailable)'
    tokens = ('grip-preserving', 'seeded joint goal', 'local multi-start',
              'local branch', 'jaw close', 'alignment ', 'trace ', 'verdict ',
              'in collision', 'colliding', 'Invalid', 'aborted')
    crash_tokens = ('process has died', 'exit code', 'ERROR', 'FATAL',
                    'bad_alloc', 'Traceback', 'terminate called', 'Killed')
    all_lines = stack.logs.splitlines()
    crash_lines = [line for line in all_lines
                   if any(tok in line for tok in crash_tokens)]
    lines = [line for line in all_lines if any(token in line for token in tokens)]
    body = crash_lines[-20:] + lines[-45:]
    return '[i155-grasp] filtered stack log tail:\n' + '\n'.join(body)


@pytest.mark.nightly
def test_grasp_holds_through_lift_and_carry(observation):
    """Acceptance 1 + 2: the pinch holds and the object travels with the gripper.

    Three assertions, each with its own failure mode:

    1. every stage of the sequence completed, and every **verdict** passed (a
       goal that will not plan, a service that never answered, a close that
       never stalled on anything, a part that never came along -- the audit
       trail says which; a sequence that only reports "the goals planned" is
       not a grasp);
    2. the object's pose **in the gripper frame** is maintained: across the
       lift and carry the ``eef <- part`` relative pose changes by no more
       than 25 mm and 15 deg (R6) -- a slip or a drop shows up in the
       translation, the part turning in the jaws in the rotation (the part's
       own world rotation is printed as a diagnostic only);
    3. the object genuinely went along: its world displacement from the fixture
       pose is >= 0.10 m, and it is still well above the support pad it was
       resting on (so "held" cannot be satisfied by having left it behind).
    """
    result = observation['result']
    assert result.success, (
        'the grasp sequence did not complete:\n%s\n%s'
        % (_stage_report(result), _grasp_log_evidence(observation)))

    # The jaws must have *stalled on the object*: a close that never stalls
    # means the pads shut on air, and every later "the object tracked the
    # gripper" claim would be meaningless. This is read from the sim (the jaw
    # joint lagged the walk-in command), not asserted from intent.
    assert result.close is not None and result.close[1] is not None, (
        'the jaws never stalled on %r -- they closed on air (contact=%r):\n%s'
        % (gs.OBJECT_ID, result.close, _stage_report(result)))

    # ... and the stall has to be *on the part's faces*, measured from the sim:
    # a close that rode over the part's top face stalls on something and reads
    # exactly like a grasp in every other number, while the lift leaves the part
    # where it was. Both plates, on opposite faces, overlapping the 0.02 m face
    # vertically -- see `grasp_sequence.pad_bearing`.
    bearing = result.pad_bearing
    assert bearing is not None, (
        'the pre-lift pad-bearing check never ran:\n%s' % _stage_report(result))
    assert bearing[0], (
        'both pads were not on %r before the lift (%s); the close is not a '
        'pinch:\n%s'
        % (gs.OBJECT_ID, bearing[1], _stage_report(result)))

    after_close = result.relative_after_close
    after_carry = result.relative_after_carry
    assert after_close is not None and after_carry is not None, (
        'relative-pose measurements missing:\n%s' % _stage_report(result))

    delta = result.relative_delta()
    part_rotation = result.part_rotation_deg()
    assert delta is not None and part_rotation is not None, (
        'the relative-pose measurements were missing:\n%s'
        % _stage_report(result))
    rise = (result.object_pose_after_carry[0][2]
            - result.object_pose_after_close[0][2])
    fixture_object = observation['fixture'].find_object(gs.OBJECT_ID)
    fixture_z = fixture_object.pose.position.z
    carried = result.object_pose_after_carry
    assert carried is not None, 'no object pose measured after the carry'
    displacement = ((carried[0][0] - fixture_object.pose.position.x) ** 2
                    + (carried[0][1] - fixture_object.pose.position.y) ** 2
                    + (carried[0][2] - fixture_z) ** 2) ** 0.5
    print('[i155-grasp] object in the gripper frame: after close '
          '%.4f m / %.1f deg; after carry %.4f m / %.1f deg; R6 delta '
          '%.4f m / %.1f deg; part world rotation %.1f deg (diagnostic); '
          'part rise %.4f m; world displacement %.4f m; sequence %.1f s'
          % (after_close[0], after_close[1], after_carry[0], after_carry[1],
             delta[0], delta[1], part_rotation, rise, displacement,
             observation['seconds']))
    assert delta[0] <= MAX_RELATIVE_DRIFT_M, (
        'the object moved %.4f m in the gripper frame through lift+carry '
        '(limit %.3f m): it was not held by friction'
        % (delta[0], MAX_RELATIVE_DRIFT_M))
    assert delta[1] <= MAX_RELATIVE_DRIFT_DEG, (
        'the object rotated %.1f deg in the gripper frame through lift+carry '
        '(limit %.0f deg)' % (delta[1], MAX_RELATIVE_DRIFT_DEG))

    assert displacement >= MIN_OBJECT_DISPLACEMENT_M, (
        'the object only moved %.4f m from its fixture pose (need >= %.2f m); '
        'it was left behind rather than carried\n%s'
        % (displacement, MIN_OBJECT_DISPLACEMENT_M, _stage_report(result)))
    assert carried[0][2] > fixture_z + 0.03, (
        'the object is back at its resting height (z=%.4f vs fixture %.4f): it '
        'was dropped through the lift' % (carried[0][2], fixture_z))


@pytest.mark.nightly
def test_no_attach_or_equality_in_the_grasp_path(observation):
    """Acceptance 3: no attach-on-close anywhere -- evidence, not assertion.

    Three independent artifacts, each produced by this run:

    1. the derived MJCF the sim loaded contains **no** ``<equality>`` element at
       all (an attach-on-close would need one: a weld/equality constraint is the
       only way to bind a body to the gripper in MuJoCo);
    2. the remote's body in that MJCF is **free-jointed** (``<freejoint>``), i.e.
       its pose is decided by contact, not by a constraint;
    3. the live world document (rewritten by the world service during the run)
       still records ``held_by`` as ``None`` for the remote -- the bookkeeping
       attach-on-close would leave behind (D34's in-process backend writes it;
       this path must not).
    """
    assert os.path.exists(DERIVED_MJCF), (
        'the derived MJCF %s was not materialized; acceptance 3 cannot be '
        'evidenced' % DERIVED_MJCF)
    with open(DERIVED_MJCF) as handle:
        mjcf = handle.read()
    assert '<equality' not in mjcf, (
        'the derived MJCF contains an <equality> element -- the sim is '
        'constraining something, so "held by friction" is not what this run '
        'shows')

    # The remote's body block, located by its own name and bounded by the next
    # body/element so the freejoint must belong to *it*.
    marker = 'name="%s"' % gs.OBJECT_ID
    assert marker in mjcf, (
        'the remote body %r is not in the derived MJCF; the fixture never '
        'reached the sim' % gs.OBJECT_ID)
    start = mjcf.index(marker)
    block = mjcf[start:mjcf.index('</body>', start)]
    assert '<freejoint' in block, (
        'the remote body in the derived MJCF is not free-jointed (%r) -- its '
        'pose is constrained, not decided by contact' % block[:200])
    assert '<weld' not in block and 'equality' not in block, (
        'the remote body carries a weld/equality link -- attach-on-close:'
        '\n%s' % block[:400])

    world = observation['fixture']
    assert world.find_object(gs.OBJECT_ID).held_by is None, (
        'the fixture document itself already records the remote as held')
    # The live file the world service writes back to is the one this run used.
    live_path = observation['world_path']
    assert live_path and os.path.exists(live_path), (
        'the live world-state file %r is gone; the held_by evidence cannot be '
        'read' % live_path)
    from robot_world.storage import read_document
    live_object = read_document(live_path).find_object(gs.OBJECT_ID)
    assert live_object is not None, (
        'the live world file no longer contains the remote')
    assert live_object.held_by is None, (
        'the live world file records the remote as held_by=%r -- the grasp '
        'path wrote the attach bookkeeping (D34) it must not'
        % live_object.held_by)


@pytest.mark.nightly
def test_planning_scene_is_restored_after_the_grasp(observation):
    """R3: the exclusion is temporary -- the object is mirrored again afterwards.

    The exclusion exists only for the grasp; leaving it in place would silently
    change how every later goal is planned (the object would stop blocking
    anything), which is the kind of drift the sequence's cleanup stage exists to
    prevent.
    """
    assert gs.OBJECT_ID in observation['scene_ids_after'], (
        'the planning scene never got %r back after the grasp; the exclusion was '
        'left in place (scene: %r)'
        % (gs.OBJECT_ID, sorted(observation['scene_ids_after'])))


# -- the pure geometry the servo is built on ------------------------------
#
# These are the contact maths the alignment loop trusts: the pads' midpoint is
# what gets driven onto the object, so an error here is an error in the grip
# itself -- and it is checkable without a robot.

def test_relative_delta_is_the_r6_change_of_the_eef_relative_pose():
    """R6's deltas come from the two relative poses, not scalar differences.

    Two ``eef<-part`` relative poses that differ by a pure rotation turn the
    unsigned relative angles by ~0 yet have a nonzero angle delta, and one
    whose relative translation vector swings (same norm) has a nonzero
    translation delta.  The delta is ``inv(M_close) @ M_carry``.
    """
    import numpy as np

    result = gs.GraspResult()
    close = np.eye(4)
    close[:3, 3] = [0.16, 0.0, 0.0]
    carried = close.copy()
    # Rotate 10 deg about z and move the relative point by 5 mm along y.
    theta = math.radians(10.0)
    carried[:3, :3] = [[math.cos(theta), -math.sin(theta), 0.0],
                       [math.sin(theta), math.cos(theta), 0.0],
                       [0.0, 0.0, 1.0]]
    carried[:3, 3] = [0.16, 0.005, 0.0]
    result.relative_pose_after_close = close
    result.relative_pose_after_carry = carried
    translation, rotation = result.relative_delta()
    assert translation == pytest.approx(0.005, abs=1e-9)
    assert rotation == pytest.approx(10.0, abs=1e-6)
    # The old scalar difference would have seen |0.16 - 0.16| = 0 here: the
    # same relative distance with its direction changed is a 5 mm R6
    # translation delta.
    swung = close.copy()
    swung[:3, 3] = [0.16, 0.0, 0.005]
    result.relative_pose_after_close = close
    result.relative_pose_after_carry = swung
    translation, rotation = result.relative_delta()
    assert translation == pytest.approx(0.005, abs=1e-9)
    assert rotation == pytest.approx(0.0, abs=1e-6)
    # A relative pose that did not change has a zero delta.
    result.relative_pose_after_close = close
    result.relative_pose_after_carry = close.copy()
    translation, rotation = result.relative_delta()
    assert translation == pytest.approx(0.0, abs=1e-9)
    assert rotation == pytest.approx(0.0, abs=1e-6)


def test_jaw_gap_matches_the_part_axes_the_close_is_tuned_for():
    """``_jaw_gap`` pins the pad opening the close's angles are chosen against.

    The close's constants are only meaningful if the gap they produce is the
    part they claim to grip: 4 mm when the jaws are shut (M27's clearance
    offset clears the M20 pad rotation), ~0.0237 m at ``CLOSE_AIM_ANGLE`` (the
    remote's 0.02 m thin axis -- what is gripped, now met by the walk-in at
    ~-0.075 rad), ~0.0088 m at ``CLOSE_MAX_CLOSE_RAD`` (as far closed as the
    overtravel may command, so the pads can never be told to close past a
    9 mm physical gap; moved from -0.045 to -0.025 by M27 for the same
    physical floor) and ~0.0546 m at -0.25 rad (the 0.05 m axis the earlier
    rounds gripped, which put the plates 27.4 deg apart on the part's edges).
    A gap that disagreed with the part would make the overtravel drive the
    pads through it.
    """
    assert gs._jaw_gap(0.0) == pytest.approx(0.004, abs=1e-12)
    assert gs._jaw_gap(gs.CLOSE_AIM_ANGLE) == pytest.approx(0.0237, abs=5e-4)
    assert gs._jaw_gap(gs.CLOSE_MAX_CLOSE_RAD) == pytest.approx(0.0088, abs=5e-4)
    assert gs._jaw_gap(-0.25) == pytest.approx(0.0546, abs=5e-4)
    # Opening is monotone in |q|: a gap that turned round would make "still
    # clear of the part" and "already through it" the same sign.
    gaps = [gs._jaw_gap(a) for a in (0.0, -0.1, -0.2, -0.3, -0.5, -0.75, -1.5)]
    assert gaps == sorted(gaps)


def test_rotate_local_y_leaves_a_zero_rotation_alone():
    """A jaw at its measured angle has its pad exactly where it was measured."""
    assert gs._rotate_local_y(gs.PAD_UPPER_LOCAL, 0.0) == gs.PAD_UPPER_LOCAL


def test_rotate_local_y_is_a_rotation_about_the_jaw_hinge_axis():
    """+90 deg about the jaw's +y maps a pad offset (0, 0, -d) to (-d, 0, 0).

    The jaws hinge about their body's ``+y`` (``gripper.xacro``'s
    ``<axis xyz="0 1 0">``), so this pins the rotation's axis *and* its sense.
    """
    x, y, z = gs._rotate_local_y((0.0, 0.0, -0.045), math.pi / 2.0)
    assert x == pytest.approx(-0.045)
    assert y == pytest.approx(0.0)
    assert z == pytest.approx(0.0, abs=1e-12)


def test_pad_midpoint_at_the_closed_jaw_is_the_documented_grasp_reference():
    """Closed jaws put the pads' midpoint on ``gripper.xacro``'s grip reference.

    The URDF states the grasp point at ``(grip_reach, tuck, 0)`` =
    ``(0.1462, 0.03337, 0)`` in the gripper base frame for the *closed* jaws;
    the jaw bodies sit at the pivots ``(pivot_x, tuck, +-pivot_z)``. If the pad
    offsets and the pivots do not compose to that number, the sequence is aiming
    at a point the gripper does not actually pinch at.
    """
    upper = ((0.05, 0.03337, 0.05), (0.0, 0.0, 0.0, 1.0))
    lower = ((0.05, 0.03337, -0.05), (0.0, 0.0, 0.0, 1.0))
    midpoint = gs.pad_midpoint(upper, lower)
    assert tuple(midpoint) == pytest.approx((0.1462, 0.03337, 0.0), abs=1e-9)


def test_pad_midpoint_stays_on_the_grip_plane_as_the_jaws_open():
    """Opening the jaws slides the midpoint back along the grip axis only.

    The two jaws are mirror images (``multiplier="-1"``), so their contributions
    to the *perpendicular* axes cancel exactly: the midpoint's y is always the
    tuck and its z is always 0 (the grip plane). Along +x the pivot-to-pad
    offset ``(0.0962, 0, -0.045)`` rotates about the hinge, giving
    ``pivot_x + 0.0962*cos(q) - 0.045*sin(q)`` -- which must reproduce the URDF's
    own grasp reference (0.1462) at q=0 and the ~0.1543 the closed pads were
    measured at for a 50 mm part. A midpoint that drifted off the grip plane
    would make "close the pads on the object's centre" wrong by the drift.
    """
    for jaw_angle in (-1.5, -0.75, -0.25, 0.0):
        upper = ((0.05, 0.03337, 0.05),
                 (0.0, math.sin(jaw_angle / 2.0), 0.0,
                  math.cos(jaw_angle / 2.0)))
        lower = ((0.05, 0.03337, -0.05),
                 (0.0, math.sin(-jaw_angle / 2.0), 0.0,
                  math.cos(-jaw_angle / 2.0)))
        midpoint = gs.pad_midpoint(upper, lower)
        assert midpoint[1] == pytest.approx(0.03337, abs=1e-9)
        assert midpoint[2] == pytest.approx(0.0, abs=1e-9)
        expected_x = (0.05 + 0.0962 * math.cos(jaw_angle)
                      - 0.045 * math.sin(jaw_angle))
        assert midpoint[0] == pytest.approx(expected_x, abs=1e-9)


def test_describe_renders_the_measured_geometry_and_the_bearing_verdict():
    """The audit trail has to carry the new stages' values, not a repr.

    ``_stage`` records every stage's return value through ``_describe``, and
    the measured geometry and the bearing verdict are what the acceptance test
    and the red-team read: a bare ``repr`` (or, worse, a ``float()`` on a dict)
    would either hide them or fail the stage that produced them.
    """
    geometry = gs.GripGeometry(midpoint=(0.25, -0.25, 0.66),
                               jaw_axis=(0.2, 0.96, -0.18),
                               upper_pad=(0, 0, 0), lower_pad=(0, 0, 0))
    described = gs._describe(geometry)
    assert 'mid=' in described and 'jaw_axis=' in described
    bearing = gs._describe((False, {'pads': [], 'opposite_sides': False}))
    assert 'bears=False' in bearing
    assert gs._describe((0.004, 1.5)) == 'relative 0.0040 m / 1.5 deg'


def test_grip_yaw_puts_the_part_axis_on_the_measured_jaw_axis():
    """The fixture yaw is derived from the *measured* jaw axis (R5).

    The part lies flat, so the only freedom left is its yaw, and the whole point
    of measuring the jaw axis (rather than trusting the FK's nominal one) is
    that the part's 0.05 m axis has to land on the axis the jaws actually close
    along. ``yaw`` is the angle that does it, and it round-trips: the part's
    local ``+y``, rotated by the yaw, is the axis' horizontal projection.
    """
    for axis in ((0.0, 1.0, 0.0), (1.0, 0.0, 0.0),
                 (0.1798, 0.9578, -0.2241), (-0.3, 0.9, 0.2)):
        yaw = gs.grip_yaw(axis)
        part_y = (-math.sin(yaw), math.cos(yaw), 0.0)
        horizontal = math.hypot(axis[0], axis[1])
        expected = (axis[0] / horizontal, axis[1] / horizontal, 0.0)
        assert part_y == pytest.approx(expected, abs=1e-9)


def test_grip_geometry_fixture_pose_stands_the_part_on_its_thin_axis():
    """The fixture pose the measurement implies: centred, rolled upright.

    This is the fix the pinch actually needs -- the part is placed where the
    gripper measurably *is*, and it is presented to the jaws across its **thin**
    axis: the pads' measured separation axis becomes the part's local ``z``
    (0.02 m, the hinge-splay angle that made the 0.05 m grip an edge grip) and
    the part's local ``y`` becomes vertical, so the pads press its 50 mm-tall
    0.18 x 0.05 faces. Pinned here without a robot: the rotation is the yaw that
    puts local ``+y`` on the jaw axis, composed with a 90 deg roll about the
    part's own ``x``.
    """
    geometry = gs.GripGeometry(midpoint=(0.2576, -0.2477, 0.6688),
                               jaw_axis=(0.1798, 0.9578, 0.0),
                               upper_pad=(0.28, -0.15, 0.68),
                               lower_pad=(0.23, -0.34, 0.66))
    (position, quaternion) = geometry.fixture_pose()
    assert position == pytest.approx((0.2576, -0.2477, 0.6688))
    rotation = gs._quaternion_matrix(quaternion)
    # local +y is world up: the part stands, its 0.05 m axis vertical.
    assert rotation[:, 1] == pytest.approx([0.0, 0.0, 1.0], abs=1e-9)
    # local +z (the 0.02 m thin axis) is horizontal, on the jaw axis.
    horizontal = (0.1798 / math.hypot(0.1798, 0.9578),
                  0.9578 / math.hypot(0.1798, 0.9578), 0.0)
    assert rotation[2, 2] == pytest.approx(0.0, abs=1e-12)
    assert rotation[:, 2] == pytest.approx(
        (-horizontal[0], -horizontal[1], 0.0), abs=1e-9)
    # ... and the part is square on the pads: local x is the cross product.
    assert rotation[:, 0] == pytest.approx(
        (horizontal[1], -horizontal[0], 0.0), abs=1e-9)
    assert geometry.as_dict()['midpoint'] == [0.2576, -0.2477, 0.6688]


def test_shipped_fixture_presents_the_remote_across_its_thin_axis():
    """The shipped fixture stands the `remote` so its 0.02 m axis faces the jaws.

    The orientation is not a preference: the pads are hinged plates, so the
    opening needed is the part's thickness across the grip, and 0.02 m gives
    11.5 deg of splay against 0.05 m's 27.4 deg. The document also has to stay
    consistent with the physical geometry the sim materializes -- the part's
    local ``y`` (0.05 m) vertical, its local ``z`` (0.02 m) horizontal -- or the
    grip the sequence aims at is not the grip the sim presents.
    """
    document = fixture_document()
    remote = document.find_object(gs.OBJECT_ID)
    orientation = remote.pose.orientation
    rotation = gs._quaternion_matrix((orientation.x, orientation.y,
                                      orientation.z, orientation.w))
    # local y vertical (the part stands on a 0.18 x 0.02 m face)
    assert rotation[2, 1] == pytest.approx(1.0, abs=1e-6)
    # local z -- the 0.02 m thin axis -- horizontal: that is the grip axis.
    assert rotation[2, 2] == pytest.approx(0.0, abs=1e-6)
    assert math.hypot(rotation[0, 2], rotation[1, 2]) == pytest.approx(
        1.0, abs=1e-6)
    # Its vertical half-extent is therefore the 0.025 m half of the 0.05 m axis.
    half = (0.09, 0.025, 0.01)
    assert abs(rotation[2, :]) @ half == pytest.approx(0.025, abs=1e-6)


def test_pad_bearing_accepts_a_grip_across_the_thin_axis():
    """Both plates on the part's 0.18 x 0.05 m faces is bearing, too.

    The part is rolled upright -- its local ``z`` (0.02 m) horizontal -- and the
    pads press its two wide faces, whose half-height is 0.025 m. A bearing test
    that only knew the flat pose would call a correct thin-axis grip a miss.
    """
    (_, quaternion) = gs.GripGeometry(
        midpoint=(0, 0, 0), jaw_axis=(0.0, 1.0, 0.0),
        upper_pad=(0, 0, 0), lower_pad=(0, 0, 0)).fixture_pose()
    part = ((0.0, 0.0, 0.0), quaternion)
    # The pinch axis is local z (world y here); the plates sit just outside
    # +-0.01 m, a plate thickness apart, and well inside the 0.18 x 0.05 m face.
    bears, report = gs.pad_bearing((0.0, 0.013, 0.0), (0.0, -0.013, 0.0), part,
                                   pinch_axis=(0.0, 1.0, 0.0))
    assert bears, report
    assert report['pinch_index'] == 2
    assert report['axis_alignment'] == pytest.approx(1.0, abs=1e-9)
    assert all(entry['over_face'] and entry['over_length']
               for entry in report['pads'])


def test_pad_bearing_rejects_a_grip_that_misses_the_face_plane():
    """A pinch axis tilted off the part's face is an edge grip, not a face one.

    13 deg off the face normal is what the old 0.05 m grip gave (the two hinged
    plates 27.4 deg apart): the pads touch the part on its edges, and the contact
    normal carries the downward component the diagnosis measured. The bearing
    check reports the alignment so the log says so.
    """
    (_, quaternion) = gs.GripGeometry(
        midpoint=(0, 0, 0), jaw_axis=(0.0, 1.0, 0.0),
        upper_pad=(0, 0, 0), lower_pad=(0, 0, 0)).fixture_pose()
    part = ((0.0, 0.0, 0.0), quaternion)
    tilt = math.radians(13.0)
    axis = (math.sin(tilt), math.cos(tilt), 0.0)
    bears, report = gs.pad_bearing((0.0, 0.013, 0.0), (0.0, -0.013, 0.0), part,
                                   pinch_axis=axis)
    assert not bears
    assert report['axis_alignment'] < 0.99


def test_pad_bearing_accepts_a_part_between_both_plates():
    """Both plates on the part's two faces is the pinch the close is for.

    The part is 0.18 x 0.05 x 0.02 m at the origin; a pad centre at y = +-0.03
    (just outside its 0.025 m face, within a plate thickness) at z = 0 is
    bearing, on both sides.
    """
    part = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    bears, report = gs.pad_bearing((0.0, 0.03, 0.0), (0.0, -0.03, 0.0), part)
    assert bears, report
    assert report['opposite_sides']
    assert all(entry['over_face'] and entry['over_length']
               and entry['on_its_side'] for entry in report['pads'])


def test_pad_bearing_rejects_a_close_that_rode_over_the_top_face():
    """A close 40 mm high presses the part's top, not its faces -- no pinch.

    This is the measured failure this check exists for: the pads sit above the
    part's 20 mm faces, contact its top corners, and the lift leaves it on its
    support while every other number (jaw lag, contact detection) still reads
    like a grasp.
    """
    part = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    bears, report = gs.pad_bearing((0.0, 0.03, 0.04), (0.0, -0.03, 0.04), part)
    assert not bears
    assert all(not entry['over_face'] for entry in report['pads'])


def test_pad_bearing_rejects_a_close_that_only_caught_one_side():
    """Both pads on the same side of the part is not a straddle.

    The two plates are mirror images, so a mis-alignment that puts them on one
    side cannot pinch at all -- and, read from the sim, it looks like a close
    that stalled on something.
    """
    part = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    bears, report = gs.pad_bearing((0.0, 0.03, 0.0), (0.0, 0.05, 0.0), part)
    assert not bears
    assert not report['opposite_sides']


def test_pad_bearing_rejects_a_pad_past_the_end_of_the_part():
    """A plate beyond the part's 0.18 m length is on air, not on the part.

    The part is 0.18 m long, so an alignment error along *that* axis is
    harmless -- until the plate runs off the end entirely, which this rejects.
    """
    part = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    bears, _ = gs.pad_bearing((0.2, 0.03, 0.0), (0.2, -0.03, 0.0), part)
    assert not bears


def test_pad_midpoint_jaw_delta_matches_the_poses_it_predicts():
    """``jaw_delta`` predicts the pads at another angle from the measured poses.

    The approach is planned with the jaws *open*, but the grip depends on where
    the pads will be when they *close*: feeding the rotation the mimic will
    apply (``+q`` upper, ``-q`` lower) has to reproduce the pads the sim would
    report after that motion, or the alignment would aim at the wrong place.
    """
    for jaw_angle, delta in ((-1.5, 1.4), (-1.5, 1.5), (-1.0, 0.75)):
        rotation = (0.0, math.sin(jaw_angle / 2.0), 0.0,
                    math.cos(jaw_angle / 2.0))
        moved_upper = ((0.05, 0.03337, 0.05),
                       (0.0, math.sin((jaw_angle + delta) / 2.0), 0.0,
                        math.cos((jaw_angle + delta) / 2.0)))
        moved_lower = ((0.05, 0.03337, -0.05),
                       (0.0, math.sin(-(jaw_angle + delta) / 2.0), 0.0,
                        math.cos(-(jaw_angle + delta) / 2.0)))
        predicted = gs.pad_midpoint(
            ((0.05, 0.03337, 0.05), rotation),
            ((0.05, 0.03337, -0.05),
             (0.0, -rotation[1], 0.0, rotation[3])),
            delta)
        actual = gs.pad_midpoint(moved_upper, moved_lower)
        assert tuple(predicted) == pytest.approx(tuple(actual), abs=1e-9)


def test_clear_goal_constraints_restores_every_parameter_the_sequence_sets():
    """RULING M27: the sequence restores cartesian_goal exactly as found.

    ``set_goal_constraints`` tightens the axis gate and
    ``_move_preserving_grip``
    sets loaded-transport velocity/acceleration scaling (and sets the orientation
    hold and refine seed). ``clear_goal_constraints`` must put back *all* of
    them, including ``axis_min_dot`` and both scaling factors -- previously it
    left the next caller with the 0.95 gate and 1.0 scaling. The restored
    values are the node's declared defaults, imported from ``cartesian_goal``.
    """
    sequencer = object.__new__(gs.GraspSequencer)
    calls = []
    sequencer._set_parameters = (
        lambda node_name, values: calls.append((node_name, values)))
    sequencer.set_goal_constraints()
    sequencer.clear_goal_constraints()
    assert [name for name, _ in calls] == [gs.CARTESIAN_GOAL_NODE] * 2
    set_values = calls[0][1]
    clear_values = calls[1][1]
    assert set(set_values) <= set(clear_values), (
        'parameters set by the sequence and not restored: %r'
        % sorted(set(set_values) - set(clear_values)))
    # The two groups M27 found leaking, plus the per-leg keys written by
    # _move_preserving_grip (orientation hold / refine seed / both scalings).
    for name in ('axis_min_dot', 'max_velocity_scaling_factor',
                 'max_acceleration_scaling_factor', 'orientation_hold_rad',
                 'orientation_hold_ref_joints', 'refine_seed',
                 'prefer_local_seed_goal'):
        assert name in clear_values, name
    assert clear_values['orientation_hold_ref_joints'][1] == []
    assert clear_values['prefer_local_seed_goal'][1] is False
    assert clear_values['axis_min_dot'][1] == gs.DEFAULT_AXIS_MIN_DOT
    assert (clear_values['max_velocity_scaling_factor'][1]
            == gs.DEFAULT_VELOCITY_SCALING)
    assert (clear_values['max_acceleration_scaling_factor'][1]
            == gs.DEFAULT_ACCELERATION_SCALING)
    # The defaults are the ones the goal node actually declares (0.9 / 0.5 /
    # 0.5), not the tighter values the sequence uses.
    assert clear_values['axis_min_dot'][1] == pytest.approx(0.9)
    assert clear_values['max_velocity_scaling_factor'][1] == pytest.approx(0.5)
    assert (clear_values['max_acceleration_scaling_factor'][1]
            == pytest.approx(0.5))

    # Exercise the REAL _set_parameters serializer too (mocking _set_parameters
    # above hid a missing PARAMETER_BOOL branch from fast CI, failing only in
    # sim with 'unsupported parameter type 1' at set_goal_constraints).
    from rcl_interfaces.msg import ParameterType as PT
    seq_real = object.__new__(gs.GraspSequencer)
    sent = []

    class _FakeParamClient:
        srv_name = '/fake/set_parameters'

    def _fake_call(client, request, timeout=None):
        sent.append(request)
        return type('Resp', (), {
            'results': [type('R', (), {'successful': True, 'reason': ''})()]})

    seq_real._client = lambda srv_type, name: _FakeParamClient()
    seq_real._call = _fake_call
    seq_real.set_goal_constraints()
    seq_real.clear_goal_constraints()
    gs.GraspSequencer._set_parameters(seq_real, gs.CARTESIAN_GOAL_NODE, {
        'prefer_local_seed_goal': (PT.PARAMETER_BOOL, True)})
    assert len(sent) == 3
    for req in sent:
        by_name = {p.name: p.value for p in req.parameters}
        if 'prefer_local_seed_goal' in by_name:
            pv = by_name['prefer_local_seed_goal']
            assert pv.type == PT.PARAMETER_BOOL
            assert isinstance(pv.bool_value, bool)
    assert sent[0].parameters and True in [
        p.value.bool_value for p in sent[2].parameters
        if p.name == 'prefer_local_seed_goal']


def test_failing_verdicts_make_the_result_unsuccessful():
    """A failing verdict (not a stage) is part of ``GraspResult.success``.

    ``jaws_stalled_on_part`` and ``pad_bearing`` are recorded through
    :meth:`GraspSequencer._verdict` so a close on air or a non-bearing pinch
    cannot be reported as a success while the later stages still produce
    evidence. This pins that each failing verdict flips ``success`` to False.
    """
    sequencer = object.__new__(gs.GraspSequencer)
    sequencer._log = lambda message: None
    cases = (
        ('jaws_stalled_on_part', (-0.05, None),
         lambda value: (value[1] is not None, 'closed on air')),
        ('pad_bearing', (False, 'pads missed the face'),
         lambda value: (value[0], value[1])),
    )
    for name, value, acceptable in cases:
        result = gs.GraspResult()
        sequencer._verdict(result, name, lambda value=value: value, acceptable)
        assert not result.success, '%s failure did not fail success' % name
        assert [stage[0] for stage in result.failures] == [name]


def test_part_followed_verdict_fails_success_when_the_part_is_not_carried():
    """A part that did not move/rise makes ``part_followed`` fail ``success``.

    Constructs the result ``_record_grasp_checks`` reads: identical relative
    poses and an unmoved part satisfy no acceptance threshold, so the
    verdict is
    recorded Failed and ``GraspResult.success`` is False. The control case
    (same carried result with a 0.035 m rise and 0.12 m displacement) is True.
    """
    sequencer = object.__new__(gs.GraspSequencer)
    sequencer._log = lambda message: None
    identity = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    unit_orientation = (0.0, 0.0, 0.0, 1.0)
    result = gs.GraspResult()
    result.relative_pose_after_close = identity
    result.relative_pose_after_carry = identity
    result.object_pose_after_close = ((0.0, 0.0, 0.0), unit_orientation)
    result.object_pose_after_carry = ((0.0, 0.0, 0.0), unit_orientation)
    sequencer._record_grasp_checks(result)
    assert not result.success
    assert [stage[0] for stage in result.failures] == ['part_followed']

    carried = gs.GraspResult()
    carried.relative_pose_after_close = identity
    carried.relative_pose_after_carry = identity
    carried.object_pose_after_close = ((0.0, 0.0, 0.0), unit_orientation)
    carried.object_pose_after_carry = ((0.12, 0.0, 0.035), unit_orientation)
    sequencer._record_grasp_checks(carried)
    assert carried.success


def test_within_orientation_hold_anchors_to_fixed_reference_not_per_seed():
    """A drifted seed must not let a candidate drift another hold past anchor."""
    from robot_moveit.cartesian_goal import _within_orientation_hold

    def z_rot(deg):
        rad = math.radians(deg)
        c, s = math.cos(rad), math.sin(rad)
        return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]

    def z_quat(deg):
        rad = math.radians(deg / 2.0)
        return (0.0, 0.0, math.sin(rad), math.cos(rad))

    ref_q = z_quat(0.0)
    seed_q = z_quat(6.0)
    hold = math.radians(5.0)
    rot_10deg = z_rot(10.0)

    assert _within_orientation_hold(rot_10deg, seed_q, hold)
    assert not _within_orientation_hold(
        rot_10deg, seed_q, hold, hold_reference_quaternion=ref_q)
    assert _within_orientation_hold(
        z_rot(3.0), seed_q, hold, hold_reference_quaternion=ref_q)


def test_move_preserving_grip_captures_hold_reference_once_across_legs():
    """Across legs, hold reference stays fixed while refine_seed tracks pose."""
    from types import SimpleNamespace

    sequencer = object.__new__(gs.GraspSequencer)
    sequencer._hold_ref_joints = None
    seeds = iter([
        [0.1, -0.2, 0.3, 0.4, 0.5],
        [0.25, -0.15, 0.35, 0.45, 0.55],
    ])
    sequencer.achieved_arm_joints = lambda: list(next(seeds))
    writes = []
    sequencer._set_parameters = lambda node_name, values: writes.append(values)
    sequencer._log = lambda *args, **kwargs: None
    sequencer.move_to_world = (
        lambda point, **scaling: SimpleNamespace(message='ok'))

    def _no_sim(*args, **kwargs):
        raise gs.SequenceError('unit test: no sim')

    sequencer.pad_midpoint_world = _no_sim
    sequencer.object_world_point = _no_sim
    sequencer.grip_geometry = _no_sim
    sequencer.jaw_angle = _no_sim

    sequencer._move_preserving_grip((0.2, -0.2, 0.7))
    sequencer._move_preserving_grip((0.18, -0.2, 0.73))

    first_ref = writes[0]['orientation_hold_ref_joints'][1]
    second_ref = writes[1]['orientation_hold_ref_joints'][1]
    assert writes[0]['prefer_local_seed_goal'][1] is True
    assert writes[1]['prefer_local_seed_goal'][1] is True
    assert first_ref == [0.1, -0.2, 0.3, 0.4, 0.5]
    assert second_ref == first_ref
    assert writes[0]['refine_seed'][1] == [0.1, -0.2, 0.3, 0.4, 0.5]
    assert writes[1]['refine_seed'][1] == [0.25, -0.15, 0.35, 0.45, 0.55]


def _fake_lift_sequencer(initial_z=0.665, track_fraction=1.0):
    """Build an unbound-``GraspSequencer`` lift harness with virtual pad z."""
    from types import MethodType, SimpleNamespace

    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *args, **kwargs: None
    state = {'z': float(initial_z)}

    def _move(goal, **kwargs):
        target_z = float(goal[2])
        state['z'] += (target_z - state['z']) * track_fraction
        return SimpleNamespace(message='ok')

    seq.pad_midpoint_world = lambda: (0.25, -0.25, state['z'])
    seq._move_preserving_grip = _move
    seq._stage = MethodType(gs.GraspSequencer._stage, seq)
    return seq, result_for_lift(), state


def result_for_lift():
    return gs.GraspResult()


def test_outer_lift_reaches_target_despite_partial_leg_tracking():
    # Arm achieves only 40% of every commanded step (severe shortfall):
    # outer loop must still raise pads to target within LIFT_STOP_TOL_M.
    seq, result, state = _fake_lift_sequencer(track_fraction=0.4)
    origin_z = state['z']
    seq._lift_pads_by_height(
        result, gs.LIFT_TARGET_RISE_M, (0.25, -0.25, origin_z),
        velocity_scaling=None, acceleration_scaling=None)

    achieved_rise = state['z'] - origin_z
    assert achieved_rise >= gs.LIFT_TARGET_RISE_M - gs.LIFT_STOP_TOL_M - 1e-9
    assert achieved_rise > 0.05
    names = [name for name, ok, _ in result.stages if ok]
    assert names == ['lift_%d' % i for i in range(len(names))]
    assert len(names) >= 4  # needed more legs than the old fixed 3-step list


def test_outer_lift_stops_bounded_on_stall_or_max_legs():
    # 0% progress -> stops after LIFT_STALL_LEGS legs (never loops forever).
    seq_stall, result_stall, _ = _fake_lift_sequencer(track_fraction=0.0)
    seq_stall._lift_pads_by_height(
        result_stall, gs.LIFT_TARGET_RISE_M, (0.25, -0.25, 0.665),
        velocity_scaling=None, acceleration_scaling=None)
    stall_legs = [s for s in result_stall.stages if s[0].startswith('lift_')]
    assert len(stall_legs) == gs.LIFT_STALL_LEGS

    # Tiny 3 mm per leg progress (> 2 mm stall threshold) never finishes 70 mm
    # target -> must stop at LIFT_MAX_LEGS budget, bounded.
    seq_cap, result_cap, state_cap = _fake_lift_sequencer(track_fraction=1.0)

    def _tiny_move(goal, **kwargs):
        state_cap['z'] += 0.003
        return 'ok'

    seq_cap._move_preserving_grip = _tiny_move
    seq_cap._lift_pads_by_height(
        result_cap, gs.LIFT_TARGET_RISE_M, (0.25, -0.25, 0.665),
        velocity_scaling=None, acceleration_scaling=None)
    cap_legs = [s for s in result_cap.stages if s[0].startswith('lift_')]
    assert len(cap_legs) == gs.LIFT_MAX_LEGS


def test_cartesian_goal_param_writes_replay_static_constraints_after_respawn():
    """Parameter-only writes keep the sequence's search constraints active.

    If the launch respawns ``cartesian_goal`` after a C++ crash, the next
    parameter write must also replay the pad offset, approach/grasp axes,
    orientation preference and refinement budget so the node never plans with
    its defaults mid-sequence. ``clear_goal_constraints`` still drops the
    replay and restores the defaults.
    """
    from rcl_interfaces.msg import ParameterType as PT

    seq = object.__new__(gs.GraspSequencer)
    seq._hold_ref_joints = None
    sent = []

    class _FakeParamClient:
        srv_name = '/fake/set_parameters'

    def _fake_call(client, request, timeout=None):
        sent.append(request)
        return type('Resp', (), {
            'results': [type('R', (), {'successful': True, 'reason': ''})()]})

    seq._client = lambda srv_type, name: _FakeParamClient()
    seq._call = _fake_call
    seq.set_goal_constraints()
    gs.GraspSequencer._set_parameters(seq, gs.CARTESIAN_GOAL_NODE, {
        'refine_seed': (PT.PARAMETER_DOUBLE_ARRAY, [0.1, 0.2])})
    names = {p.name for p in sent[-1].parameters}
    assert {
        'approach_axis', 'grasp_axis', 'axis_min_dot',
        'prefer_orientation', 'goal_offset', 'ik_refine_iterations',
        'refine_seed',
    } <= names
    assert seq._cartesian_static_params is not None

    seq.clear_goal_constraints()
    clear_names = {p.name for p in sent[-1].parameters}
    assert 'goal_offset' in clear_names
    assert seq._cartesian_static_params is None
    # After clear, a later write is no longer merged with stale constraints.
    gs.GraspSequencer._set_parameters(seq, gs.CARTESIAN_GOAL_NODE, {
        'refine_seed': (PT.PARAMETER_DOUBLE_ARRAY, [])})
    assert [p.name for p in sent[-1].parameters] == ['refine_seed']


def test_param_write_retries_once_after_goal_server_respawn():
    """A cartesian_goal crash during SetParameters retries on the respawn."""
    from types import SimpleNamespace

    seq = object.__new__(gs.GraspSequencer)
    seq._cartesian_static_params = None
    seq._log = lambda *a, **k: None
    waits = []
    seq._wait_for_cartesian_goal_service = lambda timeout_s=120.0: waits.append(
        timeout_s)
    calls = {'n': 0}

    class _FakeParamClient:
        srv_name = '/cartesian_goal/set_parameters'

    seq._client = lambda srv_type, name: _FakeParamClient()

    def _call(client, request, timeout=None):
        calls['n'] += 1
        if calls['n'] == 1:
            exc = gs.SequenceError('server went away')
            exc.server_lost = True
            raise exc
        return SimpleNamespace(results=[
            SimpleNamespace(successful=True, reason='')])

    seq._call = _call
    seq._set_parameters(gs.CARTESIAN_GOAL_NODE, {
        'refine_seed': (gs.ParameterType.PARAMETER_DOUBLE_ARRAY, [0.1])})
    assert calls['n'] == 2 and len(waits) == 1
    assert 'refine_seed' in seq._last_cartesian_params


def test_move_to_retries_once_after_goal_server_respawn():
    """A crash during a CartesianGoal call retries after replaying params."""
    from types import SimpleNamespace

    seq = object.__new__(gs.GraspSequencer)
    seq._side = 'right'
    seq._cartesian_static_params = None
    seq._last_cartesian_params = {
        'prefer_local_seed_goal': (
            gs.ParameterType.PARAMETER_BOOL, True)}
    seq._log = lambda *a, **k: None
    waits = []
    seq._wait_for_cartesian_goal_service = lambda timeout_s=120.0: waits.append(
        timeout_s)
    replays = []
    seq._set_parameters = lambda node_name, values: replays.append(
        (node_name, dict(values)))
    calls = {'n': 0}

    class _FakeGoalClient:
        srv_name = '/cartesian_goal/cartesian_goal'

    seq._client = lambda srv_type, name: _FakeGoalClient()

    def _call(client, request, timeout=None):
        calls['n'] += 1
        if calls['n'] == 1:
            exc = gs.SequenceError('server went away')
            exc.server_lost = True
            raise exc
        return SimpleNamespace(success=True, status=0, message='ok')

    seq._call = _call
    response = seq.move_to((0.2, -0.1, 0.7))
    assert response.success and calls['n'] == 2 and len(waits) == 1
    assert replays and replays[0][0] == gs.CARTESIAN_GOAL_NODE
    assert 'prefer_local_seed_goal' in replays[0][1]


def test_service_call_returns_immediately_when_future_already_done():
    """_call checks done() before spinning so completed replies cost 0 ticks."""
    from types import SimpleNamespace

    seq = object.__new__(gs.GraspSequencer)
    expected = SimpleNamespace(value=42)
    future = SimpleNamespace(done=lambda: True, result=lambda: expected)

    class _Client:
        srv_name = '/unit_fake_service'

        def service_is_ready(self):
            return True

        def call_async(self, request):
            return future

    def _no_spin(_s):
        raise AssertionError('_spin must not run when future is already done')

    seq._spin = _no_spin
    got = seq._call(_Client(), object(), timeout=1.0)
    assert got is expected


def test_stage_records_wall_durations_and_summary():
    """_stage records non-negative wall durations into GraspResult audit."""
    result = gs.GraspResult()
    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *args, **kwargs: None
    out = seq._stage(result, 'unit_stage_a', lambda: 7)
    assert out == 7
    assert result.stage_durations['unit_stage_a'] >= 0.0
    assert 'unit_stage_a=' in gs.stage_timing_summary(result)


def test_set_jaw_repeat_s_zero_streams_without_inter_spin():
    """Fine-close repeat_s=0 streams samples with zero set_jaw spin sleeps."""
    seq = object.__new__(gs.GraspSequencer)
    sent = []
    spins = []
    seq._command_pub = type('P', (), {'publish': lambda self, m: sent.append(list(m.data))})()
    seq._spin = lambda s: spins.append(s)
    seq._column_lift = 0.3
    seq._wait_for_column_lift = lambda: None
    seq._log = lambda *a, **k: None

    seq.set_jaw(-0.2, repeat_s=0.0)
    assert len(sent) == 2 and spins == []
    assert sent[0] == sent[1] and sent[0][2] == -0.2


def test_set_jaw_default_keeps_three_sample_spaced_publish():
    """Default set_jaw repeat_s keeps original 3x0.1 s startup behavior."""
    seq = object.__new__(gs.GraspSequencer)
    sent = []
    spins = []
    seq._command_pub = type('P', (), {'publish': lambda self, m: sent.append(list(m.data))})()
    seq._spin = lambda s: spins.append(s)
    seq._column_lift = 0.3
    seq._wait_for_column_lift = lambda: None
    seq._log = lambda *a, **k: None

    seq.set_jaw(-0.2)
    assert len(sent) == 3 and spins == [0.1, 0.1, 0.1]


def test_loaded_transport_scaling_gentler_than_unloaded_default():
    """Loaded transport scaling stays below the node's unloaded 0.5 defaults."""
    assert 0.0 < gs.LIFT_VELOCITY_SCALING < gs.DEFAULT_VELOCITY_SCALING
    assert 0.0 < gs.LIFT_ACCELERATION_SCALING < gs.DEFAULT_ACCELERATION_SCALING


def test_move_preserving_grip_disables_uncompensated_base_retry():
    """Loaded grip-preserving legs never ask for uncompensated base retry."""
    from types import SimpleNamespace

    seq = object.__new__(gs.GraspSequencer)
    seq._hold_ref_joints = None
    seq.achieved_arm_joints = lambda: [0.1, 1.0, 1.5, -0.5, 0.2]
    seq._set_parameters = lambda *a, **k: None
    seq._log = lambda *a, **k: None
    calls = []

    def _m2w(point, **kwargs):
        calls.append((point, kwargs))
        return SimpleNamespace(message='ok')

    seq.move_to_world = _m2w
    seq._move_preserving_grip((0.2, -0.25, 0.7))
    assert len(calls) == 1
    assert calls[0][1].get('allow_nominal_fallback') is False
    assert seq._hold_ref_joints == [0.1, 1.0, 1.5, -0.5, 0.2]


def test_move_to_world_nominal_retry_switch_exact():
    """Disabled switch raises first failure without retry; default still retries."""
    from types import SimpleNamespace

    for allow, expect_ok in ((False, False), (True, True)):
        seq = object.__new__(gs.GraspSequencer)
        seq._log = lambda *a, **k: None
        seq._goal_point = lambda wp: (float(wp[0]) + 0.05, float(wp[1]), float(wp[2]))
        calls = []

        def _move_to(pt, **kwargs):
            calls.append(tuple(pt))
            if len(calls) == 1:
                raise gs.SequenceError('local branch miss')
            return SimpleNamespace(message='ok-retry')

        seq.move_to = _move_to
        if allow:
            out = seq.move_to_world(
                (0.2, -0.2, 0.7), allow_nominal_fallback=allow)
            assert out.message == 'ok-retry' and len(calls) == 2
            assert calls[0] == (0.25, -0.2, 0.7)
            assert calls[1] == (0.2, -0.2, 0.7)
        else:
            with pytest.raises(gs.SequenceError, match='local branch miss'):
                seq.move_to_world(
                    (0.2, -0.2, 0.7), allow_nominal_fallback=allow)
            assert len(calls) == 1 and calls[0] == (0.25, -0.2, 0.7)


def test_carry_xy_step_pure_bounds():
    """carry_xy_step stops within tolerance, caps step and never overshoots."""
    assert gs.carry_xy_step((0.20, -0.25), (0.204, -0.252),
                            tolerance=0.008) == (0.0, 0.0)
    dx, dy = gs.carry_xy_step((0.25, -0.25), (0.10, -0.25))
    assert dx == pytest.approx(-gs.CARRY_LEG_STEP_M)
    assert dy == pytest.approx(0.0)
    # Within default tolerance band (0.01 m <= 0.012 m) helper stops at zero.
    assert gs.carry_xy_step((0.25, -0.25), (0.24, -0.25)) == (0.0, 0.0)
    # With explicit tighter tolerance and target smaller than step cap -> exact landing.
    dx2, dy2 = gs.carry_xy_step((0.25, -0.25), (0.24, -0.25), tolerance=0.002)
    assert (0.25 + dx2) == pytest.approx(0.24)
    assert dy2 == pytest.approx(0.0)


def _fake_closed_carry_seq(move_frac=1.0, drop_at_leg=None, stall=False,
                           start=(0.253, -0.253, 0.722)):
    from types import MethodType

    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    seq._stage = MethodType(gs.GraspSequencer._stage, seq)
    state = {'pads': list(start), 'obj': list(start),
             'legs': 0, 'jaw': -0.080}
    obj0 = list(start)

    seq.pad_midpoint_world = lambda: list(state['pads'])
    seq.object_world_point = lambda: list(state['obj'])
    seq.jaw_angle = lambda: float(state['jaw'])

    def _move(goal, **kwargs):
        state['legs'] += 1
        px, py, pz = state['pads']
        if not stall:
            nx = px + move_frac * (goal[0] - px)
            ny = py + move_frac * (goal[1] - py)
            nz = pz + move_frac * (goal[2] - pz)
            ox = state['obj'][0] + (nx - px)
            oy = state['obj'][1] + (ny - py)
            oz = state['obj'][2] + (nz - pz)
            state['pads'] = [nx, ny, nz]
            state['obj'] = [ox, oy, oz]
        if drop_at_leg is not None and state['legs'] == drop_at_leg:
            state['obj'][2] = obj0[2] - 0.070  # back on support
            state['jaw'] = -0.030

    seq._move_preserving_grip = _move
    result = gs.GraspResult()
    result.object_pose_after_close = (
        (0.253, -0.253, start[2] - 0.070), (0.0, 0.0, 0.0, 1.0))
    return seq, result, state


def test_closed_loop_carry_converges_above_displacement_floor():
    seq, result, state = _fake_closed_carry_seq(move_frac=0.65)
    history = seq._carry_object_closed_loop(result)
    carry_stages = [s for s in result.stages if s[0].startswith('carry_')]
    assert carry_stages and all(ok for _n, ok, _d in carry_stages)
    net_dx = 0.253 - state['obj'][0]
    # Object -x travel converges near target neighbourhood.
    assert 0.08 <= net_dx <= gs.CARRY_TARGET_DX_M + 0.01
    # 3D displacement from after-close pose exceeds the 0.10 m acceptance floor.
    z0 = result.object_pose_after_close[0][2]
    disp3d = ((state['obj'][0] - 0.253) ** 2
              + (state['obj'][1] - (-0.253)) ** 2
              + (state['obj'][2] - z0) ** 2) ** 0.5
    assert disp3d >= 0.10
    assert len(history) == len(carry_stages) < gs.CARRY_MAX_LEGS


def test_closed_loop_carry_stops_bounded_on_stall():
    seq, result, state = _fake_closed_carry_seq(stall=True)
    seq._carry_object_closed_loop(result)
    carry_stages = [s for s in result.stages if s[0].startswith('carry_')]
    assert len(carry_stages) == gs.CARRY_STALL_LEGS


def test_closed_loop_carry_drop_guard_stops_empty_jaw_walk():
    seq, result, state = _fake_closed_carry_seq(move_frac=0.9, drop_at_leg=2)
    seq._carry_object_closed_loop(result)
    carry_stages = [s for s in result.stages if s[0].startswith('carry_')]
    # Executed leg 0 and leg 1 (drop on leg 2 counting from 1); next iteration
    # sees dropped object height and breaks BEFORE running another arm leg.
    assert len(carry_stages) == 2
    assert state['legs'] == 2
    # Honest audit: sequence itself still leaves verdict judgement to
    # _record_grasp_checks, which must fail this dropped carry.
    result.object_pose_after_carry = (
        tuple(state['obj']), (0.0, 0.0, 0.0, 1.0))
    seq._record_grasp_checks(result)
    verdicts = [s for s in result.stages if s[0] == 'part_followed']
    assert verdicts and verdicts[-1][1] is False


def _fake_flat_jaw_align_seq(side='right'):
    from types import MethodType

    seq = object.__new__(gs.GraspSequencer)
    seq._side = side
    seq._object_id = gs.OBJECT_ID
    seq._log = lambda *a, **k: None
    seq._hold_ref_joints = None
    seq._spin = lambda s: None
    seq._set_parameters = lambda node, values: seq_param_writes.append(
        (node, dict(values)))
    seq.set_refine_seed = MethodType(gs.GraspSequencer.set_refine_seed, seq)
    seq._move_preserving_grip = MethodType(
        gs.GraspSequencer._move_preserving_grip, seq)

    state = {'pads': [0.260, -0.248, 0.668]}
    target_obj = (0.253, -0.255, 0.6527)

    def _move_to_world(pt, **kwargs):
        from types import SimpleNamespace
        # Simulate realistic local arm tracking toward the base-compensated goal.
        for k in range(3):
            state['pads'][k] += 0.85 * (pt[k] - state['pads'][k])
        return SimpleNamespace(success=True, message='ok')

    seq.move_to_world = _move_to_world
    seq.pad_midpoint_world = lambda aim=None: list(state['pads'])
    seq._sim_body_pose = lambda name: (
        target_obj, (0.0, 0.0, 0.0, 1.0))
    seq.base_world_pose = lambda: ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    seq.achieved_arm_joints = lambda: [0.2, 1.1, 2.0, -1.0, -0.02]
    seq_param_writes = []
    return seq, seq_param_writes


def test_align_right_arm_uses_local_6d_flat_jaw_and_restores_params():
    seq, writes = _fake_flat_jaw_align_seq(side='right')
    goal, history = seq.align_pads_to_object(gs.GRASP_TARGET)
    assert history and history[-1][1] <= gs.ALIGN_TOLERANCE_M
    assert len(history) < gs.ALIGN_MAX_ITERATIONS
    # Clean flat-jaw anchor retained for lift/carry _move_preserving_grip.
    assert seq._hold_ref_joints == list(gs.GRIP_REFERENCE_JOINTS)

    arm_writes = [w for n, w in writes if n == gs.CARTESIAN_GOAL_NODE]
    first = arm_writes[0]
    assert first['prefer_local_seed_goal'][1] is True
    assert first['orientation_hold_rad'][1] == pytest.approx(
        gs.GRIP_ORIENTATION_HOLD_RAD)
    assert first['orientation_hold_ref_joints'][1] == list(
        gs.GRIP_REFERENCE_JOINTS)
    # Restored in finally after align completes (no leaked align-only hold).
    last = arm_writes[-1]
    assert last['prefer_local_seed_goal'][1] is False
    assert last['orientation_hold_rad'][1] == 0.0
    assert last['orientation_hold_ref_joints'][1] == []

    # Subsequent _move_preserving_grip leg keeps the clean flat-jaw anchor.
    seq._move_preserving_grip((0.23, -0.253, 0.70))
    mpg_write = [w for n, w in writes if 'prefer_local_seed_goal' in w][-1]
    assert mpg_write['prefer_local_seed_goal'][1] is True
    assert mpg_write['orientation_hold_ref_joints'][1] == list(
        gs.GRIP_REFERENCE_JOINTS)


def test_align_non_right_side_keeps_existing_parameters():
    from types import MethodType
    seq, writes = _fake_flat_jaw_align_seq(side='left')
    seq.set_goal_constraints = MethodType(gs.GraspSequencer.set_goal_constraints, seq)
    seq.set_goal_constraints()
    writes.clear()
    seq.align_pads_to_object(gs.GRASP_TARGET)
    # No align-start batch setting orientation_hold_ref_joints on non-right.
    assert seq._hold_ref_joints is None
    for w in writes:
        if 'prefer_local_seed_goal' in w:
            assert w['prefer_local_seed_goal'][1] is not True


def test_carry_leg_once_ik_ceiling_stops_cleanly_without_failed_stage():
    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    seq._stage = __import__('types').MethodType(gs.GraspSequencer._stage, seq)
    calls = {'n': 0}

    def _move(goal, **kwargs):
        calls['n'] += 1
        if calls['n'] == 3:
            raise gs.SequenceError(
                'goal (0.15, -0.25, 0.72) failed: status=3 no arm configuration '
                'puts the gripper within 0.02 m of (0.15, -0.25, 0.73)')

    seq._move_preserving_grip = _move
    seq.object_world_point = lambda: (0.18 - 0.02 * calls['n'], -0.253, 0.72)
    result = gs.GraspResult()
    assert seq._carry_leg_once(result, 0, (0.22, -0.25, 0.72), -0.02) is not None
    assert seq._carry_leg_once(result, 1, (0.20, -0.25, 0.72), -0.02) is not None
    out = seq._carry_leg_once(result, 2, (0.18, -0.25, 0.72), -0.02)
    assert out is None
    # Only the two executed ok legs remain in the audit trail; no failed or fake leg.
    assert len(result.stages) == 2
    assert result.failures == []
    assert [s[0] for s in result.stages] == ['carry_0', 'carry_1']


def test_carry_leg_once_retries_goal_state_invalid_with_half_step():
    """GOAL_STATE_INVALID retries a half x step without lateral bias."""
    from types import MethodType

    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    seq._stage = MethodType(gs.GraspSequencer._stage, seq)
    goals = []

    def _move(goal, **kwargs):
        goals.append(tuple(goal))
        if len(goals) == 1:
            raise gs.SequenceError(
                'goal failed: status=3 plan failed: error_code=-27, '
                'contacts=0 (GOAL_STATE_INVALID)')
        return None

    seq._move_preserving_grip = _move
    seq.pad_midpoint_world = lambda: [0.20, -0.25, 0.72]
    seq.object_world_point = lambda: [0.195, -0.25, 0.71]
    result = gs.GraspResult()
    out = seq._carry_leg_once(result, 0, (0.182, -0.265, 0.726), -0.018)
    assert out is not None
    assert len(goals) == 2
    assert goals[1][0] == pytest.approx(0.20 - 0.009)
    assert goals[1][1] == pytest.approx(-0.25)
    assert goals[1][2] == pytest.approx(0.726)
    assert result.stages and result.stages[-1][0] == 'carry_0'
    assert result.stages[-1][1] is True


def test_carry_leg_once_non_ik_error_still_fails_stage_and_raises():
    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    seq._stage = __import__('types').MethodType(gs.GraspSequencer._stage, seq)

    def _move(goal, **kwargs):
        raise gs.SequenceError('goal failed: status=2 collision in planning scene')

    seq._move_preserving_grip = _move
    seq.object_world_point = lambda: (0.2, -0.25, 0.72)
    result = gs.GraspResult()
    with pytest.raises(gs.SequenceError):
        seq._carry_leg_once(result, 0, (0.18, -0.25, 0.72), -0.02)
    assert result.failures and result.stages[-1][0] == 'carry_0'


def test_align_flat_jaw_anchor_false_opt_out_keeps_hold_ref_none():
    """Opt-out runs original align and leaves _hold_ref_joints None for lift capture."""
    seq, writes = _fake_flat_jaw_align_seq(side='right')
    seq.set_goal_constraints = __import__('types').MethodType(
        gs.GraspSequencer.set_goal_constraints, seq)
    seq.set_goal_constraints()
    assert seq._hold_ref_joints is None
    writes.clear()
    goal, history = seq.align_pads_to_object(gs.GRASP_TARGET, flat_jaw_anchor=False)
    assert history and history[-1][1] <= gs.ALIGN_TOLERANCE_M
    assert seq._hold_ref_joints is None
    for _n, w in writes:
        if 'orientation_hold_ref_joints' in w:
            # Only refine_seed writes in loop; no flat-jaw hold ref batch set.
            assert w['orientation_hold_ref_joints'][1] == []


def test_align_custom_hold_ref_joints_override_and_default_preserved():
    """Custom hold_ref_joints reaches hold params; default stays GRIP_REFERENCE."""
    anchor = (0.478, 1.025, 1.727, -0.447, -0.021)
    seq, writes = _fake_flat_jaw_align_seq(side='right')
    goal, history = seq.align_pads_to_object(
        gs.GRASP_TARGET, hold_ref_joints=anchor)
    assert history and history[-1][1] <= gs.ALIGN_TOLERANCE_M
    assert seq._hold_ref_joints == list(anchor)
    batches = [w for _n, w in writes if 'orientation_hold_ref_joints' in w]
    assert batches[0]['orientation_hold_ref_joints'][1] == list(anchor)
    assert batches[0]['orientation_hold_rad'][1] == gs.GRIP_ORIENTATION_HOLD_RAD

    seq2, writes2 = _fake_flat_jaw_align_seq(side='right')
    seq2.align_pads_to_object(gs.GRASP_TARGET)
    assert seq2._hold_ref_joints == list(gs.GRIP_REFERENCE_JOINTS)
    b2 = [w for _n, w in writes2 if 'orientation_hold_ref_joints' in w]
    assert b2[0]['orientation_hold_ref_joints'][1] == list(gs.GRIP_REFERENCE_JOINTS)


def test_closed_loop_carry_retries_small_pure_x_on_single_ik_ceiling():
    """One local IK ceiling miss retries smaller pure -x leg, not immediate stop."""
    seq, result, state = _fake_closed_carry_seq(move_frac=1.0)
    real_move = seq._move_preserving_grip
    seen_goals = []
    failures_left = {'n': 1}

    def _move_with_one_ik_miss(goal, **kwargs):
        seen_goals.append(tuple(goal))
        if failures_left['n'] > 0 and len(seen_goals) >= 2:
            failures_left['n'] -= 1
            raise gs.SequenceError(
                'goal failed: status=3 no arm configuration puts the gripper '
                'within 0.02 m of target')
        return real_move(goal, **kwargs)

    seq._move_preserving_grip = _move_with_one_ik_miss
    history = seq._carry_object_closed_loop(result)
    # Carry continued after the single NO_IK ceiling leg instead of breaking:
    assert failures_left['n'] == 0
    assert len(history) >= 2
    # Retry leg (immediately after first NO_IK attempt) was pure -x (dy == 0)
    # and smaller step cap:
    # seen_goals[0] normal leg 0, seen_goals[1] failed 18mm attempt,
    # seen_goals[2] pure -x retry:
    assert len(seen_goals) >= 3
    # Carry stage names and history indices stay contiguous from 0:
    carry_names = [s[0] for s in result.stages if s[0].startswith('carry_')]
    assert carry_names == [f'carry_{i}' for i in range(len(carry_names))]
    assert [h[0] for h in history] == list(range(len(history)))
    assert all(ok for _n, ok, _d in result.stages)


def test_closed_loop_carry_stops_after_bounded_consecutive_ik_ceilings():
    """Persistent consecutive NO_IK ceilings stop cleanly within small budget."""
    seq, result, _state = _fake_closed_carry_seq(move_frac=1.0)
    calls = {'n': 0}

    def _always_no_ik(goal, **kwargs):
        calls['n'] += 1
        raise gs.SequenceError(
            'goal failed: status=3 no arm configuration puts the gripper within')

    seq._move_preserving_grip = _always_no_ik
    history = seq._carry_object_closed_loop(result)
    # Exactly CARRY_IK_CEILING_STALL_LEGS failed attempts (retracted stages),
    # zero failed stages left, no infinite loop:
    assert calls['n'] == gs.CARRY_IK_CEILING_STALL_LEGS
    assert history == []
    assert result.stages == []
    assert result.failures == []


def test_closed_loop_carry_no_lateral_shear_on_natural_inward_arc():
    """Rigid carry drifting +y with pads gets ~zero lateral goal correction."""
    seq, result, state = _fake_closed_carry_seq(move_frac=1.0)
    real_move = seq._move_preserving_grip
    dy_cmds = []

    def _move_with_inward_arc(goal, **kwargs):
        py = state['pads'][1]
        dy_cmds.append(goal[1] - py)
        # Simulate arm's natural inward arc: object moves WITH pads +4 mm y/leg:
        state['pads'][1] += 0.004
        state['obj'][1] += 0.004
        return real_move(goal, **kwargs)

    seq._move_preserving_grip = _move_with_inward_arc
    seq._carry_object_closed_loop(result)
    ref = result.object_pose_after_close[0]
    disp = math.dist(state['obj'], ref)
    assert disp >= gs.MIN_PART_DISPLACEMENT_M, disp
    # Relative obj-pads y offset never changed -> no y_bias shear commanded.
    assert max(abs(dy) for dy in dy_cmds) < 1e-6, dy_cmds


def test_closed_loop_carry_stops_on_first_ik_ceiling_once_floor_met():
    """Once 3D displacement >= 0.10 m, first NO_IK stops without wall grinding."""
    seq, result, state = _fake_closed_carry_seq(move_frac=1.0)
    calls = {'n': 0, 'no_ik': 0}

    def _move_to_wall_then_no_ik(goal, **kwargs):
        calls['n'] += 1
        if calls['n'] > 4:
            calls['no_ik'] += 1
            raise gs.SequenceError(
                'goal failed: status=3 no arm configuration puts the gripper '
                'within 0.02 m of target')
        # 4 legs of 18 mm -x -> dx = 72 mm, dz from after-close = 70 mm ->
        # 3D displacement sqrt(0.072^2 + 0.07^2) = 0.10045 m (>=0.10, <0.101 aim).
        real = state['pads'][:]
        state['pads'][0] = real[0] - 0.018
        state['obj'][0] -= 0.018
        return 'moved'

    seq._move_preserving_grip = _move_to_wall_then_no_ik
    seq._carry_object_closed_loop(result)
    ref = result.object_pose_after_close[0]
    disp = math.dist(state['obj'], ref)
    assert disp >= gs.MIN_PART_DISPLACEMENT_M, disp
    assert disp < gs.CARRY_DISP_AIM_M  # stopped on ceiling rule, not aim rule
    assert calls['no_ik'] == 1, calls  # NO grinding retries once floor met
    assert result.failures == []


def test_close_slipped_past_contact_and_thin_axis_overtravel_window():
    """Jaw closing past contact detects slip; overtravel keeps lift force."""
    # Run 52613385022 squeeze-out: contact -0.0789 -> jaw closed to -0.0522.
    assert gs._close_slipped_past_contact(-0.0789, -0.0522) is True
    # Healthy press blocked by the part: held stays ~1 mrad near contact.
    assert gs._close_slipped_past_contact(-0.0789, -0.0780) is False
    # Closed on air is not a slip event.
    assert gs._close_slipped_past_contact(None, 0.0) is False
    # Proven lift-force overtravel must stay >= 0.04 rad (0.02 rad on head
    # af3a30b failed lift in both nightlies 52619002181 / 52619010606).
    assert gs.CLOSE_OVERTRAVEL_RAD >= 0.04
    assert gs.CLOSE_SLIP_ESCAPE_RAD < gs.CLOSE_OVERTRAVEL_RAD


def test_lift_slip_detected_on_jaw_closure_and_low_rise():
    """Post-lift slip trigger fires on jaw past contact or low object rise."""
    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    result = gs.GraspResult()
    result.object_pose_after_close = (
        (0.253, -0.253, 0.6527), (0.0, 0.0, 0.0, 1.0))

    # Severe jaw escape (>25 mrad past contact) during lift triggers.
    seq.contact_angle = -0.0785
    seq.jaw_angle = lambda: -0.0500
    seq.object_world_point = lambda: [0.253, -0.253, 0.715]
    assert seq._lift_slip_detected(result) is True
    # Benign lift jaw compliance up to ~20 mrad with the part tracking does
    # not trigger (run 52703842856 +18.3 mrad, 52623683571 +20.2 mrad).
    seq.jaw_angle = lambda: -0.0583
    assert seq._lift_slip_detected(result) is False

    # Healthy press: jaw stays near contact and object rose ~60 mm.
    seq.contact_angle = -0.0813
    seq.jaw_angle = lambda: -0.0769
    seq.object_world_point = lambda: [0.253, -0.253, 0.713]
    assert seq._lift_slip_detected(result) is False

    # Part never rose (pads closed on air / slipped back to support).
    seq.jaw_angle = lambda: -0.080
    seq.object_world_point = lambda: [0.253, -0.253, 0.6527]
    assert seq._lift_slip_detected(result) is True

    # Benign lift jaw compliance (+13 mrad) with the part tracking is below
    # the 18 mrad threshold (run 52699586474 false positive).
    seq.contact_angle = -0.0823
    seq.jaw_angle = lambda: -0.0693
    seq.pad_midpoint_world = lambda: [0.253, -0.253, 0.700]
    seq.object_world_point = lambda: [0.253, -0.253, 0.688]
    assert seq._lift_slip_detected(
        result, (0.253, -0.253, 0.665)) is False

    # Relative pad-vs-object rise slip > 10 mm triggers even while the object
    # rose > 20 mm and the jaw never closed past contact.
    seq.contact_angle = -0.0813
    seq.jaw_angle = lambda: -0.0769
    seq.pad_midpoint_world = lambda: [0.253, -0.253, 0.700]
    seq.object_world_point = lambda: [0.253, -0.253, 0.675]
    assert seq._lift_slip_detected(
        result, (0.253, -0.253, 0.665)) is True
    # Healthy tracking (~0 relative slip) does not trigger.
    seq.object_world_point = lambda: [0.253, -0.253, 0.688]
    assert seq._lift_slip_detected(
        result, (0.253, -0.253, 0.665)) is False


def test_recover_lift_slip_lowers_opens_realigns_and_recloses():
    """Lift-slip recovery lowers to grasp height, opens, aligns, re-closes."""
    from types import MethodType
    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    seq._stage = MethodType(gs.GraspSequencer._stage, seq)
    seq._spin = lambda s: None
    state = {'pads_z': 0.735, 'jaws': [], 'align_calls': 0,
             'closed': []}
    seq.pad_midpoint_world = lambda: [0.253, -0.253, state['pads_z']]
    seq.object_world_point = lambda: [0.253, -0.253, 0.700]
    seq.set_jaw = lambda angle, repeat_s=0.0: state['jaws'].append(angle)
    seq.grip_geometry = lambda: 'geom'

    def _move(goal, **kwargs):
        state['pads_z'] += goal[2] - state['pads_z']

    seq._move_preserving_grip = _move

    def _align(base_goal, flat_jaw_anchor=True):
        state['align_calls'] += 1
        return (0.252, -0.253, 0.667), [(0, 0.0)]

    seq.align_pads_to_object = _align

    def _measure_close():
        state['closed'].append(True)
        seq.contact_angle = -0.079
        seq.contact_detected = True
        seq.object_pose_after_close = (
            (0.253, -0.253, 0.6527), (0.0, 0.0, 0.0, 1.0))
        seq.relative_pose_after_close = None
        return (0.165, 179.8)

    seq._measure_close = _measure_close
    result = gs.GraspResult()
    result.object_pose_after_close = (
        (0.253, -0.253, 0.6527), (0.0, 0.0, 0.0, 1.0))
    base, origin = seq._recover_lift_slip(
        result, (0.253, -0.253, 0.667), gs.GRASP_TARGET)
    assert base == (0.252, -0.253, 0.667)
    assert abs(origin[2] - 0.667) <= gs.LIFT_STOP_TOL_M + 1e-6, origin
    assert state['jaws'] == [gs.PRE_CLOSE_RAD]
    assert state['align_calls'] == 1
    assert state['closed'] == [True]
    assert result.close == (-0.079, True)
    names = [s[0] for s in result.stages]
    assert 'lift_retry_lower_0' in names
    assert 'lift_retry_align' in names
    assert all(ok for _n, ok, _d in result.stages)


def test_lift_slip_recoverable_rejects_flat_fallen_part():
    """Flat/tilted parts skip retry; xy guard uses relative pad-object slip."""
    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    result = gs.GraspResult()
    result.object_pose_after_close = (
        (0.253, -0.253, 0.6527), (0.0, 0.0, 0.0, 1.0))
    seq.object_world_pose = lambda: (
        (0.253, -0.253, 0.637), (0.0, 0.0, 0.0, 1.0))  # flat rest
    assert seq._lift_slip_recoverable(result) is False
    qz = math.sin(math.radians(15.0))
    qw = math.cos(math.radians(15.0))
    seq.object_world_pose = lambda: (
        (0.253, -0.253, 0.654), (0.0, 0.0, qz, qw))  # 30 deg tilt
    assert seq._lift_slip_recoverable(result) is False
    # Relative xy slip: pads held still while part moved 25 mm.
    seq.pad_midpoint_world = lambda: [0.253, -0.253, 0.700]
    seq.object_world_pose = lambda: (
        (0.278, -0.253, 0.690), (0.0, 0.0, 0.0, 1.0))
    assert seq._lift_slip_recoverable(
        result, (0.253, -0.253, 0.665)) is False
    # Natural arm drift in xy (pads + part move together) is still held.
    seq.pad_midpoint_world = lambda: [0.270, -0.237, 0.700]
    seq.object_world_pose = lambda: (
        (0.270, -0.237, 0.690), (0.0, 0.0, 0.0, 1.0))
    assert seq._lift_slip_recoverable(
        result, (0.253, -0.253, 0.665)) is True


def test_lift_pads_stop_on_slip_breaks_after_first_lagging_leg():
    """stop_on_slip breaks lift early when pads outrun the object."""
    from types import MethodType
    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    seq._stage = MethodType(gs.GraspSequencer._stage, seq)
    state = {'pad_z': 0.665, 'obj_z': 0.6527}
    seq.pad_midpoint_world = lambda: [0.253, -0.253, state['pad_z']]
    seq.object_world_point = lambda: [0.253, -0.253, state['obj_z']]
    seq.contact_angle = -0.080
    seq.jaw_angle = lambda: -0.078

    def _move(goal, **kwargs):
        state['pad_z'] = float(goal[2])
        state['obj_z'] += 0.001  # only 1 mm of the 12 mm pad rise follows

    seq._move_preserving_grip = _move
    result = gs.GraspResult()
    result.object_pose_after_close = (
        (0.253, -0.253, 0.6527), (0.0, 0.0, 0.0, 1.0))
    history = seq._lift_pads_by_height(
        result, gs.LIFT_TARGET_RISE_M, (0.253, -0.253, 0.665),
        velocity_scaling=None, acceleration_scaling=None,
        stop_on_slip=True)
    assert len(history) == 1, history
    assert [s[0] for s in result.stages] == ['lift_0']


def test_lift_with_slip_retries_retries_until_recovered_and_skips_flat():
    """Shared lift helper retries recoverable slip and skips a flat part."""
    from types import MethodType
    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    seq._spin = lambda s: None
    seq._stage = MethodType(gs.GraspSequencer._stage, seq)
    seq._trace = lambda label: None
    seq._lift_pads_by_height = lambda *a, **k: []

    calls = {'lift': 0, 'recover': 0, 'reclose': 0}

    def _detect(result, lift_origin=None):
        return calls['lift'] == 1

    def _recover(result, lift_origin, base_goal, **kwargs):
        calls['recover'] += 1
        return base_goal, lift_origin

    orig_lift = seq._lift_pads_by_height

    def _counted_lift(*a, **k):
        calls['lift'] += 1
        return orig_lift(*a, **k)

    seq._lift_with_slip_retries = MethodType(
        gs.GraspSequencer._lift_with_slip_retries, seq)
    seq._lift_pads_by_height = _counted_lift
    seq._lift_slip_detected = _detect
    seq._lift_slip_recoverable = lambda result, lift_origin=None: True
    seq._recover_lift_slip = _recover
    seq._record_close_verdicts = lambda result: calls.__setitem__(
        'reclose', calls['reclose'] + 1)
    result = gs.GraspResult()
    base, origin = seq._lift_with_slip_retries(
        result, (0.253, -0.253, 0.665), gs.GRASP_TARGET,
        on_reclose=lambda: seq._record_close_verdicts(result))
    assert calls == {'lift': 2, 'recover': 1, 'reclose': 1}, calls
    assert base == gs.GRASP_TARGET and origin[2] == 0.665

    # Flat-fallen part: one lift, zero recovery attempts.
    calls.update(lift=0, recover=0, reclose=0)
    seq._lift_slip_detected = lambda result, lift_origin=None: True
    seq._lift_slip_recoverable = lambda result, lift_origin=None: False
    seq._lift_with_slip_retries(
        result, (0.253, -0.253, 0.665), gs.GRASP_TARGET,
        on_reclose=lambda: seq._record_close_verdicts(result))
    assert calls == {'lift': 1, 'recover': 0, 'reclose': 0}, calls


def test_lift_with_slip_retries_stage_names_stay_contiguous():
    """Retry lift legs continue lift_N numbering so feedback has no gaps."""
    from types import MethodType
    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    seq._spin = lambda s: None
    seq._trace = lambda label: None
    seq._stage = MethodType(gs.GraspSequencer._stage, seq)
    seq._lift_relative_slip = MethodType(
        gs.GraspSequencer._lift_relative_slip, seq)
    seq._lift_pads_by_height = MethodType(
        gs.GraspSequencer._lift_pads_by_height, seq)
    seq._lift_slip_detected = MethodType(
        gs.GraspSequencer._lift_slip_detected, seq)
    seq._lift_with_slip_retries = MethodType(
        gs.GraspSequencer._lift_with_slip_retries, seq)
    state = {'pad_z': 0.665, 'obj_z': 0.6527, 'lift_calls': 0, 'recover': 0}
    seq.pad_midpoint_world = lambda: [0.253, -0.253, state['pad_z']]
    seq.object_world_point = lambda: [0.253, -0.253, state['obj_z']]
    seq.object_world_pose = lambda: (
        (0.253, -0.253, state['obj_z']), (0.0, 0.0, 0.0, 1.0))
    seq.contact_angle = -0.080
    seq.jaw_angle = lambda: -0.078
    result = gs.GraspResult()
    result.object_pose_after_close = (
        (0.253, -0.253, 0.6527), (0.0, 0.0, 0.0, 1.0))

    def _move(goal, **kwargs):
        # First lift call: object lags (slip stops leg 0); afterwards track 1:1.
        if state['lift_calls'] <= 1:
            state['obj_z'] += 0.0005
        else:
            state['obj_z'] += float(goal[2]) - state['pad_z']
        state['pad_z'] = float(goal[2])

    def _stage_wrap(result_, name, action):
        if name.startswith('lift_') and name[5:].isdigit():
            state['lift_calls'] += 1
        return gs.GraspSequencer._stage(seq, result_, name, action)

    seq._stage = _stage_wrap
    seq._move_preserving_grip = _move

    def _recover(result_, lift_origin, base_goal, **kwargs):
        state['recover'] += 1
        state['obj_z'] = 0.6527
        state['pad_z'] = 0.665
        return base_goal, lift_origin

    seq._recover_lift_slip = _recover
    seq._lift_with_slip_retries(
        result, (0.253, -0.253, 0.665), gs.GRASP_TARGET)
    assert state['recover'] == 1, state
    lift_names = [n for n in (s[0] for s in result.stages)
                  if n.startswith('lift_') and n[5:].isdigit()]
    indices = [int(n[5:]) for n in lift_names]
    assert indices == list(range(len(indices))), lift_names
    assert len(indices) >= 2, lift_names


def test_record_close_verdicts_handles_closed_on_air_without_raising():
    """contact_angle=None + detected=False records a False verdict, no raise."""
    seq = object.__new__(gs.GraspSequencer)
    seq._log = lambda *a, **k: None
    seq.contact_angle = None
    seq.contact_detected = False
    seq.pad_bearing = lambda geometry: (False, 'no bearing')
    result = gs.GraspResult()
    result.grip_geometry = 'geom'
    seq._record_close_verdicts(result)
    assert [s[0] for s in result.stages] == [
        'jaws_stalled_on_part', 'pad_bearing']
    assert result.stages[0][1] is False
    assert 'closed on air' in result.stages[0][2]
    assert result.pad_bearing == (False, 'no bearing')


def _record_carry_leg_deltas(seq):
    """Wrap ``_carry_leg_once`` and return the list of abs(delta_x) values."""
    real_leg = gs.GraspSequencer._carry_leg_once
    deltas = []

    def _record(result, index, goal, delta_x, hold_ref_joints=None):
        deltas.append(abs(delta_x))
        return real_leg(
            seq, result, index, goal, delta_x,
            hold_ref_joints=hold_ref_joints)

    seq._carry_leg_once = _record
    return deltas


def test_closed_loop_carry_start_ref_aim_continues_past_after_close_aim():
    """Carry keeps moving until displacement from original start meets aim."""
    seq, result, state = _fake_closed_carry_seq(move_frac=1.0)
    deltas = _record_carry_leg_deltas(seq)
    start_ref = (0.235, -0.253, 0.652)
    history = seq._carry_object_closed_loop(result, start_ref=start_ref)
    final = state['obj']
    assert math.dist(final, start_ref) >= gs.CARRY_START_DISP_AIM_M
    assert (math.dist(final, result.object_pose_after_close[0])
            >= gs.CARRY_DISP_AIM_M)
    # Default after-close-only aim stops at 5 legs; shifted start ref needs 6
    # full legs plus one gentle top-up once the floor is already met.
    assert len(history) == 7, history
    assert any(0.0 < d <= gs.CARRY_TOPOFF_STEP_M for d in deltas), deltas


def test_closed_loop_carry_topfills_gently_once_floor_met():
    """Once the 0.10 m floor is met, finish the aim in 4 mm steps."""
    seq, result, state = _fake_closed_carry_seq(move_frac=1.0)
    deltas = _record_carry_leg_deltas(seq)
    history = seq._carry_object_closed_loop(result)
    assert len(history) == len(deltas) == 6, (history, deltas)
    assert all(d == pytest.approx(gs.CARRY_LEG_STEP_M) for d in deltas[:4])
    assert all(0.002 <= d <= gs.CARRY_TOPOFF_STEP_M for d in deltas[4:])
    ref = result.object_pose_after_close[0]
    assert math.dist(state['obj'], ref) >= gs.CARRY_DISP_AIM_M
    assert gs.CARRY_TOPOFF_STEP_M < gs.CARRY_LEG_STEP_M
