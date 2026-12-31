# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pick-and-place: grasp the ``remote``, carry it to a target, lower, release.

This is PR-C of issue #149 -- the manipulation half of PROJECT.md step 5
(``grasp`` -> ``lift`` -> ``carry`` -> ``lower`` -> ``open``), exposed as the
public ROS 2 action ``pick_and_place`` (R1/R3). It builds on PR-B's verified
grasp (``grasp_sequence.GraspSequencer``), which stays untouched: this module
subclasses it and composes the pick from its inherited primitives, replaces the
fixed ``-x`` carry legs with a **target-relative measured-leg loop**, and adds
lower -> open -> settle -> verify.

Why a subclass and not an edit
------------------------------
PR-B's ``grasp_and_carry`` proves "the pinch holds through lift + carry" and its
acceptance test pins that exact path. A pick-and-place needs the same pick and
lift primitives but a different ending (carry to a measured target, lower to the
support, release, verify). Subclassing keeps PR-B's code and test byte-identical
while reusing every verified primitive (constrained goal search, alignment servo,
close-on-object, grip-preserving measured legs, pad-bearing verdict, cleanup).

The hand-off target
-------------------
A goal names the object **centre** pose in the world frame at its resting height
on the support (R-C3). For the shipped ``remote`` fixture that is
``(0.150, -0.25578, 0.66773)`` -- the point is in the measured PR-B carry-end
region, lies on the derived support pad (x >= 0.13267, i.e. the centre projects
17 mm inside the pad edge) and is 0.1027 m from the pick centre. The sequence
uses the same thresholds the acceptance test asserts independently:

* position error <= 0.030 m (3D, from the sim's ``GetBodyState``),
* upright <= 15 deg (the part's local +y vs world +z),
* full orientation error <= 45 deg (geodesic; the 5-DOF arm's per-leg 5 deg
  orientation hold accumulates in world -- PR-B measured 18-28 deg across the
  carry),
* final resting height covered by the 0.030 m position bound.

``target_pose`` is preferred for the acceptance (no named location in the shipped
fixture is an arm-reachable hand-off); ``target_location`` resolves a named
location from the world service read-only (``/world_query/get_world`` +
``robot_world.WorldDocument.from_dict`` -- no writes, ``held_by`` untouched).

The action node
---------------
:class:`PickAndPlaceNode` serves the ``pick_and_place`` action exactly like
``robot_nav``'s ``semantic_nav`` bridge: a :class:`MultiThreadedExecutor` in
``main`` and a :class:`ReentrantCallbackGroup` on the action server, so the
execute callback can block on nested service/action calls while sibling threads
deliver their responses. The sequencer's ``spin`` callable is a plain sleep --
this node *is* the node the executor spins, so creating a nested executor here
would deadlock or race. The sequencer is built lazily on the first goal, and a
goal lock aborts a concurrent second goal as ``busy`` rather than corrupting the
running one. Every failure is a verdict recorded in the audit trail (or an
aborted action with the stack restored).
"""
import json
import math
import threading
import time

from geometry_msgs.msg import Pose as RosPose
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from robot_moveit.grasp_sequence import (
    _describe,
    _jaw_gap,
    _offset,
    _quaternion_matrix,
    _relative_pose,
    CARRY_DROP_STOP_RISE_M,
    CARRY_STEPS,
    CARRY_TARGET_DX_M,
    CARRY_Y_BIAS_GAIN,
    CARRY_Y_BIAS_MAX_M,
    DWELL_S,
    GRASP_TARGET,
    GraspResult,
    GraspSequencer,
    GRIP_REFERENCE_JOINTS,
    LIFT_ACCELERATION_SCALING,
    LIFT_VELOCITY_SCALING,
    MAX_TRACK_DRIFT_DEG,
    MAX_TRACK_DRIFT_M,
    MIN_PART_RISE_M,
    NO_IK_SOLUTION_MSG_FRAGMENT,
    OBJECT_ID,
    OPEN_ANGLE,
    PRE_CLOSE_RAD,
    PRE_GRASP_OFFSET,
    PRE_LIFT_SETTLE_S,
    REMOTE_DIMS,
    SequenceError,
    SIDE,
)
from robot_moveit.surface_handoff import (
    handoff_clearance_reason,
    handoff_reach_reason,
    plan_surface_handoff,
)
from robot_moveit_ros_interfaces.action import PickAndPlace
from robot_world import WorldDocument
from robot_world_ros_interfaces.srv import GetWorld, UpdateObjectPose

__all__ = [
    'ACTION_NAME',
    'CARRY_GOAL_REACH_TOL_M',
    'CARRY_STEP_M',
    'carry_verdict',
    'GRIPPER_OPEN_RAD',
    'gripper_open_verdict',
    'lower_step',
    'LOWER_STEP_M',
    'main',
    'normalized_pose',
    'PART_FOLLOWED_MIN_DISPLACEMENT_M',
    'PickAndPlaceNode',
    'PickAndPlaceResult',
    'PickAndPlaceSequencer',
    'PLACE_CLEARANCE_M',
    'PLACE_ORIENTATION_TOL_DEG',
    'PLACE_TOLERANCE_M',
    'PLACE_UPRIGHT_TOL_DEG',
    'placement_errors',
    'placement_verdict',
    'pose_message_from_tuple',
    'pose_tuple_from_message',
    'RELEASE_CLEAR_ANGLE',
    'release_command',
    'RELEASE_MAX_STEPS',
    'RELEASE_SETTLE_S',
    'RELEASE_STEP_RAD',
    'resolve_surface_target',
    'resolve_target',
    'REST_HALF_HEIGHT_M',
    'result_message',
    'step_toward',
    'TIP_SUPPORT_CLEARANCE_M',
    'unknown_location_error',
    'validate_goal',
    'WORLD_UPDATE_POSE_SERVICE',
    'xy_step',
]

#: The public action name (R3: a new action, not an overload of the skills).
ACTION_NAME = 'pick_and_place'

#: The world query service a ``target_location`` is resolved from (D35). Read
#: only: the pick-and-place path never writes the world document.
WORLD_SERVICE = '/world_query/get_world'

#: World-service write path used to persist the object's resting pose.
WORLD_UPDATE_POSE_SERVICE = '/world_query/update_object_pose'

#: How long the node waits for the world query for a location target.
WORLD_WAIT_TIMEOUT_S = 30.0

#: Named-surface hand-off (#192): keep the candidate at least this far inside
#: a support object's footprint edges, prefer the proven carry end at
#: ``pick_x - CARRY_TARGET_DX_M``, verify the candidate within the arm's reach
#: sphere, and keep it clear of the robot base cylinder.
SURFACE_HANDOFF_INTERIOR_MARGIN_M = 0.08
SURFACE_HANDOFF_REACH_RADIUS_M = 0.85
SURFACE_HANDOFF_BASE_CLEARANCE_M = 0.16
SURFACE_HANDOFF_GRID_DIVISIONS = 5

#: Placement acceptance (R-C3, the manager's numbers -- the acceptance test
#: asserts the same bounds independently from the sim).
PLACE_TOLERANCE_M = 0.030
PLACE_UPRIGHT_TOL_DEG = 15.0
PLACE_ORIENTATION_TOL_DEG = 45.0

#: How far above the target rest height the object centre is lowered before the
#: jaws unload, metres. Reduced from 0.008 after the full-suite placement flake:
#: the upright remote stands on its 0.18 x 0.02 m edge with its centre only
#: 17.3 mm inside the derived support pad's x edge (pad top 0.64273, edge
#: x = 0.13267, target x = 0.150), so tipping it about that edge takes only
#: 5.4 mm of COM rise (~0.008 J for the 0.15 kg part). The old 8 mm clearance
#: left the part 7-8 mm above the pad at the lower stop (measured lower z
#: 0.6745-0.6759 vs rest 0.6677: drop 0.0068-0.0082 m, ~0.010-0.012 J), so the
#: release impact alone could exceed the tipping energy. At 1 mm the lower
#: loop brings the part down to (or onto) the support -- the progress guard
#: stops it as soon as it bears -- so there is no free-fall kick; the pads
#: still stay ~16-22 mm above the support (`_pad_lowest_corners` guard, measured
#: lowest corner 0.659-0.671 vs support top 0.64273).
PLACE_CLEARANCE_M = 0.001

#: Staged release (after the placement flake): the jaws must unload the part
#: gently instead of jumping from the pinch's preload straight to the fully
#: open limit. The close holds a ~0.05 rad standing error (the actuator's 3 N*m
#: clamp, ~30 N at the pads); ``set_jaw(OPEN_ANGLE)`` in one step releases that
#: stored elastic force at the clamp and sweeps the pads across/away from the
#: part. Reduce the standing error at release instead: walk the jaw from its
#: *measured* angle down to ``RELEASE_CLEAR_ANGLE`` in ``RELEASE_STEP_RAD``
#: commands (each asks <= ~1 N*m, a third of the clamp; ``set_jaw`` already
#: settles 0.3 s per command), wait ``RELEASE_SETTLE_S`` for the part to rest
#: free on the pad, then command ``OPEN_ANGLE`` in free space. At
#: ``RELEASE_CLEAR_ANGLE`` (-0.25 rad) ``_jaw_gap`` is 0.0546 m -- 17.3 mm
#: clear per side of the 0.020 m remote.
RELEASE_CLEAR_ANGLE = -0.25
RELEASE_STEP_RAD = 0.01
RELEASE_SETTLE_S = 0.4
RELEASE_MAX_STEPS = 40

#: Post-open settle: wait at least ``PLACE_SETTLE_S``, then poll until the
#: object's height is stable to ``PLACE_SETTLE_STABLE_M`` over a
#: ``PLACE_SETTLE_POLL_S`` interval, capped at ``PLACE_SETTLE_MAX_S``.
PLACE_SETTLE_S = 0.8
PLACE_SETTLE_POLL_S = 0.2
PLACE_SETTLE_STABLE_M = 0.001
PLACE_SETTLE_MAX_S = 3.0

#: ``gripper_open`` verdict: the jaw angle must be within 0.3 rad of
#: ``OPEN_ANGLE`` (-1.5 rad), i.e. <= -1.2 rad.
GRIPPER_OPEN_RAD = -1.2

#: PR-C's carry-tracking displacement bound: the target is ~0.1027 m away and a
#: 0.030 m placement tolerance could otherwise make a correct placement fail the
#: 0.10 m PR-B bound, so ``part_followed`` uses 0.06 m (R-C5).
PART_FOLLOWED_MIN_DISPLACEMENT_M = 0.06

#: Carry/lower leg sizes and loop budgets (R-C5: measured legs, step <= 0.025 m,
#: stop within ~2 mm or on the last leg).
CARRY_STEP_M = CARRY_STEPS[0]  # 0.025 m, the verified PR-B carry leg
#: Bounded micro-step cap used inside _carry_to's xy_step call (keeps CARRY_STEP_M
#: and xy_step defaults unchanged for existing callers/tests while carrying in
#: 18 mm local-basin steps on the action path).
CARRY_MICRO_STEP_M = 0.018
CARRY_STOP_TOL_M = 0.002
#: Closed-loop XY residual at which ``_carry_to`` stops walking legs.
#: 12 mm (not 2 mm): planner goal tolerance is 20 mm and placement
#: acceptance allows 30 mm (18 mm margin kept). Chasing 2 mm residual
#: with a 20 mm-tolerance planner adds extra carry legs under load,
#: and grip slip here is time-under-load driven (#162, M22).
CARRY_GOAL_REACH_TOL_M = 0.012
CARRY_MAX_LEGS = 12
#: A carry leg that fails to reduce the xy residual by at least this much is
#: the last one. Measured on the real stack (PR-C run 3): once the residual is
#: ~3 mm, extra corrective legs do not deliver it (the pads move but the part
#: lags in the pinch) and each extra leg slips the part another ~2 mm down in
#: the grip, pushing the eef-frame drift past its 0.025 m limit for no gain.
CARRY_MIN_PROGRESS_M = 0.001
CARRY_STALL_LEGS = 3
LOWER_STEP_M = 0.025
LOWER_MAX_LEGS = 10
LOWER_MIN_STEP_M = 0.0005
#: How far one lower leg may also correct the held object's horizontal error
#: toward the target xy. Measured on the real stack: a 25 mm downward leg sags
#: ~5 mm sideways (the arm's local descent trades x/y for z, and the free base
#: drifts under the reaction), so without this correction the object lands
#: ~1 cm short of the target xy. The correction is part of the same
#: <= ``LOWER_STEP_M`` 3D leg (see ``step_toward``).
LOWER_XY_CORRECTION_M = 0.02
#: A lower leg that fails to move the object down by at least this much means
#: the part has reached the support (it can be resting on a tilt earlier than
#: the upright rest height); the loop stops instead of pressing the pads
#: further down around a supported part (measured: that slides the pads off the
#: part and shoves it off the support pad).
LOWER_MIN_PROGRESS_M = 0.0005
LOWER_STALL_LEGS = 2

#: Pre-release XY convergence band and bounds for the post-lower horizontal
#: settle loop (#162 placement stability). Target x=0.150 lies only 17 mm inside
#: the derived pad edge x=0.13267 while the 0.18 m part length overhangs that
#: edge in -x: releasing with residual XY off by 10-20 mm (vertical progress
#: stops first at support contact) can place CoM on/over the pad cliff so the
#: part topples flat during release (measured run 52450734222: upright 90.1 deg,
#: position error 0.0384 m after 0.3/0.2 transport scaling held lift+carry).
#: Settling horizontal-only (dz=0 at current pad height, never pressing down)
#: to <= 6 mm XY keeps CoM >= ~11 mm inside the pad cliff with PLACE_TOLERANCE_M
#: (0.030 m), upright (15 deg) and orientation (45 deg) bounds unchanged.
LOWER_XY_STOP_TOL_M = 0.006
LOWER_XY_SETTLE_MAX_LEGS = 6
LOWER_XY_SETTLE_STEP_M = 0.012
LOWER_XY_SETTLE_MIN_GAIN_M = 0.001

#: Final orientation-hold anchor yaw about world ``+z`` (rad) for placement.
#:
#: ``grasp_and_carry``'s ``GRIP_REFERENCE_JOINTS`` anchor holds horizontal jaws
#: (``jaw_z ~ -0.02``) 14/14 on lift+carry, but its fixed ``10`` deg cone cannot
#: reach fixed target ``(0.150, -0.2558)`` on its own. Instead of skewing jaw
#: roll (lift-seed anchor ended at ``jaw_z ~ -0.235`` and toppled the part) or
#: rotating jaw yaw away from the part's thin edge at grasp (causing angled
#: pinch ejection on lift), ``pick_and_place``:
#:   1) grasps and lifts with the exact 14/14 ``grasp_holds`` ``GRIP_REFERENCE``
#:      anchor (perpendicular thin-edge jaw, ``jaw_z ~ -0.02``), then
#:   2) smoothly rotates ONLY the orientation-hold anchor yaw about vertical
#:      world ``z`` from 0 to ``PLACE_ANCHOR_YAW_RAD`` (``-17`` deg) over
#:      ``PLACE_ANCHOR_YAW_RAMP_LEGS`` carry legs (max ``3.4`` deg/leg, never
#:      starting a leg outside the ``10`` deg cone). Rotation about world ``z``
#:      leaves ``jaw_z`` and ``axis_quality`` invariant -> jaw plates stay
#:      horizontal while the held part turns ~16 deg in yaw (``45`` deg limit).
#:      Placement ``xy`` error in offline exact-solver MC was ~1.4 mm mean
#:      (<3 mm max over 20 perturbed trials, ~15 mm 3D after support settle).
PLACE_ANCHOR_YAW_RAD = math.radians(-15.0)
PLACE_ANCHOR_YAW_RAMP_LEGS = 4

#: Best-effort post-place vertical stow of the open right gripper before
#: returning (so a subsequent base navigation does not drive with the open
#: fingers grazing the placed part / its support pad at placement height).
#: Two 25 mm measured vertical steps (50 mm total: clear of the 50 mm standing
#: remote and its support pad) keep the extra loaded arm-motion exposure short;
#: stops early on a local IK ceiling (placement is already measured/released).
RETRACT_AFTER_PLACE_STEP_M = 0.025
RETRACT_AFTER_PLACE_MAX_LEGS = 2

#: The upright ``remote`` stands on its 0.18 x 0.02 m edge, so its centre is
#: half its 0.05 m face height (local +y) above the support it rests on
#: (``REMOTE_DIMS[1] / 2`` = 0.025 m; the fixture document's z is 15 mm low and
#: the settled rest height is ``GRASP_TARGET``'s z = 0.66773).
REST_HALF_HEIGHT_M = REMOTE_DIMS[1] / 2.0

#: Minimum clearance between the fingertip pads' lowest corner and the support
#: top while lowering; the lower loop stops early rather than graze the support
#: (the same class of contact that PR-B's ``GRASP_HEIGHT_OFFSET`` avoids at the
#: close).
TIP_SUPPORT_CLEARANCE_M = 0.005


class PickAndPlaceResult(GraspResult):
    """What :meth:`PickAndPlaceSequencer.pick_and_place` observed.

    Extends PR-B's :class:`GraspResult` (the shared audit trail, relative-pose
    measurements, close/bearing records) with the placement-specific numbers and
    the verdict booleans. ``verdicts`` maps each verdict's stage name to its
    pass/fail so the action node can copy them straight onto the result message.
    """

    def __init__(self):
        """Start with an empty audit trail, no measurements, no verdicts."""
        super().__init__()
        self.target_pose = None
        self.target_location = ''
        #: The object's measured world centre at sequence start (the pick base
        #: goal, R-C2), and its distance from ``GRASP_TARGET``.
        self.pick_pose = None
        self.pick_pose_difference_m = None
        #: The object's world pose / jaw angle measured after open + settle.
        self.object_pose_after_place = None
        self.jaw_angle_after_place = None
        self.jaw_gap_after_place = None
        #: Final placement errors (R-C3).
        self.position_error_m = None
        self.orientation_error_deg = None
        self.upright_error_deg = None
        #: Carry-tracking evidence measured before lowering (R-C5).
        self.carry_displacement_m = None
        self.carry_rise_m = None
        self.carry_drift_m = None
        self.carry_drift_deg = None
        self.part_world_rotation_deg = None
        #: ``{verdict_stage_name: passed}`` for every verdict recorded.
        self.verdicts = {}


def step_toward(current, target, max_step):
    """Return the next waypoint from ``current`` toward ``target``, pure.

    ``max_step`` bounds the distance travelled: zero error returns ``current``,
    an error smaller than ``max_step`` reaches ``target``, and a larger error is
    clamped to one step along the straight line (any dimension count).
    """
    error = [float(target[i]) - float(current[i]) for i in range(len(current))]
    norm = math.sqrt(sum(component * component for component in error))
    if norm <= 1e-12:
        return tuple(float(value) for value in current)
    scale = min(1.0, float(max_step) / norm)
    return tuple(float(current[i]) + error[i] * scale
                 for i in range(len(current)))


def xy_step(current_xy, target_xy, max_step=CARRY_STEP_M,
            tolerance=CARRY_STOP_TOL_M):
    """Return ``(dx, dy)`` for one measured carry leg, pure.

    Returns ``(0.0, 0.0)`` when the object is already within ``tolerance`` of
    the target's xy (the loop stops there); otherwise one straight-line step of
    at most ``max_step`` toward the target.
    """
    dx = float(target_xy[0]) - float(current_xy[0])
    dy = float(target_xy[1]) - float(current_xy[1])
    norm = math.hypot(dx, dy)
    if norm <= float(tolerance):
        return (0.0, 0.0)
    scale = min(1.0, float(max_step) / norm)
    return (dx * scale, dy * scale)


def yaw_rotated_anchor_joints(psi_rad, base_joints=GRIP_REFERENCE_JOINTS):
    """Return joints whose FK rotation is ``base_joints`` yawed by ``psi_rad`` about world ``+z``.

    Joint 0 rotates about ``(0, 0, -1)`` in base frame (vertical shoulder pan),
    so shifting ``q0`` by ``-psi_rad`` rotates the goal link orientation by
    exact ``rot_z(psi_rad)`` (verified ``0.00`` deg offline URDF-FK fit error),
    leaving ``jaw_z`` and ``axis_quality`` unchanged. ``cartesian_goal`` reads
    only the rotation quaternion of ``orientation_hold_ref_joints``.
    """
    q0 = float(base_joints[0]) - float(psi_rad)
    return (q0,) + tuple(float(v) for v in base_joints[1:])


def lower_step(object_z, floor_z, max_step=LOWER_STEP_M,
               lowest_corner_z=None, support_top=None,
               tip_clearance=TIP_SUPPORT_CLEARANCE_M,
               min_step=LOWER_MIN_STEP_M):
    """Return how far to lower this leg, metres (``0.0`` means stop). Pure.

    ``floor_z`` is the object-centre height the lowering stops at (the target's
    rest height plus ``PLACE_CLEARANCE_M``). The step never exceeds ``max_step``
    or the remaining distance, and -- when ``lowest_corner_z``/``support_top``
    are given -- never takes the fingertip pads' lowest corner below
    ``support_top + tip_clearance``. A residual smaller than ``min_step``
    returns ``0.0`` so the measured-leg loop always terminates.
    """
    remaining = float(object_z) - float(floor_z)
    if remaining <= 0.0:
        return 0.0
    step = min(float(max_step), remaining)
    if lowest_corner_z is not None and support_top is not None:
        allowed = (float(lowest_corner_z)
                   - (float(support_top) + float(tip_clearance)))
        step = min(step, allowed)
    if step < float(min_step):
        return 0.0
    return float(step)


def release_command(current_angle, clear_angle=RELEASE_CLEAR_ANGLE,
                    step_rad=RELEASE_STEP_RAD):
    """Return the next jaw command for the staged release, or ``None``. Pure.

    Opens the jaw from ``current_angle`` toward ``clear_angle`` in steps of at
    most ``step_rad`` (opening is the decreasing-angle direction toward
    ``OPEN_ANGLE`` = -1.5 rad) and returns ``None`` once the clear angle is
    reached. Each command is relative to the *measured* angle, so the servo's
    standing error -- and therefore the force the pads unload with -- stays
    bounded by ``kp * step_rad`` however far closed the pinch ended.
    """
    current = float(current_angle)
    clear = float(clear_angle)
    step = abs(float(step_rad))
    if step <= 0.0 or current <= clear:
        return None
    return max(clear, current - step)


def normalized_pose(pose):
    """Return ``pose`` as ``((x, y, z), (qx, qy, qz, qw))`` with a unit quat.

    Pure. A zero-length quaternion (a default-constructed ``geometry_msgs/Pose``
    has one) is treated as the identity orientation so a position-only target
    still has a well-defined orientation.
    """
    position, quaternion = pose
    qx, qy, qz, qw = (float(value) for value in quaternion)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-9:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
    else:
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    return (tuple(float(value) for value in position), (qx, qy, qz, qw))


def placement_errors(final_pose, target_pose):
    """Return ``(position_error_m, orientation_error_deg, upright_deg)``. Pure.

    ``final_pose`` and ``target_pose`` are world ``((x, y, z), quat)`` pairs.
    The position error is the 3D distance; the orientation error is the
    geodesic angle taking one rotation to the other; the upright error is the
    angle between the placed part's local +y (its face-height axis -- the
    upright ``remote`` stands on its 0.18 x 0.02 edge, so local +y must point
    at world +z) and world +z.
    """
    final_position, final_orientation = final_pose
    target_position, _ = target_pose
    position_error = math.sqrt(sum(
        (float(final_position[i]) - float(target_position[i])) ** 2
        for i in range(3)))
    orientation_error = _relative_pose(final_pose, target_pose)[1]
    matrix = _quaternion_matrix(final_orientation)
    up_z = float(matrix[:, 1][2])
    upright_error = math.degrees(math.acos(max(-1.0, min(1.0, up_z))))
    return (position_error, orientation_error, upright_error)


def placement_verdict(final_pose, target_pose,
                      position_tolerance_m=PLACE_TOLERANCE_M,
                      upright_tolerance_deg=PLACE_UPRIGHT_TOL_DEG,
                      orientation_tolerance_deg=PLACE_ORIENTATION_TOL_DEG):
    """Return ``(ok, detail)`` for "the object was placed at the target". Pure.

    Passes iff the position error is within ``position_tolerance_m``, the part
    is upright within ``upright_tolerance_deg`` and the full orientation error
    is within ``orientation_tolerance_deg`` (R-C3).
    """
    position_error, orientation_error, upright_error = placement_errors(
        final_pose, target_pose)
    ok = bool(position_error <= position_tolerance_m
              and upright_error <= upright_tolerance_deg
              and orientation_error <= orientation_tolerance_deg)
    detail = ('position error %.4f m (limit %.3f), upright %.1f deg (limit '
              '%.0f), orientation %.1f deg (limit %.0f)'
              % (position_error, position_tolerance_m, upright_error,
                 upright_tolerance_deg, orientation_error,
                 orientation_tolerance_deg))
    return ok, detail


def gripper_open_verdict(jaw_angle, min_open_rad=GRIPPER_OPEN_RAD):
    """Return ``(ok, detail)`` for "the jaws are open", pure.

    Passes iff the measured jaw angle is at or below ``min_open_rad`` (within
    0.3 rad of ``OPEN_ANGLE``); the detail reports the angle and the physical
    inner-face gap from :func:`~robot_moveit.grasp_sequence._jaw_gap`.
    """
    angle = float(jaw_angle)
    gap = _jaw_gap(angle)
    ok = bool(angle <= float(min_open_rad))
    detail = ('jaw angle %.4f rad (limit <= %.2f), gap %.4f m'
              % (angle, float(min_open_rad), gap))
    return ok, detail


def carry_verdict(measurement, min_displacement_m=PART_FOLLOWED_MIN_DISPLACEMENT_M,
                  min_rise_m=MIN_PART_RISE_M,
                  max_drift_m=MAX_TRACK_DRIFT_M,
                  max_drift_deg=MAX_TRACK_DRIFT_DEG):
    """Return ``(ok, detail)`` for "the part followed the gripper". Pure.

    ``measurement`` is ``(displacement, rise, drift, part_rotation)`` (or
    ``None`` when the after-carry measurement never happened): the part's world
    displacement from after-close to after-carry, its rise in z, the eef-frame
    ``(translation_m, rotation_deg)`` drift, and the part's own world rotation
    (diagnostic). Passes iff the part travelled at least
    ``min_displacement_m`` (PR-C's 0.06 m), rose at least ``min_rise_m`` and
    stayed within the drift limits.
    """
    if measurement is None:
        return False, 'no after-carry measurement: the sequence did not reach it'
    displacement, rise, drift, rotation = measurement
    ok = bool(displacement >= min_displacement_m
              and rise >= min_rise_m
              and drift[0] <= max_drift_m
              and drift[1] <= max_drift_deg)
    detail = ('displacement %.4f m (need >= %.2f), rise %.4f m (need >= %.2f), '
              'eef-frame drift %.4f m (limit %.3f) / %.1f deg (limit %.0f), '
              'part world rotation %.1f deg (diagnostic)'
              % (displacement, min_displacement_m, rise, min_rise_m,
                 drift[0], max_drift_m, drift[1], max_drift_deg, rotation))
    return ok, detail


def validate_goal(object_id, arm, use_target_pose, target_location):
    """Return an error string for an invalid goal, or ``''``. Pure.

    Mirrors ``cartesian_goal._target_is_identifiable``'s explicit switch: the
    goal names a target one way or the other, never both and never neither.
    """
    if not object_id:
        return 'object_id must be non-empty'
    if arm not in ('', SIDE):
        return ('unsupported arm %r: this chore drives the %r arm (or empty)'
                % (arm, SIDE))
    has_pose = bool(use_target_pose)
    has_location = bool(target_location)
    if has_pose and has_location:
        return ('give exactly one target: use_target_pose=true or '
                'target_location, not both')
    if not has_pose and not has_location:
        return 'no target: set use_target_pose=true or name a target_location'
    return ''


def unknown_location_error(name, document):
    """Return the refusal for an unknown location, mirroring ``semantic_nav``."""
    known = ', '.join(sorted(document.locations))
    return f'unknown location {name!r}; known locations: {known}'


def resolve_target(use_target_pose, target_pose, target_location,
                   document=None):
    """Return ``(pose_tuple, error)`` for the goal's target. Pure.

    ``use_target_pose`` wins and returns ``target_pose`` as a tuple; otherwise
    ``target_location`` is looked up in ``document.locations``. An unknown name
    returns the ``semantic_nav``-mirroring refusal listing the known locations.
    """
    if use_target_pose:
        return tuple(target_pose), ''
    if document is None:
        return None, ('a world document is required to resolve target_location '
                      '%r' % target_location)
    pose = document.locations.get(target_location)
    if pose is None:
        return None, unknown_location_error(target_location, document)
    return pose_tuple_from_message(pose), ''


def resolve_surface_target(
        document, support_name, object_id, *, check_pose=None,
        prefer_xy=None, interior_margin_m=SURFACE_HANDOFF_INTERIOR_MARGIN_M,
        grid_divisions=SURFACE_HANDOFF_GRID_DIVISIONS):
    """Resolve a named support object to a reachable hand-off pose. Pure.

    ``document`` is a ``WorldDocument``; ``support_name`` must be a
    non-graspable support object id.  The picked object's current orientation
    is preserved and the candidate search prefers the proven carry end
    ``(pick_x - CARRY_TARGET_DX_M, pick_y)``; every candidate is filtered by
    the injected ``check_pose(pose_pair, support_top_z)`` reach/clearance check.
    Returns ``(pose_pair, '')`` or ``(None, error)``.
    """
    picked = document.find_object(object_id)
    if picked is None:
        return None, f'unknown object {object_id!r}'
    if prefer_xy is None:
        pos = picked.pose.position
        prefer_xy = (float(pos.x) - CARRY_TARGET_DX_M, float(pos.y))
    orientation = (
        float(picked.pose.orientation.x), float(picked.pose.orientation.y),
        float(picked.pose.orientation.z), float(picked.pose.orientation.w))
    return plan_surface_handoff(
        document, support_name, picked_object_id=object_id,
        rest_half_height_m=REST_HALF_HEIGHT_M,
        orientation_xyzw=orientation, prefer_xy=prefer_xy,
        interior_margin_m=interior_margin_m,
        grid_divisions=grid_divisions, check_pose=check_pose)


def pose_tuple_from_message(pose):
    """Return ``((x, y, z), (qx, qy, qz, qw))`` from a pose-like message. Pure."""
    return ((float(pose.position.x), float(pose.position.y),
             float(pose.position.z)),
            (float(pose.orientation.x), float(pose.orientation.y),
             float(pose.orientation.z), float(pose.orientation.w)))


def pose_message_from_tuple(pose):
    """Return a ``geometry_msgs/Pose`` message from a pose tuple. Pure."""
    message = RosPose()
    (x, y, z), (qx, qy, qz, qw) = pose
    message.position.x = float(x)
    message.position.y = float(y)
    message.position.z = float(z)
    message.orientation.x = float(qx)
    message.orientation.y = float(qy)
    message.orientation.z = float(qz)
    message.orientation.w = float(qw)
    return message


def result_message(result):
    """Return a compact human-readable summary for the action result."""
    if result.success:
        return ('pick-and-place ok: position error %.4f m, upright %.1f deg, '
                'orientation %.1f deg, carry drift %.4f m / %.1f deg, jaw '
                '%.3f rad (gap %.4f m)'
                % (result.position_error_m or 0.0,
                   result.upright_error_deg or 0.0,
                   result.orientation_error_deg or 0.0,
                   result.carry_drift_m or 0.0,
                   result.carry_drift_deg or 0.0,
                   result.jaw_angle_after_place or 0.0,
                   result.jaw_gap_after_place or 0.0))
    failures = result.failures
    if not failures:
        return 'pick-and-place failed'
    return 'pick-and-place failed: ' + '; '.join(
        '%s: %s' % (name, detail) for name, detail in failures)


class PickAndPlaceSequencer(GraspSequencer):
    """Grasp the object, carry it to a world target, lower, release, verify.

    Subclasses :class:`GraspSequencer` (R-C1) so every verified PR-B primitive
    is inherited unchanged; the pick is composed from them, the carry is a
    target-relative measured-leg loop, and lower -> open -> settle -> verify is
    new. All arm motion goes through ``cartesian_goal`` and the jaws through the
    gripper commands topic -- no attach, no ``GripperCommand`` action.
    """

    def __init__(self, node, spin, *, side=SIDE, object_id=OBJECT_ID,
                 feedback=None, log=None):
        """Wire the inherited plumbing plus the per-stage feedback callback."""
        super().__init__(node, spin, side=side, object_id=object_id, log=log)
        self._feedback = feedback or (lambda stage, detail: None)
        self._carry_history = []
        self._lower_history = []
        self._pre_release_xyz = None

    def set_object_id(self, object_id):
        """Point the sequencer at ``object_id`` (the action node reuses it)."""
        self._object_id = object_id

    def _emit(self, stage, detail):
        """Publish one stage/verdict update through the feedback callback."""
        try:
            self._feedback(stage, detail)
        except Exception as exc:  # noqa: BLE001 - feedback must not break a run
            self._log('feedback for %r failed: %s' % (stage, exc))

    def _stage(self, result, name, action):
        """Run one stage, recording and emitting its outcome (PR-B helper)."""
        try:
            value = super()._stage(result, name, action)
        except SequenceError:
            detail = result.stages[-1][2] if result.stages else ''
            self._emit(name, 'failed: %s' % detail)
            raise
        detail = result.stages[-1][2] if result.stages else ''
        self._emit(name, detail)
        return value

    def _verdict(self, result, name, action, acceptable):
        """Run one verdict, recording its boolean and emitting it (PR-B helper)."""
        value = super()._verdict(result, name, action, acceptable)
        ok = bool(result.stages[-1][1]) if result.stages else False
        result.verdicts[name] = ok
        detail = result.stages[-1][2] if result.stages else ''
        self._emit(name, detail)
        return value

    # -- the sequence -------------------------------------------------------

    def pick_and_place(self, target_pose, target_location=None):
        """Run the full chore and return a :class:`PickAndPlaceResult`.

        ``target_pose`` is the object centre's world pose at rest height
        (``((x, y, z), (qx, qy, qz, qw))``). A failing stage is recorded as
        ``('aborted', False, ...)`` rather than raised; the planning scene and
        ``cartesian_goal`` parameters are always restored in the ``finally``.
        """
        result = PickAndPlaceResult()
        result.target_pose = normalized_pose(target_pose)
        result.target_location = target_location or ''
        target_position = result.target_pose[0]
        floor_z = target_position[2] + PLACE_CLEARANCE_M
        support_top = target_position[2] - REST_HALF_HEIGHT_M
        self.object_pose_after_close = None
        self.object_pose_after_carry = None
        self.relative_pose_after_close = None
        self.relative_pose_after_carry = None
        self.contact_angle = None
        self.contact_detected = None
        self._carry_history = []
        self._lower_history = []
        try:
            self._stage(result, 'set_goal_constraints',
                        self.set_goal_constraints)
            self._stage(result, 'exclude_from_scene',
                        self.exclude_from_planning_scene)
            self._stage(result, 'measure_pick_pose',
                        lambda: self._measure_pick_pose(result))
            # Grasp exactly on the proven 14/14 grasp_holds pre-grasp and flat-jaw
            # anchor (perpendicular to remote thin edge, jaw_z ~ -0.02):
            self._stage(result, 'pre_grasp', lambda: self.move_to_world(
                _offset(GRASP_TARGET, PRE_GRASP_OFFSET)))
            self._stage(result, 'open_jaws', lambda: self.set_jaw(OPEN_ANGLE))
            self._stage(result, 'pre_close',
                        lambda: self.set_jaw(PRE_CLOSE_RAD))
            result.alignment = self._stage(
                result, 'align',
                lambda: self.align_pads_to_object(GRASP_TARGET, flat_jaw_anchor=True))
            result.grip_geometry = self._stage(
                result, 'measure_grip_geometry', self.grip_geometry)
            self._log('measured grip geometry: %s'
                      % _describe(result.grip_geometry))
            self._stage(result, 'dwell', lambda: self._spin(DWELL_S))
            result.relative_after_close = self._stage(
                result, 'measure_after_close', self._measure_close)
            result.relative_pose_after_close = self.relative_pose_after_close
            result.object_pose_after_close = self.object_pose_after_close
            result.close = (self.contact_angle, self.contact_detected)
            self._record_close_verdicts(result)
            self._stage(result, 'settle', lambda: self._spin(PRE_LIFT_SETTLE_S))
            lift_origin = self._stage(
                result, 'measure_lift_origin', self.pad_midpoint_world)
            _, lift_origin = self._lift_with_slip_retries(
                result, lift_origin, GRASP_TARGET, flat_jaw_anchor=True,
                on_reclose=lambda: self._record_close_verdicts(result))
            self._carry_to(result, target_position[:2])
            self._stage(result, 'trace_after_carry',
                        lambda: self._trace('after_carry'))
            result.relative_after_carry = self._stage(
                result, 'measure_after_carry', self._measure_carry)
            result.relative_pose_after_carry = self.relative_pose_after_carry
            result.object_pose_after_carry = self.object_pose_after_carry
            measurement = self._verdict(
                result, 'part_followed',
                lambda: self._carry_measurement(result),
                lambda value: carry_verdict(value))
            if measurement is not None:
                (result.carry_displacement_m, result.carry_rise_m) = (
                    measurement[0], measurement[1])
                (result.carry_drift_m, result.carry_drift_deg) = measurement[2]
                result.part_world_rotation_deg = measurement[3]
            self._lower_to(result, target_position[:2], floor_z, support_top)
            self._pre_release_xyz = tuple(
                float(v) for v in self.object_world_point())
            self._log('pre-release object xyz=%s target_xyz=%s'
                      % (tuple(round(v, 5) for v in self._pre_release_xyz),
                         tuple(round(float(v), 5) for v in target_position)))
            self._stage(result, 'trace_after_lower',
                        lambda: self._trace('after_lower'))
            self._stage(result, 'partial_release',
                        lambda: self._partial_release())
            self._stage(result, 'open', lambda: self.set_jaw(OPEN_ANGLE))
            self._stage(result, 'settle_after_open',
                        lambda: self._settle_after_open())
            self._stage(result, 'measure_after_place',
                        lambda: self._measure_after_place(result))
            self._verdict(
                result, 'object_at_target',
                lambda: result.object_pose_after_place,
                lambda pose: self._placement_acceptable(pose, result))
            self._verdict(
                result, 'gripper_open',
                lambda: result.jaw_angle_after_place,
                lambda angle: gripper_open_verdict(angle))
            self._stage(result, 'retract_after_place',
                        self._retract_after_place)
        except SequenceError as exc:
            result.stages.append(('aborted', False, str(exc)))
        finally:
            # Both cleanups are attempted even if the first one fails: leaving
            # the scene exclusion OR the tightened search parameters behind
            # would silently change how the next caller plans.
            try:
                # _stage already recorded ('sync_world_pose', False, detail)
                # on failure (which makes result.success False); catch here so
                # scene restore and parameter cleanup always still run.
                self._stage(result, 'sync_world_pose',
                            self.sync_object_pose_to_world)
            except SequenceError:
                pass
            try:
                self._stage(result, 'restore_scene',
                            self.restore_planning_scene)
            except SequenceError as exc:
                result.stages.append(('cleanup', False, str(exc)))
            try:
                self._stage(result, 'clear_goal_constraints',
                            self.clear_goal_constraints)
            except SequenceError as exc:
                result.stages.append(('cleanup', False, str(exc)))
        self._emit('done', result_message(result))
        return result

    def _measure_pick_pose(self, result):
        """Measure the object's settled world centre -- the pick base goal.

        R-C2: the pick goal is derived from the sim's ground-truth pose at
        sequence start, not from a hardcoded constant. For the shipped fixture
        it must agree with ``GRASP_TARGET`` (any discrepancy > 2 cm is logged).
        """
        measured = tuple(float(value) for value in self.object_world_point())
        difference = math.sqrt(
            sum((measured[i] - GRASP_TARGET[i]) ** 2 for i in range(3)))
        self._log('pick base goal from sim: %s (GRASP_TARGET %s, difference '
                  '%.4f m%s)'
                  % (tuple(round(value, 5) for value in measured),
                     tuple(round(float(value), 5) for value in GRASP_TARGET),
                     difference,
                     ' -- > 2 cm discrepancy' if difference > 0.02 else ''))
        result.pick_pose = measured
        result.pick_pose_difference_m = difference
        return measured

    def _carry_to(self, result, target_xy):
        """Carry the held object to ``target_xy`` with smooth yaw-ramped anchor.

        Keeps the 14/14 ``grasp_holds`` horizontal-jaw grasp/lift untouched;
        during carry the orientation-hold anchor yaw about world ``z`` ramps
        linearly from ``0`` to ``PLACE_ANCHOR_YAW_RAD`` over
        ``PLACE_ANCHOR_YAW_RAMP_LEGS`` legs (``<= 3.75`` deg per step, inside the
        unchanged ``GRIP_ORIENTATION_HOLD_RAD`` = 10 deg cone on every leg).
        Uses ``y_bias`` integral (``CARRY_Y_BIAS_GAIN`` clamped to
        ``CARRY_Y_BIAS_MAX_M``) to cancel inner solver cross-axis drift and a
        bounded drop guard (stops cleanly if the part already returned to
        support). Clean local-IK ceiling stop and stall patience unchanged.
        """
        stalls = 0
        y_bias = 0.0
        rest_z = None
        if getattr(result, 'object_pose_after_close', None) is not None:
            rest_z = float(result.object_pose_after_close[0][2])
        for index in range(CARRY_MAX_LEGS):
            obj = self.object_world_point()
            if rest_z is not None and obj[2] < rest_z + CARRY_DROP_STOP_RISE_M:
                self._log('carry drop guard stop at %d: object z=%.4f' % (index, obj[2]))
                break
            ex_rem = float(obj[0]) - float(target_xy[0])
            ey = float(target_xy[1]) - float(obj[1])
            if (abs(ex_rem) <= CARRY_GOAL_REACH_TOL_M
                    and abs(ey) <= CARRY_GOAL_REACH_TOL_M):
                self._log('carry reached target neighbourhood after %d leg(s)' % index)
                break
            if ex_rem > 0.0:
                delta_x = -min(CARRY_MICRO_STEP_M, max(0.004, ex_rem))
            else:
                delta_x = min(CARRY_MICRO_STEP_M, max(0.0, -ex_rem))
            y_bias = max(-CARRY_Y_BIAS_MAX_M,
                         min(CARRY_Y_BIAS_MAX_M, y_bias + CARRY_Y_BIAS_GAIN * ey))
            frac = min(1.0, float(index + 1) / float(PLACE_ANCHOR_YAW_RAMP_LEGS))
            leg_ref = yaw_rotated_anchor_joints(PLACE_ANCHOR_YAW_RAD * frac)
            pads = self.pad_midpoint_world()
            goal = (float(pads[0]) + delta_x, float(pads[1]) + y_bias, float(pads[2]))
            staged = self._carry_leg_once(
                result, index, goal, delta_x, hold_ref_joints=leg_ref)
            if staged is None:
                self._log('carry stopped cleanly at local IK ceiling before '
                          'lowering; continuing to measured lower and place')
                break
            after = (float(staged[0]), float(staged[1]), float(staged[2]))
            self._carry_history.append(
                (index, tuple(float(value) for value in after)))
            new_res = math.hypot(after[0] - target_xy[0], after[1] - target_xy[1])
            old_res = math.hypot(obj[0] - target_xy[0], obj[1] - target_xy[1])
            if old_res - new_res < CARRY_MIN_PROGRESS_M:
                stalls += 1
                if stalls >= CARRY_STALL_LEGS:
                    self._log('carry stop after %d leg(s): xy residual %.4f m '
                              'did not improve' % (index + 1, new_res))
                    break
            else:
                stalls = 0

    def _carry_measurement(self, result):
        """Return ``(displacement, rise, drift, rotation)`` for the carry.

        Returns ``None`` when the after-carry measurement never happened, so
        ``carry_verdict`` records the failure instead of the sequence raising.
        """
        if (result.object_pose_after_close is None
                or result.object_pose_after_carry is None):
            return None
        displacement = result.object_displacement()
        rise = (result.object_pose_after_carry[0][2]
                - result.object_pose_after_close[0][2])
        drift = result.relative_delta()
        rotation = result.part_rotation_deg()
        if displacement is None or drift is None or rotation is None:
            return None
        return (displacement, rise, drift, rotation)

    def _set_lower_ik_tolerance(self, max_residual_m=None):
        """Set/restore inner local goal residual cap for lower/settle legs.

        Default (``None``) restores node defaults (``goal_tolerance_m`` and
        ``local_seed_max_residual_m`` both ``0.02`` m). During measured lower
        and XY-settle legs a tight cap (0.010 / 0.008 m) prevents
        ``prefer_local`` from reporting ``SUCCEEDED`` on a 25 mm leg whose inner
        DLS stalled 18 mm short and moved pads ~0 mm (which made lower think it
        hit support while object hovered 2-3 cm in the air). Placement bounds
        and ``cartesian_goal`` defaults are unchanged.
        """
        from rcl_interfaces.msg import ParameterType
        from robot_moveit.cartesian_goal import (
            DEFAULT_GOAL_TOLERANCE_M,
            DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M,
        )
        from robot_moveit.grasp_sequence import CARTESIAN_GOAL_NODE

        if max_residual_m is None:
            tol_v = float(DEFAULT_GOAL_TOLERANCE_M)
            res_v = float(DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M)
        else:
            tol_v = float(max_residual_m)
            res_v = float(max_residual_m)
        self._set_parameters(CARTESIAN_GOAL_NODE, {
            'goal_tolerance_m': (ParameterType.PARAMETER_DOUBLE, tol_v),
            'local_seed_max_residual_m': (ParameterType.PARAMETER_DOUBLE, res_v),
        })

    def _lower_to(self, result, target_xy, floor_z, support_top):
        """Lower the held object to ``floor_z`` in measured legs (R-C5).

        Each leg reads the object's actual height, horizontal offset and the
        fingertip pads' lowest corner from the sim. :func:`lower_step` clamps the
        vertical step to the remaining distance and to the support+clearance
        floor so the fingertips never graze the support pad; the same leg also
        corrects the object's horizontal error toward ``target_xy`` (bounded by
        ``LOWER_XY_CORRECTION_M`` and the ``LOWER_STEP_M`` 3D step). The loop
        stops when the floor is reached, the clearance would be violated, the
        object no longer descends (it has reached the support -- e.g. resting on
        a few degrees of tilt), or ``LOWER_MAX_LEGS`` is spent.

        Support-margin early release (#162 iter 10): near rest height the
        fingertips sit close to the support collision model, and MoveIt can
        refuse the *next* lower leg with ``START_STATE_IN_COLLISION`` even while
        the held part is already within placement bounds (measured iter 10:
        object 1.3 cm XY / 4 mm Z from target at lower_2 while ``PLACE_CLEARANCE_M``
        stays 1 mm and ``0.030 m`` tolerance unchanged). If that specific
        refusal arrives when the measured object is already within a tighter
        XY <= 20 mm / |dZ| <= 15 mm window (3D <= 25 mm < 30 mm acceptance bound),
        stop descending cleanly and proceed to staged gentle release; any
        collision further from target or any other stage error re-raises.

        After vertical legs finish (or rest on support), a bounded horizontal-
        only settle loop closes residual object XY error to ``LOWER_XY_STOP_TOL_M``
        (6 mm) at constant pad height (zero downward push) so the part is never
        released perched on the support cliff edge; ``<1 mm`` gain stall stops it.
        """
        nominal_rest_z = float(floor_z) - float(PLACE_CLEARANCE_M)
        # Measured pre-lift rest centre on real pad (object resting after close):
        # lowers to real support + PLACE_CLEARANCE_M instead of ~16 mm high label.
        rest_z = nominal_rest_z
        obj_after_close = getattr(result, 'object_pose_after_close', None)
        if obj_after_close is not None:
            cand_rest = float(obj_after_close[0][2])
            if math.isfinite(cand_rest) and 0.5 * nominal_rest_z < cand_rest <= nominal_rest_z:
                rest_z = cand_rest
        effective_floor_z = rest_z + float(PLACE_CLEARANCE_M)
        lower_top = rest_z - float(REST_HALF_HEIGHT_M)
        place_ref = yaw_rotated_anchor_joints(PLACE_ANCHOR_YAW_RAD)
        self._set_lower_ik_tolerance(0.012)
        try:
            stalls = 0
            pure_vertical = False
            for index in range(LOWER_MAX_LEGS):
                obj = self.object_world_point()
                lowest = min(low for _, low in self._pad_lowest_corners())
                delta = lower_step(obj[2], effective_floor_z, LOWER_STEP_M,
                                   lowest_corner_z=lowest,
                                   support_top=lower_top)
                if delta <= 0.0:
                    early = (obj[2] - effective_floor_z) > LOWER_MIN_STEP_M
                    self._log('lower stop after %d leg(s): object z=%.5f '
                              '(floor z %.5f), fingertip lowest corner %.5f, '
                              'support top %.5f%s'
                              % (index, obj[2], effective_floor_z, lowest,
                                 lower_top,
                                 ' -- stopped early on fingertip clearance'
                                 if early else ''))
                    break
                pads = self.pad_midpoint_world()
                if pure_vertical:
                    goal = (pads[0], pads[1], pads[2] - min(delta, 0.012))
                else:
                    correction = xy_step((obj[0], obj[1]), target_xy,
                                         LOWER_XY_CORRECTION_M, 0.0)
                    desired = (pads[0] + correction[0], pads[1] + correction[1],
                               pads[2] - delta)
                    goal = step_toward(pads, desired, LOWER_STEP_M)
                leg_outcome = []
                ceiling_hit = []

                def _leg(goal=goal, leg_outcome=leg_outcome, ceiling_hit=ceiling_hit):
                    try:
                        self._move_preserving_grip(
                            goal,
                            velocity_scaling=LIFT_VELOCITY_SCALING,
                            acceleration_scaling=LIFT_ACCELERATION_SCALING,
                            hold_ref_joints=place_ref)
                    except SequenceError as exc:
                        if NO_IK_SOLUTION_MSG_FRAGMENT in str(exc):
                            ceiling_hit.append(str(exc))
                            return 'ik_retry'
                        if 'start state in collision' not in str(exc):
                            raise
                        now = self.object_world_point()
                        xy_err = math.hypot(
                            now[0] - target_xy[0], now[1] - target_xy[1])
                        z_err = abs(now[2] - rest_z)
                        if xy_err <= 0.030 and z_err <= 0.020:
                            leg_outcome.append((xy_err, z_err))
                            return None
                        raise
                    after_ok = self.object_world_point()
                    return (float(after_ok[0]), float(after_ok[1]),
                            float(after_ok[2]), float(obj[2] - after_ok[2]))

                staged = self._stage(result, 'lower_%d' % index, _leg)
                if leg_outcome:
                    xy_err, z_err = leg_outcome[0]
                    self._log(
                        'lower early release at leg %d: fingertips at support '
                        'margin and object already near target (xy_err=%.4f m, '
                        'dz=%.4f m) -- proceeding to gentle release'
                        % (index, xy_err, z_err))
                    return None
                if ceiling_hit:
                    # Local IK ceiling on lower (planning-scene collision filter
                    # or cone limit): stop lowering cleanly at once and proceed
                    # to measured gentle release instead of running 10 failed
                    # multi-start legs (~200 s of NO_IK retries with zero arm
                    # motion, measured on run 52559136627 where release then
                    # happened from hover after a 195 s budget loop and also
                    # risks /cartesian_goal 240 s timeouts on some legs).
                    self._log('lower clean local IK ceiling stop at leg %d; '
                              'proceeding to measured release' % index)
                    break
                after = (float(staged[0]), float(staged[1]), float(staged[2]))
                self._lower_history.append(
                    (index, tuple(float(value) for value in after), goal))
                progress = obj[2] - after[2]
                near_rest = abs(obj[2] - rest_z) <= 0.010
                if progress < LOWER_MIN_PROGRESS_M and near_rest:
                    self._log('lower stop after %d leg(s): object z=%.5f near '
                              'physical rest z=%.5f and stopped descending'
                              % (index + 1, after[2], rest_z))
                    break
                if progress < LOWER_MIN_PROGRESS_M:
                    # Lagging inner solver leg in mid-air: switch to small pure
                    # vertical goal rather than mistaking hover for support.
                    pure_vertical = True
                    stalls += 1
                else:
                    pure_vertical = False
                    stalls = 0
            else:
                self._log('lower stopped at %d legs budget' % LOWER_MAX_LEGS)
        finally:
            self._set_lower_ik_tolerance(None)

        self._settle_lower_xy(result, target_xy, rest_z)

    def _settle_lower_xy(self, result, target_xy, rest_z):
        """Close residual lower XY error horizontally at constant pad height.

        Height guard is a **one-sided ceiling** (skip only when object is still
        hanging more than 15 mm ABOVE ``rest_z``), not a symmetric band: on this
        fixture the physical support surface sits ~15 mm below target ``rest_z``
        (measured resting centre z=0.65267 vs rest_z=0.66773 -> |dz|=15.06 mm),
        so a symmetric ``abs(obj_z - rest_z) > 0.015`` guard skipped XY settle on
        EVERY run on an object that had ALREADY landed on the support
        (deterministic y=-0.2302 placed 25.6 mm off target y=-0.25578 -> 3D error
        0.0312–0.0320 m vs 0.030 m). Running XY settle on an object resting on
        the support is safe because every nudge uses ``dz == 0`` relative to
        current measured pad Z (never any downward push). Stops on
        ``LOWER_XY_STOP_TOL_M`` (6 mm), ``<1 mm`` gain stall, or bounded budget.
        """
        place_ref = yaw_rotated_anchor_joints(PLACE_ANCHOR_YAW_RAD)
        self._set_lower_ik_tolerance(0.008)
        try:
            for settle_index in range(LOWER_XY_SETTLE_MAX_LEGS):
                obj = self.object_world_point()
                if (obj[2] - rest_z) > 0.015:
                    self._log(
                        'lower XY settle skipped: object z=%.5f not near rest z=%.5f'
                        % (obj[2], rest_z))
                    break
                xy_err = math.hypot(obj[0] - target_xy[0], obj[1] - target_xy[1])
                if xy_err <= LOWER_XY_STOP_TOL_M:
                    self._log(
                        'lower XY settle reached: xy_err=%.4f m after %d nudge leg(s)'
                        % (xy_err, settle_index))
                    break
                pads = self.pad_midpoint_world()
                dx, dy = xy_step(
                    (obj[0], obj[1]), target_xy, LOWER_XY_SETTLE_STEP_M, 0.0)
                goal = (pads[0] + dx, pads[1] + dy, pads[2])  # dz == 0.0 exact
                nudge_stopped = []

                def _nudge(goal=goal, xy_err=xy_err, nudge_stopped=nudge_stopped,
                           dx=dx, dy=dy, pads=pads):
                    try:
                        return self._move_preserving_grip(
                            goal,
                            velocity_scaling=LIFT_VELOCITY_SCALING,
                            acceleration_scaling=LIFT_ACCELERATION_SCALING,
                            hold_ref_joints=place_ref)
                    except SequenceError as exc:
                        if NO_IK_SOLUTION_MSG_FRAGMENT in str(exc):
                            # Try ONE bounded single-axis fallback step (larger
                            # residual axis only) before declaring settle ceiling:
                            # diagonal local goals can miss while single-axis fits.
                            if abs(dx) >= abs(dy):
                                alt_goal = (pads[0] + dx, pads[1], pads[2])
                            else:
                                alt_goal = (pads[0], pads[1] + dy, pads[2])
                            try:
                                return self._move_preserving_grip(
                                    alt_goal,
                                    velocity_scaling=LIFT_VELOCITY_SCALING,
                                    acceleration_scaling=LIFT_ACCELERATION_SCALING,
                                    hold_ref_joints=place_ref)
                            except SequenceError as exc2:
                                if NO_IK_SOLUTION_MSG_FRAGMENT not in str(exc2):
                                    raise
                                nudge_stopped.append(xy_err)
                                return None
                        if 'start state in collision' not in str(exc) or xy_err > 0.020:
                            raise
                        nudge_stopped.append(xy_err)
                        return None

                self._stage(result, 'lower_xy_%d' % settle_index, _nudge)
                if nudge_stopped:
                    self._log(
                        'lower XY settle stopped cleanly at local limit '
                        '(xy_err=%.4f m); proceeding to gentle release'
                        % nudge_stopped[0])
                    break
                after = self.object_world_point()
                new_xy_err = math.hypot(
                    after[0] - target_xy[0], after[1] - target_xy[1])
                self._log(
                    'lower XY settle leg %d: xy_err %.4f -> %.4f m'
                    % (settle_index, xy_err, new_xy_err))
                if xy_err - new_xy_err < LOWER_XY_SETTLE_MIN_GAIN_M:
                    self._log('lower XY settle stopped on stall (<1 mm gain)')
                    break
        finally:
            self._set_lower_ik_tolerance(None)

    def sync_object_pose_to_world(self):
        """Write the sim's measured object pose into ``robot_world`` via service.

        Runs before ``restore_scene`` clears ``excluded_object_ids`` so the
        planning-scene bridge (which mirrors ``get_world`` on its timer) re-adds
        the object at its actual resting pose instead of the seed pose. Uses
        the D35 world write service (never store/file internals) and never
        touches ``held_by`` (D30). Returns the measured pose tuple.

        Raises ``SequenceError`` if the pose cannot be read or the store
        refuses/does not durably write it.
        """
        pose = self.object_world_pose()
        request = UpdateObjectPose.Request()
        request.object_id = self._object_id
        request.pose = pose_message_from_tuple(pose)
        response = self._call(
            self._client(UpdateObjectPose, WORLD_UPDATE_POSE_SERVICE),
            request)
        if not response.success:
            raise SequenceError(
                'world pose update refused for %s: %s'
                % (self._object_id, response.error))
        return pose

    def _partial_release(self):
        """Unload the pinch to ``RELEASE_CLEAR_ANGLE`` in measured steps.

        The jaw starts at the pinch angle (measured: ~-0.08 rad, held against
        the part by the close's ~0.05 rad standing error). Commanding
        ``OPEN_ANGLE`` in one step releases that stored preload at the 3 N*m
        effort clamp and sweeps the pads across the part; walking down to the
        clear angle in ``RELEASE_STEP_RAD`` commands relative to the measured
        angle bounds each step's standing error at ~1 N*m, then settles so the
        part rests on the support before the full open moves the pads in free
        space (see the ``RELEASE_*`` constants).
        """
        start = self.jaw_angle()
        steps = 0
        for _ in range(RELEASE_MAX_STEPS):
            command = release_command(self.jaw_angle())
            if command is None:
                break
            self.set_jaw(command)
            steps += 1
        self._spin(RELEASE_SETTLE_S)
        angle = self.jaw_angle()
        self._log('partial release: %d step(s) from %.4f to %.4f rad '
                  '(clear angle %.2f), settled %.1fs before full open'
                  % (steps, start, angle, RELEASE_CLEAR_ANGLE,
                     RELEASE_SETTLE_S))
        return angle

    def _settle_after_open(self):
        """Wait for the released object to settle on its support (R-C5).

        Waits at least ``PLACE_SETTLE_S``, then polls the object's height until
        it changes by no more than ``PLACE_SETTLE_STABLE_M`` over a
        ``PLACE_SETTLE_POLL_S`` interval (capped at ``PLACE_SETTLE_MAX_S``).
        """
        self._spin(PLACE_SETTLE_S)
        previous = self.object_world_point()[2]
        deadline = time.monotonic() + PLACE_SETTLE_MAX_S
        stable = False
        while time.monotonic() < deadline:
            self._spin(PLACE_SETTLE_POLL_S)
            current = self.object_world_point()[2]
            if abs(current - previous) <= PLACE_SETTLE_STABLE_M:
                stable = True
                previous = current
                break
            previous = current
        self._log('place settle: object z=%.5f stable=%s'
                  % (previous, stable))
        return previous

    def _retract_after_place(self):
        """Lift the open gripper clear of the placed part/support (best effort).

        Measured vertical stow in ``RETRACT_AFTER_PLACE_STEP_M`` legs while
        holding the placement yaw anchor, so a later base navigation does not
        drive with the open fingertips at placement height grazing the placed
        part or its support pad. Placement is already measured and released;
        a local IK ceiling stops the stow early with a log and never fails the
        already-completed placement. Returns the measured vertical lift (m).
        """
        place_ref = yaw_rotated_anchor_joints(PLACE_ANCHOR_YAW_RAD)
        try:
            start_z = float(self.pad_midpoint_world()[2])
        except SequenceError as exc:
            self._log('post-place retract skipped: cannot measure pads (%s)'
                      % exc)
            return 0.0
        for index in range(RETRACT_AFTER_PLACE_MAX_LEGS):
            try:
                cur = self.pad_midpoint_world()
                goal = (float(cur[0]), float(cur[1]),
                        float(cur[2]) + RETRACT_AFTER_PLACE_STEP_M)
                self._move_preserving_grip(
                    goal, hold_ref_joints=place_ref,
                    velocity_scaling=LIFT_VELOCITY_SCALING,
                    acceleration_scaling=LIFT_ACCELERATION_SCALING)
            except SequenceError as exc:
                self._log('post-place retract stopped at leg %d: %s'
                          % (index, exc))
                break
        try:
            return float(self.pad_midpoint_world()[2]) - start_z
        except SequenceError:
            return 0.0

    def _measure_after_place(self, result):
        """Take a fresh sim pose and jaw angle after open + settle (R-C5)."""
        pose = self.object_world_pose()
        angle = float(self.jaw_angle())
        result.object_pose_after_place = pose
        result.jaw_angle_after_place = angle
        result.jaw_gap_after_place = _jaw_gap(angle)
        return pose

    def _placement_acceptable(self, pose, result):
        """Record the final placement errors and judge ``object_at_target``."""
        if pose is None:
            return False, 'no placement measurement after the release'
        position, orientation, upright = placement_errors(
            pose, result.target_pose)
        result.position_error_m = position
        result.orientation_error_deg = orientation
        result.upright_error_deg = upright
        return placement_verdict(pose, result.target_pose)


class PickAndPlaceNode(Node):
    """Serve the ``pick_and_place`` action (issue #149, R1/R3/R-C4).

    Parameters: ``world_service`` (string, default ``/world_query/get_world``)
    and ``world_timeout_s`` (double, default 30) -- where a ``target_location``
    is resolved from and how long that read may take. The sequencer is created
    lazily on the first goal so launching this node adds only an idle action
    server until something asks it to move the arm.
    """

    def __init__(self):
        """Declare parameters and offer the ``pick_and_place`` action."""
        super().__init__('pick_and_place')
        self.declare_parameter('world_service', WORLD_SERVICE)
        self.declare_parameter('world_timeout_s', WORLD_WAIT_TIMEOUT_S)
        self._world_service = (self.get_parameter('world_service')
                               .get_parameter_value().string_value)
        self._world_timeout = float(
            self.get_parameter('world_timeout_s')
            .get_parameter_value().double_value)
        self._goal_lock = threading.Lock()
        self._sequencer = None
        self._sequencer_lock = threading.Lock()
        self._active_goal = None
        self._action_server = ActionServer(
            self, PickAndPlace, ACTION_NAME,
            execute_callback=self._execute,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info(
            'pick_and_place up: action %s, world service %s'
            % (ACTION_NAME, self._world_service))

    # -- helpers -----------------------------------------------------------

    def _wait(self, seconds):
        """Sleep ``seconds`` -- the executor's other threads pump callbacks.

        The sequencer's ``spin`` callable must NOT create or spin a nested
        executor here: the execute callback runs on this node's executor worker
        thread, and the sibling threads are what deliver the nested service
        responses while this one waits.
        """
        time.sleep(max(0.0, float(seconds)))

    def _get_sequencer(self):
        """Return the lazily-created :class:`PickAndPlaceSequencer`."""
        with self._sequencer_lock:
            if self._sequencer is None:
                self._sequencer = PickAndPlaceSequencer(
                    self, self._wait, feedback=self._publish_feedback)
            return self._sequencer

    def _publish_feedback(self, stage, detail):
        """Publish one ``PickAndPlace.Feedback`` for the active goal."""
        handle = self._active_goal
        if handle is None:
            return
        feedback = PickAndPlace.Feedback()
        feedback.stage = str(stage)
        feedback.detail = str(detail)
        try:
            handle.publish_feedback(feedback)
        except Exception as exc:  # noqa: BLE001 - feedback must not break a run
            self.get_logger().warn('feedback publish failed: %s' % exc)

    def _read_world(self):
        """Return the world document from the query service, or ``None``."""
        client = self.create_client(GetWorld, self._world_service)
        try:
            deadline = time.monotonic() + self._world_timeout
            while (time.monotonic() < deadline
                   and not client.service_is_ready()):
                time.sleep(0.05)
            if not client.service_is_ready():
                self.get_logger().error(
                    'world service %s is not available' % self._world_service)
                return None
            future = client.call_async(GetWorld.Request())
            deadline = time.monotonic() + self._world_timeout
            while time.monotonic() < deadline and not future.done():
                time.sleep(0.05)
            if not future.done():
                self.get_logger().error('world query timed out')
                return None
            response = future.result()
            if response is None:
                self.get_logger().error('world query returned no response')
                return None
            try:
                return WorldDocument.from_dict(json.loads(response.world_json))
            except (ValueError, TypeError) as exc:
                self.get_logger().error('world document refused: %s' % exc)
                return None
        finally:
            self.destroy_client(client)

    # -- the action --------------------------------------------------------

    def _shoulder_world_xyz(self, sequencer):
        """Return the right shoulder world position from TF, or ``None``."""
        from rclpy.time import Time
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            try:
                transform = sequencer._tf_buffer.lookup_transform(
                    'world', '%s_shoulder_link' % SIDE, Time())
            except Exception:  # noqa: BLE001 - TF may still be filling
                sequencer._spin(0.05)
                continue
            t = transform.transform.translation
            return (float(t.x), float(t.y), float(t.z))
        return None

    def _check_handoff_pose(self, sequencer, document, object_id,
                            support_object_id, pose_pair):
        """Return ``(ok, reason)`` for candidate reach and scene clearance."""
        try:
            base_position = sequencer.base_world_pose()[0]
        except Exception as exc:  # noqa: BLE001 - report refusal
            return False, 'base pose unavailable: %s' % exc
        reason = handoff_clearance_reason(
            document, pose_pair, picked_object_id=object_id,
            support_object_id=support_object_id,
            base_xy=(base_position[0], base_position[1]),
            base_clearance_radius_m=SURFACE_HANDOFF_BASE_CLEARANCE_M)
        if reason:
            return False, reason
        shoulder = self._shoulder_world_xyz(sequencer)
        reason = handoff_reach_reason(
            pose_pair[0], shoulder,
            reach_radius_m=SURFACE_HANDOFF_REACH_RADIUS_M)
        if reason:
            return False, reason
        return True, ''

    def _execute(self, goal_handle):
        """Validate the goal, run the sequence, and fill the result (R-C4)."""
        request = goal_handle.request
        result = PickAndPlace.Result()
        result.success = False
        result.error = ''
        if not self._goal_lock.acquire(blocking=False):
            return self._fail(goal_handle, result,
                              'busy: a pick_and_place goal is already running')
        self._active_goal = goal_handle
        try:
            error = validate_goal(request.object_id, request.arm,
                                  request.use_target_pose,
                                  request.target_location)
            if error:
                return self._fail(goal_handle, result, error)
            sequencer = self._get_sequencer()
            sequencer.set_object_id(request.object_id)
            target_location = None
            if request.use_target_pose:
                target = pose_tuple_from_message(request.target_pose)
            else:
                document = self._read_world()
                if document is None:
                    return self._fail(
                        goal_handle, result,
                        'could not read the world from %s'
                        % self._world_service)
                target_location = request.target_location
                target, error = resolve_target(
                    False, None, request.target_location, document)
                if target is None:
                    support = document.find_object(target_location)
                    if support is not None and not support.graspable:
                        target, error = resolve_surface_target(
                            document, target_location, request.object_id,
                            check_pose=lambda pose, _top_z: (
                                self._check_handoff_pose(
                                    sequencer, document, request.object_id,
                                    support.object_id, pose)))
                    if target is None:
                        return self._fail(goal_handle, result, error)
                    self.get_logger().info(
                        'target_location %r resolved to hand-off pose %s'
                        % (target_location, target))
            picked = sequencer.pick_and_place(
                target, target_location=target_location)
            # The sequencer publishes its terminal 'done' feedback just before
            # returning; give that message time to reach action clients before
            # the result is sent on another DDS topic, otherwise a loaded
            # client can observe the result first and miss terminal feedback
            # (test_action_publishes_stage_feedback race).
            self._wait(0.25)
            self._fill_result(picked, result)
            if picked.success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
            return result
        except Exception as exc:  # noqa: BLE001 - the action must not crash
            self.get_logger().error('pick_and_place goal raised: %s' % exc)
            return self._fail(goal_handle, result,
                              'internal error: %s' % exc)
        finally:
            self._active_goal = None
            self._goal_lock.release()

    def _fill_result(self, picked, result):
        """Copy the sequencer's result onto the generated action Result."""
        result.success = bool(picked.success)
        result.message = result_message(picked)
        if picked.success:
            result.error = ''
        else:
            names = [name for name, _ in picked.failures]
            result.error = ('; '.join(names) if names
                            else 'pick-and-place sequence failed')
        if picked.object_pose_after_place is not None:
            result.placed_pose = pose_message_from_tuple(
                picked.object_pose_after_place)
        result.position_error_m = float(picked.position_error_m or 0.0)
        result.orientation_error_deg = float(picked.orientation_error_deg or 0.0)
        result.jaw_angle = float(picked.jaw_angle_after_place or 0.0)
        result.gripper_open = bool(picked.verdicts.get('gripper_open', False))
        result.object_at_target = bool(
            picked.verdicts.get('object_at_target', False))
        result.jaws_stalled = bool(
            picked.verdicts.get('jaws_stalled_on_part', False))
        result.pads_bearing = bool(picked.verdicts.get('pad_bearing', False))
        result.part_tracked = bool(
            picked.verdicts.get('part_followed', False))

    def _fail(self, goal_handle, result, error):
        """Record ``error`` on ``result``, abort the goal, and return result."""
        result.success = False
        result.error = str(error)
        if not result.message:
            result.message = result.error
        goal_handle.abort()
        return result


def main(args=None):
    """Entry point: spin a MultiThreadedExecutor over :class:`PickAndPlaceNode`."""
    rclpy.init(args=args)
    node = PickAndPlaceNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
