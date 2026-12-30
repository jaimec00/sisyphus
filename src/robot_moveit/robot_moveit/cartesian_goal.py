# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Drive a Cartesian goal for one arm through MoveIt (PR2 / issue #147, R5).

This is the service the brain (and the acceptance tests) speak to when it wants
"put the gripper at this pose". It is a thin, honest wrapper around MoveIt's
planning interface plus one thing MoveIt cannot tell us: *why* a plan failed.

Why the envelope pre-check exists (R3)
--------------------------------------
``moveit_msgs/MoveItErrorCodes.PLANNING_FAILED`` (-1) is ambiguous: OMPL returns
it both for "no collision-free path" and for "the goal is out of reach" (the IK
sampler simply never succeeds, and the group has no Cartesian path to fall back
on). A caller that wants ``out_of_reach`` to be a distinct outcome -- the Mock
backend and the skill layer both treat it as one, and acceptance criterion 2
asks for it -- cannot recover that from the code alone. So this node reproduces
the backend's reach rule *before* planning: the target must lie within
``reach_radius`` (0.85 m) of the arm's own shoulder origin, both measured in
``base_link``.

The ``world`` frame is pinned to ``map`` by launch's static identity
``world -> map`` (Nav2's map_node pins ``map -> odom``); ``base_link`` is
reached through live ``odom -> base_link`` when ``nav:=true``, or a static
identity ``map -> base_link`` when ``nav:=false``. A goal's ``world`` pose
therefore resolves through TF into the live ``base_link`` even after the
base has moved. Nothing in this node invents a frame.

The shoulder origin comes from TF2, not a constant. That is deliberate: the
shoulder rides the prismatic column, so its height depends on the current
``column_lift`` position, and a hard-coded z would be wrong the moment the lift
moves. TF2 gives the same growing/spinning frame the planner uses.

Where the numbers come from
---------------------------
``reach_radius`` is 0.85 m, the sphere around each shoulder that
``robot_backends.mock_backend._require_reachable`` enforces and that
``robot_description/urdf/arm.xacro`` declares (``xacro:property
reach_radius``). The "~0.4 m" figure in the D39 prose is the *task* envelope,
not arm reach. It is a parameter with the URDF's value as the default, so an arm
swap changes one config value rather than a buried literal.

Why the goal is a joint-space state, not a 6-DOF pose (empirical)
------------------------------------------------------------------
The SO-101 arm is **5-DOF** (shoulder pan/lift, elbow flex, wrist flex/roll --
there is no wrist yaw), so its *reachable set is a position volume with a
position-dependent orientation*, not a 6-DOF pose set. Measured on this stack
(``/compute_ik``, with the neutral tip orientation (-0.5, 0.5, 0.5, 0.5)):

* the neutral tip position (0.383, 0.18, 0.791) -> ``val=1`` (solvable);
* (0.30, 0.18, 0.791) -> ``val=1``; but
* (0.45, 0.18, 0.791) -> ``val=-31`` and (0.45, 0.34, 0.70) -> ``val=-31``.

Forward reach needs the tool to *rotate*, and a fixed-orientation pose goal
(what ``set_goal_state(pose_stamped_msg=...)`` builds, with its tight default
orientation tolerance) is unsatisfiable for most of the workspace -- OMPL then
reports "Unable to sample any valid states for goal tree" and the plan fails
with ``FAILURE``. A ``motion_plan_constraints`` **position-only** goal fails the
same way: MoveIt's constraint sampler still needs an IK solve, and KDL's IK
targets the full pose.

The approach that works, and the one this node uses: **search the arm's own
forward kinematics for a joint state whose tip lands within tolerance of the
requested point**, then hand MoveIt that state as a joint-space goal
(``set_goal_state(robot_state=...)``). This is exactly "a Cartesian goal" on an
under-actuated arm -- the position is honoured, the orientation is whatever the
arm must adopt to get there -- and it is what the Mock backend's reach test (a
*sphere* around the shoulder) already models. Recorded in implementation.md
along with the reason R5's literal ``pose_stamped_msg`` form cannot work here.

Optional orientation constraint (issue #155 / R5)
------------------------------------------------
A *position-only* goal is orientation-blind: for a given point the FK search
returns whichever in-tolerance joint state the grid reaches first, and on this
under-actuated arm that is often a *forward* approach where a *top-down* one is
needed (a grasp must come down onto the object with the jaws straddling its thin
axis, else the close pinches nothing). Two optional, backward-compatible
parameters pin the orientation without touching the goal shape:

* ``approach_axis`` -- the base-frame direction the gripper's approach axis
  (``<side>_gripper_base_link`` local ``+x``, the direction the jaws point) must
  have at the goal;
* ``grasp_axis`` -- the base-frame direction the jaw-separation axis (local
  ``+z``) must have (compared by absolute value -- the jaws are symmetric).

Both default to empty (disabled) so every existing caller is unchanged. When
set, a candidate only counts if it is within ``goal_tolerance_m`` *and* every
requested axis is aligned to at least ``axis_min_dot`` (cosine). The search then
returns ``NO_IK_SOLUTION`` when no sampled state satisfies both -- honestly
reporting an unreachable *constrained* goal rather than silently returning a
mis-oriented one.

Plan -> execute
---------------
``moveit_py``'s ``PlanningComponent`` plans with the full collision checker (the
same disabled-collision set the SRDF declares), and ``MoveItPy``'s
``TrajectoryExecutionManager`` -- wired to the arm JTCs through
``moveit_controllers.yaml`` -- turns the plan into a
``FollowJointTrajectory`` goal. That is the "not a teleport" property the tests
assert: a real time-parameterised joint trajectory executed by the controller,
not a jump in the sim state.

Error mapping
-------------
* plan ``SUCCESS`` + executed + execution ``SUCCEEDED`` -> ``SUCCESS`` (0)
* envelope pre-check fails                              -> ``OUT_OF_REACH`` (1)
* ``START_STATE_IN_COLLISION`` (-10) / ``GOAL_IN_COLLISION`` (-12) /
  ``PLANNING_FAILED`` (-1) *with contacts*             -> ``COLLISION`` (2)
* any other plan/execute failure                        -> ``FAILURE`` (3)

The ``-1``-with-contacts test is what separates "the arm would have to pass
through itself or the column" from "the planner gave up": MoveIt attaches a
contact list to the response when it found a collision during planning and
attaches none when it simply timed out. Both are reported honestly; neither is
dressed up as success.

Empirically-pinned moveit_py API (2.12.4)
----------------------------------------
Read from the installed bindings and the upstream binding sources, not from
memory (ruling R5's probe):

* ``MoveItPy(node_name=..., name_space='', launch_params_filepaths=[...],
  config_dict=None, provide_planning_service=True, remappings=None)`` -- the
  ctor spins its *own* node on its own executor thread, so it must be given the
  MoveIt parameters (we pass them via ``config_dict``). NB the config dict needs
  ``planning_pipelines: {pipeline_names: [...], namespace: ''}`` -- the flat
  ``planning_pipelines: [...]`` move_group takes is rejected by MoveItCpp with
  "Failed to load any planning pipelines" (verified).
* ``PlanningComponent.set_goal_state(pose_stamped_msg=..., pose_link=...)``.
* ``PlanningComponent.plan(single_plan_parameters=..., multi_plan_parameters=None,
  planning_scene=None, solution_selection_function=None,
  stopping_criterion_callback=None)`` -- the kwargs are ``single_plan_parameters``
  / ``multi_plan_parameters`` (NOT ``plan_parameters``, which is what the
  docstring text says; the binding is authoritative).
* ``PlanRequestParameters(moveit_cpp, ns)`` -- constructed *from the MoveItPy
  instance* plus a parameter namespace, then fields
  ``planning_pipeline``/``planning_time``/``planning_attempts``/
  ``max_velocity_scaling_factor``/``max_acceleration_scaling_factor`` are
  read-write attributes.
* ``MoveItPy.execute(robot_trajectory, controllers=[])`` -- the ``controllers``
  argument is REQUIRED (no default in the binding), so it must be passed
  explicitly. Returns an ``ExecutionStatus`` whose ``__bool__`` is
  ``status == SUCCEEDED``.
* ``PlanningComponent.set_goal_state(robot_state=...)`` takes
  ``moveit.core.RobotState`` (the C++ wrapper), NOT ``moveit_msgs/RobotState``;
  passing the message raises "incompatible function arguments".
* ``RobotState.get_global_link_transform(link)`` returns a **4x4 numpy matrix**
  (translation in the last column), not a pose object -- reading ``.translation``
  raises ``AttributeError``.
* ``JointModelGroup.active_joint_model_bounds`` returns a list of single-element
  lists of ``VariableBounds`` objects (a pybind quirk), read via
  ``entry[0].min_position`` / ``.max_position``.
"""
import math
import threading

from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from robot_moveit.world_to_scene import scene_objects_from_world_json
from robot_moveit_ros_interfaces.srv import CartesianGoal
from robot_world_ros_interfaces.srv import GetWorld
from tf2_ros import Buffer, TransformException, TransformListener

#: Outcome classes on the response (the enum the .srv documents).
STATUS_SUCCESS = 0
STATUS_OUT_OF_REACH = 1
STATUS_COLLISION = 2
STATUS_FAILURE = 3

#: The frame every goal is reasoned about in: the same base the SRDF groups and
#: the planning scene use, and the frame TF2 always has by the time a plan runs.
BASE_FRAME = 'base_link'

#: The frame the *world service* reports object poses in (robot_world's frame
#: name). The launch publishes the identity ``world -> map`` so this frame is
#: resolvable in TF (see moveit_execution.launch.py for why it hangs off `map`
#: and not off `base_link`). Configurable via the `world_frame` parameter.
WORLD_FRAME = 'world'


#: MoveIt's per-arm goal link: the group's tip, the frame the SRDF declares as
#: the arm chain's tip and as the EEF's parent.
GOAL_LINK = '%s_gripper_base_link'

#: How close the gripper must get to the requested point for the FK search to
#: accept a joint state. 2 cm: finer than the objects the robot handles at this
#: stage, coarse enough that a 5-DOF arm's discrete samples land inside it.
DEFAULT_GOAL_TOLERANCE_M = 0.02

#: Grid resolution of the forward-kinematics search, per joint. 14 per joint is
#: 14^5 = 537824 candidates, which at ~0.02 ms per MoveIt FK call is ~10 s for a
#: full sweep -- the search breaks out early when a candidate is in tolerance.
#: Coarser (12) was tried and *missed reachable targets*: the lexicographic grid
#: walks the joint nearest the tool last, so truncating the sweep finds nothing
#: for a target the arm can plainly reach.
DEFAULT_IK_SAMPLES = 14

#: Hard ceiling on forward-kinematics candidates evaluated per goal. A 5-DOF
#: grid at 14 samples/joint is 537824 points; the cap is set just above it so a
#: full sweep always completes (a truncated sweep is what made reachable targets
#: look unreachable) while a larger configured grid still stays bounded.
DEFAULT_IK_MAX_CANDIDATES = 550000

#: How long to wait for a TF chain that is still being published (see
#: ``_lookup_with_wait``). 30 s: enough for the bringup's static transform to
#: reach a late-joining listener, short enough to answer a broken launch.
DEFAULT_TF_WAIT_TIMEOUT_S = 30.0

#: MoveIt's trajectory start-state tolerance, radians. The 0.01 default is
#: tighter than the sim's settled error; 0.1 rad (~5.7 deg) accepts the honest
#: "the arm is close to where the plan assumed" case without accepting an
#: actual jump.
DEFAULT_START_TOLERANCE_RAD = 0.1

#: Planning budget per request. Generous relative to a 5-DOF arm, small enough
#: that a genuinely unreachable goal still answers within one service call.
DEFAULT_PLANNING_TIME_S = 5.0

#: The planning pipeline the config package ships (see move_group.launch.py:
#: the builder is pinned to OMPL because the Pilz template demands a file this
#: package does not ship).
PLANNING_PIPELINE = 'ompl'

#: Minimum cosine between a requested axis (``approach_axis`` / ``grasp_axis``)
#: and the candidate's actual axis, when the constraint is enabled. 0.9 is ~26
#: deg: loose enough that a 14-per-joint FK grid (which walks the tool joint
#: last, so the tool orientation is quantised) still finds candidates, tight
#: enough to reject a wrong-axis approach. Overridable per node.
DEFAULT_AXIS_MIN_DOT = 0.9

#: Local-refinement passes applied to the FK grid's winning candidate (issue
#: #155). 0 (the default) leaves the pre-#155 search byte-for-byte unchanged.
#: The bare grid is coarse by construction -- 14 samples/joint on a 5-DOF arm
#: quantises the tip by up to a couple of centimetres, and a *small* change in
#: the requested point can flip the winner to a neighbouring cell and move the
#: achieved tip by ~2 cm the other way. That is fine for "plan to roughly
#: here", but a friction pinch has to place two 20 mm pads around a 50 mm part,
#: so the sequence turns this on.
DEFAULT_IK_REFINE_ITERATIONS = 0

#: Default point *within* the goal link that a goal is measured at (metres, in
#: the link's own frame). Empty (``None``) means "the link origin", i.e. the
#: pre-#155 behaviour. A grasp measures its goal at the *fingertip pads'*
#: midpoint instead: that point sits ~0.15 m out along the link's +x, so a tilt
#: of theta moves it by 0.15*theta -- an orientation error of a few degrees is
#: centimetres of pad misplacement, and the pads are what has to close on the
#: part. Asking the search for the pad point directly makes orientation error
#: second-order instead of the dominant positioning error.
DEFAULT_GOAL_OFFSET = None

#: ``refine_seed``: a joint vector (the arm's active joints, in group order) to
#: refine *from*, instead of walking the global FK grid. Empty means the grid.
#: This is what turns the search into a **continuous** local solver: the grid's
#: winner is quantised, so a few millimetres of change in the request can flip
#: it to a neighbouring cell and move the achieved point by ~2 cm the other way
#: (measured, issue #155). A caller that can supply the joint vector the robot is
#: *actually* at -- read from `/joint_states` -- gets a local descent whose
#: answer moves smoothly with the request, which is what makes a measured
#: alignment loop converge instead of oscillating.
DEFAULT_REFINE_SEED = None

#: Damped-least-squares settings for the continuous local solve (see
#: ``_joint_goal_for_position._solve``). ``DLS_POSITION_TOL_M`` is the point
#: accuracy the descent aims for -- 0.1 mm, two orders below the ~5 mm the
#: pinch's +/-5 mm budget allows, so the *search* is no longer what limits the
#: grasp. The damping starts small (a good seed is already close) and follows
#: the usual accept-halve / reject-double schedule.
DLS_ITERATIONS = 200

#: Iteration budget for multi-start fallback local DLS solves on held-object legs.
#: Multi-start runs 8 perturbed solves; at full 200 iterations x 12 backtracks
#: each MoveIt is_state_colliding call per trial can cost >200 s wall time under
#: 4-worker CI load (measured: PR #243 iter 11 carry_5 240 s service timeout after
#: single-start residual 0.0234 m triggered multi-start). 45 iterations is >5x
#: more budget than a converging local step needs (typical convergence <15 iters)
#: while bounding worst-case multi-start collision checks so unreachable legs
#: fail fast to NO_IK_SOLUTION -> clean carry ceiling stop. Single-start keeps 200.
DLS_MULTI_START_ITERATIONS = 45
DLS_STEP_EPS_RAD = 1e-5
DLS_DAMPING0 = 1e-3
DLS_DAMPING_MIN = 1e-7
DLS_DAMPING_MAX = 1e3
DLS_POSITION_TOL_M = 1e-4

#: Halvings of the raw Gauss-Newton step allowed per DLS iteration. The raw
#: step can be right in position but overshoot the orientation hold; halving it
#: shrinks the rotation too, so a smaller step is often acceptable where the
#: full one is not (see ``_solve``). 12 halvings = 1/4096 of the step.
DLS_BACKTRACK_STEPS = 12
#: Patience in consecutive non-improving iterations before DLS stops early
#: and returns its best candidate. Once a descent sits on an orientation/
#: axis cone wall, remaining iterations reject all 12 backtracks or gain
#: <1 um while calling RobotState.update() hundreds of times -- seconds
#: of stationary loaded hang per micro-leg (#162).
DLS_STALL_PATIENCE = 12
DLS_MIN_STEP_IMPROVEMENT_M = 1e-6

#: Max position residual (m) at which prefer_local_seed_goal keeps the
#: smooth seeded local DLS joint candidate instead of the global FK grid.
#: Set equal to DEFAULT_GOAL_TOLERANCE_M (2 cm, #162 iteration 8): pure 3D
#: position DLS stalls on the orientation-hold cone wall at 25-60 mm residuals,
#: and a 6 cm cap reported those stalled steps 'ok' (measured iter 7: lift
#: stalled after 3 legs at 4.1 cm part rise, carry delivered only 0.073 m net
#: displacement < 0.10 m, placement landed 4.33 cm off target). Tightening the
#: cap alongside 6D orientation-weighted DLS keeps local motion ONLY for legs
#: that actually reach their target. Opt-in, default off elsewhere.
DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M = DEFAULT_GOAL_TOLERANCE_M

#: lever-arm weight (m per rad) for grip-preserving local 6D DLS. Raised
#: 0.16 -> 0.22 (PR #243 iter 6): exact URDF-FK simulation from the grasp pose
#: showed 0.16 lets lift/carry drift all the way onto the 10 deg hold cone wall
#: (orientation excursion ~10 deg, where part torque levers the pinch open),
#: whereas 0.22 tracks the grasp orientation to ~2 deg excursion across the
#: full +70 mm lift and -0.11..-0.12 m carry with zero local misses inside the
#: unchanged 0.02 m per-leg residual cap and 10 deg cone.
DEFAULT_LOCAL_ORIENTATION_WEIGHT_M_PER_RAD = 0.22

#: Non-improving line-search patience for the 6D orientation-weighted local
#: solver (two-cone trade-off needs a few extra backtracks near cone boundary).
DLS_LOCAL_6D_STALL_PATIENCE = 16

#: Inner joint-bound margin (rad) for the local 6D solver. Exact URDF limits are
#: forbidden: clamping local goals to exact min/max parks joints on the limit,
#: sim settling droops epsilon past it, and MoveIt rejects the next leg's plan
#: with START_STATE_INVALID (-26, contacts=0) -- measured #162 iter 9 lower_1.
DLS_LOCAL_BOUND_MARGIN_RAD = 0.01

#: Float-roundoff tolerance (rad) on the orientation-hold cone comparison.
#: _orientation_error uses 2*acos(dot), which can round an exactly-on-boundary
#: angle to hold + 1e-16 and make backtracking reject every shrinking step.
#: 1e-9 rad (~5.7e-8 deg) absorbs float noise without moving the physical cone
#: (pinned tiny by unit test: hold + 1e-6 rad still refused).
DLS_HOLD_EPS_RAD = 1e-9

#: Max per-joint excursion (rad) from current measured seed allowed for a
#: multi-start local fallback candidate on grip-preserving legs. Prevents large
#: wrist reconfigurations from returning under the "local" label.
MAX_LOCAL_FALLBACK_DQ_RAD = 0.8

#: Minimum per-joint excursion (rad) from current seed a ``prefer_local`` goal
#: candidate must have to be planned/executed by MoveIt. When DLS cannot beat
#: the initial seed's position residual it returns the seed unchanged; sending
#: that (or a <0.01 rad delta) to MoveIt plans a trivial zero-length trajectory
#: that returns ``SUCCEEDED`` in ~0.2 s with zero physical pad motion (measured
#: on runs 52583976633 and 52594597799 stalling carry 0.6-1.2 mm below the 0.10 m
#: displacement floor). 0.012 rad sits just above MoveIt's 0.01 rad tolerance.
MIN_LOCAL_STEP_DQ_RAD = 0.012

#: Deterministic single-joint seed offsets (joint index, delta rad) for local
#: multi-start fallback around current seed when first local DLS stalls above
#: 0.02 m. Pure stdlib verification on URDF FK chain: single-start stalled on
#: 2/4 lift+carry runs while these 8 offsets completed 4/4 with zero global
#: grid jumps and residuals 0.0175-0.0198 m (all inside 0.02 m cap).
LOCAL_MULTI_START_OFFSETS = (
    (0, 0.18), (0, -0.18),
    (1, 0.18), (1, -0.18),
    (2, 0.18), (2, -0.18),
    (4, 0.2), (4, -0.2),
)

#: Axis quality (worst requested axis cosine) a *seed* may have before it is
#: refused. 0.85 is ~32 deg. A seed is the robot's real configuration -- read
#: from ``/joint_states`` -- and the sim's position servos settle a few degrees
#: away from the commanded pose under gravity, so the strict gate the grid must
#: satisfy can be just outside at the seed. Refusing it then hands the
#: correction to the quantised FK grid, which is precisely what made the pad
#: alignment fail to converge (measured, issue #155 resume-6: seed at 0.93 vs
#: the 0.95 gate -> grid fallback -> a correction that moved the pads the wrong
#: way). The descent is now held by the ``orientation_hold_rad``
#: parameter instead of an axis-quality floor: the orientation cannot move far enough to
#: change the axis family, and the quality floor itself stalled small
#: corrections (see the seeded branch). The strict axis gate continues to apply
#: to every grid-resolved goal.
SEED_AXIS_MIN_DOT = 0.85

#: Lever arm (m) converting an orientation error into metres of misplacement of
#: the grasped object (it hangs ~0.15 m past the goal link), used as the mild
#: tie-break between two candidates that are equally close to the request.
#: Deliberately SMALL: the orientation is a *preference*, and letting it outweigh
#: position is what made a 0.02 m-off grid cell win over a 0.001 m one.
REFINE_LEVER_ARM_M = 0.02

#: Orientation *gate* (rad) for the preference. A candidate further than this
#: from the preferred orientation is treated as a different wrist family and
#: penalised by :data:`ORIENTATION_GATE_PENALTY_M`, which no real position error
#: can outbid. The two families this disambiguates are ~180 deg apart (the
#: wrist-roll flip), so a 0.5 rad (~29 deg) gate keeps the family without
#: constraining the pose inside it.
ORIENTATION_GATE_RAD = 0.5
ORIENTATION_GATE_PENALTY_M = 1.0

#: Default MoveIt velocity/acceleration scaling for a plan's execution. The
#: original PR2 value (0.5) is kept as the default so existing callers are
#: unchanged; a caller that carries a grasped object can lower it (issue #155
#: R2(c): inertia must not break a friction hold).
DEFAULT_VELOCITY_SCALING = 0.5
DEFAULT_ACCELERATION_SCALING = 0.5

#: Service-call / TF wait budget inside a request handler.
_SERVICE_TIMEOUT_S = 5.0


def classify_plan_failure(error_code, contacts):
    """Map a failed plan to ``(status, human-readable reason)``.

    Pure, so the mapping is unit-testable without a graph. The distinction that
    matters: a collision is actionable (the caller chose a bad goal, or the
    scene moved) while a bare ``-1`` is "the planner did not find a path" -- do
    not report the second as the first.
    """
    if error_code in (MoveItErrorCodes.START_STATE_IN_COLLISION,
                      MoveItErrorCodes.GOAL_IN_COLLISION):
        which = ('start state in collision'
                 if error_code == MoveItErrorCodes.START_STATE_IN_COLLISION
                 else 'goal in collision')
        return STATUS_COLLISION, (
            'plan rejected: %s (error_code=%d, contacts=%d)'
            % (which, error_code, len(contacts)))
    if error_code == MoveItErrorCodes.PLANNING_FAILED and contacts:
        return STATUS_COLLISION, (
            'plan rejected: collision during planning (error_code=-1, '
            'contacts=%d)' % len(contacts))
    return STATUS_FAILURE, (
        'plan failed: error_code=%d, contacts=%d' % (error_code, len(contacts)))


def is_out_of_reach(target_xyz, shoulder_xyz, reach_radius):
    """Return True when ``target_xyz`` lies outside the reach sphere.

    The same rule as ``mock_backend._require_reachable``: Euclidean distance in
    the planning frame, inclusive at the boundary (a target exactly on the
    sphere is reachable). Pure.
    """
    distance = _distance(target_xyz, shoulder_xyz)
    return distance > reach_radius


def quaternion_to_axis_angle(q_xyzw) -> tuple[float, float, float]:
    """Return rotation vector (axis * angle in rad) of an ``(x, y, z, w)`` quat.

    Pure stdlib math. Canonicalizes to shortest hemisphere (``w >= 0``, angle
    in ``[0, pi]``) so small local rotations never wrap by ``2*pi``; normalizes
    non-unit input and returns ``(0, 0, 0)`` for zero-norm input.
    """
    x, y, z, w = (float(v) for v in q_xyzw)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        return (0.0, 0.0, 0.0)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    sin_half = math.sqrt(x * x + y * y + z * z)
    if sin_half < 1e-12:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(sin_half, w)
    k = angle / sin_half
    return (x * k, y * k, z * k)


def accept_seeded_candidate(
        best_distance: float, tolerance_m: float, prefer_local_seed_goal: bool,
        max_local_residual_m: float = DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M) -> bool:
    """Return True to use seeded local DLS joint state instead of FK grid.

    Default (``prefer_local_seed_goal=False``) preserves exact node behavior:
    accept only within ``tolerance_m``, else fall back to global FK grid. With
    ``prefer_local_seed_goal=True`` (grasp micro-legs), the 6D orientation-held
    local candidate is kept when within ``max_local_residual_m`` (default
    ``DEFAULT_GOAL_TOLERANCE_M`` = 2 cm, finite) — never for multi-centimetre
    short stalls that fail to translate the held part.
    """
    d = float(best_distance)
    if math.isfinite(d) and d <= float(tolerance_m):
        return True
    return (bool(prefer_local_seed_goal) and math.isfinite(d)
            and d <= float(max_local_residual_m))


def select_local_branch_candidate(
        candidates, seed_joints, tolerance_m, max_residual_m, max_dq_rad,
        min_dq_rad=0.0):
    """Pick smoothest branch-safe local candidate or ``None`` (pure).

    ``candidates`` is an iterable of ``(positions, distance_m)``. A candidate
    is eligible iff ``accept_seeded_candidate(..., prefer_local_seed_goal=True,
    max_local_residual_m=max_residual_m)`` holds (finite distance within
    ``max_residual_m``) and its maximum per-joint excursion ``dq`` from
    ``seed_joints`` satisfies ``min_dq_rad <= dq <= max_dq_rad`` (``min_dq_rad``
    default ``0.0`` excludes nothing; ``prefer_local`` passes
    ``MIN_LOCAL_STEP_DQ_RAD`` so trivial near-seed plans never execute).
    Winner minimises ``(max_dq, distance)`` so a local fallback takes the
    smallest joint excursion before tightening residual. Returns
    ``(positions, distance_m, max_dq)`` or ``None``.
    """
    best_key = None
    best_val = None
    seed = [float(v) for v in seed_joints]
    for positions, dist in candidates:
        d = float(dist)
        if len(positions) != len(seed):
            continue
        if not accept_seeded_candidate(
                d, tolerance_m, True, max_local_residual_m=max_residual_m):
            continue
        dq = (max(abs(float(a) - b) for a, b in zip(positions, seed))
              if seed else float('inf'))
        if dq > float(max_dq_rad) or dq < float(min_dq_rad):
            continue
        key = (dq, d)
        if best_key is None or key < best_key:
            best_key = key
            best_val = (list(positions), d, dq)
    return best_val


def _product_of_ranges(dimensions, samples):
    """Yield every index tuple in ``range(samples) ** dimensions`` (a grid).

    A generator rather than ``itertools.product(range(samples), repeat=n)`` only
    for the readable name at the call site; the cost is identical.
    """
    import itertools
    return itertools.product(range(samples), repeat=dimensions)


def _orientation_is_unset(quaternion):
    """Return True when a quaternion is the all-zero (invalid) default.

    A default-constructed ``geometry_msgs/Quaternion`` is (0, 0, 0, 0) -- not a
    rotation at all. A caller that left the orientation field alone produces
    this; a caller that means identity sets ``w = 1``.
    """
    return (quaternion.x == 0.0 and quaternion.y == 0.0
            and quaternion.z == 0.0 and quaternion.w == 0.0)


def _distance(a, b):
    """Euclidean distance between two 3-vectors."""
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** 0.5


def _matrix_to_quaternion(rotation):
    """Return ``(x, y, z, w)`` for a 3x3 rotation given as rows of a list.

    Shepperd's method (largest diagonal term first, for numerical stability).
    Pure, so the orientation tie-break is unit-testable without a robot model.
    """
    m = rotation
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        scale = (trace + 1.0) ** 0.5 * 2.0
        w = 0.25 * scale
        x = (m[2][1] - m[1][2]) / scale
        y = (m[0][2] - m[2][0]) / scale
        z = (m[1][0] - m[0][1]) / scale
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        scale = (1.0 + m[0][0] - m[1][1] - m[2][2]) ** 0.5 * 2.0
        w = (m[2][1] - m[1][2]) / scale
        x = 0.25 * scale
        y = (m[0][1] + m[1][0]) / scale
        z = (m[0][2] + m[2][0]) / scale
    elif m[1][1] > m[2][2]:
        scale = (1.0 + m[1][1] - m[0][0] - m[2][2]) ** 0.5 * 2.0
        w = (m[0][2] - m[2][0]) / scale
        x = (m[0][1] + m[1][0]) / scale
        y = 0.25 * scale
        z = (m[1][2] + m[2][1]) / scale
    else:
        scale = (1.0 + m[2][2] - m[0][0] - m[1][1]) ** 0.5 * 2.0
        w = (m[1][0] - m[0][1]) / scale
        x = (m[0][2] + m[2][0]) / scale
        y = (m[1][2] + m[2][1]) / scale
        z = 0.25 * scale
    return (x, y, z, w)


def _orientation_error(rotation, preferred_quaternion):
    """Return the rotation angle (radians) between ``rotation`` and a quaternion.

    Compared up to sign (a rotation and its negation are the same orientation),
    so the result is the *smallest* angle taking one to the other -- what an
    orientation tie-break wants. Pure.
    """
    qx, qy, qz, qw = _matrix_to_quaternion(rotation)
    px, py, pz, pw = preferred_quaternion
    dot = abs(qx * px + qy * py + qz * pz + qw * pw)
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def _within_orientation_hold(rotation, seed_quaternion, hold,
                             hold_reference_quaternion=None):
    """Return True when ``rotation`` is within ``hold`` of the hold anchor.

    The anchor is ``hold_reference_quaternion`` when given (fixed orientation
    captured at grasp completion, in the goal-link frame) and otherwise
    ``seed_quaternion`` (the per-leg seed). Comparing each leg to the previous
    leg's seed let every 2.5 cm step add another ``hold`` of world rotation,
    accumulating 18-28 deg over a carry -- past a narrow-based part's tipping
    angle at release. Pure.
    """
    reference = (seed_quaternion if hold_reference_quaternion is None
                 else hold_reference_quaternion)
    return _orientation_error(rotation, reference) <= (
        float(hold) + DLS_HOLD_EPS_RAD)


def _parameter_or_none(node, name):
    """Return a declared parameter's value, or ``None`` while it is uninitialized.

    A parameter declared by *type* (see :class:`CartesianGoalNode.__init__`) has
    no value until someone sets one, and rclpy answers ``get_parameter`` with
    ``ParameterUninitializedException`` rather than a default. "Unset" is the
    documented disabled state for the issue #155 switches, so it is translated to
    ``None`` here instead of leaking an exception out of a service handler.
    """
    from rclpy.exceptions import ParameterUninitializedException
    try:
        return node.get_parameter(name).value
    except ParameterUninitializedException:
        return None


def _as_axis(value):
    """Return ``value`` as a normalised 3-tuple, or ``None`` when disabled.

    A parameter array that is empty (the default) or not three numbers means
    "no constraint" -- the pre-#155 behaviour -- rather than an error, so an
    unset parameter can never turn a valid goal into a failure. A non-zero
    vector is normalised so a caller may pass any scale.
    """
    if value is None:
        return None
    try:
        numbers = [float(component) for component in value]
    except (TypeError, ValueError):
        return None
    if len(numbers) != 3:
        return None
    norm = (numbers[0] ** 2 + numbers[1] ** 2 + numbers[2] ** 2) ** 0.5
    if norm == 0.0:
        return None
    return tuple(component / norm for component in numbers)


def _as_offset(value):
    """Return ``value`` as a 3-tuple offset in metres, or ``None`` when unset.

    Unlike :func:`_as_axis` this must NOT normalise: the offset's *length* is
    the point (it says where on the tool the goal is measured). An unset or
    malformed parameter means "the link origin" -- the pre-#155 behaviour -- so
    a bad value can never turn a valid goal into a failure.
    """
    if value is None:
        return None
    try:
        numbers = [float(component) for component in value]
    except (TypeError, ValueError):
        return None
    if len(numbers) != 3:
        return None
    return tuple(numbers)


def _as_seed(value):
    """Return ``value`` as a joint vector (any length), or ``None`` when unset.

    A seed is one number per arm joint, so unlike :func:`_as_offset` -- a
    *point on the tool*, which must be exactly three numbers -- its length is
    the joint group's. Routing it through ``_as_offset`` was a real bug (found
    by probe, issue #155 resume-6): a five-joint seed came back ``None``, so the
    seeded continuous path never ran and *every* goal silently fell back to the
    quantised FK grid. An unset or malformed value means "no seed" -- the
    caller asked for the grid -- so a bad value can only fall back, never
    mis-aim. Pure, so it is unit-testable without a robot model.
    """
    if value is None:
        return None
    try:
        numbers = [float(component) for component in value]
    except (TypeError, ValueError):
        return None
    if not numbers:
        return None
    return tuple(numbers)


def _axis_dots(rotation, approach_axis, grasp_axis):
    """Return the candidate's alignment with each requested axis (cosines).

    ``rotation`` is the goal link's 3x3 rotation (column 0 = the link's local
    ``+x`` in the base frame, column 2 = its local ``+z``). The approach axis is
    the link's local ``+x`` (the direction the jaws point) and the
    jaw-separation axis its local ``+z``; the gripper is symmetric about the
    grasp plane, so the grasp axis is compared by absolute value while the
    approach axis is signed (a gripper pointing *up* is not a top-down
    approach). Only the constrained axes are reported. Pure.
    """
    dots = []
    if approach_axis is not None:
        dots.append(sum(rotation[i][0] * approach_axis[i] for i in range(3)))
    if grasp_axis is not None:
        dots.append(abs(sum(rotation[i][2] * grasp_axis[i] for i in range(3))))
    return dots


def _axis_quality(rotation, approach_axis, grasp_axis):
    """Return the candidate's worst requested-axis cosine (``inf`` = none).

    One number for "how aligned is this configuration", which is what both the
    hard gate (:func:`_axes_match`) and the seeded solve's relaxed floor need.
    Pure.
    """
    dots = _axis_dots(rotation, approach_axis, grasp_axis)
    return float('inf') if not dots else min(dots)


def _axes_match(rotation, approach_axis, grasp_axis, min_dot):
    """Return True iff ``rotation`` puts the gripper's axes where asked.

    See :func:`_axis_dots` for the convention. With both constraints absent
    this is always True -- the caller's unconstrained path. Pure, so it is
    unit-testable without a robot model.
    """
    if approach_axis is None and grasp_axis is None:
        return True
    return _axis_quality(rotation, approach_axis, grasp_axis) >= min_dot


#: A goal is *identified* either by a world object id or by an explicit pose.
#: ROS services have no field presence (no proto3-style "optional"), and a
#: default-constructed ``geometry_msgs/Pose`` is a *valid* pose (position zero,
#: unit quaternion) -- so there is no pose value that can mean "not given".
#: The discriminator is therefore an explicit boolean on the request; a caller
#: that only wants a pose sets ``use_target_pose`` and leaves ``object_id``
#: empty. See the .srv header.
def _target_is_identifiable(request):
    """Return True when the request names a target one way or the other."""
    if request.object_id:
        return True
    return request.use_target_pose


def _quaternion_rotate(vector, quaternion):
    """Rotate ``vector`` by the unit ``quaternion``; returns a 3-tuple.

    Expanded ``q * v * q^-1`` with no external dependency, so the transform math
    is testable and obviously-correct in one place.
    """
    x, y, z = vector
    qx, qy, qz, qw = quaternion
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    return (
        x + qw * tx + (qy * tz - qz * ty),
        y + qw * ty + (qz * tx - qx * tz),
        z + qw * tz + (qx * ty - qy * tx),
    )


def apply_transform(stamped, transform):
    """Return a new PoseStamped: ``stamped`` expressed in the transform's target.

    ``transform`` must be the TF2 transform *into* the desired frame
    (``lookup_transform(target, source)``). Pure -- the unit test drives it with
    a hand-built transform.
    """
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    rotated = _quaternion_rotate(
        (stamped.pose.position.x, stamped.pose.position.y,
         stamped.pose.position.z),
        (rotation.x, rotation.y, rotation.z, rotation.w))

    result = PoseStamped()
    result.header.frame_id = transform.header.frame_id or BASE_FRAME
    result.pose.position.x = rotated[0] + translation.x
    result.pose.position.y = rotated[1] + translation.y
    result.pose.position.z = rotated[2] + translation.z

    # q_result = q_tf * q_pose.
    px, py, pz, pw = (stamped.pose.orientation.x, stamped.pose.orientation.y,
                      stamped.pose.orientation.z, stamped.pose.orientation.w)
    qx, qy, qz, qw = rotation.x, rotation.y, rotation.z, rotation.w
    result.pose.orientation.x = qw * px + qx * pw + qy * pz - qz * py
    result.pose.orientation.y = qw * py - qx * pz + qy * pw + qz * px
    result.pose.orientation.z = qw * pz + qx * py - qy * px + qz * pw
    result.pose.orientation.w = qw * pw - qx * px - qy * py - qz * pz
    return result


class CartesianGoalNode(Node):
    """Serves ``~/cartesian_goal``: resolve a target, check it, plan it, run it."""

    def __init__(self):
        """Declare parameters, wire the clients/TF, advertise the service."""
        super().__init__('cartesian_goal')
        self.declare_parameter('reach_radius', 0.85)
        self.declare_parameter('planning_time_s', DEFAULT_PLANNING_TIME_S)
        self.declare_parameter('world_service', '/world_query/get_world')
        self.declare_parameter('world_frame', WORLD_FRAME)
        self.declare_parameter('tf_wait_timeout_s', DEFAULT_TF_WAIT_TIMEOUT_S)
        self.declare_parameter('moveit_node_name', 'cartesian_goal_moveit')
        self.declare_parameter('goal_tolerance_m', DEFAULT_GOAL_TOLERANCE_M)
        self.declare_parameter('local_seed_max_residual_m', DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M)
        self.declare_parameter('ik_samples_per_joint', DEFAULT_IK_SAMPLES)
        self.declare_parameter('ik_max_candidates', DEFAULT_IK_MAX_CANDIDATES)
        self.declare_parameter('ik_refine_iterations',
                               DEFAULT_IK_REFINE_ITERATIONS)
        # Declared by *type* for the same reason as the axis constraints: an
        # empty-list default would be inferred as BYTE_ARRAY and then refuse
        # the DOUBLE_ARRAY a grasp caller sets.
        self.declare_parameter('goal_offset', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('refine_seed', Parameter.Type.DOUBLE_ARRAY)
        # Issue #155: how far a *seeded* descent may rotate the tool from the
        # seed's own orientation (0/unset = disabled). The grasp sequence turns
        # it on for the lift and carry only (see grasp_sequence), because those
        # must not change the pinch orientation; the alignment servo corrects
        # position and must stay free to re-orient. Measured (issue #155
        # resume-7): a 60 mm lift reached the point in a configuration whose jaw
        # axis was 12 deg off the grasp's -- the pads climb the part's faces and
        # squeeze it out -- although a zero-tilt lift to the same point exists
        # (verified offline against the same derived MJCF). The position-only
        # DLS is under-constrained here: the axis gates allow ~20 deg and
        # nothing else pins the roll.
        self.declare_parameter('orientation_hold_rad', 0.0)
        # Optional fixed joint anchor for orientation_hold (empty = per-seed
        # hold, the pre-fix behaviour). Lift/carry/lower set this once at
        # grasp completion so each leg cannot add another hold of drift.
        self.declare_parameter('orientation_hold_ref_joints',
                               Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('prefer_local_seed_goal', False)
        self.declare_parameter('start_tolerance_rad',
                               DEFAULT_START_TOLERANCE_RAD)
        # Issue #155 / R5: optional orientation constraints (empty = disabled,
        # the pre-#155 behaviour). See the module docstring.
        # Issue #155 / R5: optional orientation constraints. Declared by *type*
        # (not by an empty-list default): rclpy infers BYTE_ARRAY from an empty
        # list, which would then refuse the DOUBLE_ARRAY a caller sets (verified:
        # "Wrong parameter type, expected 'Type.BYTE_ARRAY'"). Declaring by type
        # leaves the value unset until a caller sets one, which is exactly the
        # "no constraint" default.
        self.declare_parameter('approach_axis', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('grasp_axis', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('axis_min_dot', DEFAULT_AXIS_MIN_DOT)
        self.declare_parameter('prefer_orientation', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('max_velocity_scaling_factor',
                               DEFAULT_VELOCITY_SCALING)
        self.declare_parameter('max_acceleration_scaling_factor',
                               DEFAULT_ACCELERATION_SCALING)

        self._reach_radius = float(self.get_parameter('reach_radius').value)
        self._planning_time = float(
            self.get_parameter('planning_time_s').value)
        self._world_service = str(self.get_parameter('world_service').value)
        self._world_frame = str(self.get_parameter('world_frame').value)
        self._tf_wait_timeout_s = float(
            self.get_parameter('tf_wait_timeout_s').value)
        self._moveit_node_name = str(
            self.get_parameter('moveit_node_name').value)
        self._goal_tolerance_m = float(
            self.get_parameter('goal_tolerance_m').value)
        self._ik_samples_per_joint = int(
            self.get_parameter('ik_samples_per_joint').value)
        self._ik_max_candidates = int(
            self.get_parameter('ik_max_candidates').value)
        # `ik_refine_iterations` is deliberately NOT cached -- it is read per
        # request (see `_joint_goal_for_position`), because the grasp caller
        # switches it on and off at runtime.
        self._start_tolerance_rad = float(
            self.get_parameter('start_tolerance_rad').value)

        # The handler blocks on planning/execution (seconds) while it still needs
        # the world client to answer and TF to buffer, so the group must be
        # reentrant and the executor multi-threaded -- otherwise the handler's
        # own future would never be serviced.
        self._group = ReentrantCallbackGroup()
        self._srv = self.create_service(
            CartesianGoal, '~/cartesian_goal', self._handle,
            callback_group=self._group)
        self._world_client = self.create_client(
            GetWorld, self._world_service, callback_group=self._group)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # MoveIt params captured from *this* node so the lazy MoveItPy can be
        # handed exactly the config the launch put on the parameter server.
        # Built lazily (not here) so the node starts and advertises the service
        # even before move_group's params land, and so a MoveItPy init failure
        # is a *service error* rather than a launch-time crash.
        self._moveit = None
        self._moveit_lock = threading.Lock()
        self._moveit_params = None
        # Build the MoveIt backend eagerly, on a background thread, so the
        # ~45 s model/pipeline/controller load happens *while* the rest of the
        # bringup comes up rather than on the first goal. `ready` is what the
        # e2e test waits on -- the service existing is not readiness.
        # `ready` is exposed as a settable parameter too, so a client (the e2e
        # test) can poll for backend readiness instead of scraping logs --
        # `ros2 launch` buffers its children's stdout, so a readiness *line* is
        # not reliably observable from outside.
        self.declare_parameter('ready', False)
        self._ready = False
        self._prewarm = threading.Thread(target=self._prewarm_moveit, daemon=True)
        self._prewarm.start()

    def _prewarm_moveit(self):
        """Build the MoveItPy backend in the background (see ``ready``)."""
        try:
            if self._moveit_py() is not None:
                self._ready = True
                try:
                    self.set_parameters([
                        rclpy.parameter.Parameter(
                            'ready', value=True)])
                except Exception:
                    pass
                self.get_logger().info('MoveIt backend ready')
            else:
                self.get_logger().error('MoveIt backend failed to initialise')
        except Exception as exc:  # pragma: no cover - defensive
            self.get_logger().error('MoveIt backend prewarm raised: %s' % exc)

        self.get_logger().info(
            'cartesian_goal ready (reach_radius=%.2f m, frame=%s, world=%s)'
            % (self._reach_radius, BASE_FRAME, self._world_service))

    def _current_constraints(self):
        """Return the *live* orientation constraints (issue #155 / R5).

        Read from the parameter server on every request rather than cached in
        ``__init__``: a grasp caller narrows the search for its own goals (and
        widens it back afterwards) by setting these at runtime, and a cached
        copy would ignore that -- the failure mode the exclusion parameter in
        ``planning_scene_bridge`` is written to avoid too.

        Returns ``(approach_axis, grasp_axis, min_dot, prefer_orientation)``.
        """
        prefer = _parameter_or_none(self, 'prefer_orientation') or []
        quaternion = None
        if len(prefer) == 4:
            norm = sum(float(v) ** 2 for v in prefer) ** 0.5
            if norm > 0.0:
                quaternion = tuple(float(v) / norm for v in prefer)
        return (_as_axis(_parameter_or_none(self, 'approach_axis')),
                _as_axis(_parameter_or_none(self, 'grasp_axis')),
                float(self.get_parameter('axis_min_dot').value),
                quaternion)

    def _current_scaling(self):
        """Return the live MoveIt velocity/acceleration scaling factors."""
        return (float(self.get_parameter(
                    'max_velocity_scaling_factor').value),
                float(self.get_parameter(
                    'max_acceleration_scaling_factor').value))

    # -- MoveIt backend ----------------------------------------------------

    def _moveit_py(self):
        """Return the lazily-built ``MoveItPy``, or ``None`` on failure."""
        # Hold the lock across construction: the background prewarm thread and
        # a service request that arrives right after a respawn must not build
        # two MoveItPy instances in one process concurrently. A caller that
        # arrives mid-build waits for the one instance instead.
        with self._moveit_lock:
            if self._moveit is not None:
                return self._moveit
            try:
                from moveit.planning import MoveItPy
            except Exception as exc:  # pragma: no cover - import error path
                self.get_logger().error('moveit_py unavailable: %s' % exc)
                return None
            try:
                instance = MoveItPy(
                    node_name=self._moveit_node_name,
                    # Explicit empty list: MoveItPy otherwise reads
                    # `--params-file` entries out of *this* process's sys.argv
                    # (moveit.utils.get_launch_params_filepaths) and re-applies
                    # the launch's parameter files to its own node -- which
                    # carries a `qos_overrides` mapping whose string value does
                    # not match the clock subscription's declared type, so the
                    # node aborts ("InvalidParameterValueException: parameter
                    # 'qos_overrides./clock.subscription.durability' could not be
                    # set"). Passing [] makes it use only `config_dict`.
                    launch_params_filepaths=[],
                    config_dict=self._collect_moveit_params())
            except Exception as exc:
                self.get_logger().error('MoveItPy init failed: %s' % exc)
                return None
            self._moveit = instance
            return instance

    def _collect_moveit_params(self):
        """Return the MoveIt parameter dict MoveItPy's own node needs.

        ``MoveItPy`` spins a *separate* node, so it cannot inherit this node's
        parameters -- the MoveIt config must be handed to it explicitly. The
        launch passes that config as the ``cartesian_goal`` node's own
        parameters (the standard moveit_py pattern); this reads them back off the
        node's parameter overrides.

        Why the node's private ``_parameter_overrides`` and not
        ``has_parameter``: this node does not declare the MoveIt parameters (it
        does not want them in its own namespaces) and does not run with
        ``automatically_declare_parameters_from_overrides``, so
        ``has_parameter('robot_description')`` is *False* even though the value
        arrived on the command line. rclpy keeps the raw overrides on the node
        as ``_parameter_overrides`` (a name -> Parameter mapping); it is private,
        but it is the only honest view of what the launch actually supplied, and
        reading it is confined to this one pass-through. ``getattr`` guards
        against its removal so a future rclpy that renames it degrades to the
        logged warning rather than an AttributeError in the service handler.
        """
        if self._moveit_params is not None:
            return self._moveit_params
        overrides = getattr(self, '_parameter_overrides', None) or {}
        overrides = {name: getattr(param, 'value', param)
                     for name, param in overrides.items()}
        # Everything the launch supplied *except* this node's own switches; the
        # MoveIt config is exactly the rest (robot description + semantic +
        # kinematics + planning + controller manager).
        own_switches = {
            'reach_radius', 'planning_time_s', 'world_service',
            'world_frame', 'tf_wait_timeout_s',
            'moveit_node_name', 'goal_tolerance_m',
            'ik_samples_per_joint', 'ik_max_candidates',
            'start_tolerance_rad',
            # Issue #155: the orientation constraints and the execution scaling
            # are this node's own switches, not MoveIt config -- they must not
            # be replayed into MoveItPy's parameter set.
            'approach_axis', 'grasp_axis', 'axis_min_dot',
            'prefer_orientation', 'orientation_hold_rad',
            'orientation_hold_ref_joints', 'prefer_local_seed_goal',
            'max_velocity_scaling_factor', 'max_acceleration_scaling_factor',
        }
        params = {name: value for name, value in overrides.items()
                  if name not in own_switches}

        # MoveItCpp (which MoveItPy wraps) does NOT read the flat shape
        # move_group uses. It reads `planning_pipelines.pipeline_names` and
        # optionally `planning_pipelines.namespace`
        # (moveit_cpp.hpp PlanningPipelineOptions::load). The builder's
        # `to_dict()` emits `planning_pipelines: ['ompl']` for move_group, and
        # MoveItPy given that flat list fails with "Failed to load any planning
        # pipelines" -- empirically observed. Translate it here so one builder
        # dict can serve both consumers.
        pipeline_names = params.pop('planning_pipelines', None)
        if pipeline_names:
            params['planning_pipelines'] = {
                'pipeline_names': list(pipeline_names),
                'namespace': '',
            }
        # The pipeline's own parameters (e.g. `ompl.*`) live under the pipeline
        # name at the root, which is where createPlanningPipelineMap looks when
        # the namespace is empty.

        # `use_sim_time` IS set on MoveItPy's node here (see below), and the
        # four clock QoS overrides are supplied alongside it. The reason is a
        # MoveItPy/rclpy interaction: rclpy declares
        # `qos_overrides.<topic>.subscription.durability` as a READ-ONLY
        # parameter for a sim-time node (rclpy/qos_overriding_options.py), and
        # MoveItPy's node -- created with
        # `automatically_declare_parameters_from_overrides(true)` over a
        # generated params file -- aborts trying to set it when no value is
        # present:
        #
        #   terminate called after throwing an instance of
        #   'rclcpp::exceptions::InvalidParameterValueException'
        #     what(): parameter 'qos_overrides./clock.subscription.durability'
        #             could not be set
        #
        # (SIGABRT, exit -6). The fix is to supply each override *up front*, as
        # the STRING rclpy itself would declare (a QoS policy name), leaving
        # nothing for the node to resolve -- see the `params.update` below.
        params['use_sim_time'] = True
        # rclpy declares one parameter per QoS policy on the clock subscription,
        # so every policy it inspects must be present and correctly typed;
        # leaving any out aborts on the next one (observed: fixing `durability`
        # moved the failure to `history`). The parameter name is dotted, so the
        # YAML form is a single flattened key -- not a nested mapping. Values
        # match the /clock subscription rclpy's time source creates.
        params.update({
            'qos_overrides./clock.subscription.durability': 'volatile',
            'qos_overrides./clock.subscription.history': 'keep_last',
            'qos_overrides./clock.subscription.depth': 1,
            'qos_overrides./clock.subscription.reliability': 'reliable',
        })
        self._moveit_params = params
        if not params.get('robot_description'):
            self.get_logger().warn(
                'no robot_description parameter on cartesian_goal; MoveItPy '
                'will fail to build its model (the launch passes it)')
        return params

    # -- target resolution --------------------------------------------------

    def _resolve_target(self, request):
        """Return ``(target_pose_stamped_in_base, None)`` or ``(None, message)``."""
        pose_msg = request.target_pose
        if request.object_id:
            resolved = self._object_pose(request.object_id)
            if resolved is None:
                return None, ('object %r not found via the world service'
                              % request.object_id)
            pose_msg = resolved

        stamped = PoseStamped()
        stamped.header.frame_id = self._world_frame
        stamped.pose = pose_msg
        transform = self._lookup_with_wait(
            BASE_FRAME, self._world_frame, timeout_s=self._tf_wait_timeout_s)
        if transform is None:
            return None, ('no %s -> %s transform after %.0fs (is the TF chain '
                          'up? the launch publishes a static world -> base_link)'
                          % (BASE_FRAME, self._world_frame,
                             self._tf_wait_timeout_s))
        return apply_transform(stamped, transform), None

    def _lookup_with_wait(self, target, source, timeout_s):
        """Look up a transform, retrying until ``timeout_s`` elapses.

        A static transform is latched, but a *late-joining* listener only
        receives it on the next delivery -- and the goal node may be asked
        before its buffer has seen the frames. Rather than fail a goal on a
        startup race, wait for the chain (bounded), so the first request after
        bringup succeeds instead of needing a retry from the caller.
        """
        import time as _time

        deadline = _time.monotonic() + timeout_s
        while True:
            try:
                return self._tf_buffer.lookup_transform(
                    target, source, rclpy.time.Time())
            except TransformException as exc:
                last = exc
                if _time.monotonic() >= deadline:
                    self.get_logger().warn(
                        'TF lookup %s -> %s gave up after %.0fs: %s'
                        % (target, source, timeout_s, last))
                    return None
                _time.sleep(0.1)

    def _object_pose(self, object_id):
        """Return the world-frame pose of ``object_id``, or ``None``.

        Reuses PR1's world plumbing: the service returns the world JSON and
        ``robot_moveit.world_to_scene`` turns it into descriptors with frame and
        pose. The reference point is the object's own pose -- the world document
        stores the pose the scene builder uses -- *not* the origin plus a
        hand-tuned grasp offset: the skill layer owns grasp offsets.
        """
        if not self._world_client.service_is_ready():
            if not self._world_client.wait_for_service(
                    timeout_sec=_SERVICE_TIMEOUT_S):
                self.get_logger().warn('world service unavailable')
                return None
        future = self._world_client.call_async(GetWorld.Request())
        event = threading.Event()
        future.add_done_callback(lambda _f: event.set())
        if not event.wait(_SERVICE_TIMEOUT_S):
            self.get_logger().warn('world service call timed out')
            return None
        response = future.result()
        if response is None:
            return None
        descriptors = scene_objects_from_world_json(response.world_json)
        known = [d.object_id for d in descriptors]
        for descriptor in descriptors:
            if descriptor.object_id != object_id:
                continue
            from geometry_msgs.msg import Pose
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (
                descriptor.position)
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = descriptor.orientation
            return pose
        self.get_logger().warn(
            'object %r not in the world service scene; known ids: %r'
            % (object_id, known))
        return None

    # -- Cartesian -> joint-space goal (see the module docstring) ---------

    def _joint_goal_for_position(self, moveit, side, target_xyz,
                                 approach_axis=None, grasp_axis=None,
                                 min_dot=DEFAULT_AXIS_MIN_DOT,
                                 prefer_orientation=None):
        """Return a joint-space goal state reaching ``target_xyz``, or ``None``.

        A bounded forward-kinematics search: discretise the arm's five active
        joints over their URDF bounds, compute the tip pose for each candidate
        via MoveIt's ``RobotState.get_global_link_transform``, and keep the
        candidate whose tip is closest to the target. Coarse by design -- it
        only has to land inside ``goal_tolerance_m``; the planner smooths the
        path from there.

        ``approach_axis`` / ``grasp_axis`` optionally require the goal link's
        local ``+x`` / ``+-z`` to point along the given base-frame directions
        (see the module docstring's orientation section); a candidate must
        satisfy every requested axis as well as the position tolerance.

        Why not IK: see the module docstring. The arm is 5-DOF, KDL's IK targets
        a full pose, and no single orientation covers the workspace; the FK
        search is the honest way to answer "which joint vector puts the tip
        here" for an under-actuated arm.

        The returned value is a ``moveit.core.RobotState`` (what
        ``set_goal_state(robot_state=...)`` takes -- *not* the message type),
        with the arm's joints set to the winning vector.
        """
        from moveit.core.robot_state import RobotState as MoveItRobotState

        group_name = '%s_arm' % side
        robot_model = moveit.get_robot_model()
        if not robot_model.has_joint_model_group(group_name):
            return None
        group = robot_model.get_joint_model_group(group_name)
        names = list(group.active_joint_model_names)
        # `active_joint_model_bounds` comes back as a list of SINGLE-ELEMENT
        # lists of ``VariableBounds`` (a pybind quirk: 5 joints -> 5 one-item
        # lists), NOT as flat doubles and NOT as (min, max) pairs. Both wrong
        # guesses raise at the unpack, which is how this was pinned down.
        bounds = []
        for entry in list(group.active_joint_model_bounds):
            variable = entry[0] if isinstance(entry, list) and entry else entry
            bounds.append((float(variable.min_position),
                           float(variable.max_position)))

        link_name = GOAL_LINK % side
        samples = self._ik_samples_per_joint
        # Read live, not cached: a grasp caller turns the refinement on for its
        # own goals and off again afterwards (same reason as
        # `_current_constraints`). Reading `self._ik_refine_iterations` here
        # would silently keep the value the node started with.
        refine_iterations = int(
            _parameter_or_none(self, 'ik_refine_iterations') or 0)
        goal_offset = _as_offset(_parameter_or_none(self, 'goal_offset'))
        state = MoveItRobotState(robot_model)
        # Zero every joint before searching: a fresh RobotState leaves the
        # non-arm joints (notably the prismatic column) at their uninitialized
        # defaults, and FK off a garbage column height puts the tip hundreds of
        # mm away from where it actually is -- which reads as "unreachable" for
        # a plainly reachable target (observed: residual 0.27 m in the node vs
        # 0.015 m for the same target in a standalone probe that zeroed first).
        state.set_to_default_values()
        state.update()

        def _offset_point(positions):
            """Return ``(point, rotation)`` for ``positions`` (see `goal_offset`).

            `get_global_link_transform` returns a 4x4 numpy matrix (verified),
            not a pose object -- the translation is its last column and the
            first three columns of the top-left 3x3 are the link's local x/y/z
            axes in the base frame (what the optional axis constraints read).
            When ``goal_offset`` is set the point is measured *on the tool*
            rather than at the link origin, so a goal can name the fingertip
            pads' midpoint (issue #155) instead of the wrist.
            """
            state.set_joint_group_positions(group_name, positions)
            state.update()
            transform = state.get_global_link_transform(link_name)
            tip = (float(transform[0][3]), float(transform[1][3]),
                   float(transform[2][3]))
            rotation = [[float(transform[i][j]) for j in range(3)]
                        for i in range(3)]
            if goal_offset is None:
                return tip, rotation
            point = tuple(
                tip[i] + sum(rotation[i][j] * goal_offset[j]
                             for j in range(3))
                for i in range(3))
            return point, rotation

        def _pose_for(positions):
            """Return ``(distance, rotation, axes_ok)`` for ``positions``.

            The distance is measured at ``goal_offset`` when one is set (see
            that parameter), so a goal can name a point on the tool rather than
            the link origin.
            The tolerance is deliberately *not* baked in here: the grid walk
            wants the raw distance, and the refiners need to see a candidate
            that has stepped back out of tolerance rather than a bare 'False'.
            """
            point, rotation = _offset_point(positions)
            return (_distance(point, target_xyz), rotation,
                    _axes_match(rotation, approach_axis, grasp_axis, min_dot))

        def _solve_local_6d(seed, axis_floor, orientation_hold,
                            hold_reference_quaternion, weight_m_per_rad,
                            collision_free_fn=None, max_iterations=None):
            """6D position + orientation-weighted local DLS (#162 iter 8).

            Augmented residual is ``[target_xyz - point, w*(u_ref - u_cur)]``
            with ``u`` the axis-angle vector of the link quaternion and ``w``
            the lever-arm weight. Backtracking accepts a step when the
            *augmented* residual norm decreases while axis floor, hard
            orientation-hold cone and (when given) ``collision_free_fn``
            still hold — so the local descent slides along self-collision
            boundaries instead of returning a colliding goal state (#162
            iter 8 ``status=2`` at close-in carry/lower positions). ``best``
            tracks the smallest true Euclidean POSITION residual among
            collision-free accepted states, so returned ``distance`` stays
            metres of position error only.
            """
            import numpy as np

            floor = min_dot if axis_floor is None else float(axis_floor)
            hold = (math.pi if orientation_hold is None
                    else float(orientation_hold))
            w = float(weight_m_per_rad)
            count = len(names)
            margin = float(DLS_LOCAL_BOUND_MARGIN_RAD)
            eff_bounds = []
            for low, high in bounds:
                inset = min(margin, max(0.0, (high - low)) * 0.05)
                eff_bounds.append((low + inset, high - inset))
            q = [min(max(float(value), low), high)
                 for value, (low, high) in zip(seed, eff_bounds)]
            point, rot0 = _offset_point(q)
            seed_quaternion = _matrix_to_quaternion(rot0)
            ref_quat = (hold_reference_quaternion
                        if hold_reference_quaternion is not None
                        else seed_quaternion)
            rlq = quaternion_to_axis_angle(ref_quat)
            target_aug = np.asarray(
                [float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2]),
                 w * rlq[0], w * rlq[1], w * rlq[2]], dtype=float)
            aug_dim = 6

            def _eval(positions):
                """Evaluate FK and 6D residual together in one state update.

                Computing position and orientation residual from one
                ``_offset_point`` call halves MoveIt ``RobotState.update()``
                calls per candidate, cutting stationary hold time under
                load before each leg with identical math (#162 iter 12).
                """
                pt, rot = _offset_point(positions)
                lq = quaternion_to_axis_angle(_matrix_to_quaternion(rot))
                return (
                    np.asarray(
                        [pt[0], pt[1], pt[2],
                         w * lq[0], w * lq[1], w * lq[2]], dtype=float),
                    pt, rot)

            def _is_cf(positions):
                if collision_free_fn is None:
                    return True
                try:
                    return bool(collision_free_fn(positions))
                except Exception:  # noqa: BLE001 - fail closed on check error
                    return False

            cur_aug, _p0, _r0 = _eval(q)
            # Gate the initial best on the SAME axis floor, orientation-hold cone
            # and collision check as accepted steps. Before this, perturbed
            # multi-start seeds (offset +-0.18..0.2 rad from measured seed) that
            # already lay inside the position residual cap initialised `best`
            # un-gated and could be returned unchanged with 14-20 deg of wrist
            # error -- outside GRIP_ORIENTATION_HOLD_RAD (10 deg).
            if (_axis_quality(_r0, approach_axis, grasp_axis) >= floor
                    and _within_orientation_hold(
                        _r0, seed_quaternion, hold, hold_reference_quaternion)
                    and _is_cf(q)):
                best = (list(q), float(_distance(point, target_xyz)))
            else:
                best = (None, float('inf'))
            best_aug_err = float(np.linalg.norm(target_aug - cur_aug))
            damping = DLS_DAMPING0
            stalled = 0

            iters = (DLS_ITERATIONS if max_iterations is None
                     else int(max_iterations))
            for _iteration in range(iters):
                cur_aug, cur_pt, _cur_rot = _eval(q)
                err = target_aug - cur_aug
                aug_norm = float(np.linalg.norm(err))
                if aug_norm <= DLS_POSITION_TOL_M:
                    break
                jacobian = np.zeros((aug_dim, count))
                for column in range(count):
                    low, high = eff_bounds[column]
                    delta = DLS_STEP_EPS_RAD
                    trial = list(q)
                    trial[column] += delta
                    if trial[column] > high:
                        trial[column] = q[column] - delta
                        if trial[column] < low:
                            continue
                    actual_d = trial[column] - q[column]
                    if actual_d == 0.0:
                        continue
                    moved_aug, _mpt, _mrot = _eval(trial)
                    jacobian[:, column] = (moved_aug - cur_aug) / actual_d
                gram = (jacobian @ jacobian.T
                        + (damping * damping) * np.eye(aug_dim))
                step = jacobian.T @ np.linalg.solve(gram, err)
                accepted = False
                for attempt in range(DLS_BACKTRACK_STEPS):
                    scale = 0.5 ** attempt
                    candidate = [min(max(q[i] + scale * float(step[i]), low),
                                     high)
                                 for i, (low, high) in enumerate(eff_bounds)]
                    cand_aug, moved, rotation = _eval(candidate)
                    cand_aug_norm = float(
                        np.linalg.norm(target_aug - cand_aug))
                    if (cand_aug_norm < aug_norm
                            and _axis_quality(
                                rotation, approach_axis, grasp_axis) >= floor
                            and _within_orientation_hold(
                                rotation, seed_quaternion, hold,
                                hold_reference_quaternion)
                            and _is_cf(candidate)):
                        accepted = True
                        break
                if accepted:
                    q = candidate
                    damping = max(damping / 2.0, DLS_DAMPING_MIN)
                    pos_d = _distance(moved, target_xyz)
                    if pos_d < best[1]:
                        best = (list(q), float(pos_d))
                else:
                    damping = min(damping * 2.0, DLS_DAMPING_MAX)
                if accepted:
                    cur_aug_norm = cand_aug_norm
                else:
                    cur_now, _pn, _rn = _eval(q)
                    cur_aug_norm = float(
                        np.linalg.norm(target_aug - cur_now))
                if best_aug_err - cur_aug_norm < DLS_MIN_STEP_IMPROVEMENT_M:
                    stalled += 1
                    if stalled >= DLS_LOCAL_6D_STALL_PATIENCE:
                        break
                else:
                    stalled = 0
                    best_aug_err = min(best_aug_err, cur_aug_norm)
            if best[0] is None:
                # No cone/axis/collision-valid point found; inf residual is
                # refused by accept_seeded_candidate (math.isfinite gate) so
                # prefer_local callers go to bounded multi-start, never grid.
                return list(q), float('inf')
            return best

        def _solve(seed, axis_floor=None, orientation_hold=None,
                   hold_reference_quaternion=None,
                   orientation_weight=0.0, collision_free_fn=None,
                   max_iterations=None):
            """Damped-least-squares descent on the offset point from ``seed``.

            The same algorithm `robot_backends`' IK uses on this arm (a
            forward-difference numeric Jacobian of the position error, solved
            with Levenberg-Marquardt damping and joint-limit clamping), and the
            reason it is needed here: the FK grid samples the whole URDF range
            at 14 points/joint, so under the grasp's axis constraints -- the
            feasible set is a *thin* manifold (approach axis down, jaws across
            the part) -- its nearest cell can sit centimetres from a plainly
            reachable point. Measured (issue #155 resume-6): the base-frame
            goals the alignment servo asks for came back "no arm configuration
            within 0.02 m" while the point was reachable, and the servo's
            corrections then walked out of the search's reachable set. A
            Jacobian step converges to the exact point instead of quantising
            it, and the achieved point then moves *with* the request.

            ``orientation_hold`` (radians, ``None`` = no limit) caps how far a
            step may rotate the tool from the seed's own orientation.
            ``axis_floor`` is the minimum axis quality (see
            :func:`_axis_quality`) a step must keep; ``None`` means the strict
            :data:`min_dot` gate. It is itself a candidate, so the descent can
            never return a worse or wrong-axis configuration than where it
            started: a stalled descent returns the seed unchanged. A step may
            also not rotate the tool more than
            ``orientation_hold`` away from the hold reference
            (``hold_reference_quaternion`` when given, else the seed's own
            orientation). Returns ``(positions, distance)``.
            """
            if orientation_weight and float(orientation_weight) > 0.0:
                return _solve_local_6d(
                    seed, axis_floor, orientation_hold,
                    hold_reference_quaternion,
                    float(orientation_weight),
                    collision_free_fn=collision_free_fn,
                    max_iterations=max_iterations)
            import numpy as np

            floor = min_dot if axis_floor is None else float(axis_floor)
            hold = (math.pi if orientation_hold is None
                    else float(orientation_hold))
            count = len(names)
            q = [min(max(float(value), low), high)
                 for value, (low, high) in zip(seed, bounds)]
            point, seed_rotation = _offset_point(q)
            seed_quaternion = _matrix_to_quaternion(seed_rotation)
            error = np.asarray(target_xyz, dtype=float) - np.asarray(point, dtype=float)
            best = (list(q), float(np.linalg.norm(error)))
            damping = DLS_DAMPING0
            stalled = 0
            iters = (DLS_ITERATIONS if max_iterations is None
                     else int(max_iterations))
            for iteration in range(iters):
                step_length = float(np.linalg.norm(error))
                if step_length <= DLS_POSITION_TOL_M:
                    break
                jacobian = np.zeros((3, count))
                for column in range(count):
                    low, high = bounds[column]
                    delta = DLS_STEP_EPS_RAD
                    trial = list(q)
                    trial[column] += delta
                    if trial[column] > high:
                        trial[column] = q[column] - delta
                        delta = -delta
                        if trial[column] < low:
                            continue
                    moved, _ = _offset_point(trial)
                    jacobian[:, column] = (
                        np.asarray(moved, dtype=float)
                        - np.asarray(point, dtype=float)) / delta
                step = jacobian.T @ np.linalg.solve(
                    jacobian @ jacobian.T + (damping * damping) * np.eye(3),
                    error)
                # Backtracking line search. The raw Gauss-Newton step can be
                # right in position but swing the tool past
                # the orientation hold -- measured (issue #155 resume-7): a
                # 60 mm lift's first step reached 12 mm of residual with an
                # 18.5 deg rotation; halving the step kept the tilt under the
                # hold and still cut the residual from 79 mm to ~20 mm. Damping
                # alone does NOT shrink such a step: at this Jacobian the
                # damping term is negligible next to J^T J, so the damping
                # schedule is kept only for steps that genuinely stop helping.
                accepted = False
                for attempt in range(DLS_BACKTRACK_STEPS):
                    scale = 0.5 ** attempt
                    candidate = [min(max(q[i] + scale * float(step[i]), low),
                                     high)
                                 for i, (low, high) in enumerate(bounds)]
                    moved, rotation = _offset_point(candidate)
                    candidate_error = (np.asarray(target_xyz, dtype=float)
                                       - np.asarray(moved, dtype=float))
                    if (float(np.linalg.norm(candidate_error)) < step_length
                            and _axis_quality(rotation, approach_axis,
                                              grasp_axis) >= floor
                            and _within_orientation_hold(
                                rotation, seed_quaternion, hold,
                                hold_reference_quaternion)):
                        accepted = True
                        break
                best_before = best[1]
                if accepted:
                    q, point, error = candidate, moved, candidate_error
                    damping = max(damping / 2.0, DLS_DAMPING_MIN)
                    if float(np.linalg.norm(error)) < best[1]:
                        best = (list(q), float(np.linalg.norm(error)))
                else:
                    damping = min(damping * 2.0, DLS_DAMPING_MAX)
                if best_before - best[1] < DLS_MIN_STEP_IMPROVEMENT_M:
                    stalled += 1
                    if stalled >= DLS_STALL_PATIENCE:
                        break
                else:
                    stalled = 0
            return best

        def _score(distance, rotation):
            """Rank a candidate: position first, orientation as a family gate.

            The axis constraints already forbid a wrong-axis approach; what is
            left for the preference to do is keep the winner inside one
            wrist-roll *family* (the flip is ~180 deg and the grasp axis is
            compared by absolute value, so it would otherwise be free to flip).
            A candidate outside :data:`ORIENTATION_GATE_RAD` therefore takes a
            penalty no position error can outbid, and inside the gate it is
            ranked on position with a small orientation tie-break. Ranking on a
            weighted sum of the two (the first cut of this) let a cell 0.02 m
            off the request win over one 0.001 m off, which is exactly the
            accuracy a pinch cannot afford. With no preference the score *is*
            the distance, so the unconstrained ranking is unchanged.
            """
            if prefer_orientation is None:
                return distance
            angle = _orientation_error(rotation, prefer_orientation)
            score = distance + REFINE_LEVER_ARM_M * angle
            if angle > ORIENTATION_GATE_RAD:
                score += ORIENTATION_GATE_PENALTY_M
            return score

        def _refine(seed, seed_distance, seed_score, steps, tolerance=None,
                    rounds=None):
            """Pattern-search ``seed``: try +-step per joint, halve steps, repeat.

            Coordinate descent with a shrinking step, run for
            ``refine_iterations`` rounds. A candidate is kept only while it
            still satisfies every axis constraint and the position tolerance
            (``tolerance``, default :attr:`_goal_tolerance_m`), so refining can
            never trade a valid goal for an invalid one; the score is the same
            one the grid ranked on. A **seeded** refinement passes an unbounded
            tolerance instead: its seed is the robot's real configuration, so it
            starts wherever that is and has to be free to descend from there.
            Returns ``(positions, distance, score)``. Pure apart from
            ``_pose_for``.
            """
            limit = self._goal_tolerance_m if tolerance is None else tolerance
            count = refine_iterations if rounds is None else rounds
            best_positions = list(seed)
            best_d = seed_distance
            best_s = (seed_score if seed_score is not None
                      else _score(seed_distance, _pose_for(seed)[1]))
            for _ in range(count):
                progressed = True
                while progressed:
                    progressed = False
                    for i in range(len(names)):
                        for sign in (1.0, -1.0):
                            trial = list(best_positions)
                            trial[i] += sign * steps[i]
                            low, high = bounds[i]
                            if trial[i] < low or trial[i] > high:
                                continue
                            distance, rotation, axes_ok = _pose_for(trial)
                            if (not axes_ok or distance > limit):
                                continue
                            score = _score(distance, rotation)
                            if score < best_s - 1e-9:
                                best_positions = trial
                                best_d = distance
                                best_s = score
                                progressed = True
                steps = [step * 0.5 for step in steps]
            return best_positions, best_d, best_s

        # Global grid over the full URDF range. A 5-DOF grid is expensive, so
        # the loop exits the moment a candidate lands inside tolerance -- a
        # reachable target is usually found well before the grid is exhausted.
        #
        # An orientation *preference* (issue #155) changes that: the best
        # combined position+orientation score is only knowable after the whole
        # grid is walked, so the early exit is disabled and the ranking becomes
        # `_score` (position first, orientation as the tie-break) instead of the
        # bare lowest-position-residual rule. Without a preference the
        # behaviour is byte-for-byte what it always was.
        # Seeded refinement (opt-in, issue #155): a caller that knows the joint
        # vector the robot is actually at gets a *local* descent from it instead
        # of the global grid's quantised winner -- which is what makes a
        # measured alignment loop converge (see DEFAULT_REFINE_SEED).
        seed = _as_seed(_parameter_or_none(self, 'refine_seed'))
        if seed is not None and len(seed) == len(names):
            trial = [min(max(float(value), low), high)
                     for value, (low, high) in zip(seed, bounds)]
            distance, rotation, axes_ok = _pose_for(trial)
            # A seed is the robot's REAL configuration (the sim's own
            # `/joint_states`), not a grid candidate: the strict axis gate below
            # is what keeps the *search* from returning a wrong-axis approach,
            # but refusing the real configuration and falling back to the
            # quantised grid is how the measured alignment loop failed to
            # converge (see SEED_AXIS_MIN_DOT). Accept the seed down to that
            # floor and hold the descent to no worse than the seed's own axis
            # quality -- so the robot's real configuration can never be made
            # worse, and cannot be silently replaced by a grid cell centimetres
            # away.
            quality = _axis_quality(rotation, approach_axis, grasp_axis)
            if axes_ok or quality >= SEED_AXIS_MIN_DOT:
                if not axes_ok:
                    self.get_logger().warn(
                        '%s: seeded joint vector %s is at axis quality %.3f '
                        '(gate %.2f); descending from that real configuration '
                        % (side, [round(float(v), 4) for v in trial],
                           quality, min_dot))
                # With the orientation-hold guard in ``_solve`` the descent
                # cannot leave the seed's own axis family, which is a tighter
                # guarantee than a per-step quality floor; so when the caller
                # holds the orientation the floor is off. Without a hold (the
                # alignment servo) the old "never worse than the seed's own
                # axis quality" floor stays. A floor at the exact seed value
                # used to stall on float jitter, but the backtracking line
                # search now finds a smaller step that satisfies it.
                # Continuous local solve, not a coordinate descent: the seed is
                # the joint vector the robot is *actually* at, and the DLS
                # converges to the exact offset point from there (see `_solve`).
                orientation_hold = _parameter_or_none(
                    self, 'orientation_hold_rad')
                hold_value = (float(orientation_hold)
                              if orientation_hold else None)
                hold_reference_quat = None
                if hold_value is not None:
                    ref_joints = _as_seed(_parameter_or_none(
                        self, 'orientation_hold_ref_joints'))
                    if ref_joints is not None and len(ref_joints) == len(names):
                        hold_reference_quat = _matrix_to_quaternion(
                            _offset_point(ref_joints)[1])
                prefer_local = bool(
                    _parameter_or_none(self, 'prefer_local_seed_goal')
                    or False)
                collision_free = None
                from contextlib import ExitStack
                with ExitStack() as stack:
                    if prefer_local:
                        try:
                            monitor = moveit.get_planning_scene_monitor()
                            scene = stack.enter_context(monitor.read_only())
                            cf_state = MoveItRobotState(robot_model)
                            cf_state.set_to_default_values()
                            cf_state.update()

                            def _cf(positions, _scene=scene, _st=cf_state):
                                _st.set_joint_group_positions(
                                    group_name, positions)
                                _st.update()
                                return not _scene.is_state_colliding(
                                    _st, group_name, False)

                            collision_free = _cf
                        except Exception as exc:  # noqa: BLE001
                            self.get_logger().warn(
                                'local 6D collision filter unavailable: %s'
                                % exc)
                            collision_free = None
                    refined, best_distance = _solve(
                        trial,
                        axis_floor=(0.0 if hold_value is not None else quality),
                        orientation_hold=hold_value,
                        hold_reference_quaternion=hold_reference_quat,
                        orientation_weight=(
                            DEFAULT_LOCAL_ORIENTATION_WEIGHT_M_PER_RAD
                            if prefer_local else 0.0),
                        collision_free_fn=collision_free)
                self.get_logger().info(
                    '%s seeded joint goal -> residual %.4f m (axis %.3f) %s'
                    % (side, best_distance, _axis_quality(
                        _pose_for(refined)[1], approach_axis, grasp_axis),
                       {name: round(float(value), 4)
                        for name, value in zip(names, refined)}))
                # A local descent can stall short of the target (an axis-floor
                # wall, a local minimum). Returning that state used to report
                # SUCCESS for a goal the arm never reached -- measured: a lift
                # goal 60 mm away executed as a 0.3 mm move, with every stage
                # "ok". The tolerance is the contract, so a short descent falls
                # through to the global grid, which enforces it.
                max_local_res = float(
                    _parameter_or_none(self, 'local_seed_max_residual_m')
                    or DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M)
                refined_dq = (
                    max(abs(float(a) - float(b))
                        for a, b in zip(refined, trial))
                    if trial and len(refined) == len(trial) else float('inf'))
                if (accept_seeded_candidate(
                        best_distance, self._goal_tolerance_m, prefer_local,
                        max_local_residual_m=max_local_res)
                        and (not prefer_local
                             or refined_dq >= MIN_LOCAL_STEP_DQ_RAD)):
                    if best_distance > self._goal_tolerance_m:
                        self.get_logger().info(
                            '%s seeded local step kept at residual %.4f m '
                            '(prefer_local_seed_goal on; no global grid jump)'
                            % (side, best_distance))
                    state.set_joint_group_positions(group_name, refined)
                    state.update()
                    return state
                if prefer_local:
                    # Held-object leg: NEVER fall back to the unconstrained
                    # global lexicographic FK grid. Measured (#162 run
                    # 52455919539): lift held part cleanly, one carry leg
                    # stalled above 0.02 m -> global grid picked a far wrist
                    # cell -> arm swung part ~139 deg out of jaws (obj-pads
                    # offset -0.77 m in z, empty jaw closed to -0.03 target).
                    # Try bounded multi-start of the SAME local 6D DLS (inner
                    # joint margin, orientation cone to fixed anchor and
                    # collision filter all enforced inside _solve_local_6d)
                    # around current measured seed; accept only <= 0.02 m
                    # residual candidates within MAX_LOCAL_FALLBACK_DQ_RAD
                    # joint excursion; otherwise return None (clean IK fail,
                    # no wrist-jumping trajectory executed).
                    ms_candidates = [(refined, best_distance)]
                    axis_floor_ms = (0.0 if hold_value is not None else quality)
                    for j_idx, delta_j in LOCAL_MULTI_START_OFFSETS:
                        if j_idx >= len(bounds):
                            continue
                        ms_seed = list(trial)
                        low_j, high_j = bounds[j_idx]
                        ms_seed[j_idx] = min(
                            max(ms_seed[j_idx] + delta_j, low_j), high_j)
                        q_ms, d_ms = _solve(
                            ms_seed, axis_floor=axis_floor_ms,
                            orientation_hold=hold_value,
                            hold_reference_quaternion=hold_reference_quat,
                            orientation_weight=(
                                DEFAULT_LOCAL_ORIENTATION_WEIGHT_M_PER_RAD),
                            collision_free_fn=collision_free,
                            max_iterations=DLS_MULTI_START_ITERATIONS)
                        ms_candidates.append((q_ms, d_ms))
                    chosen = select_local_branch_candidate(
                        ms_candidates, trial, self._goal_tolerance_m,
                        max_local_res, MAX_LOCAL_FALLBACK_DQ_RAD,
                        min_dq_rad=MIN_LOCAL_STEP_DQ_RAD)
                    if chosen is not None:
                        q_pick, d_pick, dq_pick = chosen
                        self.get_logger().info(
                            '%s local multi-start branch kept: residual '
                            '%.4f m max_dq %.3f rad (no global grid jump)'
                            % (side, d_pick, dq_pick))
                        state.set_joint_group_positions(group_name, q_pick)
                        state.update()
                        return state
                    self.get_logger().warn(
                        '%s: local branch stalled at best residual %.4f m '
                        'and multi-start found no branch-safe <= %.3f m '
                        'candidate within %.2f rad excursion; refusing '
                        'global grid jump on held-object leg'
                        % (side, best_distance,
                           max_local_res, MAX_LOCAL_FALLBACK_DQ_RAD))
                    return None
                self.get_logger().warn(
                    '%s: seeded joint goal stalled at residual %.4f m '
                    '(tolerance %.4f); falling back to the global FK grid'
                    % (side, best_distance, self._goal_tolerance_m))
            else:
                self.get_logger().warn(
                    '%s: seeded joint vector %s violates the approach/grasp '
                    'axes (quality %.3f, seed floor %.2f); falling back to the '
                    'global FK grid'
                    % (side, [round(float(v), 4) for v in trial], quality,
                       SEED_AXIS_MIN_DOT))

        best = None
        best_distance = None
        best_score = None
        budget = self._ik_max_candidates
        for count, index in enumerate(_product_of_ranges(len(names), samples)):
            if count >= budget:
                break
            # Sample strictly inside the bounds: the endpoints are the URDF's
            # exact min/max, and a value *at* the limit is rejected by MoveIt's
            # start-state bounds check (START_STATE_INVALID, -26) -- which would
            # make a genuinely in-collision goal look like a bad-state goal.
            positions = [
                low + (high - low) * ((index[i] + 0.5) / samples)
                for i, (low, high) in enumerate(bounds)
            ]
            distance, rotation, axes_ok = _pose_for(positions)
            # An axis-constrained candidate that points the wrong way is not a
            # goal: skip it (it must never become the returned state, nor stop
            # the search).
            if not axes_ok:
                continue
            if prefer_orientation is not None:
                # Rank on position *and* orientation together (see _score):
                # ranking on the orientation error alone would happily return a
                # candidate sitting a full tolerance off the target, which is
                # half the 50 mm part this search is asked to pinch.
                score = _score(distance, rotation)
                if best_score is None or score < best_score:
                    best_score = score
                    best = positions
                    best_distance = distance
                continue
            if best_distance is None or distance < best_distance:
                best_distance = distance
                best = positions
                if best_distance <= self._goal_tolerance_m:
                    break

        # Local refinement (opt-in): polish the winning grid cell so the achieved
        # point lands within ~1 mm of the request instead of wherever the grid
        # happened to sample. See `ik_refine_iterations`.
        #
        # The damped-least-squares solve runs FIRST and is deliberately *not*
        # gated on the grid having landed inside the goal tolerance: under the
        # grasp's axis constraints the feasible set is thin, and the case that
        # matters is precisely the one where the nearest grid sample is a couple
        # of centimetres off a plainly reachable point (measured: the
        # base-compensated goals the pad-alignment servo asks for came back "no
        # arm configuration within 0.02 m" with the best grid sample 0.023 m
        # away). Gating the polish on "already in tolerance" is what left those
        # goals unresolvable.
        if refine_iterations > 0 and best is not None:
            solved, solved_distance = _solve(best)
            if solved_distance < best_distance:
                best, best_distance = solved, solved_distance
            if best_distance <= self._goal_tolerance_m:
                steps = [(high - low) / float(samples) for low, high in bounds]
                best, best_distance, best_score = _refine(
                    best, best_distance, best_score, steps)
                solved, solved_distance = _solve(best)
                if solved_distance < best_distance:
                    best, best_distance = solved, solved_distance

        if best is None or best_distance > self._goal_tolerance_m:
            self.get_logger().warn(
                '%s: FK search best residual %s for (%.2f, %.2f, %.2f) '
                '(tolerance %.2f%s)'
                % (side, ('none' if best_distance is None
                          else '%.4f m' % best_distance),
                   target_xyz[0], target_xyz[1], target_xyz[2],
                   self._goal_tolerance_m,
                   (', approach_axis=%s grasp_axis=%s'
                    % (approach_axis, grasp_axis))
                   if (approach_axis or grasp_axis) else ''))
            return None

        # `set_goal_state(robot_state=...)` takes moveit_py's OWN
        # `moveit.core.RobotState` (C++), not a `moveit_msgs/RobotState`
        # (verified against the pybind: passing the message raises
        # "incompatible function arguments"). `state` already holds the winning
        # joint vector, so hand it straight over.
        # Clamp the winning vector into the URDF bounds before handing it over:
        # a state a hair outside them is rejected by CheckStartStateBounds
        # (START_STATE_INVALID, -26) *before* the collision checker runs, which
        # would make a genuinely colliding goal look like a bad-state goal.
        clamped = [
            min(max(value, low), high)
            for value, (low, high) in zip(best, bounds)
        ]
        state.set_joint_group_positions(group_name, clamped)
        state.update()

        self.get_logger().info(
            '%s Cartesian goal -> joint state (residual %.4f m) %s'
            % (side, best_distance,
               {name: round(float(value), 4)
                for name, value in zip(names, best)}))
        return state

    # -- R3: the shoulder the reach sphere is centred on --------------------

    def _shoulder_xyz(self, side):
        """Return the ``side`` shoulder origin in ``BASE_FRAME``, or ``None``.

        ``<side>_shoulder_link`` is the arm chain's base, so its TF origin *is*
        the shoulder point the reach sphere is centred on -- and because TF
        composes through the prismatic column it is already at the current lift
        height.
        """
        link = '%s_shoulder_link' % side
        transform = self._lookup_with_wait(
            BASE_FRAME, link, timeout_s=self._tf_wait_timeout_s)
        if transform is None:
            return None
        translation = transform.transform.translation
        return (translation.x, translation.y, translation.z)

    # -- request handling ---------------------------------------------------

    def _handle(self, request, response):
        """Answer one CartesianGoal request; never raise out of the handler.

        The service handler runs on a multi-threaded executor, so an uncaught
        exception aborts the *process* (observed: a ``ValueError`` from a bad
        MoveIt attribute killed the node, and every subsequent call then failed
        as "planning interface unavailable" -- a far worse failure mode than a
        clean error response). Everything below the guard is expected to raise
        only its own ``_fail``; this catches the unexpected.
        """
        try:
            return self._handle_request(request, response)
        except Exception as exc:  # pragma: no cover - defensive
            self.get_logger().error('cartesian_goal handler raised: %s' % exc)
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.FAILURE,
                'internal error: %s' % exc)

    def _handle_request(self, request, response):
        """Answer one CartesianGoal request (see the module docstring)."""
        side = request.arm
        if side not in ('left', 'right'):
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.INVALID_GROUP_NAME,
                "arm must be 'left' or 'right', got %r" % side)

        if not _target_is_identifiable(request):
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.FAILURE,
                'either object_id or use_target_pose is required')

        target, error = self._resolve_target(request)
        if target is None:
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.FAILURE, error)

        # -- R3: envelope pre-check, BEFORE planning (see module docstring).
        shoulder = self._shoulder_xyz(side)
        if shoulder is None:
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.FAILURE,
                'no %s_shoulder_link transform; cannot apply the reach '
                'envelope check' % side)
        target_xyz = (target.pose.position.x, target.pose.position.y,
                      target.pose.position.z)
        if is_out_of_reach(target_xyz, shoulder, self._reach_radius):
            self.get_logger().info(
                'out_of_reach: %r %.2f m from the %s shoulder'
                % (request.object_id or 'explicit pose',
                   _distance(target_xyz, shoulder), side))
            response.success = False
            response.status = STATUS_OUT_OF_REACH
            # MoveIt's own code for "IK could not reach it": the pre-check is
            # what makes it unambiguous, and the code keeps the wire format a
            # real MoveItErrorCodes value.
            response.error_code = MoveItErrorCodes.NO_IK_SOLUTION
            response.message = (
                'target (%.2f, %.2f, %.2f) is %.2f m from the %s shoulder, '
                'beyond the %.2f m reach'
                % (target_xyz[0], target_xyz[1], target_xyz[2],
                   _distance(target_xyz, shoulder), side, self._reach_radius))
            return response

        moveit = self._moveit_py()
        if moveit is None:
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.FAILURE,
                'MoveIt planning interface unavailable')

        return self._plan_and_execute(
            moveit, side, target, request.object_id, response)

    def _plan_and_execute(self, moveit, side, target, object_id, response):
        # Read goal_tolerance_m live per goal, not once at __init__:
        # grasp lift/carry tightens it per stage via parameters.
        self._goal_tolerance_m = float(
            self.get_parameter('goal_tolerance_m').value)
        """Plan the pose goal and execute it; fill ``response``."""
        group_name = '%s_arm' % side
        try:
            component = moveit.get_planning_component(group_name)
        except Exception as exc:
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.INVALID_GROUP_NAME,
                'no planning component %r: %s' % (group_name, exc))

        target_xyz = (target.pose.position.x, target.pose.position.y,
                      target.pose.position.z)
        approach_axis, grasp_axis, min_dot, prefer = self._current_constraints()
        goal_state = self._joint_goal_for_position(
            moveit, side, target_xyz, approach_axis=approach_axis,
            grasp_axis=grasp_axis, min_dot=min_dot,
            prefer_orientation=prefer)
        if goal_state is None:
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.NO_IK_SOLUTION,
                'no arm configuration puts the gripper within %.2f m of '
                '(%.2f, %.2f, %.2f)'
                % (self._goal_tolerance_m, target_xyz[0], target_xyz[1],
                   target_xyz[2]))
        # A goal the arm can only reach by colliding with itself/the column must
        # be rejected as COLLISION. MoveIt does detect it, but reports it as the
        # opaque FAILURE (99999) out of the planning pipeline -- because a goal
        # state that is in collision fails the constraint *sampler*, not the
        # planner, so no contact list comes back either. Checking the goal state
        # directly against the planning scene is the honest, readable way to say
        # why: `check_collision` is the same checker the planner uses, with the
        # same disabled-collision set (R2).
        collision_reason, check_failed = self._goal_collision_reason(
            moveit, goal_state, group_name)
        if check_failed:
            # The checker raised -- do NOT fall through as if the goal were
            # collision-free (that would mask a self-colliding goal behind the
            # opaque pipeline FAILURE). Surface it as an explicit failure.
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.FAILURE,
                'goal collision check failed; cannot decide whether the goal '
                'is in collision (arm=%s)' % side)
        if collision_reason is not None:
            response.success = False
            response.status = STATUS_COLLISION
            response.error_code = MoveItErrorCodes.GOAL_IN_COLLISION
            response.message = ('goal rejected: %s (arm=%s)'
                                % (collision_reason, side))
            return response

        component.set_goal_state(robot_state=goal_state)

        try:
            params = self._plan_request_parameters(moveit)
            # NB the kwarg is `single_plan_parameters` (the pybind name), not
            # `plan_parameters` (the docstring's prose) -- see the module
            # docstring's "Empirically-pinned moveit_py API" section.
            plan_result = component.plan(single_plan_parameters=params)
        except Exception as exc:
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.FAILURE,
                'planning raised: %s' % exc)

        error_code = int(plan_result.error_code.val)
        contacts = list(getattr(plan_result, 'contacts', []) or [])
        if error_code != MoveItErrorCodes.SUCCESS:
            status, reason = classify_plan_failure(error_code, contacts)
            response.success = False
            response.status = status
            response.error_code = error_code
            response.message = '%s (object_id=%r, arm=%s)' % (
                reason, object_id, side)
            return response

        try:
            # Raise MoveIt's start-state tolerance before executing. The default
            # (0.01 rad) is tighter than the sim's settled tracking error, so a
            # trajectory planned from the *believed* start state is rejected
            # ("Invalid Trajectory: start point deviates from current robot
            # state more than 0.01 at joint 'left_shoulder_pan'") whenever the
            # arm is not exactly where the plan assumed -- which is exactly what
            # happens after the first commanded move on a lagging sim.
            # `TrajectoryExecutionManager.set_allowed_start_tolerance` is the
            # exposed knob (verified in the moveit_py bindings).
            execution_manager = moveit.get_trajectory_execution_manager()
            if execution_manager is not None:
                execution_manager.set_allowed_start_tolerance(
                    self._start_tolerance_rad)

            # `execute` takes the trajectory AND a controllers list; the
            # binding has no default for the second argument (verified: omitting
            # it raises "incompatible function arguments"). An empty list means
            # "let the controller manager pick", which is what msscm does.
            execution_status = moveit.execute(plan_result.trajectory, [])
        except Exception as exc:
            return self._fail(
                response, STATUS_FAILURE, MoveItErrorCodes.FAILURE,
                'execution raised: %s' % exc)

        # ExecutionStatus.__bool__ is ``status == SUCCEEDED`` (MoveIt core's own
        # definition), so the bool is the authoritative success test.
        succeeded = bool(execution_status)
        response.success = succeeded
        response.error_code = (MoveItErrorCodes.SUCCESS if succeeded
                               else MoveItErrorCodes.FAILURE)
        response.status = STATUS_SUCCESS if succeeded else STATUS_FAILURE
        response.message = (
            'executed %s arm goal for %r (execution=%s)'
            % (side, object_id or 'explicit pose',
               _execution_status_text(execution_status)))
        return response

    def _goal_collision_reason(self, moveit, goal_state, group_name):
        """Return ``(reason, failed)`` for the goal-state collision check.

        Runs the planning scene's own collision checker (the same one the
        planner uses, with the SRDF's disabled-collision set) against the goal
        configuration for ``group_name``.

        ``(reason, False)`` means the goal state IS in collision and ``reason``
        names the group; ``(None, False)`` means it checked cleanly with no
        collision; ``(None, True)`` means the check itself raised. The failure
        case is no longer swallowed -- the caller turns it into a loud FAILURE,
        because silently treating "checker crashed" as "not colliding" would
        flip a self-colliding goal back to the opaque FAILURE the collision
        path exists to replace (the defect the re-red-team flagged).
        """
        try:
            monitor = moveit.get_planning_scene_monitor()
            with monitor.read_only() as scene:
                # `is_state_colliding(robot_state, joint_model_group_name,
                # verbose)` -- the group name is required (verified against the
                # moveit_py binding; calling it with the state alone raises
                # "incompatible function arguments").
                colliding = scene.is_state_colliding(
                    goal_state, group_name, False)
        except Exception as exc:  # noqa: BLE001 - surfaced, not swallowed
            self.get_logger().error(
                'goal collision check failed: %s' % exc)
            return None, True
        if colliding:
            return ('goal configuration is in collision (%s)'
                    % group_name), False
        return None, False

    def _plan_request_parameters(self, moveit):
        """Build PlanRequestParameters from the MoveItPy instance.

        ``PlanRequestParameters(moveit_cpp, ns)`` reads the defaults off the
        parameter server namespace; the caller then overrides the fields it
        cares about. The ns is left to ``load``'s default (the root), which is
        where the launch puts ``ompl``/``planning_pipelines``.
        """
        from moveit.planning import PlanRequestParameters

        params = PlanRequestParameters(moveit, '')
        params.planning_pipeline = PLANNING_PIPELINE
        params.planning_time = self._planning_time
        # RULING M26 (c): 5 -> 1; measured per-leg move 1.1-1.7 s -> 0.7-0.95 s
        # (all plans succeeded across the 4-run acceptance check).
        params.planning_attempts = 1
        params.max_velocity_scaling_factor, params.max_acceleration_scaling_factor = (
            self._current_scaling())
        return params

    @staticmethod
    def _fail(response, status, error_code, message):
        """Fill ``response`` with a failure and return it."""
        response.success = False
        response.status = status
        response.error_code = error_code
        response.message = message
        return response


def _execution_status_text(execution_status):
    """Return the ExecutionStatus string, or a repr when it has no asString."""
    status = getattr(execution_status, 'status', execution_status)
    as_string = getattr(status, 'asString', None)
    if callable(as_string):
        return str(as_string())
    return repr(status)


def main(args=None):
    """Spin the cartesian_goal node."""
    rclpy.init(args=args)
    node = CartesianGoalNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        moveit = node._moveit
        if moveit is not None:
            try:
                moveit.shutdown()
            except Exception:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
