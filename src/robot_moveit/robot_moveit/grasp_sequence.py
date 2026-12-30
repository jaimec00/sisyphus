# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Grasp-through-carry: close the jaws on the `remote` and carry it (issue #155).

This is PR-B's capability. It is *not* a pick-and-place chore (that is PR-C):
there is no hand-off and no placement. What it proves is the part the whole
classical track rests on -- that the jaws can physically pinch the `remote` at
its known pose and that **friction**, not an equality constraint, holds it
through a lift and a carry (issue #155 R4).

Shape of the capability
-----------------------
:class:`GraspSequencer` is a plain library class, not a node: it is driven by
whatever owns the rclpy node and executor (the acceptance test, or the thin
``grasp_sequence_node`` entry point). It composes the existing stack's pieces and
adds nothing to the graph except clients for two standard services -- it does not
invent an interface package. R1 records that as a deliberate deviation from #149
R3: the public action is PR-C's to add, and #155 owns only ``src/robot_moveit``.

The sequence, and why each step is what it is
---------------------------------------------
1. **Narrow the goal search.** ``cartesian_goal`` solves a *position-only* joint
   goal, so for a given point it returns whichever in-tolerance arm configuration
   the FK grid reaches first -- on this 5-DOF arm that is often a *forward*
   approach where a top-down one is required, and the winning wrist roll flips by
   ~180 deg between neighbouring targets. Carrying an object through that is a
   guaranteed slip. The sequencer therefore sets, for the duration of the grasp,
   ``approach_axis`` (down), ``grasp_axis`` (the jaw separation direction),
   ``axis_min_dot`` and ``prefer_orientation`` (the measured orientation of the
   verified grasp configuration), plus a local FK refinement pass
   (``ik_refine_iterations``). All five are ordinary ``cartesian_goal`` node
   parameters; with them unset the node behaves exactly as it did in PR2.
   ``prefer_orientation`` is what keeps every stage in one wrist-roll family,
   and the refinement is what makes the tip land *where it was asked to* -- the
   bare grid quantises it by up to a tolerance-width, which is the whole width
   of the pads.
2. **Exclude the grasped object from the planning scene** (R3). While the gripper
   holds the remote, the *static* scene copy of it would make the lift/carry plan
   collide with the very object the arm is obliged to touch. The exclusion is
   planning-only bookkeeping -- the object is **not** attached and **not** welded
   (R4): the sim body stays a free joint and the world's ``held_by`` is never
   written by this path.
3. **Open the jaws, then move to the pre-grasp and align the pads.** The jaws
   open before the approach because the sim starts them closed, and closed pads
   would strike the object on the way in. The grasp itself is *servoed*: the
   pads' and the object's actual world points are read back from the sim after
   each goal and the difference is fed into the next one until the two agree to
   a few millimetres (:meth:`GraspSequencer.align_pads_to_object`). Two measured
   errors make an open-loop grasp impossible here -- the FK grid quantises the
   tip by up to ~2 cm, and the sim's free-jointed base drifts a centimetre or so
   per arm move -- and closing the loop on the sim removes both without
   constraining anything.
4. **Close the jaws by direct topic publish** of a ``std_msgs/Float64MultiArray``
   ``[column_lift, left_gripper, right_gripper]`` to
   ``/arm_gripper_position_controller/commands`` (R8; no ``GripperCommand``
   action, no gripper planning group). ``column_lift`` is held at its current
   value, so the pinch happens without moving the column. The close *walks the
   jaws in* and stops when they stall on the part, then holds a small preload
   (:meth:`GraspSequencer.close_on_object`) -- a fixed near-closed command would
   apply the actuator's whole effort, which is far more force than a friction
   grip needs and enough to push this sim's unheld base away from the object.
5. **Dwell**, so the pinch settles before the arm moves (R2(b)).
6. **Lift, then carry**, again through ``cartesian_goal``, at a reduced
   velocity/acceleration scaling (R2(d)) so the inertial transient cannot break
   the hold.
7. **Restore** the search parameters and the planning scene, so the stack is left
   exactly as it was found.

Why every goal is re-expressed in the base frame
------------------------------------------------
``cartesian_goal`` resolves a goal through the ``world -> base_link`` transform,
which the execution launch publishes as a **static identity** ("the robot sits at
the world origin"). The sim's base is a **free joint**: it settles a centimetre
or two off the origin and drifts further under the arm's reaction, so a
world-frame point handed over as-is lands the gripper wherever the base happens
to be -- several centimetres off a 5 cm-wide object, enough to close on air. The
sequencer therefore reads the base's *actual* world pose back from the sim
(``GetBodyState``, the same R7 channel acceptance 2 uses) and expresses every
goal in that base frame, so the pads reach the intended *world* point. For the
same reason the acceptance-2 measurement reads the gripper's pose from the sim
(its wrist-roll body -- the MJCF bakes the identity ``gripper_base_link`` away)
rather than from the static-TF frame, which would carry the base's error.

The measured geometry (what makes this deterministic)
-----------------------------------------------------
The grasp configuration, the pick pose in the shipped world fixture and the
preferred orientation are all **measured on the real model**, not tuned blind:
they come from a bounded FK sweep over the actual ``right_arm`` joint bounds (14
samples/joint -- the grid ``cartesian_goal`` itself searches, which at 14^5 =
537,824 candidates is the largest grid its candidate budget covers completely).
``docs/features/i155-real-contact-grasp/implementation.md`` holds the
derivation and every number.
"""
import math
import threading
import time

from moveit_msgs.srv import GetPlanningScene
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from robot_moveit.cartesian_goal import (
    DEFAULT_ACCELERATION_SCALING,
    DEFAULT_AXIS_MIN_DOT,
    DEFAULT_GOAL_TOLERANCE_M,
    DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M,
    DEFAULT_VELOCITY_SCALING,
)
from robot_moveit_ros_interfaces.srv import CartesianGoal
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener

#: The arm this capability uses (#149 R11: the right arm).
SIDE = 'right'

#: The sim body that carries the robot's base pose. The derived MJCF gives the
#: mobile base a **free joint** (``base_free``), so its actual world pose is
#: whatever the physics settled it to -- while the launch publishes a *static
#: identity* ``world -> base_link`` (the "robot at the origin" statement).
#: Every world-frame arm goal is therefore mis-aligned by the base's actual
#: pose unless the sequence reads it back (see :meth:`GraspSequencer._goal_in_base`).
BASE_BODY = 'base_link'

#: The world object this capability grasps. It is not in the frozen seed (#152
#: froze `robot_world`); it arrives through the shipped world fixture, which the
#: launch passes as ``world_state_path`` (R4).
OBJECT_ID = 'remote_1'

#: The gripper's own base link -- MoveIt's goal link for the arm chain, and the
#: frame acceptance 2 measures the object's relative pose in.
GOAL_LINK = '%s_gripper_base_link' % SIDE

#: The jaw-separation and approach axes of ``GOAL_LINK`` (see ``gripper.xacro``:
#: the jaws rotate about local ``+y``, so they separate along local ``+z``, and
#: the grip direction is local ``+x``).
APPROACH_AXIS = (0.0, 0.0, -1.0)
GRASP_AXIS = (0.0, 1.0, 0.0)

#: The gripper's reference link in the sim. The URDF's
#: ``<side>_gripper_base_link`` is a fixed, identity-mounted child of
#: ``<side>_wrist_roll_link`` -- and the derived MJCF bakes it away -- so the
#: wrist-roll body *is* the gripper base frame, and its pose can be read from
#: the sim (rather than from a TF that assumes a static base).
GRIPPER_SIM_BODY = '%s_wrist_roll_link'

#: The two jaw bodies in the sim, whose poses carry the fingertip pads.
UPPER_JAW_BODY = '%s_gripper_upper_jaw_link'
LOWER_JAW_BODY = '%s_gripper_lower_jaw_link'

#: The fingertip pad's centre in its own jaw body frame, metres -- the box the
#: URDF's ``gripper.xacro`` places at ``(grip_reach - pivot_x, 0, +-tip_z/2)``
#: (0.1462-0.05, 0, -0.05+0.005). Its inner face lands on the gripper's grip
#: plane when the jaws are closed, which is what makes the pads' midpoint the
#: grip point; the derived MJCF moves the boxes 2 mm outward along local z to
#: clear the M20 rotation (``PAD_CLEARANCE_OFFSET``), which leaves that
#: midpoint unchanged.
PAD_UPPER_LOCAL = (0.0962, 0.0, -0.045)
PAD_LOWER_LOCAL = (0.0962, 0.0, 0.045)

#: How far the derived MJCF moves each pad box *outward* along the jaw's
#: separation axis (local z) to clear the M20 pad-face rotation at the closed
#: jaw (RULING M27). Mirrors
#: ``robot_description.mjcf_model._GRIPPER_PAD_CLEARANCE_OFFSET``: the pad
#: boxes' centres are at +-0.043 m rather than the URDF's +-0.045 m, which
#: widens every pad-face gap by 2 * this value (4 mm). The midpoint is
#: unchanged (both pads move symmetrically), so PAD_UPPER/LOWER_LOCAL stay the
#: URDF offsets for the midpoint maths; ``_jaw_gap`` adds this back so the
#: reported gap remains the *physical* inner-face separation.
#: Note: PAD_UPPER/LOWER_LOCAL's +-0.045 are a diagnostics-only approximation
#: of the MJCF pad centres (+-0.043); no commanded goal is derived from them.
PAD_CLEARANCE_OFFSET = 0.002

#: Local-refinement passes handed to ``cartesian_goal`` for every goal this
#: sequence plans (see ``cartesian_goal.DEFAULT_IK_REFINE_ITERATIONS``). The
#: bare FK grid quantises the tip by up to ~2 cm, which is wider than the pads
#: are -- a pinch needs millimetres.
REFINE_ITERATIONS = 12

#: Pad-alignment servo (see :meth:`GraspSequencer.align_pads_to_object`).
#: ``ALIGN_TOLERANCE_M`` is the accepted pad-to-object-centre error: the pads
#: are 20 mm boxes on a 50 mm part, so ~5 mm leaves both faces in contact.
#: ``ALIGN_SETTLE_S`` is how long the base is given to stop moving between a
#: goal and the measurement that judges it -- the sim's mobile base is a free
#: joint held only by velocity servos, so every arm move leaves a small
#: residual drift that has to settle before it is measured.
ALIGN_TOLERANCE_M = 0.005
#: Measured: 10 iterations were not enough this run (the pads' settled z error
#: went 9.6 -> 7.7 mm over the last four steps, i.e. it was still converging at
#: the cap). Each iteration costs one constrained goal (~12 s), so the budget is
#: widened rather than the gain raised -- the history shows the *response* to a
#: correction is the slow part (the position servos sag), not the correction.
ALIGN_MAX_ITERATIONS = 16
ALIGN_SETTLE_S = 1.5

#: The arm's joints, in the order the goal node's ``<side>_arm`` joint group
#: reports them -- which is the order ``refine_seed`` has to be in. Kept here as
#: a constant because the seed is a *positional* vector: a silent reorder would
#: be a silent mis-aim.
ARM_JOINT_NAMES = ('shoulder_pan', 'shoulder_lift', 'elbow_flex',
                   'wrist_flex', 'wrist_roll')

#: Correction gain of the pad-alignment servo. The goal is nudged by this
#: fraction of the measured error rather than by all of it: the FK search's
#: achieved point has a millimetre-scale residual of its own, so a full step can
#: overshoot inside a reachable set that is only centimetres wide (measured: a
#: full-step run wandered 11 -> 17 mm and never settled, while the jaw travels are
#: centimetres -- see ``implementation.md`` §10.4).
ALIGN_GAIN = 0.6

#: How far the alignment is allowed to walk from the goal it was handed. The
#: corrected goals have to stay inside the constrained search's FK-reachable set,
#: which is thin near the grasp (a 2 cm nudge can fall outside it), so the
#: correction is clamped rather than followed anywhere: a servo that chases an
#: unreachable point turns a 4 mm error into an aborted stage.
ALIGN_MAX_CORRECTION_M = 0.04

#: Minimum axis alignment the FK search must satisfy (cosine; 0.95 is ~18 deg).
AXIS_MIN_DOT = 0.95

#: The verified grasp configuration's goal-link orientation (base frame, ``x y z
#: w``) -- measured, not chosen: it is what the constrained FK search returns for
#: ``GRASP_TARGET``. Setting it as the search's preference makes every stage
#: resolve to a configuration in the same wrist-roll family, which is what stops
#: the object being spun mid-carry.
PREFER_ORIENTATION = (-0.542888, 0.561565, 0.362414, 0.508501)

#: Goal-link target of the grasp itself, base frame -- expressed at the
#: **pads' midpoint**, not the link origin (the sequence sets `goal_offset` to
#: :data:`PAD_MID_OFFSET`, so every point it asks for is measured where the
#: fingers are). It is the `remote`'s centre: the part has to end up between the
#: pads, so the pads go to the part.
#:
#: Measured, not guessed: the shipped fixture stands the part on its
#: 0.18 x 0.02 m edge (see :data:`REMOTE_DIMS`), so its centre settles 0.025 m
#: above the support its fixture pose implies -- the fixture's z is 0.65273 and
#: the derived support pad's top is 0.64273, so the part comes to rest at
#: 0.66773. (The fixture is authored 15 mm low on purpose: the pad is derived
#: from the *unrotated* half-extent, so a standing part starts 15 mm inside it
#: and is pushed back out; measured in the derived scene, it settles upright,
#: 0.3 deg off, at exactly that height. Making the derivation
#: orientation-aware is in ``robot_description`` -- outside this PR's paths.)
#: 0.66773 is the height the constrained search demonstrably reaches, so the
#: lift (+0.06) and carry still end where earlier rounds verified the arm can
#: go.
GRASP_TARGET = (0.25267, -0.25578, 0.66773)

#: The jaw angle the alignment aims the pads at. The pads only *contact* the
#: part at the walk-in's stop angle, and the pad midpoint slides several
#: millimetres along the grip axis between an open angle and the contact one, so
#: aiming at a nominal "close angle" instead would leave a vertical bias exactly
#: where the pinch has to be symmetric. The remote's thin axis is 0.02 m. After
#: M27's 4 mm pad clearance ``_jaw_gap(-0.10)`` is 0.0237 m, so the walk-in
#: first meets the part at ~-0.075 rad; the midpoint moves <1 mm between that
#: angle and this aim point, well inside the alignment tolerance.
CLOSE_AIM_ANGLE = -0.10

#: The pads' midpoint in the goal-link frame at :data:`CLOSE_AIM_ANGLE` (i.e.
#: where the fingers will be when they contact). Derived from the URDF's gripper
#: geometry: the jaw pivots sit at ``(pivot_x, tuck, +-pivot_z)`` and each
#: fingertip box ``(grip_reach - pivot_x, 0, +-tip_z/2)`` out along the jaw, so
#: the midpoint is ``(pivot_x + 0.0962*cos(q) - 0.045*sin(q), tuck, 0)``.
#: ``pad_midpoint``'s unit test pins exactly this against the URDF's closed-jaw
#: reference (0.1462, 0.03337, 0): 0.05 + 0.0962*cos(-0.10) + 0.045*sin(0.10)
#: = 0.150215 at the thin-axis contact angle.
PAD_MID_OFFSET = (0.150215, 0.03337, 0.0)

#: Where the arm goes before it descends onto the part, from ``GRASP_TARGET``.
#: The lift and the carry are *not* written here: every leg of them is measured
#: from the pads' **measured** midpoint (see :data:`LIFT_STEPS`), because that
#: is the point the part is actually hanging from. The offsets are inside the
#: constrained search's feasible set with the measured orientation preserved to
#: within a few degrees (probed offset by offset: -0.12 m in x is NOT reachable
#: at this height, -0.10 m is).
PRE_GRASP_OFFSET = (0.0, 0.0, 0.12)

#: The lift/carry are walked in short legs (see ``grasp_and_carry``), each one
#: measured from where the pads *are*: three 23 mm legs lift 69 mm, five 25 mm
#: legs carry 125 mm, whatever the position servos sagged on the way. Two
#: measured reasons for both halves of that:
#:
#: * a single long goal cannot keep the pinch orientation -- a 60 mm leg stalled
#:   at 27.9 mm and fell back to the global grid, whose winner tilted the wrist
#:   12 deg (resume-7);
#: * a leg does **not** deliver what it asks (measured, RULING M20 run: a 17 mm
#:   leg delivered 14 mm), so goals accumulated from one origin drift from the
#:   pads. By the last lift leg the goal was 14 mm above the pads, and the first
#:   carry leg then climbed those 14 mm in one go -- 10 mm of extra vertical
#:   motion that slid the part 34 mm out of the pinch in a single leg.
#: RULING M28: three 17 mm legs (51 mm requested) left the acceptance's
#: 0.03 m rise marginal (0.0288-0.0297 m on 3/6 runs; the lift/carry sag
#: 5-17 mm). Tried four 17 mm legs (68 mm) and three 23 mm legs (69 mm),
#: 4 acceptance runs each: rise passed 4/4 for both (0.039-0.047 m vs
#: 0.0415-0.0524 m), but four legs was slower and its eef-frame drift
#: (part slip in the pinch) failed 2/4 (0.0111-0.0202 m, limit 0.015)
#: vs 3/4 pass for three 23 mm legs (drift 0.0038-0.0203 m). Three 23 mm
#: legs kept.
LIFT_STEPS = (0.023, 0.023, 0.023)
#: Outer-loop vertical lift servo parameters. Keeping planner position
#: tolerance at the node default (0.02 m) avoids micro-leg planner refusals
#: (5/10 mm gates caused carry_1 status=3 aborts), while measuring achieved
#: pad height after each small step corrects shortfalls without chaining
#: blind assumptions: target pad height = origin + LIFT_TARGET_RISE_M, stop
#: within LIFT_STOP_TOL_M (0.07 - 0.012 = 0.058 m minimum pad rise vs 0.03 m
#: acceptance floor), bounded by LIFT_MAX_LEGS and LIFT_STALL_LEGS stalls.
#: Do not extend this target/tolerance: 8-leg lifts (run 52738796415) added
#: extra time under load and slipped the part further in the pinch (jaw
#: compliance reached +24 mrad, object-pad dz grew to -17 mm, carry drift
#: 0.0278 m > 0.025 m).  The carry yaw-anchor ramp below is the clearance fix.
LIFT_TARGET_RISE_M = 0.07
LIFT_LEG_STEP_M = 0.012
LIFT_STOP_TOL_M = 0.012
LIFT_MAX_LEGS = 16
LIFT_STALL_LEGS = 2
LIFT_MIN_LEG_PROGRESS_M = 0.002
#: Post-lift object rise (m) below which the grasp is treated as slipped-out
#: (retry trigger only; acceptance rise floor stays 0.03 m). Healthy lift gives
#: ~0.06 m; a dropped/empty pinch gives ~0.0 m.
LIFT_SLIP_MIN_RISE_M = 0.02
#: Relative pad-vs-object rise slip (m) during lift marking a slipping pinch
#: and stopping lift early so recovery catches the part while still upright
#: (healthy lift keeps the obj-pads offset within ~2 mm).
LIFT_SLIP_RELATIVE_LIMIT_M = 0.010
#: Object drop (m) below after-close height marking a fallen/flat part that
#: cannot be re-grasped by the standing-remote retry (flat rest is ~15 mm
#: below the standing after-close centre).
LIFT_FALLEN_DROP_M = 0.008
#: Bounded real-contact lift-slip recovery attempts.
LIFT_SLIP_MAX_RETRIES = 2
#: Recovery-only guards: a part shifted >12 mm in xy or tilted >15 deg from
#: its after-close orientation has toppled/slid away from the standing grasp
#: pose; the open/lower/re-align retry cannot re-grasp it and would only risk
#: knocking it flat, so it is skipped and the run fails honestly.
LIFT_SLIP_XY_LIMIT_M = 0.020
LIFT_SLIP_MAX_TILT_DEG = math.radians(15.0)
#: Post-lift jaw closure past contact treated as a real escape/tilt signal.
#: Healthy held lifts show up to ~0.018-0.020 rad of soft-contact jaw
#: compliance with zero relative pad-object slip (runs 52703842856 +0.0183,
#: 52799586474 +0.0130); retrying on those shifted the part and hurt carry.
#: 0.025 rad keeps real severe escape while ignoring benign compliance.
LIFT_JAW_ESCAPE_RAD = 0.025
#: Five 25 mm legs (125 mm requested): four legs measured 75-91 mm of world x
#: travel and left the acceptance's 0.10 m displacement (measured from the
#: fixture) marginal at 0.089-0.098 m. The extra leg buys the margin. M25 tried
#: four 31.25 mm legs (same 125 mm total): displacement fell to 0.0937 m and
#: the sag was not reduced, so five 25 mm legs stay.
CARRY_STEPS = (0.025, 0.025, 0.025, 0.025, 0.025)

#: Closed-loop object-anchored carry parameters for ``grasp_and_carry``
#: (PR #243 iter 6). ``CARRY_STEPS`` stays defined above because
#: ``pick_and_place`` imports ``CARRY_STEPS[0]`` as ``CARRY_STEP_M``; the
#: ``grasp_and_carry`` sequence itself now walks in measured object-space legs
#: (same pattern as ``pick_and_place._carry_to``, which passed 2/2 full-tier
#: runs on the same commit while blind ``CARRY_STEPS`` failed both).
#:
#: Target object -x travel is 0.115 m with an 8 mm arrival tolerance: when the
#: object reaches the target neighbourhood it has moved at least
#: ``0.115 - 0.008 = 0.107 m`` (acceptance floor is 0.10 m), and it stops AT the
#: target instead of blindly commanding pads to ``0.254 - 0.125 = 0.129 m``
#: (past the support's ``0.13267 m`` -x cliff, where an overhanging dropped part
#: fell 0.77 m to the floor in run 52463086266).
CARRY_TARGET_DX_M = 0.10
CARRY_REACH_TOL_M = 0.012
#: Max per-leg horizontal step during ``grasp_and_carry`` closed-loop carry.
#: 18 mm keeps every local 6D goal deep inside its smooth 2-6 mm residual basin;
#: 25 mm steps drove carry onto the 10 deg orientation cone wall (inner residual
#: 13-15 mm per leg) and shoulder_lift upper limit (3.44 rad) around pads x~0.14.
CARRY_LEG_STEP_M = 0.018
#: Bounded lateral (y) feedback gain and clamp on RELATIVE pad-to-object slip
#: (never against the arm's natural inward world-y arc, which needs no lateral
#: push and shears the remote between jaws if fought).
CARRY_Y_BIAS_GAIN = 0.5
CARRY_Y_BIAS_MAX_M = 0.012
#: Once BOTH 3D displacements already clear the unchanged 0.10 m acceptance
#: floor, only a few millimetres remain to reach the internal 0.106 m aim.
#: Driving the full 18 mm / target-x step then folds the arm into an extreme
#: inward configuration near the held part's back end (full-tier run
#: 52814978232: carry_4 dropped the part while pushing object x 0.168 -> 0.153
#: after the floor was already met at 0.104 m). Top-up in gentle 4 mm steps
#: instead: it reaches the same 0.106 m aim with the arm barely moving and
#: never changes the 0.10 m acceptance floor.
CARRY_TOPOFF_STEP_M = 0.004
CARRY_MAX_LEGS = 12
CARRY_MIN_PROGRESS_M = 0.001
#: Per-leg -x object progress (m) below which carry stops once the 0.10 m 3D
#: displacement floor is already met (prevents wall-pocket over-push shear).
CARRY_SATURATION_PROGRESS_M = 0.008
#: Consecutive near-zero-progress legs before declaring carry stall stop.
CARRY_STALL_LEGS = 3
#: Consecutive clean local-IK-ceiling (NO_IK) legs tolerated in closed-loop
#: carry before stopping at true reach ceiling (retry uses smaller pure -x).
CARRY_IK_CEILING_STALL_LEGS = 2
#: Pure -x step cap (m) for a carry leg retrying after a local IK ceiling miss.
CARRY_IK_RETRY_STEP_M = 0.016
#: Internal carry 3D-displacement aim (m) from the after-close pose — 6 mm
#: above MIN_PART_DISPLACEMENT_M
#: (0.10 m floor NEVER lowered). The acceptance floor is checked both from the
#: after-close pose (sequencer verdict) and independently from the fixture pose
#: (test): close/align can shift the part ~1-2 mm, so a 1 mm aim margin landed
#: at 0.0997 m fixture displacement on PR #253 run 52678686005. 6 mm covers
#: that offset while the saturation stop (after_disp >= 0.10 and -x progress
#: < 0.008 m) and the first ceiling NO_IK stop still prevent wall-pocket grind.
CARRY_DISP_AIM_M = 0.106
#: Carry 3D-displacement aim (m) measured from the object's pose at sequence
#: start (fixture). A lift-slip retry can re-grasp the part a few mm closer to
#: the carry direction, so after-close displacement alone can hit 0.106 m while
#: fixture displacement is only 0.0958 m (run 52703835925). Same 6 mm margin
#: above the unchanged 0.10 m floor as ``CARRY_DISP_AIM_M``: measured
#: fixture-vs-sim start offsets (1-2 mm) can otherwise leave the independent
#: fixture displacement just under 0.10 m.
CARRY_START_DISP_AIM_M = 0.106
#: Carry orientation-anchor yaw ramp, mirroring pick_and_place's proven
#: placement carry: without it the fixed flat-jaw arm configuration meets the
#: remote's back end against the right-arm links around object x ~= 0.178,
#: where the part stops while the pads keep sliding (run 52734101926 fixture
#: displacement 0.0979 m, run 52738796415 drift 0.0278 m > 0.025 limit).
#: Rotating the hold anchor by -15 deg over the first 4 carry legs keeps the
#: jaw plates horizontal (orientation cone <= 10 deg/leg) and lets the same
#: arm carry to x ~= 0.15, giving the fixture-referenced floor real margin.
CARRY_ANCHOR_YAW_RAD = math.radians(-15.0)
CARRY_ANCHOR_YAW_RAMP_LEGS = 4
#: Unique cartesian_goal NO_IK_SOLUTION message fragment for local reach ceiling.
NO_IK_SOLUTION_MSG_FRAGMENT = 'no arm configuration puts the gripper within'
#: If the measured object height falls back to within ``0.015 m`` of its
#: after-close rest height (the 0.07 m lift clearly lost the part), stop
#: walking immediately rather than driving empty jaws through a dropped part
#: and shoving it off the pad edge. Verdicts are NEVER bypassed or loosened:
#: ``part_followed`` and acceptance still judge full R6 bounds on the result.
CARRY_DROP_STOP_RISE_M = 0.015

#: Jaw angles. Fully open is the joint's lower limit. The jaws are hinged
#: plates: at any opening the two pad faces splay by the jaw angle, so the part's
#: thickness decides whether the pads meet it on a FACE or on an edge. The
#: remote is gripped across its 0.02 m axis (see :data:`REMOTE_DIMS`); the old
#: 0.05 m axis put the pads 27.4 deg apart and met it on its edges. The M20 pad
#: faces are held parallel to the grip axis (M27 adds the 4 mm clearance
#: offset), so the thin-axis contact normal is on the face. The close is *not* a
#: single
#: command to a fixed angle -- see :meth:`GraspSequencer.close_on_object`, which
#: walks the jaws in until they stall on the object and then holds a bounded
#: preload. Commanding straight to a near-closed angle instead leaves a standing
#: position error the size of the part (the actuator saturates at its 3 N*m
#: limit, ~30 N at the pads), and on a mobile base that is only held by
#: wheel-velocity servos that shove is enough to push the whole robot away from
#: the object before a grip forms.
OPEN_ANGLE = -1.5

#: The jaw angle the gripper is closed to *before* it descends onto the part.
#: The pads' midpoint slides several centimetres along the approach axis as the
#: jaws travel from fully open to closed, and on this stack the approach axis is
#: ~15 deg off vertical (the FK search's axis gate is 0.95), so opening the jaws
#: wide and closing them *at* the part sweeps the fingertips across the part's
#: neighbourhood -- measured: the part is shoved 5-9 cm out of the fingers before
#: the pads ever touch it, which is what the whole grasp then fails on. Closing
#: to the pre-contact angle *above* the part moves that traverse into free space;
#: only the last few millimetres of jaw travel happen at the part. The gap here
#: is ~0.071 m, i.e. ~25 mm of clearance per side around the 0.02 m axis the
#: part is now presented on, which is far wider than the alignment servo's 5 mm
#: tolerance.
PRE_CLOSE_RAD = -0.35

#: Incremental close (see :meth:`GraspSequencer.close_on_object`). The jaws
#: walk in from fully open to :data:`CLOSE_PRECONTACT_RAD` in coarse steps, then
#: approach contact in fine ones, and stop when the joint lags the command by
#: :data:`CLOSE_TRACK_ERROR_RAD` -- that lag *is* the force the pads are
#: applying (``kp=100`` N*m/rad, over a 0.0962 m lever), so a 0.006 rad lag is
#: ~6 N, a few times what the 0.15 kg remote needs and far below the 30 N a
#: fixed near-closed command applies. ``CLOSE_PRECONTACT_RAD`` is placed where
#: the pads are still ~1 cm clear of a 50 mm part (the jaw faces open to
#: ``2*(0.05 - 0.0962*sin(q) - 0.05*cos(q))``, which is 0.061 m at -0.30 rad),
#: so the fine walk has room to *find* contact rather than slam into it -- and
#: it costs ~30 coarse steps instead of ~200 fine ones.
CLOSE_COARSE_STEP_RAD = 0.04
CLOSE_FINE_STEP_RAD = 0.006
CLOSE_PRECONTACT_RAD = -0.30
CLOSE_STEP_SETTLE_S = 0.12
CLOSE_TRACK_ERROR_RAD = 0.006

#: How far **past first contact** the close drives the jaw (R2(a)): friction
#: needs *normal force*, and stopping at the instant the jaw first lags applies
#: almost none. ``CLOSE_OVERTRAVEL_RAD`` is the standing position error the
#: position servo is then asked to hold, so the pads keep pressing:
#: ``kp = 100`` N*m/rad over the 0.0962 m pad lever is ~1 kN/rad, i.e. a 0.05 rad
#: overtravel asks for ~52 N -- clamped by the actuator's 3 N*m (``~31 N``) stop.
#: That is ~20x the weight of the 0.15 kg remote, and it is safe on the *arm*
#: because a symmetric pinch's reaction on the gripper is a couple, not a net
#: force: the two pads press inward on opposite faces and cancel.
#: How far **past first contact** the close drives the jaw (R2(a)): friction
#: needs *normal force*, and stopping at the instant the jaw first lags applies
#: almost none. Measured window (issue #155 resume-6, two runs): 0.05 rad of
#: standing error straddles the part cleanly (the pads' faces 0.0495 m apart
#: around a 0.050 m part, both pads bearing) but the normal force is still too
#: small to lift it, while 0.09 rad drives the pads *through* the part's faces
#: (a measured 0.0349 m gap, i.e. 15 mm inside a 0.050 m part) and shoves it out
#: sideways. That opposition is the signature of the soft pad/part contact the
#: derived MJCF gives (``<default><geom solref="0.01 1.0">``): the pads answer
#: extra jaw travel with penetration, not with squeezing, so the hold force
#: cannot be set by the jaw angle. 0.05 rad is kept as the least-bad setting.
#: Verified again on the current 0.02 m thin-axis pinch: reducing it to 0.02
#: rad on PR #249 (head af3a30b) made BOTH nightlies 52619002181 and
#: 52619010606 fail lift in every grasp module (remote never rose: rise
#: -0.0002/-0.0004 m, displacement 0.005-0.007 m, pads slid up and closed to
#: target) -- 0.05 rad is the minimum overtravel that carries the 20 mm
#: remote's weight against the soft pad contact. Escapes DURING the press
#: ramp are instead detected (see :func:`_close_slipped_past_contact`) and
#: retried with one clean reopen + walk-in.
CLOSE_OVERTRAVEL_RAD = 0.05

#: Actual jaw closing further than ``contact + CLOSE_SLIP_ESCAPE_RAD`` means
#: the part tilted/escaped past the pads (~3.5 mm geometric). Only then does
#: ``close_on_object`` reopen and walk in for one clean retry, and lift slip
#: checks treat jaw closure as a slip signal. Close-press squeeze-out outlier
#: 52613385022 measured +0.0267 rad; healthy close +0.0009 rad. Raised from
#: 0.012 to 0.018 after main nightly 52699586474 misclassified benign lift jaw
#: compliance (+0.0130 rad with zero relative object-pad slip) as a slip,
#: aborting a healthy lift early and leaving carry rise 0.0294 m (<0.03).
CLOSE_SLIP_ESCAPE_RAD = 0.018

#: Never command the jaw further closed than this. ``_jaw_gap`` at -0.025 rad
#: is ~0.0088 m (M27: the M20 pad rotation is cleared by moving the pads 4 mm
#: further apart, so the same 9 mm physical floor now sits at -0.025 rad
#: instead of -0.045). The floor leaves the 0.05 rad of overtravel (above) room
#: to press on the part this capability grips -- the remote's 0.02 m thin axis
#: -- while still bounding the command: the pads can never be told to close
#: past a 9 mm gap, and the actuator's own 3 N*m limit caps the force the
#: standing error can build. The overtravel is what sets the force; this is
#: only a floor.
CLOSE_MAX_CLOSE_RAD = -0.025

#: Fraction of the overtravel applied per build-up step (a two-step ramp: press,
#: then press to the target). A single jump to the target is what the earlier
#: fixed-angle close did -- it lands the whole standing error at once.
CLOSE_OVERTRAVEL_RAMP = (0.5, 1.0)

#: How far one lift/carry leg may rotate the tool from the orientation the leg
#: started with, radians. Kept tight: the pads are flat plates and the part is
#: held between them, so a tilted wrist is a wedge, not a pinch.
#:
#: 2 deg was tried (issue #155 resume-11) on the theory that the accumulated
#: tool tilt was part of the slide; it was not -- the slide rate and the outcome
#: were unchanged -- and it measurably **starved the carry**: each leg stalled
#: 10-18 mm short of its x target (41 mm of the 100 mm asked), because the hold
#: is what the local descent trades against translation in that direction. So it
#: is back to 5 deg, the value the earlier rounds verified reaches -0.10 m in x.
#: The pads' own splay is corrected by RULING M20 (the pad faces are parallel to
#: the grip axis), so there is less wedge for the tilt to open. The alignment
#: servo leaves this disabled (0): it corrects position and must stay free to
#: re-orient.
GRIP_ORIENTATION_HOLD_RAD = math.radians(10.0)  # 10 deg from anchor

#: Right-arm flat-jaw reference joint vector for ``grasp_and_carry``'s local-6D
#: orientation anchor (PR #243 iter 7, default path ``flat_jaw_anchor=True``):
#: FK jaw_axis = (0.2535, 0.9671, -0.0207) (only ~1.2 deg from horizontal ->
#: measured CI align jaw_axis z ~ -0.05, < 3 deg plate roll skew, which stopped
#: narrow-edge remote toppling and gave 8/8 full-tier grasp_holds pass across
#: iters 8-12). ``pick_and_place`` opts out (``flat_jaw_anchor=False``) because
#: placing at fixed target (0.150, -0.2558) requires the PREFER-family measured
#: lift seed branch (first-lift achieved joints), not this branch.
GRIP_REFERENCE_JOINTS = (0.26, 1.025, 1.727, -0.527, -0.021)


def yaw_rotated_anchor_joints(psi_rad, base_joints=GRIP_REFERENCE_JOINTS):
    """Return ``base_joints`` with the orientation anchor yawed by ``psi_rad``.

    Joint 0 rotates about world ``-z`` in base frame (vertical shoulder pan),
    so shifting ``q0`` by ``-psi_rad`` rotates the held tool orientation by
    exact ``rot_z(psi_rad)``, leaving jaw_z/axis quality unchanged.
    """
    q0 = float(base_joints[0]) - float(psi_rad)
    return (q0,) + tuple(float(v) for v in base_joints[1:])


#: How long the pinch settles before the arm moves (R2(b)).
#: RULING M26 (a): 2.0 -> 0.3. The close walk ends with its own 0.12 s step
#: settles and the overtravelled press; this dwell is the last settle before
#: the measurement. Shortening it trims time under load.
DWELL_S = 0.3

#: Extra settle between the settled measurement and the lift. Set to 0 in
#: RULING M25: the close already ends with ``DWELL_S`` and the sequence then
#: dwells ``DWELL_S`` again before measuring, so this was a third second of
#: dead time while the part hung in the pinch. Removing it shortens the time
#: under load; the after-close measurement is still taken at the same settled
#: pose.
PRE_LIFT_SETTLE_S = 0.0

#: MoveIt velocity/acceleration scaling for loaded lift, carry and lower legs.
#: Loaded scaling must stay gentler than the node's unloaded 0.5 default:
#: arm joints have NO URDF <dynamics> damping (MuJoCo damping=0) and pure P
#: ``<position kp="100">`` actuators (no dampratio), so 1.0-scaled TOTG profiles
#: (up to 3.5 rad/s and 3.5 rad/s^2 from joint_limits.yaml) drive steep velocity
#: corners into undamped joint oscillations that vibrate the pinched 0.15 kg
#: remote out of its friction pinch. Measured on #202 code (6D local DLS already
#: holds the wrist branch, unlike PR-B's 3D DLS where M25 tuned scaling):
#: iteration 12 passed full tier 1250/1250 on run 52437881603, then run 52446613050
#: dropped on lift (rise -0.0017 m, drift 0.066 m) and tilted 15.76 deg at place
#: (15 deg limit). At 0.3 velocity / 0.2 acceleration scaling, peak joint speed
#: (~1.05 rad/s) and accel (~0.7 rad/s^2) cut ringing velocity swing and
#: vibration energy substantially while outer measured loops still deliver
#: targets. No placement/drift/upright bound and no orientation-hold cap changed.
LIFT_VELOCITY_SCALING = 0.3
LIFT_ACCELERATION_SCALING = 0.2

#: Names of the stack's standard nodes/endpoints this capability drives. Every
#: one is fixed by the composed launch; none is invented here.
CARTESIAN_GOAL_NODE = 'cartesian_goal'
BRIDGE_NODE = 'planning_scene_bridge'
GRIPPER_COMMANDS_TOPIC = '/arm_gripper_position_controller/commands'
SIM_GET_BODY_STATE = '/mujoco_get_body_state'
PLANNING_SCENE_SERVICE = '/get_planning_scene'
CARTESIAN_GOAL_SERVICE = '/cartesian_goal/cartesian_goal'

#: Budgets (seconds).
PARAM_SERVICE_TIMEOUT_S = 20.0
SCENE_CHANGE_TIMEOUT_S = 40.0
SERVICE_CALL_TIMEOUT_S = 240.0
TF_TIMEOUT_S = 30.0
BODY_STATE_TIMEOUT_S = 30.0


#: The ``remote``'s physical box, full extents in metres, in its own frame
#: (``scene_geometry.py``: ``(BOX, (0.18, 0.05, 0.02))``). The pinch is across
#: the **0.02 m** axis (local ``z``), not the 0.05 m one, and that is the whole
#: geometry fix: the jaws are hinged plates, so the pad faces splay by the jaw
#: angle, and the opening needed scales with the part's thickness. Across 0.05 m
#: the pads sit 27.4 deg apart and meet the part on its edges (each contact
#: normal ~13-15 deg off the face normal, with a -0.24 z component that presses
#: the part into the table); across 0.02 m they sit 11.5 deg apart and the
#: measured contact normal is **0.6 deg** off the face normal with nz = +0.003.
#: The orientation the fixture presents is the consequence: the part is rolled
#: upright so its thin axis is horizontal and its 0.18 x 0.05 m faces -- 50 mm
#: tall, not 20 mm -- are what the pads press.
REMOTE_DIMS = (0.18, 0.05, 0.02)

#: How far above the part's centre the pads are aimed, metres. The pads' own
#: box reaches ~19 mm below their midpoint (30 mm plate seen along the finger
#: axis), and a part standing on its 0.18 x 0.02 m edge has its centre only
#: 25 mm above the support pad -- so a *centred* pinch leaves the fingertip
#: corners within a couple of millimetres of the table. Measured (issue #155
#: resume-11): at a 37 mm jaw gap, on the way in, the lower fingertip grazed the
#: support pad and the reaction spun the free-jointed base **12 deg**, which
#: swung the pads 9 cm off the part -- the grasp was lost before it started.
#: Aiming 8 mm high on the part's 50 mm face keeps the plates on it (they span
#: -7..+23 mm of the face, all inside the 50 mm) and lifts the fingertips clear.
GRASP_HEIGHT_OFFSET = 0.008

#: The fingertip pad box's half-extents, metres (30 x 20 x 10 mm, the URDF's
#: ``fingertip_x/y/z``; the same number ``robot_description`` emits as
#: ``<geom size="0.015 0.01 0.005">``). Used by the close's diagnostics to say
#: where the lowest fingertip corner is -- the table clearance the offset above
#: exists for is not visible in the pads' centres alone.
PAD_HALF_EXTENTS = (0.015, 0.01, 0.005)

#: What "the grasp actually happened" means, in the sequence's own words. These
#: mirror the acceptance (#155 / R6) and are what
#: :meth:`GraspSequencer.grasp_and_carry` now *fails* on: a sequence that
#: reported `success=True` with every stage "ok" while the jaws closed on air
#: (and the part never moved) is exactly the bug these verdicts close. The
#: acceptance test states the same numbers independently -- they are the
#: manager's, not this module's.
#:
#: ``MAX_TRACK_DRIFT_M`` was recalibrated 0.015 -> 0.025 m (ruling M30,
#: 2026-12-18). The 0.015 m bound was the manager's pre-data threshold (R6);
#: measured eef-frame translation drift over ~25 acceptance runs is
#: 0.004-0.022 m (median ~0.010 m), and the residual is stochastic contact
#: sag during the carry. All contact levers were measured closed (friction,
#: pad geometry/height, squeeze, noslip_iterations, speed scaling, dead-time
#: trims; M22-M29). 0.025 m covers the measured tail while still keeping the
#: criterion meaningful against the 0.10 m displacement bound.
MIN_PART_DISPLACEMENT_M = 0.10
MAX_TRACK_DRIFT_M = 0.025
MAX_TRACK_DRIFT_DEG = 15.0
#: How far the part has to rise for "carried" to mean lifted rather than
#: dragged: the lift alone is 69 mm (3 x 23 mm ``LIFT_STEPS``), so ~0.03 m is
#: the least that shows the pads carried the part's weight instead of pushing
#: it along its support.
MIN_PART_RISE_M = 0.03


class SequenceError(RuntimeError):
    """A stage of the grasp could not be completed."""


class GripGeometry:
    """The gripper's *measured* grip geometry at the pinch angle (R5).

    R5's alignment problem has no open-loop answer on this stack: the FK search
    is a grid, so the achieved point is quantised (measured: up to ~2 cm for a
    5 mm change in the request), and the sim's position servos hold the arm a
    few hundredths of a radian off their command under gravity, which is
    *centimetres* at the fingertips. Both are invisible to the node's own
    forward kinematics (it reports a 0.0000 m residual) and both are visible
    here, because every field is measured from the sim.

    ``midpoint`` is where the pads will pinch (evaluated at the pinch angle
    while the jaws sit at another one), ``jaw_axis`` is the unit vector between
    the two pad plates (the part's **0.02 m** axis has to lie along it -- see
    :data:`REMOTE_DIMS`) and ``upper_pad``/``lower_pad`` are the two plate
    centres in the world, for the bearing check (:func:`pad_bearing`).
    """

    def __init__(self, midpoint, jaw_axis, upper_pad, lower_pad):
        """Store the measured fields (see the class docstring)."""
        self.midpoint = midpoint
        self.jaw_axis = jaw_axis
        self.upper_pad = upper_pad
        self.lower_pad = lower_pad

    def fixture_pose(self, dims=REMOTE_DIMS):
        """Return ``(position, quaternion)`` for a ``remote`` at this grip.

        The fixture pose that makes the pinch exact *by construction*: the
        part's centre goes to the measured midpoint, the axis the pads separate
        along becomes the part's **thin** axis (its local ``z``, 0.02 m), and
        the part's local ``y`` is vertical -- i.e. the part is rolled upright
        and the pads meet its 0.18 x 0.05 m faces, 50 mm tall, not the 20 mm
        edge the flat pose offers. ``dims`` documents the axis lengths that
        choice is based on; the rotation itself only needs the jaw axis.

        Why the thin axis: the jaws are hinged plates, so the pad faces splay
        by the jaw angle and the opening needed is the part's thickness across
        the grip. 0.05 m -> 27.4 deg of splay (edge contact, a -0.24 z contact
        normal); 0.02 m -> 11.5 deg (measured contact normal 0.6 deg off the
        face normal). See :data:`REMOTE_DIMS`.
        """
        yaw = grip_yaw(self.jaw_axis)
        # The part's local +y is vertical and its local +z lies on the jaw axis'
        # horizontal projection: a yaw that puts local +y on the jaw axis,
        # followed by a 90 deg roll about the part's own x.
        half = math.sin(yaw / 2.0)
        cosine = math.cos(yaw / 2.0)
        root = math.sqrt(0.5)
        quaternion = (root * cosine, root * half, root * half, root * cosine)
        return (tuple(float(v) for v in self.midpoint), quaternion)

    def as_dict(self):
        """Return a JSON-friendly summary (for the test's evidence output)."""
        return {
            'midpoint': [round(float(v), 6) for v in self.midpoint],
            'jaw_axis': [round(float(v), 6) for v in self.jaw_axis],
            'upper_pad': [round(float(v), 6) for v in self.upper_pad],
            'lower_pad': [round(float(v), 6) for v in self.lower_pad],
        }


def _quaternion_matrix(quaternion):
    """Return the 3x3 rotation matrix of ``(qx, qy, qz, qw)``. Pure."""
    import numpy as np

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


#: The jaw pivot's local z offset and the pad's own reach along the jaw, derived
#: from the URDF ``gripper.xacro`` pivots ``(pivot_x, tuck, +-pivot_z)`` and the
#: fingertip boxes ``(pivot_x + 0.0962, 0, +-0.045)``. Used for the diagnostic
#: report of the pad opening at a given jaw angle (see :func:`_jaw_gap`), which
#: also adds the M27 pad-clearance offset (see :data:`PAD_CLEARANCE_OFFSET`).
PAD_PIVOT_Z = 0.05
PAD_REACH_LOCAL = PAD_UPPER_LOCAL[0]


def _yaw_deg(quaternion):
    """Return the yaw (deg) of ``(qx, qy, qz, qw)`` -- the base's heading. Pure.

    The base is a free joint held only by wheel-velocity servos, and it is the
    *yaw* that matters: everything mounted on it swings about the vertical by
    that angle, which at the arm's ~0.3 m is centimetres of fingertip motion per
    degree.
    """
    qx, qy, qz, qw = quaternion
    return math.degrees(math.atan2(2.0 * (qw * qz + qx * qy),
                                   1.0 - 2.0 * (qy * qy + qz * qz)))


def _tilt_deg(quaternion):
    """Return the base's tilt off vertical (deg) for ``(qx, qy, qz, qw)``. Pure.

    Yaw is what :func:`_yaw_deg` reports; *tilt* is the other half of the same
    story: the base rides on three wheel servos with no pose hold, so a moment
    on the arm pitches it, and 5 deg of pitch at the pads' 0.35 m radius is
    3 cm of height -- enough to walk a fingertip into the support pad.
    """
    qx, qy, qz, qw = quaternion
    up_z = 1.0 - 2.0 * (qx * qx + qy * qy)
    return math.degrees(math.acos(max(-1.0, min(1.0, up_z))))


def _jaw_gap(jaw_angle):
    """Return the pads' inner-face separation, metres, at ``jaw_angle``. Pure.

    Each jaw's pad is a lever: the inner face sits ``PAD_REACH_LOCAL`` along the
    jaw from its pivot, so the separation is
    ``2*(PAD_PIVOT_Z - PAD_REACH_LOCAL*sin(q) - PAD_PIVOT_Z*cos(q))`` plus the
    M27 pad-clearance offset (``2 * PAD_CLEARANCE_OFFSET``, 4 mm) -- ~0.004 m
    when the jaws are shut (the M27 clearance gap), ~0.0237 m at -0.10 rad
    (the remote's 0.02 m thin axis -- what is gripped, now met by the walk-in
    at ~-0.075 rad) and ~0.0546 m at -0.25 rad (its 0.05 m axis, the grip that
    put the pads 27.4 deg apart on the part's edges). Reported so a close that
    never met the part (a gap still open), or one driven through it (a gap
    smaller than the part), is visible in the log.
    """
    return (2.0 * (PAD_PIVOT_Z - PAD_REACH_LOCAL * math.sin(jaw_angle)
                   - PAD_PIVOT_Z * math.cos(jaw_angle))
            + 2.0 * PAD_CLEARANCE_OFFSET)


def _close_slipped_past_contact(contact, held):
    """Return True when the jaw closed past contact (part escaped/tilted).

    ``contact`` is the jaw angle where the pads first stalled on the part
    (negative radii, open = -1.5, closed = 0). A healthy press leaves the jaw
    near ``contact`` (blocked by the part); if ``held`` is more closed than
    ``contact + CLOSE_SLIP_ESCAPE_RAD`` (2.4 mm geometric) the part slipped or
    tilted out during the press ramp (run 52613385022: contact -0.0789, held
    -0.0522). ``contact is None`` (closed on air) is not a slip event.
    """
    return (contact is not None
            and (float(held) - float(contact)) > CLOSE_SLIP_ESCAPE_RAD)


def _rotate_local_y(offset, angle):
    """Return ``offset`` rotated about its frame's local ``+y`` by ``angle``.

    The jaws hinge about their body's ``+y`` (URDF ``<axis xyz="0 1 0">``), so
    this is how a fingertip offset moves as the jaw opens: a rotation about y is
    ``(c*x + s*z, y, -s*x + c*z)``. Pure.
    """
    x, y, z = offset
    cosine, sine = math.cos(angle), math.sin(angle)
    return (cosine * x + sine * z, y, -sine * x + cosine * z)


def pad_midpoint(upper_pose, lower_pose, jaw_delta=0.0):
    """Return the world point midway between the two fingertip pads. Pure.

    ``upper_pose``/``lower_pose`` are the two jaw bodies' world poses as
    ``((x, y, z), (qx, qy, qz, qw))`` -- exactly what the sim's ``GetBodyState``
    reports -- and ``jaw_delta`` is how far the *driven* jaw has moved from the
    angle those poses were read at, so the pads can be evaluated where they
    *will* be (at the close angle) while the jaws are still open.

    This is the sequence's contact reference: the closed pads meet on the grip
    plane through this point (``gripper.xacro`` places each pad half a pad away
    from it), so driving this point onto the object's centre is what makes the
    jaws straddle it.
    """
    import numpy as np

    upper_offset = _rotate_local_y(PAD_UPPER_LOCAL, jaw_delta)
    lower_offset = _rotate_local_y(PAD_LOWER_LOCAL, -jaw_delta)
    upper = (np.asarray(upper_pose[0], dtype=float)
             + _quaternion_matrix(upper_pose[1]) @ np.asarray(upper_offset))
    lower = (np.asarray(lower_pose[0], dtype=float)
             + _quaternion_matrix(lower_pose[1]) @ np.asarray(lower_offset))
    return (upper + lower) / 2.0


def pad_bearing(upper_pad, lower_pad, object_pose, dims=REMOTE_DIMS,
                pinch_axis=None):
    """Return ``(bears, report)``: do BOTH pads bear on the part? Pure.

    A friction pinch needs the two fingertip plates to press on the part's two
    *faces* -- not on its top corners, and not one pad on the part while the
    other closes on air. Each pad is a plate, so "bearing" is a box-vs-face
    overlap test, and it is worth checking from the sim because the failure it
    catches (the pads a centimetre high, riding over the part's short faces)
    looks identical to a good close in every other number.

    ``upper_pad``/``lower_pad`` are the two pad *centres* in the world (see
    :meth:`GraspSequencer.grip_geometry`), ``object_pose`` the part's world
    pose. ``pinch_axis`` is the world direction the jaws separate along (the
    measured jaw axis); it is taken into the part's own frame to identify which
    of the box's three axes is being pinched, so the check does not assume the
    part lies flat -- the shipped fixture grips it across its 0.02 m axis, and
    that axis is horizontal. When omitted, the pads' own separation is used,
    which is the same direction whenever the pads really straddle the part.

    Each pad must:

    * sit *outside* the pinched face but within a plate thickness of it along
      the pinch axis (``on_its_side``), on **opposite** sides from the other;
    * overlap the part along its remaining two axes -- the longer of them
      (``over_length``, the part's length) and the shorter (``over_face``, the
      face height the pads have to sit within).

    A pinch axis that is not aligned with one of the part's faces (cosine
    >= 0.99) is reported as ``axis_alignment`` and fails: an edge contact on a
    tilted plate is not the face pinch this check exists to certify.
    """
    import numpy as np

    half = np.asarray(dims, dtype=float) / 2.0
    matrix = _quaternion_matrix(object_pose[1])
    origin = np.asarray(object_pose[0], dtype=float)
    local = {'upper': matrix.T @ (np.asarray(upper_pad, dtype=float) - origin),
             'lower': matrix.T @ (np.asarray(lower_pad, dtype=float) - origin)}
    if pinch_axis is None:
        axis_local = local['upper'] - local['lower']
    else:
        axis_local = matrix.T @ np.asarray(pinch_axis, dtype=float)
    norm = float(np.linalg.norm(axis_local))
    if norm < 1e-9:
        return False, {'pads': [], 'opposite_sides': False,
                       'pinch_index': None, 'axis_alignment': 0.0}
    axis_local = axis_local / norm
    index = int(np.argmax(np.abs(axis_local)))
    alignment = float(abs(axis_local[index]))
    # The two axes that are not being pinched: the longer half-extent is the
    # part's length, the shorter is the face height the plates must sit within.
    others = [i for i in range(3) if i != index]
    others.sort(key=lambda i: half[i], reverse=True)
    length_index, face_index = others
    #: The fingertip plate: 0.02 (grip direction) x 0.02 (tuck) x 0.01 (pinch).
    plate_half_long = 0.01
    plate_half_thick = 0.005
    report = []
    for label in ('upper', 'lower'):
        here = local[label]
        on_its_side = (half[index] - plate_half_thick <= abs(here[index])
                       <= half[index] + plate_half_thick + 0.015)
        report.append({
            'pad': label,
            'local': here.tolist(),
            'pinch_index': index,
            'axis_alignment': round(alignment, 4),
            'over_length': bool(abs(here[length_index])
                                <= half[length_index] + plate_half_long),
            'over_face': bool(abs(here[face_index])
                              <= half[face_index] + plate_half_long),
            'on_its_side': bool(on_its_side),
        })
    opposite_sides = bool(np.sign(report[0]['local'][index])
                          * np.sign(report[1]['local'][index]) < 0)
    bears = bool(opposite_sides and alignment >= 0.99 and all(
        entry['over_length'] and entry['over_face'] and entry['on_its_side']
        for entry in report))
    return bears, {'pads': report, 'opposite_sides': opposite_sides,
                   'pinch_index': index, 'axis_alignment': round(alignment, 4)}


def grip_yaw(jaw_axis):
    """Return the part's yaw (rad) that puts its 0.05 m axis on ``jaw_axis``.

    Pure. The fixture's ``remote`` lies flat (its local ``z`` -- the 0.02 m
    axis -- vertical), so the only freedom the jaws' measured separation axis
    ``jaw_axis`` leaves is the yaw: its horizontal projection is the direction
    the part's local ``+y`` has to point. ``yaw = atan2(-axis_x, axis_y)`` is
    that angle -- the same derivation the fixture was first authored with, so a
    caller can regenerate the fixture from a fresh measurement.
    """
    import numpy as np

    axis = np.asarray(jaw_axis, dtype=float)
    horizontal = np.array([axis[0], axis[1], 0.0])
    norm = float(np.linalg.norm(horizontal))
    if norm < 1e-9:
        raise SequenceError('jaw axis %r has no horizontal component' % (jaw_axis,))
    horizontal = horizontal / norm
    return math.atan2(-horizontal[0], horizontal[1])


def _pose_matrix(pose):
    """Return the 4x4 matrix of ``((x, y, z), (qx, qy, qz, qw))``. Pure."""
    import numpy as np

    (x, y, z), (qx, qy, qz, qw) = pose
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    rotation = np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),
         2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz),
         2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw),
         1 - 2 * (qx * qx + qy * qy)],
    ])
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = [x, y, z]
    return matrix


def _relative_pose(reference, target):
    """Return ``(translation_m, rotation_deg)`` of ``target`` in ``reference``.

    Both are ``(translation, quaternion_xyzw)`` in the same (world) frame; the
    relative transform is ``reference^-1 * target``. The rotation is reported as
    the *smallest* angle taking one orientation to the other, which is what
    acceptance 2's 15 deg bound means. Pure.
    """
    return _matrix_delta(_pose_matrix(reference), _pose_matrix(target))


def _relative_matrix(reference, target):
    """Return the 4x4 transform of ``target`` in ``reference``. Pure.

    ``reference^-1 * target`` for two poses in the same frame (here: the
    gripper pose and the part pose in the world, giving the part in the eef).
    """
    import numpy as np

    return np.linalg.inv(_pose_matrix(reference)) @ _pose_matrix(target)


def _matrix_measure(matrix):
    """Return ``(translation_m, rotation_deg)`` of a 4x4 transform. Pure."""
    import numpy as np

    value = np.asarray(matrix, dtype=float)
    translation = float(np.linalg.norm(value[:3, 3]))
    cosine = (float(np.trace(value[:3, :3])) - 1.0) / 2.0
    angle = math.degrees(math.acos(max(-1.0, min(1.0, cosine))))
    return translation, angle


def _matrix_delta(reference, target):
    """Return ``(translation_m, rotation_deg)`` of ``target`` in ``reference``.

    Both are 4x4 transforms in the same frame; the result is the measure of
    ``reference^-1 * target``: the translation norm of the offset and the
    smallest angle taking one rotation to the other. Pure.
    """
    import numpy as np

    relative = np.linalg.inv(np.asarray(reference, dtype=float)) @ np.asarray(
        target, dtype=float)
    return _matrix_measure(relative)


class GraspResult:
    """What :meth:`GraspSequencer.grasp_and_carry` observed.

    ``stages`` is the ordered audit trail of ``(name, ok, detail)``; the two
    ``relative_*`` fields are acceptance 2's measurement -- the object's pose in
    the gripper frame right after the close, and again after the carry.
    """

    def __init__(self):
        """Start with an empty audit trail and no measurements."""
        self.stages = []
        self.stage_durations = {}
        self.relative_after_close = None
        self.relative_after_carry = None
        #: The full ``eef <- part`` 4x4 transforms those two tuples summarize;
        #: R6's deltas are measured from these (see :meth:`relative_delta`).
        self.relative_pose_after_close = None
        self.relative_pose_after_carry = None
        self.object_pose_after_close = None
        self.object_pose_after_carry = None
        #: The pad-alignment servo's trail: ``(goal, [(index, error_m), ...])``.
        self.alignment = None
        #: ``(commanded, contact_angle, detected)`` of the jaw close.
        self.close = None
        #: The measured grip geometry at the pinch angle (R5) -- a
        #: :class:`GripGeometry`, the point/axis the fixture has to satisfy.
        self.grip_geometry = None
        #: ``(bears, report)`` of the pre-lift pad-bearing check (see
        #: :func:`pad_bearing`): do *both* pads press the part's faces?
        self.pad_bearing = None

    @property
    def failures(self):
        """Return the failing stages (empty when every stage completed)."""
        return [(name, detail) for name, ok, detail in self.stages if not ok]

    @property
    def success(self):
        """Return True iff no stage failed."""
        return not self.failures

    def relative_delta(self):
        """Return R6's ``(translation_m, rotation_deg)`` across lift+carry.

        Measured from the two full ``eef <- part`` relative poses (captured
        after the close settled and after the carry): the translation delta is
        ``||p_rel_carry - p_rel_close||`` and the rotation delta is the angle of
        ``R_rel_close^-1 * R_rel_carry``. That is what R6 bounds -- the part's
        pose *in the gripper frame* is maintained. (Differencing the two
        scalar tuples instead would be ``|angle2 - angle1|`` of two unsigned
        angles and ``|d2 - d1|`` of two distances, neither of which is this
        quantity.)
        """
        if (self.relative_pose_after_close is None
                or self.relative_pose_after_carry is None):
            return None
        return _matrix_delta(self.relative_pose_after_close,
                             self.relative_pose_after_carry)

    def part_rotation_deg(self):
        """Return how far the **part itself** rotated, world frame, degrees.

        The relative transform between the part's pose right after the close and
        after the carry: both are the sim's world pose of the same body, so this
        is the part's own rotation. It is a **diagnostic only** -- it is not
        R6's quantity (R6 bounds the part's pose in the eef frame, measured by
        :meth:`relative_delta`): a gripper that turns while holding the part
        rigidly rotates the part in the world too.
        """
        if (self.object_pose_after_close is None
                or self.object_pose_after_carry is None):
            return None
        return _relative_pose(self.object_pose_after_close,
                              self.object_pose_after_carry)[1]

    def part_world_displacement(self):
        """Return the part's world displacement from after-close to after-carry."""
        return self.object_displacement()

    def object_displacement(self):
        """Return the object's world displacement from after-close to after-carry."""
        if (self.object_pose_after_close is None
                or self.object_pose_after_carry is None):
            return None
        first, second = self.object_pose_after_close[0], self.object_pose_after_carry[0]
        return math.sqrt(sum((second[i] - first[i]) ** 2 for i in range(3)))


class GraspSequencer:
    """Close the jaws on ``OBJECT_ID`` and carry it; report what the sim did.

    The caller owns the node and its executor and supplies ``spin`` -- a callable
    that pumps the executor for a number of seconds (the acceptance test's stack
    does exactly this). Nothing here creates its own executor, so the capability
    can run inside a larger test/probe process.
    """

    def __init__(self, node, spin, *, side=SIDE, object_id=OBJECT_ID, log=None):
        """Wire the clients/subscription/publisher onto ``node``."""
        self._node = node
        self._spin = spin
        self._side = side
        self._object_id = object_id
        self._goal_link = '%s_gripper_base_link' % side
        self._hold_ref_joints = None
        self._log = log or (lambda message: node.get_logger().info(message))
        self._clients = {}

        self._column_lift = None
        self._joint_states_seen = threading.Event()
        self._last_joint_state = {}
        self.object_pose_after_close = None
        self.object_pose_after_carry = None
        self.relative_pose_after_close = None
        self.relative_pose_after_carry = None
        #: Where the jaws stalled on the object (``None`` = closed on air).
        self.contact_angle = None
        self.contact_detected = None
        self._joint_sub = node.create_subscription(
            JointState, '/joint_states', self._on_joint_state, 50)
        self._command_pub = node.create_publisher(
            Float64MultiArray, GRIPPER_COMMANDS_TOPIC, 10)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)

    # -- plumbing -----------------------------------------------------------

    def _on_joint_state(self, message):
        values = dict(zip(message.name, message.position))
        self._last_joint_state = values
        if 'column_lift' in values:
            self._column_lift = float(values['column_lift'])
            self._joint_states_seen.set()

    def _client(self, srv_type, service):
        """Return a cached client for ``service`` (created once)."""
        client = self._clients.get(service)
        if client is None:
            client = self._node.create_client(srv_type, service)
            self._clients[service] = client
        return client

    def _call(self, client, request, timeout=SERVICE_CALL_TIMEOUT_S):
        """Call ``client`` with ``request``, pumping ``spin`` until it answers."""
        if not client.service_is_ready():
            if not client.wait_for_service(timeout_sec=PARAM_SERVICE_TIMEOUT_S):
                raise SequenceError('service %s never appeared'
                                    % client.srv_name)
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        # A C++ crash of the goal node leaves ``call_async``'s future pending
        # forever, so a caller that only watches the future waits the whole
        # 240 s call budget. Watch service availability too: once the server
        # has been gone for a few seconds the call is dead and fails fast
        # (launch respawns the node for the next call).
        ready_check = getattr(client, 'service_is_ready', None)
        missing_since = None
        next_ready_check = time.monotonic() + 0.25
        # Check completion before sleeping and poll at 10 ms (was an
        # unconditional 50 ms sleep before the first done() check, so every
        # service round-trip cost >=50 ms while a pinch held its load).
        while not future.done() and time.monotonic() < deadline:
            self._spin(0.01)
            now = time.monotonic()
            if (callable(ready_check) and not future.done()
                    and now >= next_ready_check):
                next_ready_check = now + 0.25
                try:
                    ready = ready_check()
                except Exception:  # noqa: BLE001 - treat unknown as ready
                    ready = True
                if ready:
                    missing_since = None
                elif missing_since is None:
                    missing_since = now
                elif now - missing_since >= 5.0:
                    err = SequenceError(
                        '%s server went away (service unavailable for %.1fs)'
                        % (client.srv_name, now - missing_since))
                    err.server_lost = True
                    raise err
        if future.done():
            try:
                result = future.result()
            except Exception as exc:  # noqa: BLE001 - surface as call failure
                raise SequenceError('%s call failed: %s'
                                    % (client.srv_name, exc))
            if result is None:
                raise SequenceError('%s returned no response'
                                    % client.srv_name)
            return result
        raise SequenceError('%s timed out after %.0fs'
                            % (client.srv_name, timeout))

    def _wait_for_cartesian_goal_service(self, timeout_s=120.0):
        """Block until the respawned ``cartesian_goal`` advertises its service."""
        client = self._client(
            SetParameters, '/%s/set_parameters' % CARTESIAN_GOAL_NODE)
        if not client.wait_for_service(timeout_sec=float(timeout_s)):
            raise SequenceError(
                'cartesian_goal did not return after respawn within %.0fs'
                % timeout_s)

    def _set_parameters(self, node_name, values):
        """Set typed parameters on ``node_name`` and check they landed.

        While a grasp/pick-and-place sequence is active, every write to
        ``cartesian_goal`` carries the sequence's static search constraints
        (approach/grasp axes, orientation preference, pad offset, refinement
        budget) in the same request. The launch respawns ``cartesian_goal``
        after a rare C++ crash; without replaying these on the respawned node
        the next goal would plan with the node defaults (notably no pad
        offset) and move the wrist where the pads were asked to go. Merging
        costs no extra round-trip, and explicit entries in ``values`` still
        win (so ``clear_goal_constraints`` restores the defaults).
        """
        if node_name == CARTESIAN_GOAL_NODE:
            static = getattr(self, '_cartesian_static_params', None)
            if static:
                merged = dict(static)
                merged.update(values)
                values = merged
        request = SetParameters.Request()
        for name, (kind, value) in values.items():
            parameter = ParameterMsg()
            parameter.name = name
            parameter.value = ParameterValue()
            parameter.value.type = kind
            if kind == ParameterType.PARAMETER_DOUBLE_ARRAY:
                parameter.value.double_array_value = [float(v) for v in value]
            elif kind == ParameterType.PARAMETER_DOUBLE:
                parameter.value.double_value = float(value)
            elif kind == ParameterType.PARAMETER_BOOL:
                parameter.value.bool_value = bool(value)
            elif kind == ParameterType.PARAMETER_INTEGER:
                parameter.value.integer_value = int(value)
            elif kind == ParameterType.PARAMETER_STRING_ARRAY:
                parameter.value.string_array_value = [str(v) for v in value]
            else:
                raise SequenceError('unsupported parameter type %r' % kind)
            request.parameters.append(parameter)
        client = self._client(
            SetParameters, '/%s/set_parameters' % node_name)
        try:
            response = self._call(
                client, request, timeout=PARAM_SERVICE_TIMEOUT_S)
        except SequenceError as exc:
            if (node_name != CARTESIAN_GOAL_NODE
                    or not getattr(exc, 'server_lost', False)):
                raise
            self._log('cartesian_goal died during parameter write (%s); '
                      'waiting for respawn and resending' % exc)
            self._wait_for_cartesian_goal_service()
            response = self._call(
                client, request, timeout=PARAM_SERVICE_TIMEOUT_S)
        refused = [result.reason for result in response.results
                   if not result.successful]
        if refused:
            raise SequenceError('%s refused parameters: %r'
                                % (node_name, refused))
        if node_name == CARTESIAN_GOAL_NODE:
            # Cumulative live parameter set, so a replay after a mid-sequence
            # respawn restores orientation hold / local seed / tolerance /
            # scaling too, not just the keys written by the latest request.
            live = dict(getattr(self, '_last_cartesian_params', None) or {})
            live.update(values)
            self._last_cartesian_params = live

    # -- stack-facing primitives -------------------------------------------

    def move_to(self, point, velocity_scaling=None, acceleration_scaling=None,
                _params_prepared=False):
        """Plan and execute an arm goal at ``point`` (base frame) via MoveIt.

        ``_params_prepared`` is internal: ``_move_preserving_grip`` has just
        sent one batched parameter write (which includes the active static
        constraints) and must not spend a second round-trip before a loaded
        leg. Every other move while a sequence is active replays the static
        constraints first, so a goal sent to a respawned ``cartesian_goal``
        node still plans with the sequence's search settings.
        """
        scaling = {}
        if velocity_scaling is not None:
            scaling['max_velocity_scaling_factor'] = (
                ParameterType.PARAMETER_DOUBLE, velocity_scaling)
        if acceleration_scaling is not None:
            scaling['max_acceleration_scaling_factor'] = (
                ParameterType.PARAMETER_DOUBLE, acceleration_scaling)
        if scaling:
            self._set_parameters(CARTESIAN_GOAL_NODE, scaling)
        elif (not _params_prepared
              and getattr(self, '_cartesian_static_params', None)):
            self._set_parameters(CARTESIAN_GOAL_NODE, {})

        def _goal_request():
            request = CartesianGoal.Request()
            request.arm = self._side
            request.use_target_pose = True
            request.target_pose.position.x = float(point[0])
            request.target_pose.position.y = float(point[1])
            request.target_pose.position.z = float(point[2])
            request.target_pose.orientation.w = 1.0
            return request

        client = self._client(CartesianGoal, CARTESIAN_GOAL_SERVICE)
        response = None
        for attempt in (1, 2):
            try:
                response = self._call(client, _goal_request())
                break
            except SequenceError as exc:
                if (attempt == 2
                        or not getattr(exc, 'server_lost', False)):
                    raise
                self._log(
                    'cartesian_goal died during goal %s (%s); waiting for '
                    'respawn, restoring parameters and retrying once'
                    % (tuple(round(float(v), 4) for v in point), exc))
                self._wait_for_cartesian_goal_service()
                last = getattr(self, '_last_cartesian_params', None)
                if last:
                    self._set_parameters(CARTESIAN_GOAL_NODE, dict(last))
        if not response.success:
            raise SequenceError(
                'goal %s failed: status=%d %s'
                % (tuple(round(float(v), 4) for v in point), response.status,
                   response.message))
        return response

    def set_goal_constraints(self):
        """Set the constrained-search parameters on ``cartesian_goal`` (R5)."""
        self._set_parameters(CARTESIAN_GOAL_NODE, {
            'approach_axis': (ParameterType.PARAMETER_DOUBLE_ARRAY,
                              APPROACH_AXIS),
            'grasp_axis': (ParameterType.PARAMETER_DOUBLE_ARRAY, GRASP_AXIS),
            'axis_min_dot': (ParameterType.PARAMETER_DOUBLE, AXIS_MIN_DOT),
            'prefer_orientation': (ParameterType.PARAMETER_DOUBLE_ARRAY,
                                   PREFER_ORIENTATION),
            # Every goal this sequence sends is a *pad* position, not a wrist
            # position: the pads are what has to close on the part, and they
            # hang ~0.15 m past the goal link, where a couple of degrees of
            # tilt is centimetres of error.
            'goal_offset': (ParameterType.PARAMETER_DOUBLE_ARRAY,
                            PAD_MID_OFFSET),
            # The grid, not a seed: every stage before the alignment aims from
            # far away, and a local descent seeded far from the answer would
            # stop short (see `align_pads_to_object`).
            'refine_seed': (ParameterType.PARAMETER_DOUBLE_ARRAY, []),
            # The grid alone lands the tip up to a tolerance away from the
            # request (and flips cell-to-cell); the pinch needs millimetres.
            'ik_refine_iterations': (ParameterType.PARAMETER_INTEGER,
                                     REFINE_ITERATIONS),
            # Orientation hold is off while aligning (see
            # GRIP_ORIENTATION_HOLD_RAD); the lift/carry turn it on.
            'orientation_hold_rad': (ParameterType.PARAMETER_DOUBLE, 0.0),
            'orientation_hold_ref_joints': (
                ParameterType.PARAMETER_DOUBLE_ARRAY, []),
            'prefer_local_seed_goal': (ParameterType.PARAMETER_BOOL, False),
        })
        # Replayed on every later cartesian_goal parameter write / unprepared
        # move so a respawned node never plans without the pad offset/search
        # constraints (see _set_parameters).
        self._cartesian_static_params = {
            'approach_axis': (ParameterType.PARAMETER_DOUBLE_ARRAY,
                              APPROACH_AXIS),
            'grasp_axis': (ParameterType.PARAMETER_DOUBLE_ARRAY, GRASP_AXIS),
            'axis_min_dot': (ParameterType.PARAMETER_DOUBLE, AXIS_MIN_DOT),
            'prefer_orientation': (ParameterType.PARAMETER_DOUBLE_ARRAY,
                                   PREFER_ORIENTATION),
            'goal_offset': (ParameterType.PARAMETER_DOUBLE_ARRAY,
                            PAD_MID_OFFSET),
            'ik_refine_iterations': (ParameterType.PARAMETER_INTEGER,
                                     REFINE_ITERATIONS),
        }
        self._hold_ref_joints = None

    def clear_goal_constraints(self):
        """Restore ``cartesian_goal``'s default (unconstrained) search.

        Every parameter the sequence writes on ``cartesian_goal`` is put back
        to the node's declared default, so a finished grasp leaves the stack
        exactly as it found it. That includes ``axis_min_dot`` (the sequence
        raises it to 0.95) and the lift/carry scaling factors
        (``_move_preserving_grip`` raises both to 1.0) -- missing either leaves
        the next caller with a stricter search or a faster arm than the node
        shipped with. The defaults are imported from ``cartesian_goal`` so
        they cannot drift from the declarations.
        """
        self._cartesian_static_params = None
        self._set_parameters(CARTESIAN_GOAL_NODE, {
            'approach_axis': (ParameterType.PARAMETER_DOUBLE_ARRAY, []),
            'grasp_axis': (ParameterType.PARAMETER_DOUBLE_ARRAY, []),
            'axis_min_dot': (ParameterType.PARAMETER_DOUBLE,
                             DEFAULT_AXIS_MIN_DOT),
            'prefer_orientation': (ParameterType.PARAMETER_DOUBLE_ARRAY, []),
            'goal_offset': (ParameterType.PARAMETER_DOUBLE_ARRAY, []),
            'refine_seed': (ParameterType.PARAMETER_DOUBLE_ARRAY, []),
            'orientation_hold_rad': (ParameterType.PARAMETER_DOUBLE, 0.0),
            'orientation_hold_ref_joints': (
                ParameterType.PARAMETER_DOUBLE_ARRAY, []),
            'prefer_local_seed_goal': (ParameterType.PARAMETER_BOOL, False),
            'goal_tolerance_m': (ParameterType.PARAMETER_DOUBLE,
                                 DEFAULT_GOAL_TOLERANCE_M),
            'local_seed_max_residual_m': (
                ParameterType.PARAMETER_DOUBLE,
                DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M),
            'ik_refine_iterations': (ParameterType.PARAMETER_INTEGER, 0),
            'max_velocity_scaling_factor': (
                ParameterType.PARAMETER_DOUBLE, DEFAULT_VELOCITY_SCALING),
            'max_acceleration_scaling_factor': (
                ParameterType.PARAMETER_DOUBLE, DEFAULT_ACCELERATION_SCALING),
        })
        self._hold_ref_joints = None

    def exclude_from_planning_scene(self, object_id=None):
        """Ask the bridge to keep ``object_id`` out of MoveIt's scene (R3).

        Then waits until the scene actually reports it gone: the bridge applies
        its exclusion on its own poll tick, and planning before that tick lands
        would still see the object and reject the lift.
        """
        object_id = object_id or self._object_id
        self._set_parameters(BRIDGE_NODE, {
            'excluded_object_ids': (ParameterType.PARAMETER_STRING_ARRAY,
                                    [object_id])})
        self._wait_for_scene(object_id, present=False)

    def restore_planning_scene(self):
        """Clear the exclusion so the world mirrors into the scene again (R3)."""
        self._set_parameters(BRIDGE_NODE, {
            'excluded_object_ids': (ParameterType.PARAMETER_STRING_ARRAY, [])})
        self._wait_for_scene(self._object_id, present=True)

    def planning_scene_object_ids(self):
        """Return the ids of the objects MoveIt's planning scene currently holds.

        The world's objects (``scene.world.collision_objects``) plus anything
        attached to the robot (``...attached_collision_objects``) -- reading
        both is what makes acceptance 3's "never attached" claim checkable from
        the planner's own view of the world, not just from a log line.

        ``PlanningSceneComponents`` is a bitmask and defaults to 0: asking for
        no components returns an *empty* scene, which reads exactly like "the
        world has no objects". Both the world geometry and the attached-object
        set are requested explicitly (verified: with the default mask the
        service answered a populated scene with an empty one).
        """
        from moveit_msgs.msg import PlanningSceneComponents
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        response = self._call(
            self._client(GetPlanningScene, PLANNING_SCENE_SERVICE), request,
            timeout=PARAM_SERVICE_TIMEOUT_S)
        scene = response.scene
        ids = {obj.id for obj in scene.world.collision_objects}
        ids |= {obj.object.id
                for obj in scene.robot_state.attached_collision_objects}
        return ids

    def wait_for_scene_object(self, object_id, *, present=True, timeout=None):
        """Return the scene's object ids once they (dis)agree about ``object_id``.

        Returns ``None`` if the scene never agreed within the budget. The ids are
        returned *from the matching poll* rather than re-read afterwards: the
        scene is updated by the bridge's own 2 s tick and asynchronously by
        move_group, so a second immediate read can legitimately observe a
        different state and would turn a satisfied wait into a flaky assertion.
        """
        deadline = time.monotonic() + (SCENE_CHANGE_TIMEOUT_S
                                       if timeout is None else timeout)
        while time.monotonic() < deadline:
            try:
                ids = self.planning_scene_object_ids()
            except SequenceError:
                ids = None
            if ids is not None and (object_id in ids) == present:
                return ids
            self._spin(0.3)
        return None

    def _wait_for_scene(self, object_id, present):
        """Spin until the planning scene (dis)agrees about ``object_id``."""
        deadline = time.monotonic() + SCENE_CHANGE_TIMEOUT_S
        last = None
        while time.monotonic() < deadline:
            try:
                ids = self.planning_scene_object_ids()
            except SequenceError as exc:
                last = exc
                self._spin(0.3)
                continue
            if (object_id in ids) == present:
                return
            self._spin(0.3)
        raise SequenceError(
            'planning scene never %s %r within %.0fs (last error: %s)'
            % ('showed' if present else 'dropped', object_id,
               SCENE_CHANGE_TIMEOUT_S, last))

    def set_jaw(self, right_angle, left_angle=None, *, repeat_s: float = 0.1):
        """Publish one ``[column_lift, left_gripper, right_gripper]`` command.

        ``column_lift`` is held at its current value (R8: the pinch must not move
        the column), read from ``/joint_states``. With ``repeat_s > 0`` (default
        0.1 s) publishes 3 times separated by ``repeat_s`` seconds of spin for
        non-latched controller startup. With ``repeat_s=0`` streams 2 back-to-back
        samples with no inter-spin so fine close loops run smoothly (#162).
        """
        self._wait_for_column_lift()
        message = Float64MultiArray()
        message.data = [float(self._column_lift),
                        float(0.0 if left_angle is None else left_angle),
                        float(right_angle)]
        if float(repeat_s) > 0.0:
            for _ in range(3):
                self._command_pub.publish(message)
                self._spin(float(repeat_s))
        else:
            self._command_pub.publish(message)
            self._command_pub.publish(message)
        self._log('jaw command [column_lift, left, right] = %s'
                  % [round(v, 4) for v in message.data])
        return tuple(message.data)

    def joint_state_snapshot(self):
        """Return the latest ``/joint_states`` sample as ``{name: position}``.

        Diagnostics only: a grasp that cannot plan is usually explained by the
        *current* robot state (which jaw angle the sim actually holds, whether
        the mirror joints track), and that is not visible from the goal alone.
        """
        self._wait_for_column_lift()
        return dict(self._last_joint_state)

    def _wait_for_column_lift(self):
        deadline = time.monotonic() + TF_TIMEOUT_S
        while (time.monotonic() < deadline
               and not self._joint_states_seen.is_set()):
            self._spin(0.1)
        if self._column_lift is None:
            raise SequenceError('no /joint_states sample carrying column_lift')

    def _lookup(self, frame):
        """Return ``((x, y, z), (qx, qy, qz, qw))`` of ``frame`` in ``world``."""
        deadline = time.monotonic() + TF_TIMEOUT_S
        last = None
        while time.monotonic() < deadline:
            try:
                transform = self._tf_buffer.lookup_transform(
                    'world', frame, rclpy.time.Time())
                translation = transform.transform.translation
                rotation = transform.transform.rotation
                return ((translation.x, translation.y, translation.z),
                        (rotation.x, rotation.y, rotation.z, rotation.w))
            except TransformException as exc:
                last = exc
                self._spin(0.1)
        raise SequenceError('no world -> %s transform after %.0fs (%s)'
                            % (frame, TF_TIMEOUT_S, last))

    def _sim_body_pose(self, name):
        """Return ``((x, y, z), (qx, qy, qz, qw))`` of a sim body in the world.

        The sim's ``GetBodyState`` service reports a MuJoCo body's world pose,
        which is the only honest source for anything physical: the MoveIt
        planning scene is exactly what this path manipulates, and the world
        document would only echo the fixture back.
        """
        request = _get_body_state_request(name)
        client = self._client(_get_body_state_type(), SIM_GET_BODY_STATE)
        response = self._call(client, request, timeout=BODY_STATE_TIMEOUT_S)
        if not response.success:
            raise SequenceError('GetBodyState(%r) failed: %s'
                                % (name, response.message))
        position = response.pose.position
        orientation = response.pose.orientation
        return ((position.x, position.y, position.z),
                (orientation.x, orientation.y, orientation.z,
                 orientation.w))

    def object_world_pose(self):
        """Return the ``remote``'s world pose from the *sim* (R7)."""
        return self._sim_body_pose(self._object_id)

    def object_world_point(self):
        """Return the ``remote``'s centre in the world, from the sim (R7).

        The body's origin *is* the collision box's centre (the MJCF's box geom
        is centred on it), so this is the point the pads have to straddle.
        """
        return self._sim_body_pose(self._object_id)[0]

    def jaw_angle(self):
        """Return the sim's ``<side>_gripper`` joint value from ``/joint_states``."""
        self._wait_for_column_lift()
        name = '%s_gripper' % self._side
        value = self._last_joint_state.get(name)
        if value is None:
            raise SequenceError(
                'no /joint_states sample carrying %s (seen: %s)'
                % (name, sorted(self._last_joint_state)))
        return float(value)

    def grip_geometry(self, jaw_angle=None):
        """Return the gripper's measured :class:`GripGeometry` (R5).

        Measured -- not modelled -- from the sim's own jaw bodies, evaluated at
        the pinch angle: the pad offsets are rotated by the difference between
        the pinch angle and the angle the jaws are actually at, which is exactly
        how far the pads travel on their way to contact. This is the point the
        *fixture* is chosen from (see :meth:`GripGeometry.fixture_pose`), so the
        alignment stops depending on the FK search's reachability.
        """
        import numpy as np

        aim = CLOSE_AIM_ANGLE if jaw_angle is None else float(jaw_angle)
        upper = self._sim_body_pose(UPPER_JAW_BODY % self._side)
        lower = self._sim_body_pose(LOWER_JAW_BODY % self._side)
        # The pads are read where they will be when they *pinch*, not where the
        # jaws are now: the jaws are pre-closed above the part, and the plates
        # travel ~5 cm along the jaw over the last of the travel, so the pinch
        # angle is the geometry the fixture and the bearing check are about.
        delta = aim - self.jaw_angle()
        upper_matrix = _quaternion_matrix(upper[1])
        lower_matrix = _quaternion_matrix(lower[1])
        upper_pad = (np.asarray(upper[0], dtype=float)
                     + upper_matrix
                     @ np.asarray(_rotate_local_y(PAD_UPPER_LOCAL, delta)))
        lower_pad = (np.asarray(lower[0], dtype=float)
                     + lower_matrix
                     @ np.asarray(_rotate_local_y(PAD_LOWER_LOCAL, -delta)))
        separation = upper_pad - lower_pad
        norm = float(np.linalg.norm(separation))
        if norm < 1e-9:
            raise SequenceError('the two pads coincide; no jaw axis')
        return GripGeometry(
            midpoint=tuple(float(v) for v in (upper_pad + lower_pad) / 2.0),
            jaw_axis=tuple(float(v) for v in separation / norm),
            upper_pad=tuple(float(v) for v in upper_pad),
            lower_pad=tuple(float(v) for v in lower_pad))

    def pad_bearing(self, geometry=None):
        """Return ``(bears, report)`` for the pads vs the part, from the sim.

        The pre-lift gate: a pinch only exists if *both* plates are on the
        part's two faces, and a close that rides over the top face (or catches
        one edge) otherwise looks indistinguishable in the numbers. ``geometry``
        defaults to a fresh measurement at the pinch angle; its measured jaw
        axis is handed to :func:`pad_bearing` as the pinch direction so the
        check knows which of the part's axes is being gripped.
        """
        geometry = geometry or self.grip_geometry()
        return pad_bearing(geometry.upper_pad, geometry.lower_pad,
                           self.object_world_pose(),
                           pinch_axis=geometry.jaw_axis)

    def achieved_arm_joints(self):
        """Return the arm's *measured* joint vector (``/joint_states``).

        In :data:`ARM_JOINT_NAMES` order -- the order ``cartesian_goal``'s joint
        group uses, and therefore what a seed has to be in. This is the vector
        the sim is actually holding, which is *not* the vector it was commanded
        (the position servos stand a few hundredths of a radian off it under
        gravity); a local refinement seeded with it corrects the pinches' few
        millimetres without re-running the global grid, whose winner is
        quantised to ~2 cm.
        """
        snapshot = self.joint_state_snapshot()
        values = []
        for joint in ARM_JOINT_NAMES:
            name = '%s_%s' % (self._side, joint)
            if name not in snapshot:
                raise SequenceError('no /joint_states sample carrying %s' % name)
            values.append(float(snapshot[name]))
        return values

    def set_refine_seed(self, values):
        """Seed ``cartesian_goal``'s next search with ``values`` (``[]`` = grid).

        The seeded search is a *local* descent, so it only means anything when
        the seed is already near the answer; `[]` restores the global FK grid,
        which is what every far-away goal needs. The goal node itself falls back
        to the grid if a seed violates the approach/grasp axes.
        """
        self._set_parameters(CARTESIAN_GOAL_NODE, {
            'refine_seed': (ParameterType.PARAMETER_DOUBLE_ARRAY,
                            [float(v) for v in (values or [])])})

    def pad_midpoint_world(self, jaw_angle=None):
        """Return the fingertip pads' midpoint in the world, from the sim.

        ``jaw_angle`` asks for the pads where they *would* be at that angle
        (the close angle, typically) while the jaws currently sit at another
        one -- the approach is planned with the jaws open, and the geometry the
        grip depends on is where they will be when they close. ``None``
        measures the pads where they are now.
        """
        upper = self._sim_body_pose(UPPER_JAW_BODY % self._side)
        lower = self._sim_body_pose(LOWER_JAW_BODY % self._side)
        delta = 0.0 if jaw_angle is None else float(jaw_angle) - self.jaw_angle()
        return pad_midpoint(upper, lower, delta)

    def base_world_pose(self):
        """Return the robot base's world pose from the sim (see ``BASE_BODY``)."""
        return self._sim_body_pose(BASE_BODY)

    def _goal_in_base(self, world_point):
        """Return ``world_point`` expressed in the sim's *actual* base frame.

        The launch publishes a **static identity** ``world -> base_link`` (the
        "the robot sits at the world origin" statement -- correct only while the
        base does not move). The sim's base is a *free joint*, so it settles a
        centimetre or two off the origin (and drifts further under the arm's
        reaction), and a world-frame point handed to ``cartesian_goal`` -- which
        resolves it through that identity TF -- then lands the gripper wherever
        the base happens to be. Reading the base back from the sim and
        expressing the goal in the base frame is what puts the gripper on the
        *world* point the sequence means.
        """
        import numpy as np

        (bx, by, bz), (qx, qy, qz, qw) = self.base_world_pose()
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
        rotation = np.array([
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),
             2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz),
             2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw),
             1 - 2 * (qx * qx + qy * qy)],
        ])
        offset = np.asarray(world_point, dtype=float) - np.array([bx, by, bz])
        return tuple(float(v) for v in (rotation.T @ offset))

    def _goal_point(self, world_point):
        """Map a world-frame goal point into the sim's base frame (R7/R5)."""
        return self._goal_in_base(world_point)

    def move_to_world(self, world_point, velocity_scaling=None,
                      acceleration_scaling=None, *, allow_nominal_fallback=True,
                      _params_prepared=False):
        """Plan/execute an arm goal at a *world* point, base-compensated (R5).

        The goal is re-expressed in the sim's actual base frame (see
        :meth:`_goal_in_base`). The base's free joint can drift far enough
        (centimetres and several degrees) that the world point is simply not
        reachable *in the base frame* -- the planner then has no candidate at
        all. That is a property of the base, not of the goal, so it falls back
        to the nominal frame (the launch's static identity) and lets the goal
        stand or fail on its own merits; the fallback is logged, never silent.

        ``allow_nominal_fallback=False`` (used by ``_move_preserving_grip`` on
        loaded lift/carry/lower legs) refuses that uncompensated retry: on
        ``nav=false`` stacks TF ``world -> base_link`` is static identity, so
        retrying the raw world point sends a *base-frame* goal shifted by the
        base's world position offset (many cm in x/y/z) -> a sudden pad jump
        during carry that rips the pinched part out (and still reports
        ``success=True`` in stage audit!). Better to raise the honest local
        failure than execute an uncontrolled loaded jump.
        """
        scaling = {'velocity_scaling': velocity_scaling,
                   'acceleration_scaling': acceleration_scaling,
                   '_params_prepared': _params_prepared}
        try:
            return self.move_to(self._goal_point(world_point), **scaling)
        except SequenceError as exc:
            if not allow_nominal_fallback:
                self._log('base-compensated goal %s failed (%s); refusing '
                          'uncompensated retry on grip-preserving leg'
                          % (tuple(round(float(v), 4) for v in world_point),
                             exc))
                raise
            self._log('base-compensated goal %s failed (%s); retrying in the '
                      'nominal base frame'
                      % (tuple(round(float(v), 4) for v in world_point), exc))
            scaling['_params_prepared'] = False
            return self.move_to(tuple(world_point), **scaling)

    def _lift_relative_slip(self, result, lift_origin):
        """Return pad rise minus object rise since ``lift_origin`` (m) or None."""
        if result.object_pose_after_close is None:
            return None
        try:
            pad_z = float(self.pad_midpoint_world()[2])
            obj_z = float(self.object_world_point()[2])
        except SequenceError:
            return None
        pad_rise = pad_z - float(lift_origin[2])
        obj_rise = obj_z - float(result.object_pose_after_close[0][2])
        return pad_rise - obj_rise

    def _lift_pads_by_height(self, result, target_rise_m, lift_origin, *,
                             velocity_scaling, acceleration_scaling,
                             stop_on_slip=False, start_index=0):
        """Lift pads to ``lift_origin[2] + target_rise_m`` in measured outer loop.

        Each leg commands a small bounded step from current measured pads
        (stays inside smooth local planner basin and default goal tolerance),
        and the outer loop measures achieved pad height after each leg so a
        partially executed leg is compensated by the next rather than
        forgotten. Terminates cleanly on target height within ``LIFT_STOP_TOL_M``,
        after ``LIFT_MAX_LEGS`` legs, after ``LIFT_STALL_LEGS`` consecutive legs
        with less than ``LIFT_MIN_LEG_PROGRESS_M`` progress, or -- with
        ``stop_on_slip=True`` -- as soon as relative pad-vs-object rise slip
        exceeds ``LIFT_SLIP_RELATIVE_LIMIT_M`` so recovery can catch the part
        while still upright. Stage labels stay
        ``lift_<n>`` continuing from ``start_index`` (contiguous across slip
        retries so the feedback stream never duplicates or drops a leg index).
        Returns ``[(index, vertical_progress_m), ...]`` history.
        """
        target_z = float(lift_origin[2]) + float(target_rise_m)
        stalls = 0
        history = []
        for index in range(LIFT_MAX_LEGS):
            stage_no = start_index + index
            cur = self.pad_midpoint_world()
            remaining = target_z - float(cur[2])
            if remaining <= LIFT_STOP_TOL_M:
                self._log('lift target reached after %d leg(s): pads z=%.5f '
                          'target z=%.5f' % (stage_no, cur[2], target_z))
                break
            step_z = min(remaining, LIFT_LEG_STEP_M)
            goal = _offset(cur, (0.0, 0.0, step_z))
            before_z = float(cur[2])
            self._stage(
                result, 'lift_%d' % stage_no,
                lambda goal=goal: self._move_preserving_grip(
                    goal, velocity_scaling=velocity_scaling,
                    acceleration_scaling=acceleration_scaling))
            after_z = float(self.pad_midpoint_world()[2])
            progress = after_z - before_z
            history.append((index, progress))
            stalls = stalls + 1 if progress < LIFT_MIN_LEG_PROGRESS_M else 0
            if stop_on_slip:
                slip = self._lift_relative_slip(result, lift_origin)
                if slip is not None and slip > LIFT_SLIP_RELATIVE_LIMIT_M:
                    self._log(
                        'lift leg %d slip detected (pads rose %.4f m, '
                        'relative slip %.4f m > %.3f m); stopping lift early'
                        % (stage_no + 1, after_z - float(lift_origin[2]),
                           slip, LIFT_SLIP_RELATIVE_LIMIT_M))
                    break
            if stalls >= LIFT_STALL_LEGS:
                self._log('lift stop after %d leg(s): no vertical progress '
                          '(pads z=%.5f target z=%.5f)'
                          % (stage_no + 1, after_z, target_z))
                break
        return history

    def _lift_slip_detected(self, result, lift_origin=None):
        """Return True when the pinch slipped/tilted during lift (retry trigger)."""
        jaw = None
        try:
            jaw = float(self.jaw_angle())
        except SequenceError:
            jaw = None
        contact = getattr(self, 'contact_angle', None)
        if (jaw is not None and contact is not None
                and jaw - contact > LIFT_JAW_ESCAPE_RAD):
            self._log('lift slip: jaw %.4f closed > %.3f rad past contact %s'
                      % (jaw, LIFT_JAW_ESCAPE_RAD, contact))
            return True
        if lift_origin is not None:
            slip = self._lift_relative_slip(result, lift_origin)
            if slip is not None and slip > LIFT_SLIP_RELATIVE_LIMIT_M:
                self._log('lift slip: relative pad-vs-object rise slip '
                          '%.4f m > %.3f m'
                          % (slip, LIFT_SLIP_RELATIVE_LIMIT_M))
                return True
        if result.object_pose_after_close is None:
            return False
        try:
            z_now = float(self.object_world_point()[2])
        except SequenceError:
            return False
        rise = z_now - float(result.object_pose_after_close[0][2])
        if rise < LIFT_SLIP_MIN_RISE_M:
            self._log('lift slip: object rise %.4f m < %.3f m after lift'
                      % (rise, LIFT_SLIP_MIN_RISE_M))
            return True
        return False

    def _lift_slip_recoverable(self, result, lift_origin=None):
        """Return True if the part is upright and still held near its grasp pose."""
        if result.object_pose_after_close is None:
            return True
        try:
            pose = self.object_world_pose()
        except SequenceError:
            return True
        pos0, quat0 = result.object_pose_after_close
        pos1, quat1 = pose
        z0 = float(pos0[2])
        dz = float(pos1[2]) - z0
        if dz < -LIFT_FALLEN_DROP_M:
            self._log('lift slip: part dropped %.4f m below grasp height; '
                      'skipping standing re-grasp retry' % (-dz))
            return False
        if lift_origin is not None:
            try:
                pad = self.pad_midpoint_world()
            except SequenceError:
                pad = None
            if pad is not None:
                rel0_x = float(pos0[0]) - float(lift_origin[0])
                rel0_y = float(pos0[1]) - float(lift_origin[1])
                rel1_x = float(pos1[0]) - float(pad[0])
                rel1_y = float(pos1[1]) - float(pad[1])
                xy_shift = math.hypot(rel1_x - rel0_x, rel1_y - rel0_y)
                if xy_shift > LIFT_SLIP_XY_LIMIT_M:
                    self._log('lift slip: part shifted %.4f m relative to pads '
                              'in xy; skipping standing re-grasp retry'
                              % xy_shift)
                    return False
        dot = abs(sum(float(quat0[i]) * float(quat1[i])
                      for i in range(4)))
        tilt_deg = math.degrees(2.0 * math.acos(min(1.0, dot)))
        if tilt_deg > math.degrees(LIFT_SLIP_MAX_TILT_DEG):
            self._log('lift slip: part tilted %.1f deg from grasp orientation; '
                      'skipping standing re-grasp retry' % tilt_deg)
            return False
        return True

    def _recover_lift_slip(self, result, lift_origin, base_goal, *,
                           flat_jaw_anchor=True, prefix='lift_retry_'):
        """Lower back to grasp height, reopen, re-align and re-close (once).

        Called only after :meth:`_lift_slip_detected` fires following a lift.
        Real contact throughout (no attach): pads lower to the measured grasp
        height (opening clear first when the part is already back on its
        support), jaws open to ``PRE_CLOSE_RAD`` so the part settles, the
        alignment servo re-centres on the measured object, and
        ``close_on_object`` re-pinches. Returns ``(base_goal, lift_origin)``
        from the retry. Every acceptance bound is unchanged.
        """
        rise_now = None
        if result.object_pose_after_close is not None:
            try:
                rise_now = (float(self.object_world_point()[2])
                            - float(result.object_pose_after_close[0][2]))
            except SequenceError:
                rise_now = None
        low_first = not (rise_now is not None
                         and rise_now < LIFT_SLIP_MIN_RISE_M)
        if not low_first:
            # Part already slipped back to its support: open clear of it
            # before descending the pads around it.
            self._stage(result, prefix + 'open_before_lower',
                        lambda: self.set_jaw(PRE_CLOSE_RAD))
            self._spin(CLOSE_STEP_SETTLE_S)
        target_z = float(lift_origin[2])
        for index in range(LIFT_MAX_LEGS):
            cur = self.pad_midpoint_world()
            remaining = target_z - float(cur[2])
            if remaining >= -LIFT_STOP_TOL_M:
                self._log('lift-slip recovery lower reached after %d leg(s): '
                          'pads z=%.5f target z=%.5f'
                          % (index, cur[2], target_z))
                break
            step_z = max(remaining, -LIFT_LEG_STEP_M)
            goal = _offset(cur, (0.0, 0.0, step_z))
            self._stage(
                result, prefix + 'lower_%d' % index,
                lambda goal=goal: self._move_preserving_grip(
                    goal,
                    velocity_scaling=LIFT_VELOCITY_SCALING,
                    acceleration_scaling=LIFT_ACCELERATION_SCALING))
        if low_first:
            self._stage(result, prefix + 'open',
                        lambda: self.set_jaw(PRE_CLOSE_RAD))
            self._spin(CLOSE_STEP_SETTLE_S)
        self._spin(DWELL_S)
        base_goal, result.alignment = self._stage(
            result, prefix + 'align',
            lambda: self.align_pads_to_object(
                base_goal, flat_jaw_anchor=flat_jaw_anchor))
        result.grip_geometry = self._stage(
            result, prefix + 'measure_grip_geometry', self.grip_geometry)
        self._stage(result, prefix + 'dwell', lambda: self._spin(DWELL_S))
        result.relative_after_close = self._stage(
            result, prefix + 'measure_after_close', self._measure_close)
        result.relative_pose_after_close = self.relative_pose_after_close
        result.object_pose_after_close = self.object_pose_after_close
        result.close = (self.contact_angle, self.contact_detected)
        new_origin = self._stage(
            result, prefix + 'measure_lift_origin',
            self.pad_midpoint_world)
        return base_goal, new_origin

    def _record_close_verdicts(self, result):
        """Record the close-stall and pad-bearing verdicts on ``result``."""
        self._verdict(
            result, 'jaws_stalled_on_part',
            lambda: (self.contact_angle, self.contact_detected),
            lambda value: (
                bool(value[1]) and value[0] is not None,
                'jaw stalled at %.4f' % value[0]
                if bool(value[1]) and value[0] is not None else
                'the jaw reached the commanded angle without stalling -- '
                'it closed on air'))
        result.pad_bearing = self._verdict(
            result, 'pad_bearing',
            lambda: self.pad_bearing(result.grip_geometry),
            lambda value: (value[0], _describe(value)))

    def _lift_with_slip_retries(self, result, lift_origin, base_goal, *,
                                flat_jaw_anchor=True, on_reclose=None):
        """Lift, recovering up to ``LIFT_SLIP_MAX_RETRIES`` times on slip.

        Healthy lift executes exactly the original lift + trace_after_lift
        stages. If any lift leg slips (jaw past contact, relative pad-vs-object
        rise slip > ``LIFT_SLIP_RELATIVE_LIMIT_M``, or object rise below
        ``LIFT_SLIP_MIN_RISE_M``), lift stops early; when the part is still
        upright (``_lift_slip_recoverable``) the pads lower back, reopen,
        re-align, re-close and re-lift (real contact; ``on_reclose`` re-records
        caller verdicts). A fallen/flat part skips the futile standing regrasp
        retry and fails honestly under the unchanged acceptance bounds.
        Returns ``(base_goal, lift_origin)``.
        """
        lift_index = 0
        history = self._lift_pads_by_height(
            result, LIFT_TARGET_RISE_M, lift_origin,
            velocity_scaling=LIFT_VELOCITY_SCALING,
            acceleration_scaling=LIFT_ACCELERATION_SCALING,
            stop_on_slip=True, start_index=lift_index)
        lift_index += len(history)
        self._stage(result, 'trace_after_lift',
                    lambda: self._trace('after_lift'))
        retries = 0
        while (retries < LIFT_SLIP_MAX_RETRIES
               and self._lift_slip_detected(result, lift_origin)):
            if not self._lift_slip_recoverable(result, lift_origin):
                self._log('lift slip: part fell flat on support (drop > %.3f '
                          'm); skipping standing re-grasp retry'
                          % LIFT_FALLEN_DROP_M)
                break
            retries += 1
            self._log('lift slip detected; recovery attempt %d/%d'
                      % (retries, LIFT_SLIP_MAX_RETRIES))
            base_goal, lift_origin = self._recover_lift_slip(
                result, lift_origin, base_goal,
                flat_jaw_anchor=flat_jaw_anchor,
                prefix='lift_retry%d_' % retries)
            if on_reclose is not None:
                on_reclose()
            self._stage(result, 'settle', lambda: self._spin(
                PRE_LIFT_SETTLE_S))
            history = self._lift_pads_by_height(
                result, LIFT_TARGET_RISE_M, lift_origin,
                velocity_scaling=LIFT_VELOCITY_SCALING,
                acceleration_scaling=LIFT_ACCELERATION_SCALING,
                stop_on_slip=True, start_index=lift_index)
            lift_index += len(history)
            self._stage(result, 'trace_after_lift',
                        lambda: self._trace('after_lift'))
        return base_goal, lift_origin

    def _move_preserving_grip(self, world_point, *, hold_ref_joints=None, **scaling):
        """Move to ``world_point`` *without* leaving the grasp's wrist branch.

        The lift and carry goals are only a few centimetres from the grasp,
        but the caller otherwise hands the search back to the global FK grid
        (``set_refine_seed([])``): a grid solution for the lifted point is
        free to satisfy the *soft* ``prefer_orientation`` trade-off with a
        different wrist-roll family. Measured (issue #155 resume-7): the
        lift landed in a configuration whose jaw axis was tilted **12 deg**
        from the grasp's, which swings the 0.155 m pad offset sideways/down
        (the pads rose only 10 mm of the 60 mm asked) and drags the part out
        of the pinch. Seeding the local damped-least-squares descent with the
        arm vector the sim is actually holding keeps the descent in the same
        branch, so the orientation the grasp was built around survives the
        move. A seed can only make the answer *stay near reality*: if the
        target is unreachable from it, ``move_to_world`` still falls back.
        """
        # RULING M26 (c): batch the per-leg parameter round-trips into one
        # SetParameters request. The old path made three (orientation hold,
        # refine seed, velocity/acceleration scaling) plus a dozen redundant
        # sim-body queries for the diagnostic line -- overhead that hangs the
        # part between pads. Same values, one round-trip per leg.
        seed = []
        try:
            seed = self.achieved_arm_joints()
            self._log('grip-preserving move: seeding from %s'
                      % ([round(float(v), 4) for v in seed],))
        except SequenceError as exc:
            self._log('no arm joint vector to seed the grip-preserving move '
                      'with (%s); using the global grid' % exc)
        # Capture the orientation anchor ONCE (first lift leg): later legs
        # still descend from their current joint seed for smooth position
        # steps, but may not rotate the tool more than GRIP_ORIENTATION_HOLD_RAD
        # from this fixed grasp orientation (stops 5-deg-per-leg random walk).
        if self._hold_ref_joints is None and seed:
            self._hold_ref_joints = [float(v) for v in seed]
        active_ref = (list(hold_ref_joints) if hold_ref_joints is not None
                      else self._hold_ref_joints)
        values = {
            'orientation_hold_rad': (ParameterType.PARAMETER_DOUBLE,
                                     GRIP_ORIENTATION_HOLD_RAD),
            'refine_seed': (ParameterType.PARAMETER_DOUBLE_ARRAY,
                            [float(v) for v in seed]),
            'orientation_hold_ref_joints': (
                ParameterType.PARAMETER_DOUBLE_ARRAY,
                list(active_ref or [])),
            'prefer_local_seed_goal': (ParameterType.PARAMETER_BOOL, True),
        }
        if scaling.get('velocity_scaling') is not None:
            values['max_velocity_scaling_factor'] = (
                ParameterType.PARAMETER_DOUBLE,
                float(scaling['velocity_scaling']))
        if scaling.get('acceleration_scaling') is not None:
            values['max_acceleration_scaling_factor'] = (
                ParameterType.PARAMETER_DOUBLE,
                float(scaling['acceleration_scaling']))
        t_start = time.monotonic()
        self._set_parameters(CARTESIAN_GOAL_NODE, values)
        t_params = time.monotonic()
        self._log('grip-preserving move to %s'
                  % (tuple(round(float(v), 5) for v in world_point),))
        response = self.move_to_world(
            world_point, allow_nominal_fallback=False, _params_prepared=True)
        self._log('grip-preserving move timing: params %.2fs move %.2fs'
                  % (t_params - t_start, time.monotonic() - t_params))
        # No sim-body queries in per-leg logging: each GetBodyState round
        # trip parks the loaded pinch between legs and feeds time-driven
        # slip (#162, M22). Callers measure authoritative positions outside.
        self._log('grip-preserving move done (%s)' % response.message)
        return response

    def align_pads_to_object(self, base_goal, jaw_angle=None, *, object_id=None,
                             tolerance_m=None, max_iterations=None,
                             settle_s=None, flat_jaw_anchor=True,
                             hold_ref_joints=None):
        """Servo the pads onto the object's centre, measured from the sim (R5).

        A friction pinch needs the two 20 mm pads centred on a 50 mm part to a
        few millimetres, and no *open-loop* goal can deliver that here:

        * the FK search the goal node runs is a grid, so the tip lands wherever
          the nearest grid cell is (up to a couple of centimetres), and
        * the sim's mobile base is a free joint held only by wheel-velocity
          servos, so every arm move leaves a centimetre-ish of drift behind it
          (measured), which no goal-time transform can predict.

        Closing the loop on the sim is what fixes both: after each goal the
        pads' and the object's *actual* world points are read back, the
        difference is added to the next goal, and the loop stops once the two
        agree. It is servoing, not an attach: every iteration still moves the
        arm with a real plan, and nothing constrains the object.

        PR #243 iter 7 (right arm): align corrections run on the local 6D
        solver (``prefer_local_seed_goal=True``, orientation held within the
        unchanged ``GRIP_ORIENTATION_HOLD_RAD`` = 10 deg cone of
        :data:`GRIP_REFERENCE_JOINTS` whose jaw axis is horizontal along the
        part's thin axis). Previously align used ``prefer_local=False`` 3D
        position-only DLS with ``axis_min_dot=0.95`` floor: at ``axis ~ 0.95``
        small +x/+z nudges froze against the axis wall (verified offline:
        max_dq = 0.0 on 3.6 mm nudges) and then **fell back to the global FK
        grid every few iterations**, jumping the elbow ~0.25 rad around the
        standing narrow-edge part (deterministic 12-iteration, ~55 s limit
        cycle ending with -11 mm goal-y windup and skewed jaws). Local 6D
        never falls back to the global grid on ``prefer_local=True``.

        ``hold_ref_joints`` (optional keyword-only) overrides
        ``GRIP_REFERENCE_JOINTS`` as the orientation-hold reference joint vector
        when ``flat_jaw_anchor=True``; ``None`` (default) keeps
        ``GRIP_REFERENCE_JOINTS`` unchanged.

        ``ALIGN_TOLERANCE_M`` (0.005 m), gain, iteration budget and every
        acceptance bound are unchanged. Returns ``(goal, history)`` where
        ``history`` stays ``[(index, error_norm), ...]``.
        """
        target_id = object_id or self._object_id
        tolerance = ALIGN_TOLERANCE_M if tolerance_m is None else tolerance_m
        iterations = (ALIGN_MAX_ITERATIONS if max_iterations is None
                      else max_iterations)
        settle = ALIGN_SETTLE_S if settle_s is None else settle_s
        aim_angle = CLOSE_AIM_ANGLE if jaw_angle is None else jaw_angle
        goal = tuple(float(v) for v in base_goal)
        history = []
        best = None
        flat_jaw = (bool(flat_jaw_anchor)
                    and getattr(self, '_side', 'right') == 'right')
        hold_joints = []
        if flat_jaw:
            ref_j = (GRIP_REFERENCE_JOINTS if hold_ref_joints is None
                     else hold_ref_joints)
            hold_joints = list(ref_j)
        if flat_jaw:
            seed0 = []
            try:
                seed0 = [float(v) for v in self.achieved_arm_joints()]
            except SequenceError:
                seed0 = []
            self._set_parameters(CARTESIAN_GOAL_NODE, {
                'orientation_hold_rad': (
                    ParameterType.PARAMETER_DOUBLE, GRIP_ORIENTATION_HOLD_RAD),
                'orientation_hold_ref_joints': (
                    ParameterType.PARAMETER_DOUBLE_ARRAY, list(hold_joints)),
                'prefer_local_seed_goal': (ParameterType.PARAMETER_BOOL, True),
                'refine_seed': (ParameterType.PARAMETER_DOUBLE_ARRAY, seed0),
            })
            # Keep this clean horizontal-jaw-axis anchor for _move_preserving_grip
            # (lift/carry/lower/XY-settle all read self._hold_ref_joints once set).
            self._hold_ref_joints = list(hold_joints)
        try:
            for index in range(iterations):
                try:
                    if index:
                        # Seed from the joint vector the sim actually holds so
                        # local 6D corrections stay continuous; prefer_local
                        # never falls back to the unconstrained FK grid.
                        try:
                            self.set_refine_seed(self.achieved_arm_joints())
                        except SequenceError as exc:
                            self._log('no arm joint vector to seed the alignment '
                                      'with (%s); keeping prior seed' % exc)
                    self.move_to_world(goal)
                except SequenceError as exc:
                    # The base can drift far enough that the next correction leaves
                    # the arm's FK-reachable set. That is the base, not the pose:
                    # keep the best alignment measured so far and let the caller
                    # decide (the grip is still worth attempting).
                    self._log('alignment goal %s failed (%s); keeping the best '
                              'alignment so far'
                              % (tuple(round(v, 4) for v in goal), exc))
                    break
                self._spin(settle)
                pads = self.pad_midpoint_world(aim_angle)
                target = self._sim_body_pose(target_id)[0]
                # Grip slightly *high* on the part's face: see
                # GRASP_HEIGHT_OFFSET -- a centred pinch puts the fingertips against
                # the support pad, and the base is not held well enough to shrug a
                # grazing contact off.
                target = (target[0], target[1], target[2] + GRASP_HEIGHT_OFFSET)
                error = (float(target[0] - pads[0]),
                         float(target[1] - pads[1]),
                         float(target[2] - pads[2]))
                norm = math.sqrt(sum(component * component for component in error))
                history.append((index, round(norm, 5)))
                self._log('alignment %d: pads=%s object=%s error=%.4f m base=%s '
                          'yaw=%.2f tilt=%.1f deg'
                          % (index,
                             tuple(round(float(v), 4) for v in pads),
                             tuple(round(float(v), 4) for v in target), norm,
                             tuple(round(float(v), 4)
                                   for v in self.base_world_pose()[0]),
                             _yaw_deg(self.base_world_pose()[1]),
                             _tilt_deg(self.base_world_pose()[1])))
                if best is None or norm < best[0]:
                    best = (norm, goal)
                if norm <= tolerance:
                    return goal, history
                goal = tuple(goal[i] + ALIGN_GAIN * error[i] for i in range(3))
                # Keep the walk near the point the caller verified as reachable
                # (see ALIGN_MAX_CORRECTION_M).
                goal = tuple(
                    base_goal[i] + max(-ALIGN_MAX_CORRECTION_M,
                                       min(ALIGN_MAX_CORRECTION_M,
                                           goal[i] - base_goal[i]))
                    for i in range(3))

            if best is not None and best[1] != goal:
                # Leave the arm at the best alignment measured, so the caller's
                # close happens where the audit trail says it did.
                try:
                    self.move_to_world(best[1])
                    goal = best[1]
                except SequenceError as exc:
                    self._log('could not return to the best alignment %s (%s)'
                              % (tuple(round(v, 4) for v in best[1]), exc))
            # Hand the search back to the global grid: non-grip far moves that
            # follow an unconstrained align keep their old defaults. Lift/carry
            # re-enable prefer_local per leg in _move_preserving_grip.
            self.set_refine_seed([])
            return goal, history
        finally:
            if flat_jaw:
                try:
                    self._set_parameters(CARTESIAN_GOAL_NODE, {
                        'orientation_hold_rad': (
                            ParameterType.PARAMETER_DOUBLE, 0.0),
                        'orientation_hold_ref_joints': (
                            ParameterType.PARAMETER_DOUBLE_ARRAY, []),
                        'prefer_local_seed_goal': (
                            ParameterType.PARAMETER_BOOL, False),
                    })
                except SequenceError as exc:
                    self._log('post-align parameter restore failed (%s)' % exc)
                # Preserve clean flat-jaw orientation anchor for lift/carry/lower.
                self._hold_ref_joints = list(hold_joints)

    def relative_to_gripper(self):
        """Return ``(translation_m, rotation_deg)`` of the object in the eef.

        Both poses come from the **sim** (R7): the object via ``GetBodyState``
        and the gripper via its wrist-roll body. Reading the gripper's TF frame
        instead would be wrong by the base's actual pose (the static
        ``world -> base_link`` above), which is exactly the error this class
        compensates for when commanding goals.
        """
        return _matrix_measure(self.relative_to_gripper_transform())

    def relative_to_gripper_transform(self):
        """Return the 4x4 transform of the object in the eef frame (R6).

        Both poses come from the **sim**, same as :meth:`relative_to_gripper`;
        this is the full relative pose whose change across lift+carry R6
        bounds.
        """
        return _relative_matrix(
            self._sim_body_pose(GRIPPER_SIM_BODY % self._side),
            self.object_world_pose())

    # -- the sequence -------------------------------------------------------

    def grasp_and_carry(self):
        """Run the whole capability and return a :class:`GraspResult`.

        A failing *stage* (a goal that will not plan, a service that never
        answered) is recorded in the result rather than raised: the caller wants
        to see the audit trail and the measurements, not just a traceback. The
        stack is always left with the search parameters and the planning scene
        restored, even on failure.
        """
        result = GraspResult()
        base = GRASP_TARGET
        start_pose_for_carry = None
        try:
            try:
                start_pose_for_carry = tuple(
                    float(v) for v in self.object_world_point())
            except Exception:  # noqa: BLE001 - diagnostic reference only
                start_pose_for_carry = None
            self._stage(result, 'set_goal_constraints',
                        self.set_goal_constraints)
            self._stage(result, 'exclude_from_scene',
                        self.exclude_from_planning_scene)
            self._stage(result, 'pre_grasp', lambda: self.move_to_world(
                _offset(base, PRE_GRASP_OFFSET)))
            # The jaws open *after* the arm is clear of the body, not before:
            # the sim starts them closed, and wide-open jaws swinging past the
            # column on the way out is a self-collision the planner then has to
            # route around (or refuse). From the pre-grasp there is nothing to
            # hit.
            self._stage(result, 'open_jaws', lambda: self.set_jaw(OPEN_ANGLE))
            # ... and close them back down *before* the descent, so the jaw
            # travel that sweeps the fingertips ~5 cm along the approach axis
            # happens in free space rather than across the part (see
            # PRE_CLOSE_RAD).
            self._stage(result, 'pre_close',
                        lambda: self.set_jaw(PRE_CLOSE_RAD))
            # The grasp goal is *servoed*, not commanded once: the pads are
            # driven onto the object's measured centre (see
            # :meth:`align_pads_to_object`). The goal it settles on is kept as
            # the audit trail; the lift/carry are anchored on the *measured*
            # pads instead (``measure_lift_origin`` below) because the servo's
            # goal can end up centimetres from what the arm achieved.
            base, result.alignment = self._stage(
                result, 'align', lambda: self.align_pads_to_object(base))
            # R5: the *measured* grip geometry -- where the pads will pinch and
            # which way their plates face. This is the point the fixture is
            # chosen from, and it is read here (after the arm has settled at the
            # align goal) rather than from the FK, which does not model the
            # sim's servo sag.
            result.grip_geometry = self._stage(
                result, 'measure_grip_geometry', self.grip_geometry)
            self._log('measured grip geometry (the fixture pose has to match '
                      'this): %s' % _describe(result.grip_geometry))
            self._stage(result, 'dwell', lambda: self._spin(DWELL_S))
            result.relative_after_close = self._stage(
                result, 'measure_after_close', self._measure_close)
            result.relative_pose_after_close = self.relative_pose_after_close
            result.object_pose_after_close = self.object_pose_after_close
            result.close = (self.contact_angle, self.contact_detected)
            # A close that never stalled closed on air: the pads met nothing and
            # every later "the part tracked the gripper" number would be about a
            # part lying on its support. Recorded as a verdict, not a stage, so
            # the run still produces the lift/carry evidence.
            self._record_close_verdicts(result)
            self._stage(result, 'settle', lambda: self._spin(PRE_LIFT_SETTLE_S))
            # The lift/carry offsets are measured from where the fingers
            # *actually are*, not from the alignment's returned goal point.
            # The alignment servo's goal can walk away from the achieved pads
            # (measured, resume-7: the goal hit the 0.04 m correction clamp
            # while the pads stayed put to within 6 mm), so an offset from it
            # asks the arm for a move that is not the one the grab needs --
            # measured: "lift 0.06 m" was really a 7.8 mm rise, and the part
            # never left its support. Anchoring on the measured pads makes the
            # +z ramp and the -x carry the physical motion the acceptance is
            # about.
            # The lift's origin is recorded for the audit trail; the legs then
            # re-measure, so no goal is accumulated from it (see LIFT_STEPS).
            lift_origin = self._stage(
                result, 'measure_lift_origin', self.pad_midpoint_world)
            #: Each leg is measured from where the pads *are*, not accumulated
            #: from one origin. Measured (issue #155, RULING M20 run): a 17 mm
            #: leg delivered 14 mm, so by the last leg the goal was 14 mm above
            #: the pads -- and the first carry leg then climbed those 14 mm in
            #: one go, which is 10 mm of extra rise that slid the part 34 mm out
            #: of the pinch. Anchoring each leg on the measured pads makes the
            #: commanded motion the physical motion: three 23 mm legs are 69 mm
            #: of lift, five 25 mm legs are 125 mm of carry, whatever the servos
            #: sagged on the way.
            # The lift and carry are walked in a few short legs, each a fresh
            # seeded plan from the pose the arm is actually holding. One long
            # goal cannot keep the pinch orientation: a single 60 mm lift asks
            # the 5-DOF arm for a translation the orientation hold cannot reach
            # in one local descent, the descent stalls just outside tolerance
            # (measured: 27.9 mm) and the node falls back to the global grid,
            # whose winner tilts the wrist 12 deg and wedges the part out. Short
            # legs keep every goal inside the local reach of the hold, so the
            # pads stay parallel for the whole lift (measured, resume-7).
            base, lift_origin = self._lift_with_slip_retries(
                result, lift_origin, base, flat_jaw_anchor=True,
                on_reclose=lambda: self._record_close_verdicts(result))
            self._carry_object_closed_loop(
                result, start_ref=start_pose_for_carry)
            # RULING M26 (b): post-carry settle 1.0 -> 0.0 (time under load).
            self._stage(result, 'settle', lambda: self._spin(0.0))
            result.relative_after_carry = self._stage(
                result, 'measure_after_carry', self._measure_carry)
            result.relative_pose_after_carry = self.relative_pose_after_carry
            result.object_pose_after_carry = self.object_pose_after_carry
            self._stage(result, 'trace_after_carry',
                        lambda: self._trace('after_carry'))
            self._record_grasp_checks(result)
        except SequenceError as exc:
            result.stages.append(('aborted', False, str(exc)))
        finally:
            try:
                self._stage(result, 'restore_scene',
                            self.restore_planning_scene)
                self._stage(result, 'clear_goal_constraints',
                            self.clear_goal_constraints)
            except SequenceError as exc:
                result.stages.append(('cleanup', False, str(exc)))
        return result

    def _carry_leg_once(self, result, index, goal, delta_x,
                        hold_ref_joints=None):
        """Execute one carry leg via ``_stage`` with clean local-IK-ceiling stop.

        On success records ``('carry_<index>', True, (obj_x, obj_y, obj_z,
        delta_x))`` in the audit trail and returns that 4-tuple of floats.

        When ``_move_preserving_grip`` fails because local 6D IK and bounded
        multi-start cannot find a branch-safe configuration within 2 cm
        (``cartesian_goal`` ``NO_IK_SOLUTION`` message), the arm has reached the
        local reach ceiling along the carry path (measured at ``shoulder_lift``
        near its 3.45 rad limit). That is a **carry distance ceiling**, not a
        dropped part or safety fault: retract only the just-recorded failed leg
        entry for this ``carry_<index>`` (never appending a fake ok leg and never
        leaving a spurious failed stage) and return ``None`` so the caller stops
        carry cleanly and proceeds to honest post-carry measurement and
        placement verdicts (never leaving jaws closed on an aborted carry!).
        A plan rejected with OMPL ``GOAL_STATE_INVALID`` (``error_code=-27``)
        is retried up to twice with a half ``-x`` step from the measured pads
        and no lateral bias, then raises if it still fails; all other non-IK
        errors (collision, controller failure, etc.) keep exact ``_stage``
        failure behaviour and raise ``SequenceError``.
        """
        name = 'carry_%d' % index

        def _action():
            attempt_goal = tuple(float(v) for v in goal)
            attempt_delta = float(delta_x)
            for attempt in range(3):
                try:
                    self._move_preserving_grip(
                        attempt_goal, velocity_scaling=LIFT_VELOCITY_SCALING,
                        acceleration_scaling=LIFT_ACCELERATION_SCALING,
                        hold_ref_joints=hold_ref_joints)
                    break
                except SequenceError as exc:
                    msg = str(exc)
                    # OMPL can reject a seeded local goal state as invalid even
                    # when the same target was valid a leg earlier (full-tier
                    # run 52859275360: carry_2 GOAL_STATE_INVALID, zero motion).
                    # Retrying the identical target generally reproduces it;
                    # take a half step from the measured current pads with no
                    # lateral bias, which changes the local basin toward the
                    # same direction and re-solves a fresh goal state.
                    if (('error_code=-27' not in msg
                         and 'GOAL_STATE_INVALID' not in msg)
                            or attempt == 2
                            or abs(attempt_delta) < 0.002):
                        raise
                    pads = self.pad_midpoint_world()
                    attempt_delta *= 0.5
                    attempt_goal = (float(pads[0]) + attempt_delta,
                                    float(pads[1]),
                                    float(attempt_goal[2]))
                    self._log(
                        '%s goal state invalid (%s); retrying with a half '
                        'step and no lateral bias' % (name, exc))
            after_pt = self.object_world_point()
            return (float(after_pt[0]), float(after_pt[1]),
                    float(after_pt[2]), float(delta_x))

        before_len = len(result.stages)
        try:
            return self._stage(result, name, _action)
        except SequenceError as exc:
            msg = str(exc)
            if (NO_IK_SOLUTION_MSG_FRAGMENT in msg
                    and len(result.stages) == before_len + 1
                    and result.stages[-1][0] == name
                    and not result.stages[-1][1]):
                result.stages.pop()
                durations = getattr(result, 'stage_durations', None)
                if isinstance(durations, dict) and name in durations:
                    # Keep duration record only if another stage shares name.
                    del durations[name]
                self._log('carry stopped cleanly at local IK ceiling after '
                          '%d stage(s): %s' % (before_len, msg))
                return None
            raise

    def _carry_object_closed_loop(self, result, start_ref=None):
        """Carry the held object -x by ``CARRY_TARGET_DX_M`` in measured legs.

        Each leg commands pads a bounded step (<= ``CARRY_LEG_STEP_M`` = 18 mm)
        toward the measured object's target x (``x0 - CARRY_TARGET_DX_M``), with
        a small lateral ``y_bias`` feedback on RELATIVE pad-to-object slip only
        (``slip_y = (obj_y - pad_y) - slip_ref_y``, gain ``CARRY_Y_BIAS_GAIN``,
        clamp ``±CARRY_Y_BIAS_MAX_M``). World-y arc of the arm as it moves -x
        moves object and pads together (``slip_y ≈ 0``) and is never fought —
        fighting it shears the part in the jaws (run 52607508359 drift 30.9 mm).

        Stops cleanly (never aborting the sequence on local reach ceiling) when:
        * measured 3D displacements from after-close AND sequence start reach
          ``CARRY_DISP_AIM_M`` / ``CARRY_START_DISP_AIM_M`` (6 mm above the
          unchanged 0.10 m acceptance floor — never over-push a satisfied carry
          into the -x wall pocket);
        * 3D displacement is already >= 0.10 m floor (and the start-ref aim is
          met when a start pose was supplied) AND either local IK hits its
          ceiling (``_carry_leg_once`` returns None) or a leg's -x progress
          falls below ``CARRY_SATURATION_PROGRESS_M`` (saturation, no grinding);
        * below the 0.10 m floor, local 6D IK ceiling persists after bounded
          ``CARRY_IK_CEILING_STALL_LEGS`` small pure ``-x`` retries
          (``CARRY_IK_RETRY_STEP_M``);
        * target xy neighbourhood reached with ``cur_disp >= 0.10 m`` and the
          start-ref aim met;
        * ``CARRY_STALL_LEGS`` consecutive legs with -x progress below
          ``CARRY_MIN_PROGRESS_M``;
        * drop-back guard sees object z fall below after-close rest + guard;
        * ``CARRY_MAX_LEGS`` legs executed.

        Returns ``[(index, (x, y, z)), ...]`` of measured post-leg object poses.
        """
        start_obj = tuple(float(v) for v in self.object_world_point())
        # Anchor the -x target on the earlier of the start-ref (fixture) x and
        # the measured carry-start x: a lift-slip retry can re-grasp the part
        # shifted +x, and anchoring only on the shifted pose would stop before
        # the fixture-referenced displacement aim is reachable.
        anchor_x = min(float(start_obj[0]),
                       float(start_ref[0]) if start_ref is not None
                       else float(start_obj[0]))
        target_x = anchor_x - CARRY_TARGET_DX_M
        target_y = float(start_obj[1])
        rest_z = (float(result.object_pose_after_close[0][2])
                  if result.object_pose_after_close is not None else None)
        ref_pt = (tuple(float(v) for v in result.object_pose_after_close[0])
                  if result.object_pose_after_close is not None else start_obj)
        start_ref_pt = (tuple(float(v) for v in start_ref)
                        if start_ref is not None else ref_pt)
        pad0 = self.pad_midpoint_world()
        pad0_y = float(pad0[1])
        hold_pad_z = float(pad0[2])
        slip_ref_y = float(start_obj[1]) - pad0_y
        history = []
        y_bias = 0.0
        stalls = 0
        ceiling_stalls = 0
        pure_x_retry = False
        leg_seq = 0
        obj = start_obj
        for index in range(CARRY_MAX_LEGS):
            if index:
                obj = tuple(float(v) for v in self.object_world_point())
            cur_disp = math.dist(obj, ref_pt)
            start_disp = math.dist(obj, start_ref_pt)
            if (cur_disp >= CARRY_DISP_AIM_M
                    and start_disp >= CARRY_START_DISP_AIM_M):
                self._log(
                    'carry displacement aim reached: after-close %.4f m '
                    '(aim %.3f), start-ref %.4f m (aim %.3f, floor unchanged)'
                    % (cur_disp, CARRY_DISP_AIM_M, start_disp,
                       CARRY_START_DISP_AIM_M))
                break
            if rest_z is not None and obj[2] < rest_z + CARRY_DROP_STOP_RISE_M:
                self._log(
                    'carry drop guard stop after %d leg(s): object z=%.4f < '
                    'rest+guard %.4f (part already back on support); object=%s'
                    % (index, obj[2], rest_z + CARRY_DROP_STOP_RISE_M,
                       tuple(round(v, 4) for v in obj)))
                break
            ex_rem = obj[0] - target_x  # > 0 while object still needs -x travel
            ey = target_y - obj[1]
            if (abs(ex_rem) <= CARRY_REACH_TOL_M and abs(ey) <= CARRY_REACH_TOL_M
                    and cur_disp >= MIN_PART_DISPLACEMENT_M
                    and (start_ref is None
                         or start_disp >= CARRY_START_DISP_AIM_M)):
                self._log('carry reached target neighbourhood after %d leg(s): '
                          'object at %s' % (index, tuple(round(v, 5) for v in obj)))
                break
            cur_p = self.pad_midpoint_world()
            delta_x = 0.0
            floor_met = (
                cur_disp >= MIN_PART_DISPLACEMENT_M
                and (start_ref is None
                     or start_disp >= MIN_PART_DISPLACEMENT_M))
            topup = floor_met and ex_rem > 0.0
            if pure_x_retry and ex_rem > 0.0:
                # Retry one local IK ceiling miss with a smaller pure -x step
                # (no lateral coupling) before declaring the carry ceiling.
                delta_x = -min(CARRY_IK_RETRY_STEP_M, max(0.004, ex_rem))
                goal = (float(cur_p[0]) + delta_x,
                        float(cur_p[1]), hold_pad_z)
            else:
                if topup:
                    delta_x = -min(
                        CARRY_TOPOFF_STEP_M, max(0.002, ex_rem))
                else:
                    delta_x = (-min(CARRY_LEG_STEP_M, max(0.004, ex_rem))
                               if ex_rem > 0.0
                               else min(CARRY_LEG_STEP_M,
                                        max(0.0, -ex_rem)))
                slip_y = (float(obj[1]) - float(cur_p[1])) - slip_ref_y
                y_bias = max(-CARRY_Y_BIAS_MAX_M,
                             min(CARRY_Y_BIAS_MAX_M,
                                 y_bias + CARRY_Y_BIAS_GAIN * slip_y))
                goal = (float(cur_p[0]) + delta_x,
                        float(cur_p[1]) + y_bias, hold_pad_z)
            frac = min(1.0, float(leg_seq + 1)
                       / float(CARRY_ANCHOR_YAW_RAMP_LEGS))
            leg_ref = yaw_rotated_anchor_joints(
                CARRY_ANCHOR_YAW_RAD * frac)
            staged = self._carry_leg_once(
                result, leg_seq, goal, delta_x,
                hold_ref_joints=leg_ref)
            if staged is None:
                if (cur_disp >= MIN_PART_DISPLACEMENT_M
                        and (start_ref is None
                             or start_disp >= CARRY_START_DISP_AIM_M)):
                    self._log(
                        'carry clean local IK ceiling at object x=%.5f with '
                        'displacement %.4f m already >= %.2f m floor and '
                        'start-ref %.4f m >= aim; stopping without wall grind'
                        % (float(obj[0]), cur_disp, MIN_PART_DISPLACEMENT_M,
                           start_disp))
                    break
                ceiling_stalls += 1
                if ceiling_stalls >= CARRY_IK_CEILING_STALL_LEGS:
                    self._log('carry clean local IK ceiling stop after %d '
                              'consecutive NO_IK legs at object x=%.5f' % (
                                  ceiling_stalls, float(obj[0])))
                    break
                self._log('carry leg hit local IK ceiling; retrying small '
                          'pure -x step before giving up (miss %d)'
                          % ceiling_stalls)
                pure_x_retry = True
                continue
            ceiling_stalls = 0
            pure_x_retry = False
            after = (float(staged[0]), float(staged[1]), float(staged[2]))
            history.append((leg_seq, after))
            leg_seq += 1
            leg_progress_x = float(obj[0]) - after[0]
            after_disp = math.dist(after, ref_pt)
            if (not topup
                    and after_disp >= MIN_PART_DISPLACEMENT_M
                    and leg_progress_x < CARRY_SATURATION_PROGRESS_M):
                self._log(
                    'carry -x saturation stop at disp %.4f m (>= %.2f floor), '
                    'last leg dx %.4f m' % (
                        after_disp, MIN_PART_DISPLACEMENT_M, leg_progress_x))
                break
            if leg_progress_x < CARRY_MIN_PROGRESS_M:
                stalls += 1
                if stalls >= CARRY_STALL_LEGS:
                    self._log('carry stall stop after %d leg(s): object x '
                              'progress %.4f m below %.4f m threshold'
                              % (leg_seq, leg_progress_x,
                                 CARRY_MIN_PROGRESS_M))
                    break
            else:
                stalls = 0
        return history

    def close_on_object(self, start_angle=None):
        """Close the jaws until they stall on the object, then press past it.

        A pinch is a *force*, not an angle. The walk below finds contact by
        stepping the command toward closed and watching the joint track it: when
        the joint **stops** tracking, the pads have met the part, and the lag
        *is* the force (``kp=100`` N*m/rad over a 0.0962 m lever, so 0.006 rad is
        ~6 N).

        Contact alone is not a grip, though -- it is the point where the normal
        force is still ~0, and friction is proportional to it. So the close then
        drives **past** contact toward the closed limit (:data:`CLOSE_OVERTRAVEL_RAD`,
        in :data:`CLOSE_OVERTRAVEL_RAMP` steps) and *holds* that standing error,
        which is what keeps the pads pressing on the part through lift and carry.
        The reaction on the arm is a couple (equal inward presses on opposite
        faces), not a net force.

        Both jaws are driven (the lower is a ``-1`` mimic), so the pinch is
        symmetric.

        If the standing remote tilts/escapes past the pads during the press
        ramp (:func:`_close_slipped_past_contact`), reopen to
        :data:`PRE_CLOSE_RAD`, wait for the jaws to clear, and make one clean
        walk-in + press at the same aligned pose. This is real contact retry,
        not a relaxed bound: every acceptance limit is unchanged.

        Returns ``(commanded, contact_angle, detected)``: the angle last
        commanded, the angle the jaw stalled at (``None`` when it never did,
        i.e. the pads closed on air).
        """
        angle_start = (self.jaw_angle() if start_angle is None
                       else float(start_angle))
        target = angle_start
        contact = None
        for attempt in (1, 2):
            angle = angle_start
            contact = None
            fine_mode = False
            for step, limit in ((CLOSE_COARSE_STEP_RAD, CLOSE_PRECONTACT_RAD),
                                (CLOSE_FINE_STEP_RAD, 0.0)):
                if contact is not None or angle >= limit:
                    continue
                fine_mode = (step == CLOSE_FINE_STEP_RAD)
                n_step = 0
                while angle < limit:
                    angle = min(limit, angle + step)
                    n_step += 1
                    self.set_jaw(angle, repeat_s=0.0 if fine_mode else 0.1)
                    self._spin(CLOSE_STEP_SETTLE_S)
                    actual = self.jaw_angle()
                    if (not fine_mode or n_step % 3 == 0
                            or angle - actual >= CLOSE_TRACK_ERROR_RAD):
                        self._close_step(angle, actual)
                    if angle - actual >= CLOSE_TRACK_ERROR_RAD:
                        contact = actual
                        break
            if contact is None:
                target = angle
            else:
                # Press *past* first contact: hold a standing position error
                # so the pads bear on the part with a sustained normal force.
                target = min(contact + CLOSE_OVERTRAVEL_RAD,
                             CLOSE_MAX_CLOSE_RAD)
                for fraction in CLOSE_OVERTRAVEL_RAMP:
                    press = contact + (target - contact) * fraction
                    self.set_jaw(press, repeat_s=0.0)
                    self._spin(CLOSE_STEP_SETTLE_S)
                    self._close_step(press, self.jaw_angle())
            self._spin(DWELL_S)
            held = self.jaw_angle()
            slipped = _close_slipped_past_contact(contact, held)
            self._log(
                'jaw close: try %d commanded %s, contact %s, held %.4f -> '
                '%.4f%s'
                % (attempt, round(angle, 4),
                   None if contact is None else round(contact, 4),
                   target, held, ' (slipped)' if slipped else ''))
            if not slipped or attempt == 2:
                break
            self._log('jaw close slipped past contact on try 1; reopening '
                      'and walking in once more')
            self.set_jaw(PRE_CLOSE_RAD, repeat_s=0.0)
            for _ in range(10):
                self._spin(CLOSE_STEP_SETTLE_S)
                if self.jaw_angle() <= PRE_CLOSE_RAD + 0.03:
                    break
            # Let the released remote settle upright/cool before re-closing.
            self._spin(DWELL_S)
            angle_start = float(self.jaw_angle())
        self._trace('close')
        return target, contact, contact is not None

    def _pad_lowest_corners(self):
        """Return ``[(centre_z, lowest_corner_z), ...]`` for the two pad boxes.

        The fingertip's clearance from the support pad is what decides whether a
        close grazes the table (see :data:`GRASP_HEIGHT_OFFSET`), and the pads'
        *centres* do not show it: the plate is 30 mm along the finger axis, so
        its lowest corner sits ~19 mm below the midpoint. Read from the sim's
        jaw bodies, with the pad box's own half-extents.
        """
        import numpy as np

        out = []
        for body, local in ((UPPER_JAW_BODY % self._side, PAD_UPPER_LOCAL),
                            (LOWER_JAW_BODY % self._side, PAD_LOWER_LOCAL)):
            position, quaternion = self._sim_body_pose(body)
            matrix = _quaternion_matrix(quaternion)
            centre = np.asarray(position, dtype=float) + matrix @ np.asarray(
                local, dtype=float)
            half = np.asarray(PAD_HALF_EXTENTS, dtype=float)
            low = min(
                centre[2] + (matrix @ (half * np.array([sx, sy, sz])))[2]
                for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1))
            out.append((float(centre[2]), float(low)))
        return out

    def _close_step(self, commanded, actual):
        """Log close-step jaw lag and pad/object offset with minimal queries.

        Close walk runs ~35 fine steps under growing load: keep diagnostics to
        3 GetBodyState reads (jaws once shared for ``pads`` + object) instead of
        6 duplicate body reads plus base per step so the close itself takes
        seconds less of stationary contact creep (#162).
        """
        try:
            upper = self._sim_body_pose(UPPER_JAW_BODY % self._side)
            lower = self._sim_body_pose(LOWER_JAW_BODY % self._side)
            object_point = self.object_world_point()
        except SequenceError as exc:
            self._log('close step cmd=%.4f jaw=%.4f unavailable (%s)'
                      % (commanded, actual, exc))
            return
        pads = pad_midpoint(upper, lower, 0.0)
        offset = tuple(float(object_point[i] - pads[i]) for i in range(3))
        self._log('close step cmd=%.4f jaw=%.4f lag=%.4f pads=%s obj-pads=%s'
                  % (commanded, actual, commanded - actual,
                     tuple(round(float(v), 4) for v in pads),
                     tuple(round(float(v), 4) for v in offset)))

    def _trace(self, label):
        """Log the sim's pads/object/base at one moment (diagnostics, R7).

        Acceptance 1/2 are read from the sim, so the mechanisms that break them
        -- the pads not straddling the part, the part sliding between the pads,
        the base being pushed by the grasp reaction -- have to be visible in the
        same channel. Each line is one ``GetBodyState`` snapshot, so a failing
        run carries its own evidence instead of a hypothesis. Also returns
        ``(obj_minus_pad_dx, dy, dz, jaw_rad, base_x, base_y, base_z, base_yaw_deg)``
        so stage detail carries the same numbers in failure audit tables.
        """
        try:
            jaw = self.jaw_angle()
            # Share one jaw snapshot (2 body queries) for midpoint and axis
            # instead of querying both jaws twice (was 4 queries + obj + base).
            geometry = self.grip_geometry(jaw_angle=jaw)
            pads = geometry.midpoint
            object_point = self.object_world_point()
            base = self.base_world_pose()
        except SequenceError as exc:
            self._log('trace %s unavailable (%s)' % (label, exc))
            return
        offset = tuple(float(object_point[i] - pads[i]) for i in range(3))
        self._log('trace %s: pads=%s object=%s obj-pads=%s base=%s yaw=%.2f '
                  'jaw=%.4f gap=%.4f jaw_axis=%s'
                  % (label,
                     tuple(round(float(v), 4) for v in pads),
                     tuple(round(float(v), 4) for v in object_point),
                     tuple(round(float(v), 4) for v in offset),
                     tuple(round(float(v), 4) for v in base[0]),
                     _yaw_deg(base[1]),
                     jaw, _jaw_gap(jaw),
                     tuple(round(float(v), 4) for v in geometry.jaw_axis)))
        summary = (round(float(offset[0]), 4), round(float(offset[1]), 4),
                   round(float(offset[2]), 4), round(float(jaw), 4),
                   round(float(base[0][0]), 4), round(float(base[0][1]), 4),
                   round(float(base[0][2]), 4),
                   round(float(_yaw_deg(base[1])), 2))
        return summary

    def _measure_close(self):
        """Close the jaws, let the pinch settle, then measure (steps 4-5).

        Split out of :meth:`grasp_and_carry` so the ordering constraint that
        matters is visible: the measurement happens *after* the dwell, so it
        records a settled grip rather than the close transient. The close
        itself holds the column (R8), and the measurement is taken from the
        **sim** (:meth:`relative_to_gripper`), because the
        ``world -> base_link`` TF is a static identity that does not follow the
        sim's free-jointed base.
        """
        _, contact, detected = self.close_on_object()
        self.contact_angle = contact
        self.contact_detected = detected
        self.object_pose_after_close = self.object_world_pose()
        matrix = _relative_matrix(
            self._sim_body_pose(GRIPPER_SIM_BODY % self._side),
            self.object_pose_after_close)
        self.relative_pose_after_close = matrix
        return _matrix_measure(matrix)

    def _measure_carry(self):
        """Measure the object's relative pose (and world pose) after the carry."""
        self.object_pose_after_carry = self.object_world_pose()
        matrix = _relative_matrix(
            self._sim_body_pose(GRIPPER_SIM_BODY % self._side),
            self.object_pose_after_carry)
        self.relative_pose_after_carry = matrix
        return _matrix_measure(matrix)

    def _record_grasp_checks(self, result):
        """Append the "the part actually came along" verdicts (R6/#155).

        This is the fix for the second measurement bug: ``grasp_and_carry``
        used to report ``success=True`` with every stage "ok" while the part
        never left its support, because every stage only asked whether a goal
        planned. The verdicts below are read from the sim and use the same
        numbers the acceptance does (:data:`MIN_PART_DISPLACEMENT_M`,
        :data:`MAX_TRACK_DRIFT_M`, :data:`MAX_TRACK_DRIFT_DEG`):

        * the part's **world** displacement across the carry (it has to travel
          with the pads, not stay behind),
        * that it went **up** as well as across (a part shoved along the table
          also moves),
        * the gripper-frame drift, which is what a slip looks like: R6's
          translation delta (the full relative-pose change, see
          :meth:`GraspResult.relative_delta`) and rotation delta (the part's
          rotation *in the eef frame*),
        * the part's own world rotation, logged as a diagnostic only.

        They are recorded after the run rather than raised, so a failing grasp
        still carries its full trace in the audit trail.
        """
        displacement = result.part_world_displacement()
        part_rotation = result.part_rotation_deg()
        drift = result.relative_delta()
        if (displacement is None or part_rotation is None or drift is None
                or result.object_pose_after_close is None
                or result.object_pose_after_carry is None):
            result.stages.append(
                ('part_followed', False,
                 'no after-carry measurement: the sequence did not reach it'))
            self._log('verdict part_followed: FAIL (no measurement)')
            return
        rise = (result.object_pose_after_carry[0][2]
                - result.object_pose_after_close[0][2])
        ok = bool(displacement >= MIN_PART_DISPLACEMENT_M
                  and rise >= MIN_PART_RISE_M
                  and drift[0] <= MAX_TRACK_DRIFT_M
                  and drift[1] <= MAX_TRACK_DRIFT_DEG)
        detail = ('displacement %.4f m (need >= %.2f), rise %.4f m (need >= '
                  '%.2f), eef-frame drift %.4f m (limit %.3f) / %.1f deg '
                  '(limit %.0f), part world rotation %.1f deg (diagnostic)'
                  % (displacement, MIN_PART_DISPLACEMENT_M, rise,
                     MIN_PART_RISE_M, drift[0], MAX_TRACK_DRIFT_M,
                     drift[1], MAX_TRACK_DRIFT_DEG, part_rotation))
        result.stages.append(('part_followed', ok, detail))
        self._log('verdict part_followed: %s (%s)'
                  % ('ok' if ok else 'FAIL', detail))

    def _verdict(self, result, name, action, acceptable):
        """Run a check and record ``(name, ok, detail)`` **without** aborting.

        :meth:`_stage` records every returned value as "ok"; that is how a
        close on air ended up as a successful sequence. A verdict is the
        opposite: its boolean is part of :attr:`GraspResult.success`, and a
        failure is logged loudly but does not stop the sequence -- the later
        stages are what produce the evidence explaining the failure.
        """
        try:
            value = action()
        except Exception as exc:  # noqa: BLE001 - reported as a verdict
            result.stages.append((name, False, str(exc)))
            self._log('verdict %s: FAIL (could not measure: %s)' % (name, exc))
            return None
        try:
            ok, detail = acceptable(value)
        except Exception as exc:  # noqa: BLE001 - a bad check must not crash
            result.stages.append(
                (name, False, 'verdict check failed: %s' % exc))
            self._log('verdict %s: FAIL (check failed: %s)' % (name, exc))
            return value
        result.stages.append((name, bool(ok), str(detail)))
        self._log('verdict %s: %s (%s)'
                  % (name, 'ok' if ok else 'FAIL', detail))
        return value

    def _stage(self, result, name, action):
        """Run one stage, recording ``(name, ok, detail)``, timing and value."""
        t0 = time.monotonic()
        try:
            value = action()
        except Exception as exc:  # noqa: BLE001 - reported, never swallowed
            durations = getattr(result, 'stage_durations', None)
            if isinstance(durations, dict):
                durations[name] = time.monotonic() - t0
            result.stages.append((name, False, str(exc)))
            self._log('stage %s FAILED: %s' % (name, exc))
            raise SequenceError('stage %r failed: %s' % (name, exc))
        durations = getattr(result, 'stage_durations', None)
        if isinstance(durations, dict):
            durations[name] = time.monotonic() - t0
        result.stages.append((name, True, _describe(value)))
        return value

    def record(self, result):
        """Attach the world poses this sequencer captured to ``result``."""
        result.object_pose_after_close = self.object_pose_after_close
        result.object_pose_after_carry = self.object_pose_after_carry
        return result


def stage_timing_summary(result):
    """Return compact ``stage=wall_seconds`` audit summary in stage order."""
    durations = getattr(result, 'stage_durations', None)
    if not isinstance(durations, dict) or not durations:
        return '(no stage timings recorded)'
    seen = []
    for name, _ok, _detail in getattr(result, 'stages', ()):
        if name in durations and name not in seen:
            seen.append(name)
    for name in durations:
        if name not in seen:
            seen.append(name)
    return ' '.join('%s=%.2fs' % (name, durations[name]) for name in seen)


def _offset(base, offset):
    """Return ``base`` (a 3-tuple) shifted by ``offset``."""
    return tuple(base[i] + offset[i] for i in range(3))


def carry_xy_step(current_xy, target_xy, max_step=CARRY_LEG_STEP_M,
                  tolerance=CARRY_REACH_TOL_M):
    """Return ``(dx, dy)`` for one measured carry leg toward ``target_xy``. Pure.

    Returns ``(0.0, 0.0)`` when already within ``tolerance`` of the target xy;
    otherwise one straight-line step of at most ``max_step`` toward it (never
    overshooting the target). Same math as ``pick_and_place.xy_step``, defined
    locally so ``grasp_sequence`` does not import ``pick_and_place`` (which
    imports this module).
    """
    dx = float(target_xy[0]) - float(current_xy[0])
    dy = float(target_xy[1]) - float(current_xy[1])
    norm = math.hypot(dx, dy)
    if norm <= float(tolerance):
        return (0.0, 0.0)
    scale = min(1.0, float(max_step) / norm)
    return (dx * scale, dy * scale)


def _describe(value):
    """Render a stage's return value compactly for the result record."""
    if isinstance(value, GripGeometry):
        return 'mid=%s jaw_axis=%s' % (
            repr(tuple(round(float(v), 5) for v in value.midpoint)),
            repr(tuple(round(float(v), 4) for v in value.jaw_axis)))
    if (isinstance(value, tuple) and len(value) == 2
            and isinstance(value[0], bool)):
        return 'bears=%s %s' % (value[0], value[1])
    if isinstance(value, tuple) and len(value) == 2 and isinstance(
            value[0], tuple):
        goal, history = value
        return 'goal=%s align=%s' % (
            repr(tuple(round(float(v), 5) for v in goal)), history)
    if isinstance(value, tuple) and len(value) == 3:
        return 'jaw=[%.4f, %.3f, %.3f]' % value
    if isinstance(value, tuple) and len(value) == 2 and not isinstance(
            value[0], tuple):
        return 'relative %.4f m / %.1f deg' % (float(value[0]), float(value[1]))
    if isinstance(value, tuple):
        return repr(tuple(round(float(v), 5) for v in value))
    return repr(value)


def _get_body_state_type():
    """Return the sim's ``GetBodyState`` service type (imported lazily)."""
    from mujoco_ros2_control.srv import GetBodyState
    return GetBodyState


def _get_body_state_request(body_name):
    """Return a ``GetBodyState`` request for ``body_name``."""
    request = _get_body_state_type().Request()
    request.body_name = body_name
    return request


class GraspSequencerNode(Node):
    """``std_msgs/String`` in, ``std_msgs/String`` out (R1).

    A thin entry point: it owns the node/executor the library needs and exposes
    the capability over a command topic, so PR-C can compose it without a new
    interface package.
    """

    def __init__(self):
        """Wire the command/status topics and the sequencer."""
        super().__init__('grasp_sequence')
        self._executor = None
        self._sequencer = None
        self._status_pub = self.create_publisher(String, '~/status', 10)
        self._command_sub = self.create_subscription(
            String, '~/command', self._on_command, 10)
        self.get_logger().info('grasp_sequence up; send a String on ~/command')

    def _spin(self, seconds):
        if self._executor is None:
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            remaining = max(1e-4, deadline - time.monotonic())
            self._executor.spin_once(timeout_sec=min(0.01, remaining))

    def _on_command(self, message):
        text = (message.data or '').strip().lower()
        if text not in ('grasp', 'grasp_and_carry'):
            self._publish('ignored command %r' % message.data)
            return
        if self._sequencer is None:
            self._sequencer = GraspSequencer(self, self._spin)
        self._publish('running')
        try:
            result = self._sequencer.grasp_and_carry()
        except Exception as exc:  # noqa: BLE001 - reported as status
            self._publish('failed: %s' % exc)
            return
        self._publish('done success=%s relative_after_close=%r '
                      'relative_after_carry=%r'
                      % (result.success, result.relative_after_close,
                         result.relative_after_carry))

    def _publish(self, text):
        message = String()
        message.data = text
        self._status_pub.publish(message)
        self.get_logger().info('status: %s' % text)


def main(args=None):
    """Entry point: spin the thin command/status node."""
    rclpy.init(args=args)
    node = GraspSequencerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
