# implementation.md — issue #155 (PR B: real-contact grasp)

Worktree `/home/sisyphus/worktrees/i155-real-contact-grasp`.
Branch `feat/i155-real-contact-grasp`, off `origin/main` `cca5e06`.
Implementer: OpenClaw subagent (`deepseek-flash`). Manager: Sisyphus worktree manager.

> **STATUS: BLOCKED — acceptance 1 and 2 are not reachable from the owned paths.**
> Everything in scope is implemented, committed and unit/e2e-exercised; the
> grasp-through-carry sequence aborts at the `grasp` stage because the **sim's
> jaw joints do not track a position command**, which (a) leaves the gripper
> unable to straddle the remote and (b) puts MoveIt's *start state* in
> self-collision so the planner refuses the approach. The fix belongs in
> `src/robot_description/` (and/or `robot_moveit_config`), both of which ruling
> R2/R9 keep closed. Escalation recorded in `status.md`; see §7 for the evidence.

---

## 1. What was built (all inside `src/robot_moveit/**` + `scripts/test_baseline.json`)

| Path | What |
|---|---|
| `robot_moveit/grasp_sequence.py` | **new** — the grasp-through-carry capability: `GraspSequencer` (library) + `GraspResult`, and `GraspSequencerNode` (thin `std_msgs/String` in/out entry point). |
| `robot_moveit/cartesian_goal.py` | new optional, backward-compatible **orientation constraints** on the FK search: `approach_axis`, `grasp_axis`, `axis_min_dot`, `prefer_orientation`; plus `max_velocity_scaling_factor` / `max_acceleration_scaling_factor` as parameters. |
| `robot_moveit/planning_scene_bridge.py` | new `excluded_object_ids` parameter (R3): planning-only exclusion of the held object. |
| `robot_moveit/world/remote_pick_world.json` | **new** — the world fixture (`robot_world`'s shipped seed + `remote_1` at the measured pick pose). |
| `setup.py`, `package.xml` | ship `world/*.json` as data; new `grasp_sequence` entry point; deps (`std_msgs`, `rcl_interfaces`, `mujoco_ros2_control` for the test). |
| `test/test_grasp_sequence.py` | **new** — the acceptance test against the real `moveit_execution.launch.py` stack. |
| `test/test_moveit_execution.py` | `_ExecutionStack` gained three overridable class hooks (`DOMAIN_BASE`, `WORLD_FILENAME`, `_write_world`) and `_bring_up_stack(domain_id, stack_cls=None)`, so the new suite reuses its DDS hygiene instead of copying it. No behaviour change for the existing suite. |
| `test/test_cartesian_goal.py` | unit tests for the new pure helpers. |

No new interface package (R1): the only graph additions are clients for two
*standard* services (`/cartesian_goal/set_parameters`,
`/planning_scene_bridge/set_parameters`) and the sim's `GetBodyState`.

## 2. The sequence (R5/R8) and why each step is what it is

`pre_grasp` → `open jaws` → `grasp` → `close` + dwell → `lift` → `carry`, with the
arm driven through `cartesian_goal` (MoveIt plan + `FollowJointTrajectory`) and
the jaws by a direct `std_msgs/Float64MultiArray` publish of
`[column_lift, left_gripper, right_gripper]` to
`/arm_gripper_position_controller/commands` (R8; `column_lift` and the left jaw
held). `column_lift` is read live from `/joint_states` rather than assumed.

Ordering details that were earned empirically:

* **The jaws open *after* the arm reaches the pre-grasp, not before.** The sim
  starts the jaws closed; commanding them open at the default pose is what the
  sequences' first attempt did, and the planner then had to route the arm out of
  the body with wide-open jaws. From the pre-grasp there is nothing to hit.
* **The grasped object is excluded from the planning scene for the grasp's
  duration** (R3) — via `planning_scene_bridge.excluded_object_ids`, set through
  the node's standard `/set_parameters` service; the sequence waits until
  `/get_planning_scene` actually stops listing it before planning, and clears the
  exclusion (waiting for it to come back) in a `finally` block. This is
  *exclusion*, not attachment: the object is never welded, never attached, and
  the world document's `held_by` is never written (§6).
* **`/get_planning_scene` must be asked for components.** `PlanningSceneComponents`
  defaults to `0`, and a request for no components returns an *empty* scene —
  which reads exactly like "the world has no objects". Verified: with the default
  mask the service answered a populated scene with an empty one.

## 3. The orientation problem, and the mechanism that solves it (R5)

`cartesian_goal` solves a **position-only** joint goal: for a given point it
returns whichever in-tolerance arm configuration the 14-per-joint FK grid reaches
first. Measured on the real model:

* at the verified pick pose the *unconstrained* search returns a **forward**
  approach (`approach·down ≈ 0.39`) — not a grasp — and
* for neighbouring targets along the same axis the winning `wrist_roll` **flips
  by ~180°** (jaw-separation axis `+y` → `−y`), so an object carried between them
  would be spun in the jaws.

Three optional parameters (all default to "disabled", so PR2's behaviour is
unchanged) make the search deterministic and correct:

| Parameter | Meaning |
|---|---|
| `approach_axis` | base-frame direction the goal link's local `+x` (the direction the jaws point) must have — signed, so pointing *up* is not a top-down approach. |
| `grasp_axis` | base-frame direction the jaw-separation axis (local `+z`) must have — compared by absolute value (the gripper is symmetric). |
| `axis_min_dot` | cosine floor for both (default 0.9; the sequence uses 0.95 ≈ 18°). |
| `prefer_orientation` | when set, the search walks the **whole** grid and picks the in-tolerance candidate whose orientation is closest to this quaternion, instead of the first-landed one. This is what keeps every stage in one wrist-roll family. |

`_bounds`/FK/selection details are in the module docstring; the pure helpers
(`_as_axis`, `_axes_match`, `_matrix_to_quaternion`, `_orientation_error`) have
unit tests.

The parameters are declared **by type** (`Parameter.Type.DOUBLE_ARRAY`), not with
an empty-list default: rclpy infers `BYTE_ARRAY` from `[]` and then *refuses* the
`DOUBLE_ARRAY` a caller sets (verified error: `Wrong parameter type, expected
'Type.BYTE_ARRAY' got 'Type.DOUBLE_ARRAY'`). A type-only declaration leaves the
value unset, and rclpy answers `get_parameter` with
`ParameterUninitializedException` — translated to "disabled" by
`_parameter_or_none` so an unset switch can never fail a goal.

## 4. The measured geometry (all from the real model, not tuned blind)

Chosen grasp configuration — the FK grid candidate for the constrained search at
`GRASP_TARGET`, taken from a full 14^5 = 537,824-candidate sweep of the real
`right_arm` bounds (the grid `cartesian_goal` itself searches, and the largest
its candidate budget covers completely):

| Quantity | Value |
|---|---|
| grasp joint vector | `[0.15, 1.2946, 2.3062, -1.1571, -0.2244]` |
| `gripper_base_link` target | `(0.26636, -0.21343, 0.8118)` |
| approach axis | `(0.1066, -0.2412, -0.9646)` → 15.3° off vertical |
| jaw-separation axis | `(0.1776, 0.9592, -0.2202)` |
| `prefer_orientation` (x y z w) | `(-0.542888, 0.561565, 0.362414, 0.508501)` |
| fixture `remote_1` centre | `(0.25321, -0.22020, 0.66358)` |
| fixture yaw | `-0.183101 rad` (−10.491°) — aligns the remote's 0.05 m axis with the jaw axis |
| derived support pad top | `0.65358` (the sim derives it from the object's own pose; no constant) |

Chain feasibility, with `axis_min_dot = 0.95`, `goal_tolerance_m = 0.02` and the
chain's orientation preference (the numbers the sequence's offsets were chosen
from; "error" is the achieved orientation vs the grasp configuration):

| Stage | Offset from `GRASP_TARGET` | feasible | orientation error |
|---|---|---|---|
| pre-grasp | `+0.12 z` | yes | 2.5° |
| grasp | — | yes | 0.0° |
| lift | `+0.06 z` | yes | ~0.2° |
| carry | `-0.12 x, +0.06 z` | yes | 1.5° |
| carry (rejected) | `-0.12 x, +0.12 z` | yes | 16.0° |
| carry (rejected) | `±0.12 y, +0.06 z` | **no config** | — |

The chosen carry moves the object **0.135 m** from where it was picked, comfortably
past acceptance 2's 0.10 m, while holding the wrist family to 1.5°.

## 5. The acceptance test

`test/test_grasp_sequence.py` subclasses `test_moveit_execution.py`'s
`_ExecutionStack` (per-run pid-derived domain — this suite uses base **140** so it
cannot collide with the execution suite's 120 band — orphan reap, `/dev/shm`
sweep, fresh-domain retry, readiness ladder), launches the real
`moveit_execution.launch.py` with the fixture as `world_state_path`, runs the
sequence **once** and asserts on the record:

1. the fixture reaches MoveIt (the object is a collision object in the scene);
2. the sim's `GetBodyState` service is up (R7's observation channel —
   `/mujoco_get_body_state` confirmed at runtime, body name = the object id);
3. **acceptance 1+2** — every stage completed, the object's pose in
   `right_gripper_base_link` drifts ≤ 0.015 m / 15° across lift+carry, its world
   displacement ≥ 0.10 m, and it is still well above the surface it rested on
   (so "held" cannot be satisfied by leaving it behind);
4. **acceptance 3** — the derived MJCF has **no `<equality>`**, the `remote_1`
   body is **free-jointed**, and the live world document's `held_by` is still
   `None` after the run (read off artifacts the run produced, not asserted);
5. the exclusion is temporary — the object is mirrored into the scene again
   afterwards.

Tests 1, 2, 4 and 5 **pass**. Test 3 fails, for the reason in §7.

`scripts/test_baseline.json` is deliberately **left at `robot_moveit: 20`**. The
ratchet only moves on an otherwise-green run (`scripts/check_test_integrity.py`),
and this suite cannot be green while §7 stands; the count only ever has to be a
*floor*, and the suite now produces more than it (13 + 5 + 2 + 3 + 5 = 28
non-linter tests), so nothing fails on the count. Once §7 is resolved and the
run is green, `pixi run test` will raise the floor itself.

Fixture caveat: the pick pose sits at `y = −0.220`, i.e. **inside** the
`|y| ≤ 0.30` navigation corridor band the #152 seed fix keeps clear. The
`moveit_execution` stack runs with `nav:=false` by default (this PR never moves
the base), so nothing here is affected — but a caller that runs *this fixture*
with `nav:=true` would find the remote's support pad in the drive corridor.
Keeping the remote out of the corridor is impossible at this arm's verified
top-down reachable set (all of it lies in `y ∈ [−0.25, −0.10]`).

## 6. Acceptance-2 maxima

**Not measured.** The sequence aborts at `grasp`, so no post-close or post-carry
relative pose exists to report. The design target (from the offline chain
analysis) is ≤ 1.5° of wrist drift, i.e. well inside R6's 15° / 15 mm, but that
is an analysis, not a measurement, and is labelled as such.

## 7. BLOCKER — the sim's jaw joints do not track a position command

All of the following is **VERIFIED by execution** on this worktree, with the
commands used given.

**(a) The jaws do not follow the jaw position command.** Publishing
`[column_lift, 0.0, -1.5]` to `/arm_gripper_position_controller/commands` leaves
the *physical* right jaw essentially closed: the relative angle between
`right_gripper_upper_jaw_link` and `right_gripper_lower_jaw_link` (read from the
sim's `GetBodyState` body orientations) went from **0.9°** before the command to
**11.7°** after it, and stayed there. The commanded opening (fully open = 1.5 rad =
172° of jaw separation) never happens. `column_lift` — the *other* value in the
same message, through the same controller — does track (−0.0005 commanded,
≈0 reported), so the publish path and the controller are working; only the jaw
joints are not.

**(b) The jaw joints are not even held near a value.** In two runs, with no
command issued at all, `/joint_states` reported `left_gripper` at **+0.42 rad**
and **−0.13 rad** — outside the URDF's `[-1.5, 0]` range — with the mirror at
−0.50 rather than the mimic's `−1 × driven`. In a third run, after commanding
−1.5 the jaw transiently read ≈ −1.5 and then jumped to ≈ +0.42 and **stayed
there for every subsequent command** (including −0.5 and 0.0): the jaws cross and
jam about 0.42 rad past closed.

**(c) MoveIt therefore refuses to plan.** With the jaws in that state, the
planner's `CheckStartStateCollision` adapter aborts with
`6 contact(s) detected : base_chassis_link - column_top, column_rail_link -
head_camera_link, left_gripper_lower_jaw_link - left_gripper_upper_tip_link,
left_gripper_lower_tip_link - left_gripper_upper_jaw_link,
right_gripper_lower_jaw_link - right_gripper_upper_tip_link,
right_gripper_lower_tip_link - right_gripper_upper_jaw_link`,
and the goal comes back as `COLLISION` (`status=2`, `error_code=-10`). Note the
*previous* stage in the same run succeeded (`pre_grasp` executed, `SUCCEEDED`):
the start state is only in collision **once the jaw command has been sent**.

**(d) This is not caused by this PR's changes — the MoveIt execution path is
already broken on this worktree.** `pytest test/test_moveit_execution.py` on the
unmodified robot code path fails
`test_execution_stack_moves_arm_along_a_trajectory` with the *same*
start-state self-collision (left arm, jaws untouched by that test, 6 contacts
including both grippers' cross-jaw pairs). The two modules this PR edits are
inert for that test: the new `cartesian_goal` parameters default to disabled and
the bridge's new parameter defaults to "exclude nothing". The colliding pairs are
properties of the robot model and the sim's joint state, not of `robot_moveit`.

**Where the fix lives (all outside #155's owned paths).** The jaw actuation chain
is `src/robot_description/` (MJCF `overlay.xml`'s `<position kp="100">` jaw
actuators with no `kv`/`dampratio`, and `<joint range=…>` that is not enforced at
runtime, plus the dfki-ric `<mimic>` handling) and `src/robot_bringup/params/
controllers.yaml`; the pairs MoveIt reports but the SRDF does not disable
(`base_chassis_link–column_top`, `column_rail_link–head_camera_link`, and the
cross-jaw pairs) live in `robot_moveit_config/config/sisyphus.srdf`. R2 keeps
`robot_description`/`robot_bringup` closed and R9 keeps `robot_moveit_config`
closed, and the issue body forbids touching `robot_description` outright.

**Consequence for the acceptance criteria.** Acceptance 1 and 2 — "the jaws close
around the remote and friction holds it" — cannot be achieved while the jaws
cannot be opened or held at a commanded angle. This is R2's documented escalation
case ("if friction retention is still unreachable after reasonable tuning … do NOT
silently retreat to attach-on-close and do NOT silently edit out-of-scope
files"), and no in-scope lever remains: R2's four levers (close target angle,
dwell, hold column, MoveIt vel/accel) all presuppose a jaw servo that holds a
commanded angle, and it does not.

## 8. Deliberate deviation from #149 R3 (R1)

#149 R3 wanted a public `pick_and_place` **action**, which requires adding a
`.action` to `robot_moveit_ros_interfaces` — a package #155 does not own. R1
records the deviation: PR-B ships the capability as an in-package library
(`GraspSequencer.grasp_and_carry()`) plus a thin `std_msgs`-only node, and the
public action + brain wiring are PR-C's. This is the deviation the manager posts
as a follow-up on the issue.

## 9. Notes for the red-team

* The **ruling** worth attacking first is R2's premise: it assumes the jaws are
  position-commanded at `kp=100` and will hold a commanded angle. §7 shows they
  do not — on this sim, for reasons outside the PR's paths.
* The second: R5's "top-down approach" is satisfied only to ~15° (the arm cannot
  do better at a reachable top-down point — 620 of 537,824 grid candidates meet
  `approach ≥ 0.97` at all, and none meet `approach ≥ 0.99`), so the pads meet the
  remote's faces at a ~13° wedge.
* `test_grasp_sequence.py::test_grasp_holds_through_lift_and_carry` is expected to
  FAIL until §7 is resolved. It is deliberately not weakened.
