# context.md — issue #155 (PR B: real-contact grasp)

Context-explorer map for `feat/i155-real-contact-grasp` @ `origin/main` `cca5e06`.
Read-only exploration; every claim is labelled **VERIFIED** (ran it / read the installed
artifact; command given) or **INFERRED** (read source, not executed).

Companion: `docs/features/i155-real-contact-grasp/status.md` (manager). This file is the
map for the implementer.

---

## 0. Acceptance / scope (from issue #155)

Deliver the **grasp itself** on the classical track: jaws physically close on the `remote`,
**friction** holds it through **lift + carry**, **no attach-on-close** (R4).

1. Close on the `remote` at its known pose; not dropped through lift+carry — friction, not an
   equality constraint.
2. Object pose tracks the gripper during carry (relative pose within a stated tolerance).
3. No attach-on-close anywhere in the grasp path — **evidence, not assertion**.
4. `pixi run test` green (excluding documented pre-existing/env failures); docs-clean CI green.

**Owned:** `src/robot_moveit/` + `scripts/test_baseline.json`.
**Do NOT touch:** `src/robot_backends/`, `src/robot_mcp/`, `src/robot_world/`,
`src/robot_description/`.

---

## 1. `robot_moveit` current state

Package `src/robot_moveit/` (ament_python; entry points in `setup.py:28-33`).

**Nodes** (all ROS 2, rclpy):

| Node | File | Exposes |
|---|---|---|
| `cartesian_goal` | `robot_moveit/cartesian_goal.py` | srv `~/cartesian_goal` → **`/cartesian_goal/cartesian_goal`** |
| `planning_scene_bridge` | `robot_moveit/planning_scene_bridge.py` | polls world svc, `APPLY_PLANNING_SCENE` |
| (pure helpers) | `world_to_scene.py`, `scene_geometry.py` | no graph |

**The aim service and its exact shape** — `src/robot_moveit_ros_interfaces/srv/CartesianGoal.srv`
(VERIFIED, read whole file): request `string object_id`, `geometry_msgs/Pose target_pose`,
`bool use_target_pose`, `string arm` ('left'|'right'); response `bool success`,
`int32 error_code`, `uint8 status`, `string message`. Status enum:
`cartesian_goal.py:147-150` → 0=SUCCESS, 1=OUT_OF_REACH, 2=COLLISION, 3=FAILURE.

- The node resolves `object_id` through the **world service** (`/world_query/get_world`,
  default param `world_service`, `cartesian_goal.py:341`) and TF `world → base_link`
  (line ~166-190). `object_id` resolves via `world_to_scene.scene_objects_from_world_json`
  (`cartesian_goal.py:_object_pose`), **not** a hard-coded offset — "the skill layer owns
  grasp offsets".
- **Planning is a joint-space goal, not a 6-DOF pose.** The SO-101 is 5-DOF; the node does a
  bounded **FK sweep** (`_joint_goal_for_position`, grid 14/joint, cap 550000) and hands MoveIt
  `set_goal_state(robot_state=...)`. It does **not** honour orientation — the goal is
  position-only to `goal_tolerance_m=0.02`. (Module docstring lines ~60-96 documents this
  empirically.)
- **Envelope pre-check** `is_out_of_reach` (`cartesian_goal.py:234`): Euclidean distance from
  the arm's `<side>_shoulder_link` TF origin (read live, so it tracks the prismatic column) to
  the target, radius `reach_radius` default **0.85** (`:340`). Out → `OUT_OF_REACH` before planning.
- **Collision handling:** a goal that lands in collision returns `COLLISION`
  (`_goal_collision_reason`). So `cartesian_goal` will **refuse** a goal that puts the gripper
  *inside* the remote's collision body. See §6/OQ3.
- **Execution:** `moveit.execute(trajectory, [])` via msscm; `max_velocity_scaling_factor=0.5`,
  `max_acceleration_scaling_factor=0.5` (`_plan_request_parameters`, `:1005-1006`) — the in-scope
  dynamics knob (R12(c)).

**Launch files:**
- `launch/planning_scene_bridge.launch.py` — world svc + headless `move_group` + bridge + static
  `world→base_link`. No controllers, no sim.
- `launch/moveit_execution.launch.py` — the composed execution stack: includes
  `robot_bringup/mujoco.launch.py` (**sim + controllers**), `move_group` with
  `moveit_controllers.yaml`, the bridge, and `cartesian_goal`. Args: `use_sim_time` (default
  true), `nav` (default **false**), **`world_state_path`** (default `~/.ros/sisyphus_world.json`).
  `world_state_path` is forwarded to `mujoco.launch.py` (`:208-216`). This is how a `robot_moveit`
  fixture reaches both the world service and the sim — **no second world API**.

**Tests** (`src/robot_moveit/test/`, baseline `robot_moveit=20`):
- `test_cartesian_goal.py` (10) — pure: `is_out_of_reach`, `classify_plan_failure`, `apply_transform`.
- `test_world_to_scene.py` (5) — pure world→descriptors.
- `test_planning_scene_bridge_e2e.py` (2) — launches 3-node stack on **fixed domain 119**; polls
  `/get_planning_scene`.
- `test_moveit_execution.py` (3) — full execution stack, **per-run PID-derived domain** (base 120,
  span 16). See §5.
  Counts VERIFIED: `grep -c '^def test'`.

---

## 2. dfki-ric control stack — how the arm and jaws are commanded

**Config:** `src/robot_bringup/params/controllers.yaml` (VERIFIED, read whole file). Embedded CM at
`/controller_manager` (dfki-ric). Controllers:

| Name | Type | Joints |
|---|---|---|
| `joint_state_broadcaster` | JointStateBroadcaster | 18 |
| `left_arm_controller` | `joint_trajectory_controller/JointTrajectoryController` | `left_shoulder_pan/lift, elbow_flex, wrist_flex, wrist_roll` |
| `right_arm_controller` | JTC (mirror) | `right_*` same 5 |
| `arm_gripper_position_controller` | `position_controllers/JointGroupPositionController` | **`column_lift`, `left_gripper`, `right_gripper`** (in this order) |
| `base_velocity_controller` | JointGroupVelocityController | 3 wheels |

- **ARM = `control_msgs/action/FollowJointTrajectory`.** `src/robot_moveit_config/config/
  moveit_controllers.yaml:38-64`: msscm `type: FollowJointTrajectory`, `action_ns:
  follow_joint_trajectory` → resolved actions `/left_arm_controller/follow_joint_trajectory` and
  `/right_arm_controller/follow_joint_trajectory` (`default: true` per side; joint sets disjoint).
- **JAWS + column = direct topic publish.** `stdlib` `std_msgs/Float64MultiArray` of **3 floats**
  `[column_lift, left_gripper, right_gripper]` to the group-position controller's command topic.
  **Topic name VERIFIED** (not guessed) two ways: (a) `forward_command_controller` base supplies
  `~/commands` — command run:
  `strings .pixi/envs/default/lib/libforward_command_controller.so | grep -x "~/commands"` →
  `~/commands`; (b) repo docs (`mujoco.launch.py:31-34`, `controllers.yaml:19-26`) state
  `/arm_gripper_position_controller/commands`. So the topic is
  **`/arm_gripper_position_controller/commands`**.
- **No `GripperCommand` action, no gripper planning group** in the ROS path (R10 of #149).
- **Gripper-mirror joints are mimics driven by the hardware interface**, in no controller
  (`controllers.yaml:32-33`; `ros2_control.xacro:140-145`; `overlay.xml` header: equality mimics
  gone, dfki-ric writes the mirror actuator itself).
- **Sim node = `mujoco_ros2_control`, no namespace** (`mujoco.launch.py:276-308`). It exposes, on
  relative names → **`/mujoco_get_body_state`, `/mujoco_set_body_pose`, `/mujoco_step_simulation`,
  `/mujoco_play_pause`, `/mujoco_reset`** (`src/mujoco_ros2_control/.../mujoco_ros2_control_plugin.cpp:79-98`,
  VERIFIED by reading source). `GetBodyState` returns the named body's pose **in the world frame**
  (`xpos/xquat`, callback `:695-726`) — **the observation channel for acceptance 2** (read the
  `remote` body's actual sim pose through carry). Exact runtime service namespace to confirm with
  one probe (`ros2 service list`); the node has no namespace per the launch comment.

---

## 3. Getting the `remote` into the sim

**The seed has no `remote`.** VERIFIED: `python3 -c` over
`src/robot_world/robot_world/default_world.json` → objects are `mug_1, plate_1, bowl_1, counter_1,
book_1, cup_1, sofa_1` (no `remote`). `robot_world` is out of scope, so the seed stays frozen.

**But `robot_moveit` can ship its own world-state file and pass it as `world_state_path`**
(manager hypothesis — **confirmed** here):

- `moveit_execution.launch.py` forwards `world_state_path` to `mujoco.launch.py` (`:208-216`),
  which (a) forwards it to `world.launch.py` (world service, `:358-364`) and (b) reads it to
  materialize the **collidable sim MJCF** (`_world_bodies_xml`, `:127-167`, gated on
  `world_objects` default **true**, `:331-342`). One file drives both.
- `moveit_execution` **does not forward `world_seed_path`**; the world node seeds a *missing* live
  file from the shipped seed (`world_query_node.py:161-186`). So the fixture must be passed as
  `world_state_path` (a live file), exactly as `test_moveit_execution.py` already does.

**World-state schema** (`src/robot_world/robot_world/document.py`):
top-level `world_schema_version` (int), `start_location` (str), `start_column_height`,
`locations` (name→pose), `objects` (list). Each object (`WorldObject.from_dict`, `:151-172`;
required = `('object_id','label','pose')`, optional = `('graspable','held_by')`):
```
{ "object_id": "remote_1", "label": "remote",
  "pose": {"position": {"x":..,"y":..,"z":..}, "orientation": {"x":..,"y":..,"z":..,"w":..}},
  "graspable": true, "held_by": null }
```
Serialise with robot_world's own `document_text()` so the format is byte-identical to what the
service reads/writes (pattern: `test_moveit_execution.py:_seed_live_world`, `:379-413`).

**Geometry + support surface, derived at materialization:**
- Object geom: `robot_description/robot_description/world_bodies.py`; `'remote'` →
  `PhysicalGeom(BOX,(0.09,0.025,0.01),0.15)` at `:212` (**MuJoCo half-extents**: 0.18×0.05×0.02 m,
  0.15 kg). Mirrors the planner table `robot_moveit/scene_geometry.py:70` → `(BOX,(0.18,0.05,0.02))`
  (full extents). They agree — sim and planner see the same size.
- Object friction: emitted explicitly from `geom.friction` = `DEFAULT_FRICTION (1.0,0.005,0.0001)`
  (`world_bodies.py:119`, `_object_body_xml`). `remote` has **no per-label friction override**.
- **Support pad is derived one-per-graspable-object**: top = `pose.z − vertical_half_extent`
  (BOX → z half-size), centred at the object's `(x,y)`, half-extent = footprint + margin
  (`derived_support_surfaces`, `:314-355`). So a `remote` placed at `(0.22,−0.15,0.62)` gets a pad
  with top ≈ **0.61 m** under it — no constant to hand-tune.
- A `graspable:true` object is a **free-jointed** collidable body (`<freejoint>` + inertia + geom,
  no gravcomp); `graspable:false` → static (`_object_body_xml`).
- **No `<equality>` is emitted anywhere in this path** (world_bodies emits only body/inertial/geom/
  freejoint; `overlay.xml` states the two gripper equality mimics were removed). ⇒ the ROS sim has
  **no attach mechanism at all** — reinforced by §6; acceptance 3 evidence is available by grep of
  the derived MJCF plus the `held_by` field never being written in this path.

**Where to put the fixture (in-scope options):** build it in Python at test time (like
`_seed_live_world`) and/or add a JSON under `robot_moveit/` shipped via `setup.py data_files`
(currently only `launch/*` is shipped, `setup.py:12-17`). Both are inside `src/robot_moveit/`.

---

## 4. Reachability / pick pose

- `cartesian_goal`'s pre-check is a **sphere** around `<side>_shoulder_link`, radius `reach_radius`
  = 0.85 m (`:340`), not a workspace box. It only rejects gross out-of-reach; the **FK sweep**
  decides real reachability (residual ≤ 0.02 m), and a failed sweep returns `NO_IK_SOLUTION`
  (`FAILURE`).
- SO-101 tip volume in `base_link` (VERIFIED in-repo, `test_moveit_execution.py:114-126`):
  x∈[−0.23,0.38], y∈[−0.16,0.52], z∈[0.58,1.13]; neutral tip `(0.383,0.18,0.791)`.
- **i149 verified a top-down grasp at z≈0.9 within 0.6 m is kinematically INFEASIBLE** (FK sweep,
  21 samples/joint). Feasible **top-down** pick found at **`(0.22, −0.15, 0.62)`** (residual 1.2 cm;
  q≈[−0.8,−0.015,0.99,0.17,−0.90]; approach axis z=−0.9+; ≈0.27 m from base). Mirrored hand-off
  proposed `(0.22, +0.05, 0.62)`.
  Source: `/home/sisyphus/worktrees/i149-pick-and-place/docs/features/i149-pick-and-place/status.md`
  (another worktree; **read-only reference**). The i149 branch is dead — only the FK numbers carry.
- ⚠ These are **i149's** numbers, derived on the same 5-DOF arm but before PR-A's world. The
  implementer must **re-verify the chosen pick pose against the real stack** (do not copy blind).

---

## 5. Test / provisioning conventions

- **Domain hygiene (R6):** `test_moveit_execution.py` — per-run domain
  `base 120 + (pid % 16)` (`_unique_domain_id`, `:185-199`), fresh-domain retry
  (`_next_retry_domain_id`, up to 3 bringups), launch as a subprocess in its own process group,
  `killpg` teardown, **orphan reap** (scan `/proc` for cmdlines naming *this worktree's*
  `install/` + `.pixi/envs/default/lib`, `:227-303`), **`/dev/shm` sweep** (fastrtps_* unheld,
  liveness-guarded via `fuser`, `:306-363`). Note `test_planning_scene_bridge_e2e.py` uses a
  **fixed** domain 119 (lightweight stack) — different pattern, don't conflate.
- Readiness = service up **+** `cartesian_goal`'s `ready` param true (backend built ~45 s) **+**
  `/joint_states` flowing **+** full `world→base_link` TF chain (`wait_for_ready`,
  `wait_for_tf_chain`). Do the same for the grasp test.
- **Ratchets:** `scripts/test_baseline.json` records per-package non-linter test counts;
  `scripts/check_test_integrity.py` (run by `pixi run test`) **raises** the floor automatically when
  a package grows, and **fails** if a package produces fewer tests than its floor unless
  `ALLOW_TEST_DECREASE=1`. `robot_moveit` floor is **20** — a new test must keep ≥20 and the
  committed baseline must be bumped up when the suite grows. `_workspace_tooling` = 196.
- `pixi run test` `depends-on` `check-provisioning` + `ensure-mujoco-ignore` (`pixi.toml:131,137`).
  `check_provisioning.py` hard-fails if the project-local OpenClaw CLI is missing
  (`node/node_modules/.bin/openclaw`) → the six **`robot_brain`** failures the issue excludes as an
  environmental failure. The other excluded failure is `mujoco_ros2_control` provisioning
  (source-built vendored stack; manager verified it builds + the sim smoke passes).
- **docs-clean CI** (`.github/workflows/guards.yml:12-20`): `git ls-files 'docs/features/*'` must
  be empty **at merge** — leave `docs/features/i155-real-contact-grasp/` in place; Sisyphus deletes
  it at merge (expected red until then). This is the **only** thing GitHub CI enforces (no
  pixi/RoboStack env in CI); the real test gate is the laptop `test-runner`.
- ENV GOTCHA: run shell probes via `/home/sisyphus/.pixi/bin/pixi run bash -c '<cmd>'`, **not**
  `bash -lc` (login shell wipes `CONDA_PREFIX` → `libcontroller_manager.so` not found).

---

## 6. Gripper geometry, friction, and the R12 tuning surfaces — **scope escalation**

**Gripper model** (READ ONLY; no meshes loaded):
- One **driven** revolute jaw `<side>_gripper` (axis **+y**, limits **−1.5 → 0 rad**, effort 3.0,
  velocity 3.5) + one **mimic** jaw `<side>_gripper_mirror` (`multiplier="-1"`):
  `src/robot_description/urdf/gripper.xacro:117-124,197-237`. q=0 fully closed (tips meet), q=−1.5
  fully open. Jaw lever/pad ≈ wrist-local `(0.0962, 0, ∓0.045)`, closed tip gap ≈ 0.01 m, open gap
  ≈ 0.19 m (from i149 status.md, previously FK-verified; **mark as i149-measured, re-verify**).
- Fingertip links are **box collisions** parameterized by the macro
  (`gripper.xacro:132-145`, `tip_x/y/z`), but the jaw bodies' collision geoms are **meshes**
  (`Fixed_Jaw.stl`, `Moving_Jaw.stl` — `gripper.xacro:179-186,212-215`). **Do not cat meshes.**

**Where the physical grasp knobs actually live** — this is the load-bearing finding:

| R12 surface | Where it lives | In scope for #155? |
|---|---|---|
| (a) gripper kp/damping in `controllers.yaml` | **Does not exist** there. `arm_gripper_position_controller` is a *forward position* controller with **no PID/gains** (`controllers.yaml:49-50,87-93`). The gains are MuJoCo `<position ... kp="100">` actuators: `src/robot_description/mjcf/overlay.xml:89-92`. | ❌ **robot_description — out of scope** |
| (b) gripper geom friction / contact (`<default friction="1.0 0.4 0.02">`, `overlay.xml:54-56`) + the object's own explicit friction (`world_bodies.py:119`) | `src/robot_description/` | ❌ **out of scope** (seed freeze #152) |
| (c) lift/carry velocity + accel ramp | `cartesian_goal._plan_request_parameters` (`:1005-1006`) — **in `src/robot_moveit/`** ✔; also `robot_moveit_config/config/joint_limits.yaml` and `ompl_planning.yaml` (**robot_moveit_config = NOT owned**) | ✔ (in-node scaling only) |

**⇒ Escalation for the manager.** The two surfaces R12(a)/(b) nominate are (a) non-existent and
(b) now out of scope. Inside the owned paths the only retention levers are: **what the new node
publishes** (jaw close target angle, close dwell/timing, whether it over-closes past contact to
build normal force, column height held), and **MoveIt velocity/accel scaling**. If friction
retention cannot be achieved from those alone, the manager must rule (a scope change to
`robot_description`/`robot_bringup`, or a documented escalation) **before** the implementer tunes.
Also note contact friction between the remote geoms (spin 0.005) and the finger geoms (default
spin 0.4): MuJoCo's pairwise friction combination for the sliding component is a dependency
detail — **INFERRED, must be probed** when tuning (do not reason from memory).

---

## 7. Architectural invariants that apply

- Skill-API seam (D9/D21): brain commands goals/poses, never raw joints. The brain's in-process
  `grasp`/`place` (attach-on-close) is **unchanged** (R1) — the classical path is a separate ROS node.
- Backend abstraction / ROS-free at runtime (D30/D34): `robot_backends`/`robot_mcp`/`robot_world`
  stay ROS-free. Everything here is ROS-side.
- Safety layer clamps/rejects illegal commands — never bypass.
- Reuse frameworks (MoveIt 2, msscm, dfki-ric); don't reinvent.
- D39: classical/real track = the dfki-ric stack; SO-101 committed first.

---

## OPEN QUESTIONS (for the manager to rule, before dispatch)

1. **Action vs service interface.** #149 R3 wanted a new `pick_and_place` **action**. #155 owns only
   `src/robot_moveit/`; a new `.action`/`.srv` must be added to **`robot_moveit_ros_interfaces`**
   (**not owned**). Rule: (i) add the interface package to scope, (ii) implement the grasp as a new
   node/service defined in-package without a new interface (e.g. reuse/extend `CartesianGoal` or an
   in-process helper driven by the test), or (iii) keep PR-B as arm+jaw motion composed inside the
   test/node and defer the public action to PR-C. **Blocks the design.**
2. **R12 escalation (§6).** `robot_description` is frozen; R12(a) doesn't exist and R12(b) is out of
   scope. Confirm the in-scope levers (jaw command value/dwell + MoveIt vel/accel scaling) are
   sufficient, or explicitly re-open `robot_description`/`robot_bringup` for a friction/gain tune.
   Decide **before** the implementer tunes or it will burn the loop against a wall.
3. **Is the `remote` a planning-scene collision object during grasp?** `planning_scene_bridge`
   mirrors **every** world object (skips nothing; `world_to_scene.py:68-76`) and `cartesian_goal`
   rejects a goal whose final state collides with it. So the approach/close must either (a) be
   planned to a pre-grasp and then closed/advanced outside MoveIt, or (b) exclude the remote from
   the collision scene for the grasp. Rule which.
4. **Pick pose + fixture ownership.** Confirm the pick pose comes from i149's verified top-down set
   (`(0.22,−0.15,0.62)`) and **re-verified on the real stack**; and that the `remote` fixture is a
   `robot_moveit` artifact passed as `world_state_path` (not a seed edit).
5. **Acceptance-2 tolerance.** The issue says "within a stated tolerance" — the manager must set the
   number (relative-pose slack the test asserts) so the test is falsifiable.
6. **Object-pose observation.** Confirm using `/mujoco_get_body_state` (returns `remote_1`'s world
   pose) as the acceptance-2 evidence channel; confirm the runtime service name in one probe.
