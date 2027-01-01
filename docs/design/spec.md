# Sisyphus — Current Spec

This file owns the current robot state: the body, the skill/backend/safety
seams, the sim stack, and what is not built yet. Goal, open questions, and
next steps live in [`PROJECT.md`](PROJECT.md). The candidate parts list lives
in [`hardware-bom.md`](hardware-bom.md).

## Body

The modeled robot is a LeKiwi 3-omniwheel holonomic base, a linear-rail
extendable column, two SO-101 arms, stock SO-101 parallel-jaw grippers, and a
head-mounted camera link.

| Subassembly | Current state |
|---|---|
| **Base** | LeKiwi 3-omniwheel holonomic base. `base_radius = 0.125 m`, `wheel_radius = 0.05 m`, sourced from LeRobot's `lekiwi.py`. Wheels sit at 60°/180°/300° on continuous joints named `base_{left,back,right}_wheel`. |
| **Column** | Linear-rail lift, one prismatic joint `column_lift`, driven by the STS3215 through a **20 mm-lead SFS1620** ball screw (v1.2 decision, #185) with E7 fail-safe brake in the BOM. Travel in the model is **0.00–0.45 m** on the 600 mm rail kit (~0.50 m usable stroke after blocks/nut housing; endstops strictly outside software travel). Capability `0.015 m/s` no-load, policy cap `0.012 m/s`; 0.45 m stroke ~30 s no-load. |
| **Torso riser** | `torso_link` fixed to `column_top` spans the 0.50 m shoulder height with a crossbar and overlaps the camera housing; arms mount off `torso_link` at the same `RobotModel` shoulders, so no frame is left visually floating. Physical riser/crossbar is BOM row 7. |
| **Arms** | 2× SO-101, Feetech STS3215, 6-DOF, authored as a swappable xacro macro. |
| **Gripper** | Stock SO-101 parallel-jaw, the arm's 6th DOF. Hinge bosses (`gripper_base_link`) and jaw-to-fingertip struts close the mesh gaps; the fingertip is a swappable link. |
| **Head camera** | `head_camera_link` and a REP-103 optical frame exist on `column_top` (body overlaps the torso riser). The sim runs on ground-truth poses. No camera hardware has been purchased. |

Every actuated joint in the model is a Feetech STS3215 on one bus: 2 arms × 6
+ 3 base wheels + 1 column = 16 servos.

On hardware those 16 servos sit on three TTL buses (`left_arm` `11`–`16`,
`right_arm` `21`–`26`, `base_column` `31`–`34`); the two gripper mirror joints
are state-only and receive no bus writes. The C++ `ros2_control`
`SystemInterface` plugin `robot_sts3215_hardware/St3215System` (#196) drives
them in Feetech velocity mode (`1`, wheels), `STEP` mode (`3`, column on
the selected `20 mm` SFS1620 lead pending delivered-screw bench verification,
chunk-bounded to `0.02 m`) and position mode (`0`, arms/grippers), with a `0.2 s` latched command
watchdog, comm-error-streak trip (zero wheel velocity + measured hold), soft
limits inside mechanical endstops and safe reset = hold measured position.
Pure C++ multi-turn tracking, endstop-switch clamps and column homing state
machine plus an interlock-gated bench HIL smoke script are in
`src/robot_sts3215_hardware/` (see its `README.md`).

URDF/Xacro is canonical for kinematics and geometry. MJCF carries a thin
sim-only physics layer. `RobotModel` constants are read from the URDF.
`robot_description` is an `ament_python` package. The description gate expands
the installed copy, parses it, and asserts the link set, wheel layout, column
travel, and camera frames.

**Tip stability (issue #80).** Measured on the in-process MuJoCo model with
the sim floor spliced in (the stock in-process scene has no floor). At
`column_lift = 0.45 m` (current reconciled model maximum; historical
pre-reconciliation sweep measured up to 1.20 m on PRs #205/#218, recorded in
`docs/design/stability-envelope.md`) with both arms at joint zero,
the subtree CoM sits 0.031 m inside the front edge of the wheel-centre
triangle; the static tip angle to that edge is 3.15°. A 2 s hold stayed
upright with a maximum base tilt of 0.26°. The same pose on the drivable
ROS model, ramped at 1.0 m/s² to 0.20 m/s, stayed upright with a maximum
tilt of 1.35°. A 0.15 kg payload on one forward arm also stayed upright
(hold tilt 0.30°). The wheel circle and the 6 kg chassis mass are unchanged.

## Seams

**Skill API.** The brain commands skills: `navigate_to`, `move_gripper`,
`grasp`, `place`, `extend_column`, `open_gripper`, `close_gripper`. Each skill
returns a `SkillResult` with status, a failure code, a reason, and a fresh
observation. Raw joints are a debug/teleop escape hatch. The LLM does not do
IK.

**Backend.** Mock and Sim (`MuJoCoBackend`) implement one `RobotBackend`
interface: `reset()`, `get_observation()`, `execute(skill)`. New code works
against Mock first. `robot_mcp` can host Mock, MuJoCo (`--backend mock|mujoco`)
or a live ROS-graph backend (`--backend ros`, `RosRobotBackend` in
`robot_ros_backend` over `Ros2Gateway`). On `--backend ros`, `navigate_to`
calls `NavigateToLocation` (`semantic_nav` -> Nav2), `move_gripper` calls
`cartesian_goal`, and gripper/column skills write the group position controller
holding non-target joints at measured positions; `side=None` on side-bearing
skills resolves deterministically to `right` and `side='left'` is refused with
`unsupported_skill` until left-arm parity lands (#192). Standalone `grasp`/`place`
do NOT call `PickAndPlace` blindly (`grasp_place_enabled=False`): `PickAndPlace`
is one atomic `object_id`+target chore while `Grasp` carries no target and
`Place` carries no `object_id` (the part is already held); the atomic
`PickAndPlace` action is instead exposed as a dedicated fixed MCP tool
`pick_and_place` (`object_id` + `pose` OR `target_location`, `side` optional)
routed to `RosRobotBackend.pick_and_place` through `SafetyLayer` on an explicit
target pose. Reset is disabled at the MCP router
(`allow_reset=False`, `reset_disabled`) and the backend's own reset is only
zero-velocity + measured-position hold, never a seed teleport. `--backend ros`
imports its runtime lazily, so `mock`/`mujoco` and default startup stay
ROS-free. There is still **no direct physical-hardware `RealBackend`** skill adapter: the
STS3215 `ros2_control` `SystemInterface` plugin
(`robot_sts3215_hardware/St3215System`) and its unit/launch-fake tests are
merged (#196), while physical bench commissioning and a `RealBackend` adapter
are not.

On the ROS-free backends, `navigate_to` teleports the base to a named
location. Grasp on the MuJoCo backend is attach-on-close against free-jointed
objects.

**Safety.** The safety layer sits between brain-issued skills and the backend.
It clamps or rejects illegal commands and returns a structured safety event.
Reachability refusals ("can't be done") belong to the backend. Dynamic safety
("unsafe to continue") belongs to the safety layer. `robot_mcp` runs every
skill tool call through this layer, and `SafetyLayer.filter` is also enforced
directly inside `RosRobotBackend` (`make_ros_backend` wires
`DynamicWorldSafetyGate` by default with dynamic world furniture keep-out
boxes from `PHYSICAL_GEOMS_BY_LABEL` + `limits.yaml` zones, base-goal clearance
and velocity/force/e-stop telemetry checks). On direct controller command
boundaries `Ros2Gateway` rate-limits column/jaw position commands through
`CommandBoundaryGuard` (`limits.yaml` column `0.012 m/s` cap and `arm`-derived
jaw rate) and backs off closing above `max_force` estimated jaw force. Jaw
force maps to `SafetyState.gripper_forces` from sim `/joint_states` effort via
the `0.0962 m` lever; real STS3215 current->torque->Newton mapping requires
bench Kt/calibration before calibrated `40 N` force claims (detailed in
`src/robot_safety/README.md`).

**World state.** `robot_world` holds the map and object registry as a JSON
store: a shipped seed plus an opt-in live file. `robot_world_ros` exposes that
store on the ROS 2 graph. The store holds the scene. The backend holds the
robot.

**Perception.** `robot_perception` provides the headless OSMesa RGB-D bridge
(`headless_rgbd_bridge`), the pure depth-to-3D clustering/tracking/world-sync
core, and the `depth_perception` node that consumes depth + `CameraInfo`,
transforms points through live TF at the image timestamp, clusters objects on
a known support plane, and writes tracked object poses into `robot_world` via
its `AddObject` / `UpdateObjectPose` services. Mock and MuJoCo backends still
report ground-truth poses by default; perception-fed manipulation is the
remaining integration slice of issue #194.

**Wire format.** `Observation` and `SkillResult` stamp `SCHEMA_VERSION`.
Adding an optional field is non-breaking. Removing, renaming, or retyping a
field bumps the version and updates every binder in the same change.
`close_gripper` on nothing is a successful skill reporting `grasped=false`.

## Sim stack

- **ROS 2 Jazzy**, Python 3.12, pixi + RoboStack.
- **MuJoCo 3.12** in two layers:
  - In-process `MuJoCoBackend` via the Python `mujoco` binding, ROS-free at
    runtime.
  - ROS sim bringup via `dfki-ric/mujoco_ros2_control`, imported with
    `vcs import src < robot.repos`, plus a pinned MuJoCo 3.12 source tree.
- **Nav2** drives the holonomic base on the ROS sim. Localization in sim is
  ground truth (`odom → base_link` plus a static map derived from the world
  store). A semantic `navigate_to_location` bridge exists on that ROS stack.
- **MoveIt 2** plans and executes arm motion on the ROS sim. A classical
  pick-and-place of one remote is implemented as the `pick_and_place` action:
  grasp, lift, carry, lower, release, verify.
- **Foxglove** via `foxglove_bridge` for headless visualization.

The brain skill path (`robot_mcp` / `RobotBackend`) has `--backend ros` wiring
to the Nav2/MoveIt ROS track (`RosRobotBackend` -> `Ros2Gateway`); full-tier CI
acceptance proof of MCP-driven Nav2 motion and real-contact `remote_1`
pick/place on that backend is tracked in #190.

## What is not built yet

- No physical-hardware commissioning yet (no hardware purchased); STS3215 `ros2_control` driver (`robot_sts3215_hardware/St3215System`, #196) is CI-tested on fake transport only, and no `RealBackend` skill adapter exists yet.
- Perception is a skeleton (core clustering/tracker merged, node wiring #194).
- Named `target_location` placement on a reachable support footprint and
  second-geometry real-contact coverage beyond `remote_1` (#192; MCP-driven
  Nav2 motion and real-contact `remote_1` pick/place on `--backend ros` were
  verified in full-tier CI via #190/#238).
- No hardware purchased.
- Safety collision checking uses dynamic axis-aligned furniture keep-out
  volumes + swept line-segment checks (`WorldFurnitureGuard`) plus MoveIt
  planning-scene collision checks on arm goals, not full swept-body mesh
  checks inside `robot_safety` itself.

## Stack notes

`scripts/robot-mcp-launch.sh` builds `PYTHONPATH` from `src/*/package.xml` and
starts the MCP server. `pixi run test` boots that same launcher. The test
integrity guard ratchets `scripts/test_baseline.json` upward on a green run
and lowers it only under `ALLOW_TEST_DECREASE=1`.
