# robot_safety

The **dynamic-safety layer**: it sits between
brain-issued skills and the backend and **clamps or aborts** them, returning a
structured safety event. Every *safety verdict* is a returned value —
nobody has to catch an exception to learn that a motion is unsafe. Exceptions
are reserved for the other kind of problem: a caller passing the wrong type, or
an injected collision guard breaking its protocol. See `SafetyLayer.filter`'s
docstring for the exact list.

Split by *kind* of limit, not by component:

- *"can't be done"* — unreachable pose, unknown object — is a **backend
  refusal**, decided below this layer;
- *"unsafe to continue"* — column out of travel, an axis running too fast, jaws
  squeezing too hard, the e-stop line — is a **safety event**, decided here.

Backend-agnostic: Mock, Sim and Real get the same clamps. Pure Python —
importing this package needs no ROS graph and no ROS packages.

## Contents
- `state.py` — `SafetyState`, `MotionAxis`: one telemetry sample (observation +
  e-stop line + measured axis speeds + measured jaw forces). It *composes* the
  shared `Observation` rather than extending it: the brain never plans on jaw
  force, so telemetry stays a safety-layer input.
- `events.py` — `SafetyEvent`, `SafetyEventKind`: what the layer says, as data.
  Local vocabulary; `SafetyEvent.failure_code` is the single documented bridge
  onto the shared `FailureCode`.
- `limits.py` + `limits.yaml` — the configured envelope, strictly parsed. **The
  YAML is the single source of the defaults**; no metre, m/s or newton is
  hard-coded in Python.
- `policy.py` — `SKILL_POLICIES`: which checks apply to which skill, enumerated
  once. Not an `isinstance` chain, because those default to *permissive*.
- `collision.py` — `CollisionGuard` protocol plus `NullCollisionGuard` (the
  default) and `KeepOutBoxGuard` (working stub geometry).
- `layer.py` — `SafetyLayer.filter(skill, state) -> ClampedCall | SafetyEvent`.

```python
from robot_backends import MockBackend
from robot_safety import SafetyEvent, SafetyLayer, SafetyState
from robot_skills import ExtendColumn

backend = MockBackend()
layer = SafetyLayer()                                    # limits from limits.yaml
state = SafetyState(observation=backend.get_observation())

verdict = layer.filter(ExtendColumn(9.0), state)
if isinstance(verdict, SafetyEvent):
    ...                                                  # aborted: do not execute
else:
    backend.execute(verdict.skill)                       # clamped to the column stop
```

Checks run in a fixed order, **aborts before clamps**: e-stop → unclassified
skill → collision → measured velocity → gripper over-force → column clamp. An
in-limit call passes through *identically* (`verdict.skill is skill`), so
"unchanged" is checkable, not merely believed.

**A skill this layer has no policy for is refused**, not waved through, and
`unclassified_skills()` turns the same gap into a test failure — so adding a
skill to the shared seam costs one deliberate line in `policy.py` instead of
silently arriving unclamped and unchecked.

`filter` is **pure and stateless**: the same `(skill, state)` always yields the
same verdict. Today's backends are synchronous — `execute()` returns when the
motion is over, so there is nothing in flight to abort — and the layer is called
once, before execution. When an asynchronous backend arrives, "abort in flight"
is the same function re-asked against successive telemetry samples.

Two things are deliberately **not** here: poses are never clamped (an
out-of-range pose is reachability, which is the backend's refusal, and a 6-DoF
goal has no safe direction to be nudged in — geometry is *aborted* by the
collision guard instead), and `OpenGripper` is never blocked by over-force,
because opening is the remedy for it.

**Who calls it (shared policy entry point, #189).** `SafetyLayer.filter` is one
shared policy entry point called by both:
- `robot_mcp`'s `SkillToolRouter` on every MCP skill tool call (aborts become
  `rejected` `SkillResult`s; `ExtendColumn` clamps execute the clamped height);
- `RosRobotBackend` on the physical ROS execution path itself (`execute` and
  atomic `pick_and_place`) whenever constructed with `safety_gate` — which
  `make_ros_backend` wires by default (`enforce_safety=True`,
  `DynamicWorldSafetyGate`) so direct ROS-track callers that bypass
  `robot_mcp` are gated too. Refusals happen before any gateway ROS
  action/service/controller dispatch (`SkillResult` `REJECTED` with
  `safety gate refused (...)` reason).

**Dynamic world geometry and base goals.** `WorldFurnitureGuard` builds
furniture keep-out boxes dynamically from `robot_world` snapshots using
injected physical dimensions (`robot_description.world_bodies`
`PHYSICAL_GEOMS_BY_LABEL` single source via `safety_bridge.world_sizes_by_label`,
never hand-duplicated sizes) plus `limits.yaml` explicit `keep_out_boxes`
(`below_floor`). `DynamicWorldSafetyGate` refreshes boxes from the world store
on each check, so moved/added furniture updates safety volumes without
rebuilding the backend. `navigate_to` destinations are checked against map
bounds (derived from world locations with margin) and base-disc XY clearance
(`base_radius + clearance`) from furniture footprints; Cartesian targets and
straight gripper-to-goal segments are checked against furniture boxes and
explicit forbidden zones.

**Command-boundary rate and force limits.** `SafetyLayer` checks measured
telemetry against caps; `CommandBoundaryGuard` (`command_limits.py`) is the
command-side half for raw joint/column `Float64MultiArray` commands on
`/arm_gripper_position_controller/commands` (`Ros2Gateway`):
- `extend_column` steps published column position targets at no more than the
  `limits.yaml` column velocity cap (`0.012 m/s` v1.2, derived from
  `MotionLimits`, never a hard-coded constant in Python) per elapsed step, so a
  position controller cannot step faster than `0.012 m/s` on that command path;
- `set_gripper` rate-limits jaw position commands using the `arm` m/s cap
  divided by `jaw_lever_m` (`0.0962 m`) and stops + backs off closing if
  estimated force exceeds `gripper.max_force` (`40 N`);
- base `cmd_vel` on `Ros2Gateway` is only published as exact zero on
  `safe_hold_reset` (never over cap); `NavigateToLocation` drives Nav2 whose
  `nav2.yaml` `max_velocity` (`0.20 m/s` planar) is well inside `limits.yaml`
  `base: 0.6 m/s` cap. `CommandBoundaryGuard.clamp_base_twist` also provides a
  pure base-twist clamp (linear magnitude scaled to `base` cap, angular capped
  at `cap / base_radius`) for direct velocity command seams.

**Jaw force/load mapping to `SafetyState` on real STS3215 vs sim.** `SafetyState`
carries `gripper_forces` (N, keyed by `Side`) checked against `max_force` only
for jaw-closing skills (`Grasp`/`CloseGripper`; `OpenGripper` is never
force-blocked so a squeezed object can always be released). Sources today:
- **Sim (CI-enforceable today):** `Ros2Gateway` optionally reads `/joint_states`
  `effort` (actuator torque N*m via `RosBackendRuntime.joint_efforts_provider`)
  and converts to estimated jaw normal force `F_N = |tau| / jaw_lever_m`
  (`0.0962 m` pad lever arm). Both `SafetyLayer` (`gripper_forces`) and
  `Ros2Gateway` `command_guard` closing checks enforce the `40 N` ceiling on
  this estimate in sim tests; when no effort telemetry is present keys stay
  absent rather than fabricating zero force.
- **Real STS3215 hardware (physical calibration required on bench):** STS3215
  servos report electrical **present current** (mA) and position/load — **not**
  Newton force. Mapping current to jaw force is `I (mA -> A) -> motor torque
  tau_m = Kt * I` (Kt in N*m/A from datasheet, to be measured on bench) ->
  `tau_jaw = tau_m * gear_ratio * efficiency` -> tendon/rack force -> pad normal
  force `F_N = tau_jaw / r_effective_m` (or lever `0.0962 m` for direct jaw
  pivot torque). Because `Kt`, gear losses, and linkage compliance are
  uncalibrated today (explicitly flagged in #196 / BOM docs), real hardware
  Newton force must be treated as **uncalibrated** until bench load-cell
  calibration is done: `Real` bring-up must wire calibrated current->force
  into `SafetyState.gripper_forces` (and set conservative software current
  ceilings on the servo bus as an independent electrical limit) before
  claiming `gripper.max_force = 40 N` enforcement on hardware. Bench HIL
  tools and calibration procedures live in
  `src/robot_sts3215_hardware/README.md`.

Status: clamp/abort gate shared by Mock, `robot_mcp` and the ROS execution path
(`RosRobotBackend`), with dynamic world furniture geometry and controller
command-boundary rate/force guards on `Ros2Gateway`. Full mesh/swept-body
self-collision remains in MoveIt's planning scene checks on arm goals.
See `docs/design/spec.md`.
