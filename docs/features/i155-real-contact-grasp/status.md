# status.md — issue #155 (PR B: real-contact grasp — pinch holds through lift + carry)

Worktree `/home/sisyphus/worktrees/i155-real-contact-grasp`, branch `feat/i155-real-contact-grasp`,
off `origin/main` `cca5e06` (fix(i152): coherent world seed — physical world default-on (#153)).
Manager: Sisyphus worktree manager subagent. gh authed as `jaimec00`.

## Brief (restated from the issue body — the issue IS the brief)

Get the **classical track** (MoveIt 2 + dfki-ric control stack, D39) to **physically grasp the
`remote`** — jaws close around it and **friction holds it through lift + carry**, with
**no attach-on-close** (R4). Inherits #149 R1–R6. PR-A (#150/#151) + seed fix (#152/#153) landed the
collidable world; PR-C composes the full chore (out of scope).

**Owned paths:** `src/robot_moveit/` (+ its tests), `scripts/test_baseline.json`.
**Do NOT touch:** `src/robot_backends/`, `src/robot_mcp/`, `src/robot_world/`, `src/robot_description/`.

**Acceptance**
1. Gripper closes on the `remote` at its known pose; object does **not** drop through lift + carry —
   held by friction, not an equality constraint.
2. Object pose tracks the gripper during carry (relative pose within a stated tolerance).
3. No attach-on-close anywhere in the grasp path (R4) — **evidence, not assertion**.
4. Full `pixi run test` green on this host (excluding documented pre-existing/environmental failures:
   `mujoco_ros2_control` provisioning, `robot_brain` OpenClaw-CLI drift); docs-clean CI green.

## Prerequisite check (manager, VERIFIED 2026-10-15) — PASS

| Check | Result |
|---|---|
| `pixi install` | ✅ default env installed (cached) |
| `pixi run install-openclaw` | ✅ OpenClaw 2026.10.3 installed (`node/`) |
| `vcs import src < robot.repos` | ✅ `mujoco_ros2_control` @ f151b7d + `mujoco` 3.12.0 imported |
| `pixi run build` | ✅ 19 packages finished (first attempt failed on a **transient** mesh download for `mujoco_ros2_control_examples`; retry green) |
| `ros2 pkg prefix mujoco_ros2_control` | ✅ resolves to worktree `install/` |
| Sim smoke `test_mujoco_launch.py::test_joint_command_moves_sim_state` | ✅ PASS (5 passed) — sim spawns, ros2_control loads, all 5 controllers activate |

**ENV GOTCHA (manager, VERIFIED):** run everything through `pixi run bash -c '<cmd>'`, **not**
`bash -lc`. A login shell re-sources the profile and **wipes `CONDA_PREFIX`**, so
`mujoco_ros2_control` dies with `error while loading shared libraries: libcontroller_manager.so`.
`bash -c` preserves pixi's activation env. Symptom of the mistake: `controller_manager
list_controllers never became available`.

## Repo state relevant to the brief (manager, VERIFIED)

- The **frozen world seed** (`src/robot_world/robot_world/default_world.json`) has **no `remote`**
  object — it holds mug/plate/bowl/counter/book/cup/sofa. `src/robot_world/` is **out of scope**.
- `remote` already has a **physical geom profile** in two places:
  `src/robot_description/robot_description/world_bodies.py:212` →
  `PhysicalGeom(BOX, (0.09, 0.025, 0.01), 0.15)`; `src/robot_moveit/robot_moveit/scene_geometry.py:70`
  → `(BOX, (0.18, 0.05, 0.02))` (full dims). Both out-of-scope-safe to read.
- `mujoco.launch.py` takes `world_state_path` (a live world-state JSON) — so `robot_moveit` can ship
  its own **world fixture** (a world-state file containing the `remote` at an in-reach pick pose)
  and pass it through the launch, materializing the remote as a collidable sim body via PR-A's
  `world_objects` path. This keeps `robot_world` untouched. (To be confirmed by context-explorer.)
- i149 (the aborted PR3) established (VERIFIED by FK sweep) that a **top-down** grasp at
  `z≈0.9` within 0.6 m of base is **kinematically infeasible** for the SO-101 5-DOF arm; a feasible
  top-down pick was found at ~`(0.22, -0.15, 0.62)` (right arm). PR-B's fixture pose must be chosen
  from the verified feasible set, not copied from i149 R8.

## Rulings (manager, recorded 2026-10-15 BEFORE implementer dispatch)

Context map: `docs/features/i155-real-contact-grasp/context.md` (context-explorer). Rulings are binding;
a downstream agent that believes one is wrong escalates in-process — never silently deviates.

**R1 (OQ1 — interface).** PR-B adds **no new ROS interface package**. Implement the grasp-through-carry
capability as an in-package module `src/robot_moveit/robot_moveit/grasp_sequence.py` (a class exposing a
`grasp_and_carry()`-style sequence), plus a thin node entry point in the same package that triggers it and
reports status **using only `std_msgs`** (no custom `.srv`/`.action`). The acceptance test may drive the
library in-process against the live stack, or drive the node — implementer's choice; the library is the
deliverable capability. **Deliberate, recorded deviation from i149 R3** (a public `pick_and_place` action
needs `robot_moveit_ros_interfaces`, which #155's owned paths exclude): the public action + brain wiring are
**PR-C's** to add. Record this deviation in `implementation.md`; the manager posts it as a follow-up on the issue.

**R2 (OQ2 — R12 surface collapse; retention levers).** `src/robot_description/` and `src/robot_bringup/`
stay **closed**. R12(a) never existed (`arm_gripper_position_controller` is a gain-less forward position
controller) and R12(b) is out of scope (seed freeze #152). The retention levers are therefore **all
command-side, inside `src/robot_moveit/`**: (a) the jaw close *target angle* — command past first contact
(the remote is 0.05 m thick; the pads close to ≈0.01 m, so commanding toward fully-closed builds sustained
normal force at `kp=100`); (b) close dwell/settle time; (c) holding `column_lift` constant during the pinch;
(d) MoveIt velocity/accel scaling for lift + carry (`cartesian_goal._plan_request_parameters`) so inertia
does not break friction. **If friction retention is still unreachable after reasonable tuning on those,
ESCALATE — do NOT silently retreat to attach-on-close and do NOT silently edit out-of-scope files.**

**R3 (OQ3 — the grasped object in the planning scene).** The `remote` must **not** be an equality/physics
attach and must **not** be MoveIt-*attached* (R4's "no attach-on-close anywhere in the grasp path" must hold
literally). The `planning_scene_bridge` mirrors every object and `cartesian_goal` rejects a goal that collides
with it, so while the gripper holds the remote the *static* scene copy would wrongly block the lift/carry plan.
Ruling: **exclude the grasped object from the planning scene for the duration of the grasp** (a planning-only
bookkeeping change owned by `robot_moveit` — e.g. the bridge gains a backward-compatible "excluded object"
parameter/mechanism, or the sequence removes it). This is *exclusion*, **not** attachment. Implementer documents
it as such; red-team verifies the sim body stays free-jointed and unconstrained.

**R4 (OQ4 — pick pose + fixture ownership).** The `remote` fixture is a **`robot_moveit` artifact**, passed as
`world_state_path` to `moveit_execution.launch.py` — **never a seed edit** (`robot_world` frozen). Ship it as a
JSON in the package (`setup.py data_files` — currently only `launch/*`); the test copies it to a temp **live**
path (the world service writes back, so a read-only share path is wrong) exactly like
`test_moveit_execution.py::_seed_live_world`. Pick pose starts from i149's FK-verified top-down feasible point
`(0.22, −0.15, 0.62)` (right arm) and **must be re-verified by execution on the real stack** — do not copy blind.

**R5 (OQ4 — approach orientation; R2 "top-down").** `cartesian_goal` today solves a **position-only** joint
goal (`goal_tolerance_m=0.02`, orientation uncontrolled) — a wrong-axis close would produce a silently bad
grasp. The grasp must be executed with the **jaws straddling the remote's thin axis, approach top-down**. The
implementer must make the approach orientation **deterministic and correct**: either (i) extend `cartesian_goal`'s
FK sweep with an optional, backward-compatible approach/approach-axis constraint, or (ii) with the FK sweep
unchanged, choose the fixture's yaw so the remote's 0.05 m axis aligns with the jaw axis at the verified
top-down config. Either way the **red-team must verify the actual jaw orientation at close from the sim** (not
just position), and the test must assert the object does not slip (which catches a wrong-axis grasp).

**R6 (OQ5 — acceptance-2 tolerance).** Acceptance 2 is asserted as: the remote's pose **in the `<side>_gripper`
(eef) frame**, captured after close+settle, is maintained through lift + carry within **translation ≤ 0.015 m and
rotation ≤ 15°**. Additionally assert the object **actually moved with the gripper** (its world displacement ≥
0.10 m from the fixture pose, i.e. it was carried, not left behind). These numbers are the manager's;
the implementer records the **measured** maxima in `implementation.md`, and if the physics cannot meet them,
**escalates** rather than silently loosening the tolerance.

**R7 (OQ6 — observation channel + no-attach evidence).** Acceptance-2 evidence is read from the **sim**, via
`GetBodyState` (`/mujoco_get_body_state`, world-frame pose of the `remote` body) — confirm the exact runtime
service name in one probe. Acceptance-3 evidence is **greppable**: the derived MJCF for the fixture contains
**no `<equality>`** and the remote body is a **free joint** (not a weld/attach), plus `held_by` is never written
by this path. The test asserts both.

**R8 (jaws command; #149 R10/R11).** Jaws are commanded by a **direct topic publish** of `std_msgs/Float64MultiArray`
`[column_lift, left_gripper, right_gripper]` to **`/arm_gripper_position_controller/commands`** (topic name
execute-verified by context-explorer). `column_lift` holds the current lift (do **not** move the column during the
pinch). No `GripperCommand`, no gripper planning group. **Right arm** (`right_arm_controller` /
`right_eef`); follow R11 of #149.

**R9 (scope guard).** Owned paths only: `src/robot_moveit/**` + `scripts/test_baseline.json`. If any needed change
lands outside (notably `robot_moveit_config/config/*` — the joint-limit/ompl knobs are **not** owned), stop and
escalate rather than editing it. `scripts/test_baseline.json` ratchet must be committed with the change.

**R10 (evidence quality).** Every acceptance claim is executed, not asserted: the grasp test brings up the real
stack (`moveit_execution.launch.py`) with R6 domain hygiene from `test_moveit_execution.py`, drives the sequence,
and reads the sim. A test that would pass on a broken grasp is a BLOCK.

## Loop

- [x] prerequisite check (sim/ROS-control path runs on this host)
- [ ] context-explorer (context.md)
- [ ] rulings
- [ ] implementer
- [ ] red-team (N+1)
- [ ] test-runner
- [ ] PR

---

## ESCALATION (implementer, BLOCKING) — 2026-10-15

**Finding (VERIFIED by execution, not inferred): the sim's jaw joints do not
track a position command, so acceptance 1–2 are unreachable from the owned
paths.** Full evidence and commands in `implementation.md` §7.

1. Publishing `[column_lift, 0.0, -1.5]` to
   `/arm_gripper_position_controller/commands` leaves the **physical** right jaw
   essentially closed — the relative angle between `right_gripper_upper_jaw_link`
   and `right_gripper_lower_jaw_link`, read from the sim's `GetBodyState` body
   orientations, moves **0.9° → 11.7°** and stays. `column_lift` (the same
   message, the same controller) *does* track, so the publish path is fine.
2. With **no command at all**, `/joint_states` reports `<side>_gripper` outside
   the URDF's `[-1.5, 0]` range (+0.42 rad in one run, −0.13 in another), and
   after a −1.5 command the jaw jumps to ≈ +0.42 and **stays there for every
   later command** — the jaws cross and jam past closed.
3. MoveIt then aborts every plan: `CheckStartStateCollision` →
   `6 contact(s) detected : base_chassis_link - column_top, column_rail_link -
   head_camera_link, <both sides>_gripper_lower_jaw_link - *_upper_tip_link,
   <both sides>_gripper_lower_tip_link - *_upper_jaw_link` → `status=2`
   (`GOAL/START_STATE_IN_COLLISION`). The stage *before* the jaw command in the
   same run plans and executes fine, so the collision appears with the jaw state.
4. **Pre-existing, not this PR:** `test_moveit_execution.py::
   test_execution_stack_moves_arm_along_a_trajectory` fails on this worktree with
   the same start-state self-collision (left arm, jaws untouched). The two
   modules this PR edits are inert for it (new parameters default to disabled).

**Why it blocks:** the jaws must open to straddle the 0.05 m remote and then hold
a commanded angle for the pinch. R2's four in-scope levers (close target angle,
dwell, hold column, MoveIt vel/accel) all presuppose a jaw servo that holds an
angle; none can open a jaw that does not move — and no plan is accepted while the
jaw state is in self-collision.

**Where the fix belongs (all outside #155's owned paths):**
`src/robot_description/` (MJCF overlay jaw actuators: `<position kp="100">` with
no `kv`/`dampratio`, and `<joint range=…>` not enforced at runtime; the dfki-ric
`<mimic>` handling) and `src/robot_bringup/params/controllers.yaml`; the
un-disabled collision pairs are in
`robot_moveit_config/config/sisyphus.srdf`. R2 keeps `robot_description` /
`robot_bringup` closed, R9 keeps `robot_moveit_config` closed, and the issue body
forbids `robot_description` outright.

**State of the worktree:** all in-scope work is implemented and committed
(`048fc84`, `cdeb370`): the constrained FK search (with unit tests), the
planning-scene exclusion, `grasp_sequence.py` + node, the shipped world fixture,
and the acceptance test (R6 domain hygiene reused by subclassing
`_ExecutionStack`). Unit tests, linters and 4 of the 5 acceptance tests pass;
`test_grasp_holds_through_lift_and_carry` fails on the blocker above **by
design** (not weakened).

**Ask (manager decision):** either (i) re-open `robot_description` /
`robot_moveit_config` for a jaw-actuation + SRDF fix (Sisyphus → Jaime: this also
repairs the already-red `test_execution_stack_moves_arm_along_a_trajectory`), or
(ii) re-scope PR-B. Recommend (i): without a working jaw servo the classical
track cannot grasp anything, so it is a prerequisite for PR-C too.

---

## MANAGER ESCALATION + DECISION (2026-10-15) — ESCALATING, branch paused

I (worktree manager) reviewed the implementer's BLOCKING escalation and **independently
reproduced** the core fact. The escalation stands.

**Manager re-verification (VERIFIED by execution, domain 83, `mujoco.launch.py nav:=false`):**
javadoc-ok — at **rest**, with no command published, `/joint_states` reports the jaw joints
**outside their declared URDF range `[-1.5, 0]`**:
`left_gripper = +0.3905, right_gripper = +0.3905, left_gripper_mirror = -0.4853,
right_gripper_mirror = -0.4853`. A jaw joint cannot legitimately be at `+0.39` rad when its
limit is `0.0`; the jaw servo is not holding its angle, corroborating the implementer's
finding that the jaws cross/jam past closed and that MoveIt then refuses every plan with
`START_STATE_IN_COLLISION` on the gripper links.

**Concrete root-cause candidate (manager, read from the model — supports, does not replace,
the implementer's execution evidence):** `src/robot_description/urdf/gripper.xacro:229-237`
declares the **mirror** joint `<limit lower="${gripper_joint_lower}" upper="${gripper_joint_upper}">`
= `[-1.5, 0]` — the *same* range as the driven joint — while giving it
`<mimic joint="<side>_gripper" multiplier="-1">`. For a `-1` mimic the mirror's natural range is
the **negation** of the driven joint's (`[0, +1.5]`). With `[-1.5, 0]`, every open command
(negative) drives the mirror *positive*, outside its own limits → the jaw pair is driven into
its stops and the two jaws fight/cross. `gripper.xacro` is unchanged since **PR5 / #86**
(`git log`: `c7f1f83`) — so this is **pre-existing**, not introduced by this branch.

**Why this blocks PR-B:** a friction pinch requires the jaws to (1) open to straddle the
0.05 m remote and (2) hold a commanded angle at contact. R2's in-scope levers (close target,
dwell, hold column, MoveIt vel/accel) all presuppose a working jaw servo. No amount of tuning
inside `src/robot_moveit/` can open a jaw that does not move, and no plan is accepted while
the jaw state is in self-collision.

**Fix surface (ALL outside #155's owned paths, and `robot_description` is forbidden by the
issue body):** `src/robot_description/` (mirror-joint limits for the `-1` mimic; MJCF jaw
`<position kp>` lacking `kv`/`dampratio`; `<joint range>` not enforced at runtime; the
dfki-ric `<mimic>` handling) and/or `src/robot_bringup/params/controllers.yaml`; the
un-disabled collision pairs are in `robot_moveit_config/config/sisyphus.srdf` (also not owned).

**What was NOT done (deliberately):** no attach-on-close anywhere; no fake acceptance; no
edit to any out-of-scope file. The acceptance test `test_grasp_holds_through_lift_and_carry`
fails **on the blocker, unweakened**.

**State:** in-scope work implemented + committed on `feat/i155-real-contact-grasp`
(`048fc84`, `cdeb370`, `176bd26`, `e03070f`, `874fe34`); unit tests + linters green; acceptance
test fails on the blocker. **No PR opened** (branch cannot be green). Escalation posted on
issue #155. Awaiting Sisyphus's decision.

**Recommendation (to Sisyphus):** re-open `robot_description` (+ the SRDF collision pairs) for
a jaw-actuation fix as its own small PR **before** PR-B/PR-C — the classical track cannot grasp
anything without a working jaw servo, so it is a prerequisite for the whole manipulation track
(it also repairs the pre-existing red `test_execution_stack_moves_arm_along_a_trajectory`).
Alternative: re-scope PR-B to "planning + arm motion to a pre-grasp pose" without the pinch,
which defeats the PR's stated purpose (R4 is the whole point).

## Loop (updated)

- [x] prerequisite check
- [x] context-explorer (context.md)
- [x] rulings (R1-R10)
- [x] implementer (implemented, committed — blocked at the jaw)
- [ ] red-team — not run: blocked before a green implementation (red-teaming a blocked branch wastes a round)
- [ ] test-runner
- [ ] PR — not opened: the branch cannot be green while the jaw servo is broken
- [x] **ESCALATED to Sisyphus (design fork / scope blocker)**

---

## RESUME (2026-10-15, after Sisyphus) — blocker lifted, loop restarted

Sisyphus: the jaw prerequisite is **fixed and merged** — PR #157 -> `origin/main` `3bc2124e`
(issue #156 closed). Root cause was numerical instability of the jaw position DOF (pure-P
`kp=100` on a very light jaw → undamped oscillator diverging at `dt=0.002`), fixed by joint-level
viscous damping `d=0.9` on the four jaw joints + negating the mirror joint's limits to `[0, +1.5]`.

Manager actions:
- `git fetch origin && git rebase origin/main` → **clean, no conflicts** (branch now on `3bc2124e`).
- Re-provisioned: `pixi install` + `pixi run build` → green (19 pkgs).
- Re-pinned `node/` to openclaw **2026.9.1** (env-only, gitignored — the unpinned 2026.10.3 rejects
  `robot_brain`'s shipped agents.list fragment).
- **Re-verified the jaw by execution** (domain 84, `mujoco.launch.py nav:=false`): rest all four
  gripper joints `0.0` (in range); `[0,0,-1.5]` → `right_gripper -1.4999 / mirror +1.4999`;
  `[0,0,-0.75]` → `-0.75 / +0.75`; `[0,0,0.0]` → `0.0 / 0.0`. **The jaws now track.**
- Loop restarted: resuming the implementer to drive the acceptance test green, then red-team (N+1)
  → test-runner → PR. Rulings R1-R10 unchanged.

## Loop (updated)

- [x] prerequisite check
- [x] context-explorer (context.md)
- [x] rulings (R1-R10)
- [x] implementer round 1 (committed; blocked on the jaw)
- [x] **blocker resolved upstream (#157 merged); rebase + rebuild + jaw re-verified**
- [~] implementer round 2 (resumed — driving acceptance green)
- [ ] red-team (N+1)
- [ ] test-runner
- [ ] PR

---

## IMPLEMENTER RE-RUN (2026-10-15, after #157 merged into main 3bc2124e) — ESCALATING

Rebased onto `3bc2124e` (`fix(i156)` / PR #157), rebuilt (19 pkgs green). The
jaw blocker is **gone** — verified by execution, not assumed:

* at rest all four gripper joints read 0.0 (in range); `[0,0,-1.5]` ->
  `right_gripper -1.4999` / mirror `+1.4999`; `[0,0,-0.1]` -> `-0.1001`;
* the old `START_STATE_IN_COLLISION` abort is gone — `grasp_and_carry()` now
  runs **every stage** (`pre_grasp` -> `open_jaws` -> `grasp` -> `dwell` ->
  `measure_after_close` -> `lift` -> `carry`), all goals planning + executing.

**But acceptance 1/2 still fail, for a new and out-of-scope reason: the remote
is never touched (world displacement 0.0000 m).** Measured acceptance-2 from the
sim (R7): drift through lift+carry **0.0871 m / 0.3°** (limit 0.015 m / 15°);
world displacement **0.0000 m** (need >= 0.10 m).

**Root cause (VERIFIED by execution, worktree probes `/tmp/i155_probe*`).** The
launch publishes a **static identity** `world -> base_link`, but the sim's
mobile base is a **free joint** (`base_free`). Read back with
`GetBodyState('base_link')`, the base sits ~1 cm off the origin and **rotates
several degrees — up to ~20° of yaw — as the sequence runs** (at the close, and
even on a mid-air jaw command). A joint goal computed in the base frame
therefore lands the gripper wherever the base is, not where the world point is:
in pure MuJoCo the same joint vector puts the pads 17 cm off the remote once the
measured base transform is applied.

**What was done in-scope** (commit `3134cb2`):

1. fixture re-placed at the gripper's **measured** grip centre — the first pass
   shipped it 2.6 cm off (`(0.25321,-0.22020,0.66358)` vs the measured pads'
   midpoint at the contact angle `(0.25156,-0.24619,0.65891)`);
2. the sequencer reads the sim's base pose and expresses every goal in that base
   frame (logged fallback to the nominal frame when the base has drifted so far
   the world point is unreachable in the base frame);
3. acceptance 2 is measured from the sim (object + the gripper's wrist-roll
   body), not the static-TF frame that carried the base's error.

It is **still not enough**: the base moves *while* the jaws close and the arm
moves, so no goal-time correction survives to the close. Anchoring the base from
`robot_moveit` was also tried (streaming zeros to
`/base_velocity_controller/commands`; probes 6/10) and does not hold it — the
base still jumped 3 cm / 12° at the close.

**Where the fix belongs (all outside #155's owned paths, R2/R9 closed):** the
base needs a hold the sim's `kv=10` omni-wheel velocity actuators do not give
it — a fixed base / stiff base-pose hold for manipulation, i.e.
`src/robot_description/` (the `base_free` joint) and/or `src/robot_bringup/`
(the static `world -> base_link` should be the sim's real base pose).

**Ask (manager):** re-open `robot_description`/`robot_bringup` for a base hold
as its own small PR before PR-B can be green (this also affects PR-C, which must
move the base). No attach-on-close anywhere; no fake acceptance; the test fails
**unweakened**. `scripts/test_baseline.json` unchanged (the suite's test count
did not change).

---

## IMPLEMENTER RE-RUN 3 (2026-10-15) — re-diagnosed by measurement; new, narrower blocker

Resumed after the manager falsified "the base drifts by itself". **The manager's
falsification holds, and its cause was elsewhere**: the 17 cm was a *planning*
error (the FK grid + a goal measured at the wrist instead of the pads), now fixed
and measured. The blocker that remains is different, and it comes with the
control the previous claim lacked.

**Fixed this run (all in `src/robot_moveit`, all measured):** local refinement of
the FK grid winner (+ position-first ranking under `prefer_orientation`); goals
measured at the **pads** (`goal_offset`) instead of the wrist tip; a pad
alignment **servo** against the object's measured sim pose (20–60 mm wandering →
**3.9 mm, first iteration**); a **contact-detecting walk-in close** (stop when the
jaw lags the command by 0.006 rad ≈ 6 N, then hold that preload) replacing the
fixed near-closed command that applied ~30 N; the carry offset re-probed for
reachability (−0.12 m in x is NOT reachable, −0.10 m is).

**New blocker (VERIFIED by execution, with a no-contact control).** With the pads
aligned to 3.9 mm and the arm holding its pose to 0.0005 rad, the *walk-in close*
moves the base **2.9 cm and yaws it ~15°**, sweeping the arm-mounted pads
**9.4 cm** across the object; the object is dragged 9.2 cm and is 48 mm out of the
grip before the jaws settle, then slips out during the lift (it is back at its
resting height after the lift and never moves again). **Control:** the *same*
close — same pose, same jaw travel (−1.5 → 0 rad, ~60 steps), same duration — run
6 cm above the object (jaws close on air) moves the base **0.00000 m and 0.000°**
(`/tmp/i155-probe30c.log`, probe 30 phase A). So the displacement is the reaction
of the grasp contact, not this PR's commands, not the jaw's motion, and not the
arm's pose.

**Mechanism (out-of-scope files, read not executed):** the derived MJCF gives the
base `<freejoint name="base_free"/>` on a 6 kg body (yaw inertia 0.1 kg·m²), and
its only actuation is `base_velocity_controller` — a
`JointGroupVelocityController` over the 3 omni wheels
(`src/robot_bringup/params/controllers.yaml:95-101`), i.e. a MuJoCo `<velocity
kv=10>` **damping**, with no pose hold and passive roller DOFs. A sustained
contact force therefore integrates into a permanent translation + yaw.

**Where the fix belongs:** `src/robot_description/` (a base-pose hold / the
`base_free` joint + the wheel actuators in `mjcf/overlay.xml`) and/or
`src/robot_bringup/` (the base controller needs a *pose* hold for manipulation).
R2 keeps both closed and R9 keeps `robot_moveit_config` closed.

**Acceptance:** `test_grasp_sequence.py` → `1 failed, 9 passed`; the failure is
`test_grasp_holds_through_lift_and_carry` on drift **0.0968 m / 8.6°** (limit
0.015 m / 15°) and world displacement **0.0174 m** (need ≥ 0.10 m) — unweakened.
No attach-on-close anywhere. Full evidence, the per-stage in-sim trace table and
the candidate-by-candidate measurements are in `implementation.md` §§3–8.

---

## IMPLEMENTER RESUME-4 (2026-10-16) — the shove is fixed; the pads still miss the part

Resumed the timed-out run (`e9cedae` and earlier; nothing was left uncommitted).
Worked the R2 in-scope levers, in this order, measuring each:

* **`93d60d2`** — press past first contact (ramped overtravel, clamped so the pads
  can never be commanded through a 0.02 m part), lift/carry at 0.1 scaling, a
  pre-lift settle, and per-stage sim traces. Drift **0.0968 -> 0.0492 m**,
  rotation **8.6 -> 2.0 deg**.
* **`f75f07f`** — **pre-close the jaws above the part** before the descent. This is
  the fix that removed the root cause: the pads' midpoint slides ~5 cm along the
  approach axis as the jaws travel open->closed, and the FK axis gate (0.95)
  leaves that axis 15.3 deg off vertical, so closing the jaws *at* the part swept
  the fingertips across it and **shoved the part 5-9 cm out of the fingers before
  the pads ever touched it** (per-step close trace, before/after in
  `implementation.md` §10.3). With the pre-close, the part moves **1.1 mm** through
  the whole close and the base's yaw goes **~15 deg -> 0.02 deg**.

**Still failing** (`test_grasp_holds_through_lift_and_carry`, unweakened,
`1 failed, 10 passed`): the pads register **~8-9 mm above the part's centre** and
the jaw settles at a `0.0435 m` gap against a `0.05 m` part — i.e. the pads close
past the part's side faces instead of straddling them, so the lift leaves the part
on its support (displacement 0.0038 m, rotation drift 0.6 deg).

The measured cause of that last gap: the **alignment servo did not converge this
run** (11 -> 17 -> 16 mm; r5b, jaws open, converged to 4 mm), and its last
correction left the FK search's reachable set ("no arm configuration puts the
gripper within 0.02 m"). Next step is the alignment, not the close: a damped
correction and/or an aim point reachable by construction. Rulings unchanged; no
attach-on-close; `scripts/test_baseline.json` unchanged; no PR opened.

---

## IMPLEMENTER RESUME-6 (2026-10-16) — the model is clean; the search was the fault, and the grip now touches

Resumed to settle the URDF-vs-MJCF question with one direct experiment and then
make the search converge. Full numbers in `implementation.md` §12.

**Experiment 1 (the falsifiable one) — PASS, i.e. NOT a model mismatch.**
The arm is put at a known joint vector; for that *same* vector, the URDF chain's
FK of the wrist/jaw links (`/compute_fk`, the same `robot_description` the goal
node's `MoveItPy` loads) is printed beside the sim's `GetBodyState` world pose of
the same bodies, expressed in `base_link` with the sim's own measured base pose
(`/tmp/i155x/probeFK.py`, `probe1b.py`; logs `/tmp/i155-FK2.log`,
`/tmp/i155-1b.log`). Per-link deltas: **0.6-1.6 mm at rest, 0.0 mm at a
grasp-like configuration, 0.6-1.3 mm with the jaws at the pinch angle**; per-pad
deltas **1.7-2.1 mm with the jaws open and 0.01 mm at the pinch angle**. The
model question is closed: `src/robot_description` is not implicated.

**So the fault was the search — three concrete defects, all in
`cartesian_goal.py`, all fixed and measured:**

1. `67930af` — **`refine_seed` was parsed with `_as_offset`, which returns
   `None` for anything but exactly three numbers.** A seed is five joints, so it
   was discarded on every call: the seeded continuous path resume-5 believed it
   had **never ran at all** — every goal silently fell back to the quantised FK
   grid (why no `seeded joint goal` line ever appeared in a log).
2. `0aedf9e` — **the local solve was gated on the grid already being in
   tolerance.** The failing case is exactly where it is not: measured, the
   base-compensated goal the alignment asks for came back `best residual
   0.0232 m (tolerance 0.02)` -> `status 3` -> `move_to_world` fell back to the
   **nominal base frame**, silently reintroducing the base's own pose
   (~1-2.6 cm) into every goal. The DLS now runs unconditionally.
3. `ab9cb83` — **a seed's axis gate was the strict grid gate.** The seed is the
   sim's real `/joint_states`; the servos settle a few degrees off the commanded
   pose, so the gate was just outside at the seed (measured quality **0.93** vs
   the 0.95 gate) and every correction was thrown back to a 537k-candidate grid
   sweep. A seed is now accepted down to 0.85 and the descent is held to no worse
   than the seed's own axis quality.
4. `2bf54ad` — the **continuous damped-least-squares solve** itself (the pattern
   the task named: DLS on the pads' midpoint, LM damping, bounds clamped, the
   seed as a candidate).
5. `5c863e2` — alignment budget 10 -> 16 iterations (it was still converging at
   the cap). Plus `GripGeometry` ignoring its own jaw delta (flake8 `F841`), so
   the pads were measured at the wrong jaw angle.

**Measured effect (acceptance module, real stack):** for the first time the
sequence runs to completion with a *real* contact — the close stalls at a
**0.0495 m gap around a 0.050 m part**, both pads bear (`pad_bearing` passes), the
part sits **(-3.5, +1.3, -3.4) mm** from the pads' midpoint, the base stays at
yaw **-2.9 deg** (was -15), and the **translation drift passes: 0.0130 m** (was
0.0750 m). Module: **`1 failed, 17 passed`**.

**What still fails, with numbers:** the part is not lifted — `after_lift` leaves
it at its resting height (z 0.6676 vs the fixture 0.66773) after the pads climb
10 mm up its faces; drift rotation **20.5 deg** (limit 15) and world displacement
**0.0332 m** (need 0.10). Two measured levers oppose each other: 0.05 rad of
close press straddles the part cleanly but the normal force is too small; 0.09 rad
drives the pads *through* the faces (measured gap 0.0349 — 15 mm inside a 0.050 m
part) and shoves it out. That is the signature of the **soft pad/part contact**
the derived MJCF configures (`<default><geom solref="0.01 1.0"/>`), where extra
jaw travel becomes penetration instead of squeeze, **plus** the `remote_1` geom's
friction triple `1 0.005 0.0001` (spin/roll ~0, so the part rotates freely — the
20.5 deg). Both live in `src/robot_description/` (`DEFAULT_FRICTION`, solref) and
`robot_world`'s `WorldObject` has no friction field, so neither is reachable from
#155's owned paths.

**Environment (cost three runs, worth knowing):** three acceptance runs were
SIGKILLed mid-sequence — all seven launched nodes `exit code -9` in the same
second (launch logs 04:13, 04:24, 04:35) with nothing in this worktree doing it.
That is `_reap_orphans()` in `test_moveit_execution.py`: it SIGKILLs *every*
process whose cmdline names this worktree, so any other probe/launch in
`worktrees/i155-real-contact-grasp` kills a live run. Not introduced by this PR,
but it makes long runs here non-reproducible while anything else touches the
worktree.

**State:** committed on `feat/i155-real-contact-grasp` — `2bf54ad`, `67930af`,
`0aedf9e`, `5c863e2`, `ab9cb83`, plus docs. Unit tests + flake8 + pep257 +
copyright green (`16 passed`). `scripts/test_baseline.json` unchanged. No
attach-on-close; no PR opened; no out-of-scope file touched. The full
`pixi run test` gate was **not** re-run (the acceptance test is not green, and a
20-minute run is not reproducible in this worktree right now).

---

## MANAGER ESCALATION 2 + DECISION (2026-10-16) — ESCALATING (contact mechanics, out of scope)

After the jaw fix (#157) the loop was resumed. Net progress across implementer rounds r2-r6:
**real contact is now achieved**, and the manager's earlier falsification of the "unheld base"
claim held up — r6's direct experiment also **killed the "URDF vs MJCF mismatch" claim** (same
joint vector, URDF-chain FK via `/compute_fk` vs the sim's `GetBodyState`: **0.0-2.1 mm** on the
wrist/jaw links, i.e. no mismatch; the real faults were three in-scope `cartesian_goal.py` bugs —
`refine_seed` parsed by `_as_offset` and silently discarded for a 5-joint seed; the continuous
polish gated behind the grid's 0.02 m gate; a seed required to pass the strict grid gate).

**Current measured state** (r6, `acceptance` module, 1 failed / 17 passed):
- Close stalls at **0.0495 m around a 0.050 m part**; both pads bear (`pad_bearing` passes);
  part within **(-3.5, +1.3, -3.4) mm** of the pads' midpoint; base yaw -2.9 deg (was -15 deg);
  **translation drift 0.0130 m — PASSES** (limit 0.015 m).
- **Remaining failure: the part is not lifted** — `after_lift` leaves it at rest height
  (0.6676 vs fixture 0.66773) after the pads climb 10 mm up its faces; **rotation 20.5 deg**
  (limit 15) and **world displacement 0.0332 m** (need >= 0.10 m).

**Why this is out of scope (measured, not inferred):** the two levers oppose each other —
0.05 rad of press straddles cleanly but yields too little normal force; 0.09 rad drives the pads
**15 mm inside** the 0.050 m part (gap 0.0349 m) instead of squeezing it. That is the **soft
pad/part contact** from the derived MJCF (`<default><geom solref="0.01 1.0"/>`) turning extra jaw
travel into penetration rather than force, combined with `remote_1`'s **friction triple
`1 0.005 0.0001`** (spin/roll ~0 => the free 20.5 deg rotation). Both live in
`src/robot_description/` (`world_bodies.DEFAULT_FRICTION` / the geom default), which R2/R9 keep
closed and the issue body forbids. `robot_world.WorldObject` has **no friction field**, so the
`robot_moveit` fixture cannot raise the object's friction either.

**Untried in-scope option (for the record):** change the GRIP GEOMETRY by re-orienting the
fixture (e.g. pinch across a different part axis, or stand the part up) so the pads engage a
taller face — untested; it cannot fix the contact softness, only the mechanics.

**ENV WARNING (durable, for the test-runner):** `_reap_orphans()` in
`test_moveit_execution.py` SIGKILLs *every* process whose cmdline names this worktree, so ANY
concurrent probe/launch in `worktrees/i155-real-contact-grasp` kills a live run (r6 lost three
runs to this: all seven nodes `exit code -9` in the same second). **Run the suite alone in this
worktree; no concurrent probes.**

**Ask (Sisyphus):** either (i) a bounded scope re-open on the object's contact/friction in
`src/robot_description` (`DEFAULT_FRICTION` spin/roll; the geom `solref`) — the classical track
cannot hold a part by friction without it, so PR-C needs it too; or (ii) authorise one more
in-scope round on the grip-orientation option above before any scope change.

## Loop (final)

- [x] prerequisite check
- [x] context-explorer
- [x] rulings (R1-R10)
- [x] implementer r1 (committed; blocked on the jaw) -> blocker fixed upstream (#157)
- [x] implementer r2-r6 (real contact achieved; drift now passes; search bugs fixed)
- [ ] red-team / test-runner — not run: the acceptance test is red
- [ ] PR — not opened: the branch cannot be green
- [x] **ESCALATED #2 to Sisyphus (contact mechanics / scope)**

---

## RULING M17 (from Sisyphus; Jaime chose OPTION 3) — 2026-10-19 — RESUME

**Raise the GRIPPER PAD friction — not the object's.** This explicitly authorises a bounded,
single-purpose change in `src/robot_description` (previously closed to this PR):

1. Modify **ONLY** the gripper jaw **collision geoms'** friction in `src/robot_description`. The
   jaw links currently inherit the ``<default>`` geometry friction
   (`overlay.xml:55` `<geom friction="1.0 0.4 0.02" solref="0.01 1.0" priority="1"/>`). Give the
   pad geoms an **explicit, physically-reasoned friction triple** (rubber/TPU pad against a
   plastic part), reasoning in a comment, values marked **ESTIMATED** like the other sim constants.
2. **Do NOT** change the OBJECT's friction (option 1, not authorised) and **do NOT** change the
   geom ``solref`` — unless it is demonstrated that after the pad change the contact compliance
   ALONE still blocks the lift; in that case **STOP and report**, do not change it silently.
3. **Do NOT** weaken the lift/rotation assertions or any tolerance. Acceptance unchanged: the
   pinch must hold through lift + carry.
4. Rebase first (done: branch rebased onto `origin/main` `157a4c8` — includes #160 nav world-on
   and #161 D40 docs).
5. Resume the loop: implement -> **red-team (must verify the grasp is NOT relying on an
   unrealistic pad grip — BLOCK if the friction is cranked past plausible rubber-on-plastic)** ->
   test-runner -> squash-merge PR -> report 'ready'. **Do NOT merge.**

Note: the ``<default>`` friction applies to **every** geom (wheels, floor, objects), so the change
must be **per-geom on the jaw collision geoms only** — not a default edit.

## IMPLEMENTER RESUME-7 (2026-10-19) — M17 pad friction implemented; STOPPED at the contact compliance

**RULING M17 executed as instructed.** The four fingertip pad **box** geoms
(`<side>_gripper_upper/lower_jaw_link`, the only geoms that can touch a part
between the jaws -- the mesh shells sit behind them) now carry an explicit
`condim="6" friction="1.1 0.05 0.002"` (rubber/TPU on hard plastic, ESTIMATED,
reasoned in the code comment). Applied per-geom in `mjcf_model.py`
(`_set_gripper_pad_friction`, all paths), **not** on the `<default>`; the jaw
shell mesh still reads the default 1.0/0.4/0.02 (asserted by a new test), and
the object's `DEFAULT_FRICTION` and every `solref` are untouched.

**The friction change alone does not make the grasp hold, and the blocker is
the contact compliance -- the M17 item 2 STOP condition.** Measured end-to-end:

* the lift now executes exactly as commanded: pads **0.6713 -> 0.7305 m
  (+59.2 mm)** with the jaw axis unchanged to **0.2 deg** (the earlier 12 deg
  tilt is gone);
* the part is **left at rest height (z 0.6677)** and the pads slide up its
  faces and off it; drift 0.0747 m / 4.5 deg, world displacement 0.0050 m
  (need 0.10); test unweakened;
* replayed offline in the exact derived scene (same base/arm/jaw state): pads
  +55.6 mm, object 0.6677 -> 0.6677; pad-part contacts: **3 (41 N normal,
  10.5 N tangential) at the start, 0 after 18 mm of rise**. The part's faces
  are only 20 mm tall; the pads climb them rather than pulling the part up.
  Same outcome with mu 1.0 or 1.1 -- the limit is the soft tangential
  constraint (`solref="0.01 1.0"`), not the coefficient. **`solref` was not
  changed** (M17 item 2 says STOP and report).

**Four in-scope `robot_moveit` defects were found and fixed while driving the
lift** (details + measurements in `implementation.md` §13.3): a seeded goal
returning SUCCESS at a 60 mm residual (a 60 mm lift executed as 0.3 mm); no
line search in the DLS (raw steps swing the tool 18.5 deg); no way to hold the
grip orientation across the lift; and the lift/carry anchored on the
alignment's *goal* rather than the pads it actually achieved. With those fixed
the alignment converges to 0.0000 m every iteration and the lift reaches its
point with the pinch orientation intact.

**Ask (manager/Sisyphus):** this is the documented STOP -- the remaining lever
is the pad/part contact **compliance** (`solref`/`solimp`, or `condim`/
`impratio`), which M17 did not authorise. No attach-on-close; no fake
acceptance; no PR opened.

## Loop (resume-7)

- [x] M17 pad friction (per-geom, reasoned, ESTIMATED) + unit test
- [x] drive the lift to execute as intended (4 in-scope fixes, measured)
- [x] **STOPPED per M17 item 2**: contact compliance blocks the lift; reported
- [ ] red-team / test-runner / PR -- acceptance still red (1 failed, 17 passed)

---

## M17 OUTCOME (2026-10-19) — implemented; STOPPED at M17 item 2 (contact compliance)

Commit `71e7c28`. Worktree clean. The authorised change is exactly as M17 scoped it:

- `src/robot_description/robot_description/mjcf_model.py:308-309` —
  `_GRIPPER_PAD_FRICTION = (1.1, 0.05, 0.002)`, `_GRIPPER_PAD_CONDIM = 6`, applied by
  `_set_gripper_pad_friction` (called from `_build_merged_mjcf`) on the **four box geoms only**
  (`size="0.01 0.01 0.005" pos="0.0962 0 ±0.045"`), so the sim's derived file carries it.
  `condim=6` is required for the torsional/rolling terms to exist (at the previous condim 3 they
  were ignored). Reasoning is in the code and marked **ESTIMATED**: sliding 1.1 = rubber/TPU on
  ABS/PC (~0.8-1.2); torsional 0.05 = 10x the part's 0.005 (rubber resists twist); rolling 0.002
  = 20x the part's 0.0001.
- **`<default>` untouched; the OBJECT's `DEFAULT_FRICTION` untouched; no `solref` changed.**
  A new unit test asserts the jaw *shell* meshes still carry the default (only the pad boxes
  changed). The rendered change: `<geom ... type="box" condim="6" friction="1.1 0.05 0.002"/>`.
- Effect: the free 20.5 deg rotation is gone (final measured **4.5 deg**, limit 15); the pads'
  alignment converges to 0.0000 m per iteration.

**STOP CONDITION HIT (M17 item 2).** With the lift now executing exactly as commanded (pads
**+59.2 mm**, pinch orientation preserved to **0.2 deg**), the part **stays at rest**. Replayed
offline in the exact `~/.ros/sisyphus_derived_scene.xml`: pads 0.6723 -> 0.7279, object
0.6677 -> 0.6677. Per-step contact trace: **3 pad-part contacts (41 N normal, 10.5 N tangential)
at the start; 0 contacts after only +18 mm of rise** — the pads climb the part's 20 mm-tall faces
and off it. The same happens at pad mu 1.0 or 1.1, so the binding limit is the **soft tangential
constraint** (`overlay.xml:55` `solref="0.01 1.0"`), not the coefficient. Per M17 the implementer
**stopped and did not change `solref`**.

In-scope `robot_moveit` fixes kept with this run (each measured): a seeded descent no longer
returns SUCCESS at a 60 mm residual; a backtracking line search in `_solve` (alignment converges
to 0.0000 m instead of grid fall-back); opt-in `orientation_hold_rad` (5 deg) for lift/carry only;
`grasp_sequence` anchors the lift on the **measured** pads midpoint and walks it in 3 short legs.

**Gate:** full `pixi run test` NOT run (acceptance test still red). `scripts/test_baseline.json`
unchanged today; it will bump `robot_description` 96->97 on the next green gate (the new
pad-friction test). Acceptance unchanged and unweakened.

**Ask (Sisyphus, M17 follow-up):** authorise changing the **geom `solref`** (the contact
compliance that is now the binding constraint) — or a **pad-geometry** change (taller pads than
the part's 20 mm faces) — or accept a documented follow-up. Nothing else is blocking.

---

## RULING M18 (from Sisyphus; Jaime chose OPTION 1) — 2026-10-19 — RESUME

**Authorise a PER-PAD `solref` change ONLY.**

1. Change **ONLY** the `solref` on the **four pad box geoms** in
   `src/robot_description/robot_description/mjcf_model.py` — the same geoms that carry
   `_GRIPPER_PAD_FRICTION` / `_GRIPPER_PAD_CONDIM`. Do **NOT** touch the global `<default>`, the
   overlay's `solref` (`overlay.xml:55`), the object's geoms, or any other contact in the sim.
2. Justify it as the **pad material's stiffness** (rubber/TPU over a rigid backing), **not** as a
   tuning knob. Reasoning in a comment, value marked **ESTIMATED** with the other sim constants,
   and **state the measured penetration and peak normal/tangential force**. Keep it plausible;
   if something absurdly stiff would be needed to pass, **STOP** — that signals the model, not
   the number.
3. **BOUNDED: one attempt.** If the part still does not lift (world displacement >= 0.10 m,
   rotation <= 15 deg) then **STOP and report** — do not iterate indefinitely and do **not** widen
   scope to pad geometry on your own.
4. **Do NOT** weaken the lift/rotation assertions or any tolerance.
5. Finish the loop: implement -> **red-team (must confirm the grip is not relying on an unphysical
   contact stiffness — BLOCK if the penetration/forces look implausible or if `solref` is cranked
   past credible for a rubber pad)** -> test-runner -> squash-merge PR -> report 'ready'.
   **Do NOT merge.**

---

## IMPLEMENTER RESUME-8 (2026-10-19) — M18 per-pad `solref` implemented; bounded attempt exhausted, STOP

**RULING M18 executed as scoped: one per-pad `solref`, nothing else.**

* `src/robot_description/robot_description/mjcf_model.py:333` —
  `_GRIPPER_PAD_SOLREF = (0.002, 1.0)`, marked **ESTIMATED** with its
  reasoning (rubber/TPU over rigid plastic backing: 2 ms time constant,
  ~500 Hz, k = m/tc^2 ~ 2.5-5e4 N/m for a 0.1-0.2 kg effective mass ->
  millimetre-class deflection at tens of newtons). Stamped by the same
  per-geom rewrite as the M17 friction (`_set_gripper_pad_contact`) on the
  **four pad boxes only**: the derived geoms read
  `condim="6" friction="1.1 0.05 0.002" solref="0.002 1"`.
* **Untouched:** the global `<default>`, `overlay.xml:55`, the object's geoms,
  every other contact. The unit test asserts the pad boxes carry `(0.002, 1.0)`
  and the jaw shells keep the overlay `(0.01, 1.0)`. Passes.

**Measured (offline replay in the exact derived scene, same method as M17):**

| | M17 (`0.01 1.0`) | M18 (`0.002 1.0`) |
|---|---|---|
| peak pad-part normal | 50.9 N | **68.7 N** |
| peak tangential | 20.5 N | **45.8 N** (ft/fn = 1.10, at the mu cap) |
| peak penetration | 3.10 mm | **7.09 mm** |
| part rise | 0.0 mm | **0.0 mm** |

7.09 mm on a 10 mm pad is 70 % compression -- not credible for a rubber pad;
going stiffer to reach mm-scale penetration would need `solref` << 1 ms. That
is M18 item 2's "the model, not the number" signal.

**Real stack:** `test_grasp_sequence.py` **1 failed, 17 passed in 180.31 s**.
Close still stalls on the part and the pad-bearing check passes, but the part
is still left on its support: drift **0.0709 m / 18.5 deg** (limits 0.015 /
15; rotation worse than M17's 4.5 deg), world displacement **0.0031 m**
(need >= 0.10 m). Assertions/tolerances unweakened; no attach-on-close.

**STOP per M18 item 3 (bounded, one attempt used).** No further tuning; no
pad-geometry change on my own. Build green (19 packages). Full `pixi run test`
gate not run (green-path only; acceptance red). `scripts/test_baseline.json`
unchanged.

**Ask (Sisyphus/Jaime):** the pad contact material is no longer the lever. The
remaining lever is the **grasp model**: the pads are 10 mm tall against the
part's 20 mm faces and the lift starts with the pads near the face centre;
either a taller pad / deeper pre-lift engagement (pad geometry -- a #155-scope
decision, not mine) or a different grasp placement (e.g. a lower pre-lift pad
height relative to the part) is needed. Alternatively accept as a follow-up
and re-scope PR-B.

## Loop (resume-8)

- [x] M18 per-pad solref (reasoned, ESTIMATED) + unit test
- [x] measured penetration / peak forces (offline replay) + real-stack run
- [x] **STOPPED per M18 item 3**: bounded attempt used, part still not lifted
- [ ] red-team / test-runner / PR -- acceptance still red (1 failed, 17 passed)

---

## M18 OUTCOME (2026-10-19) — bounded attempt exhausted; STOP (M18 item 3)

Commit `30356b4`. Change exactly as authorised: `mjcf_model.py:333`
`_GRIPPER_PAD_SOLREF = (0.002, 1.0)`, stamped by the same per-geom rewrite
(`_set_gripper_pad_contact`) on the **four pad box geoms only**. Derived MJCF:
`<geom size="0.01 0.01 0.005" pos="0.0962 0 ±0.045" type="box" condim="6"
friction="1.1 0.05 0.002" solref="0.002 1"/>`. **Untouched:** global `<default>`,
`overlay.xml:55`, the object's geoms, every other sim contact. Unit test asserts the pad boxes
compile to `(0.002, 1.0)` and the jaw shells keep the overlay `(0.01, 1.0)`.

**Measured (offline replay, same method as the M17 trace):**

| | M17 `solref 0.01 1.0` | M18 `solref 0.002 1.0` |
|---|---|---|
| peak pad-part normal | 50.9 N | **68.7 N** |
| peak tangential | 20.5 N | **45.8 N** |
| peak ft/fn | 1.10 | **1.10 (exactly the mu cap -> sliding)** |
| peak penetration | 3.10 mm | **7.09 mm** |
| part rise | 0.0 mm | **0.0 mm** |

**Plausibility: FAILS.** 7.09 mm penetration on a 10 mm pad = 70 % compression under 69 N is not
credible for rubber/TPU over rigid plastic; reaching mm-scale penetration would need a `solref`
time constant far below 1 ms. That is M18 item 2's "the model, not the number" signal.

**Real stack:** `test/test_grasp_sequence.py` -> **1 failed, 17 passed (180 s)**; drift
**0.0709 m / 18.5 deg** (limits 0.015 m / 15 deg; rotation is worse than M17's 4.5 deg — the
stiffer contact feeds more reaction into the position-controlled arm); displacement **0.0031 m**
(need >= 0.10). Assertions/tolerances unweakened; no attach-on-close. `pixi run build` green
(19 pkgs). Full gate NOT run (acceptance red). `scripts/test_baseline.json` unchanged today.

**Diagnosis (for the next ruling):** not the pad material. The grasp MODEL is binding —
**10 mm pads against the part's 20 mm faces**, with the lift starting near the face centre: the
pads have only ~18 mm of engagement to climb before they run off the top edge, and the contact
sits at the friction cap (ft/fn = mu exactly) while the part still does not rise. Levers not in
this PR: **pad geometry** (taller/deeper pads), a different **grasp placement/approach**, or
re-scope PR-B with this as a documented follow-up.

## Loop (final)

- [x] prerequisite check, context-explorer, rulings R1-R10
- [x] implementer r1-r8 (jaw blocker fixed upstream; real contact achieved; pad friction M17;
      per-pad solref M18)
- [ ] red-team / test-runner — not run: the acceptance test is red
- [ ] PR — not opened: the branch cannot be green
- [x] **STOPPED per M18 item 3 (bounded one attempt exhausted) — reporting**

---

## RULING M19 (from Sisyphus; Jaime chose OPTION 1) — 2026-10-19 — RESUME

**Pad GEOMETRY — taller pads. Revert M18 first.**

1. **REVERT M18 first.** The `(0.002, 1.0)` pad `solref` failed its own plausibility gate
   (7.09 mm penetration on a 10 mm pad) and made rotation **worse** (18.5 deg vs M17's 4.5 deg).
   Return the pad boxes to the **overlay default `solref (0.01, 1.0)`** and **KEEP M17's pad
   friction** (`1.1 0.05 0.002`, `condim=6`). Record the revert under M19.
2. Then change **ONLY the pad box geometry** so the pads actually engage: they are **10 mm tall
   against the part's 20 mm faces**. Raise the pad height so it **exceeds the face height**
   (target **>= 25 mm along the lift axis**), keeping the **20x20 mm footprint** unless justified
   otherwise. **Pad boxes only** — NOT the jaw shell meshes, NOT the arm or gripper mount, and
   **do not change the grip aperture**.
3. Justify physically: real SO-101-class pads are taller than the object's contact band, and D26
   already treats the fingertip as a swappable link (fin-ray upgrade path), so pad geometry is a
   designed degree of freedom. Mark dimensions **ESTIMATED** like the other sim constants.
4. Do NOT weaken the lift/rotation assertions or any tolerance. Acceptance unchanged
   (>= 0.10 m displacement, <= 15 deg).
5. **BOUNDED: one attempt.** If the part still does not lift, **STOP and report** — no further
   iteration. The next step would be re-scoping PR-B with a documented follow-up.
6. Then finish: **red-team (must verify the pad size is plausible for an SO-101-class gripper,
   that no new self-collision or approach collision is introduced, and that the lift is NOT
   achieved by an unrealistic jam)** -> test-runner -> squash-merge PR -> report 'ready'.
   **Do NOT merge.**

---

## IMPLEMENTER RESUME-9 (2026-10-19) — RULING M19 executed; bounded attempt exhausted, the part still does not lift — STOP

**1. M18 reverted.** The pad boxes are back on the overlay's default
`solref = (0.01, 1.0)`; M17's friction (`1.1 0.05 0.002`, `condim=6`) is kept.
`_set_gripper_pad_contact` is back to `_set_gripper_pad_friction`; the unit
test now asserts the pad's default `solref` (and the jaw shell's overlay
defaults) instead of the M18 2 ms pair.

**2. Pad raised along the lift axis — one edit, `gripper.xacro:128`
(`fingertip_x 0.02 -> 0.03`, pad 30 x 20 x 10 mm).** Determined from the
derived MJCF, not assumed: at the verified grasp pose the pad's **local x**
(along the finger) has **0.896** of its direction along world up (y 0.387, z
0.217), so x is the lift axis and its 20 mm extent (not the 10 mm thickness,
which is the pinch/aperture axis) is what runs out against the part's 20 mm
faces. Growing z would have changed the grip aperture; x does not. The
contact face grows 20x20 -> 30x20 mm (the "unless justified" clause): real
SO-101 pads line most of the finger's inner face, and D26 makes the fingertip
a swappable link. ESTIMATED. The derived geom is
`<geom size="0.015 0.01 0.005" pos="0.0962 0 ±0.045" type="box" condim="6"
friction="1.1 0.05 0.002"/>`. No new collision: `mj_geomDistance` against all
other right-gripper geoms at jaw -1.5/-0.35/-0.28/-0.2454/0 is non-negative
everywhere (closest 27.5 mm at q=0, and the pads touch each other at 0.0
there by design).

**3. Measured, unweakened: `test_grasp_sequence.py` 1 failed, 17 passed
(200.26 s).** The sequence completes, the pad-bearing check passes (the close
still stalls on the part), and the failure is the lift:

```
after close 0.1681 m / 106.8 deg; after carry 0.2372 m / 124.3 deg;
drift 0.0691 m / 17.5 deg; world displacement 0.0009 m; sequence 161.4 s
```

Limits 0.015 m / 15 deg and >= 0.10 m. The part is left on its support, i.e.
**the taller pad did not change the outcome** (M17 0.0747/4.5/0.0050, M18
0.0709/18.5/0.0031, M19 0.0691/17.5/0.0009). Consistent with the M17 trace:
the contact runs at the friction cap (`ft/fn = 1.10`, sliding), and Coulomb
friction is area-independent, so more pad length delays geometric loss of
contact but cannot stop the part sliding between the pads.

**4. STOP per M19 item 5.** No further iteration; no tolerance/assertion
changed; no attach-on-close; no out-of-scope file beyond the three authorised
`robot_description` edits. `pixi run build` green (19 packages); pad unit
tests green (13 passed). Full `pixi run test` not run (red branch);
`scripts/test_baseline.json` unchanged (on a green gate `robot_description`
96 -> 97 from the pad-contact test). **No PR opened.** Next step is the
manager's: re-scope PR-B with the sliding-friction/contact model as a
documented follow-up.

---

## M19 OUTCOME (2026-10-19) — bounded attempt exhausted; STOP (M19 item 5)

Commit `48fd35a`.

1. **M18 REVERTED — confirmed.** `mjcf_model.py` no longer stamps `solref` (the rewrite strips/re-emits
   only `condim` + `friction`); pads inherit the overlay default `solref="0.01 1.0"`; **M17 pad
   friction kept** (`1.1 0.05 0.002`, `condim=6`). Unit test asserts pad friction/condim, the pad's
   default `(0.01, 1.0)`, and the jaw shell's overlay friction + solref.
2. **Geometry change — ONE edit:** `gripper.xacro:128` `fingertip_x 0.02 -> 0.03` (pad
   20x20x10 -> **30x20x10 mm**). `fingertip_y`/`fingertip_z`, jaw shells, arm, mount, limits
   untouched => **grip aperture unchanged**. Rendered:
   `<geom size="0.015 0.01 0.005" pos="0.0962 0 ±0.045" type="box" condim="6"
   friction="1.1 0.05 0.002"/>`. No new self/approach collision (`mj_geomDistance` non-negative
   at jaw -1.5 / -0.35 / -0.28 / -0.2454 / 0; closest 27.5 mm at q=0).
   **Correction to the ruling's premise (implementer, measured):** the pad's "10 mm" is its
   *thickness* = local **z** = the **pinch/aperture** axis; the **lift-axis extent was already
   20 mm** (local x). Growing z would have silently changed the aperture, so the only
   footprint-safe dimension is x — the contact face grew 20x20 -> 30x20 (the ruling's
   "unless justified otherwise" clause; justification: real SO-101 pads line most of the inner
   face of a ~0.1 m jaw; D26 swappable fingertip). **ESTIMATED.**
3. **Measured outcome — the part still does not lift:**
   `after close 0.1681 m / 106.8 deg; after carry 0.2372 m / 124.3 deg; drift 0.0691 m / 17.5 deg;
   displacement 0.0009 m` (limits: drift <= 0.015 m / 15 deg; displacement >= 0.10 m).
   Module **1 failed, 17 passed (200 s)**. `pixi run build` green (19 pkgs). Full gate NOT run
   (go-green condition not met). `scripts/test_baseline.json` unchanged (`robot_description` 96;
   would rise to 97 on a green gate).
4. **Diagnosis:** pad height did not change the outcome (M17 0.0747/4.5/0.0050 -> M19
   0.0691/17.5/0.0009). The pad/part contact runs at the **friction cap** (`ft/fn = 1.10`,
   sliding), and **Coulomb friction is area-independent** — a longer pad can only delay geometric
   loss of contact; it cannot stop the part sliding between the pads. **The residual limit is the
   sliding-contact model itself, not pad geometry.**

## Loop (final)

- [x] prerequisite check, context-explorer, rulings R1-R10
- [x] implementer r1-r9 (jaw blocker fixed upstream; real contact; M17 friction; M18 solref
      reverted; M19 pad geometry)
- [ ] red-team / test-runner — not run: the acceptance test is red
- [ ] PR — not opened: the branch cannot be green
- [x] **STOPPED per M19 item 5 — recommending re-scope of PR-B with a documented follow-up**
