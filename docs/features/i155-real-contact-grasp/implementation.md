# implementation.md — issue #155 (PR B: real-contact grasp)

Worktree `/home/sisyphus/worktrees/i155-real-contact-grasp`, branch
`feat/i155-real-contact-grasp` (rebased on `3bc2124e`, the #157 jaw fix).
Implementer: OpenClaw subagent (`deepseek-flash`). Manager: Sisyphus worktree manager.

> **STATUS: the in-scope grasp pipeline works end to end and is measured; the
> pinch itself is still not held, and the blocking mechanism is *contact with the
> object displacing the sim's unheld base* (measured, with a no-contact control).
> Nothing here attaches the object (R4): the failure is honest and the acceptance
> test fails unweakened.**
>
> What changed in this run: the pad-alignment servo (4 mm), pad-based goals, an
> FK local refinement, a contact-detecting walk-in close. What remains: the base
> is pushed ~3.4 cm / ~15 deg by the grasp reaction, sweeping the arm-mounted
> pads across the object before the pinch settles. §7 has the measurement and the
> out-of-scope mechanism.

---

## 1. What was built (all inside `src/robot_moveit/**` + `scripts/test_baseline.json`)

| Path | What |
|---|---|
| `robot_moveit/grasp_sequence.py` | **new** — the capability: `GraspSequencer` (library) + `GraspResult`, `GraspSequencerNode` (thin `std_msgs` entry point). Also the pad geometry (`pad_midpoint`), the sim-referenced pad-alignment servo and the contact-detecting close. |
| `robot_moveit/cartesian_goal.py` | new optional, backward-compatible search controls: `approach_axis`, `grasp_axis`, `axis_min_dot`, `prefer_orientation` (all default-off); **`goal_offset`** (measure the goal at a point on the tool); **`ik_refine_iterations`** (locally refine the FK grid's winner); live velocity/accel scaling. |
| `robot_moveit/planning_scene_bridge.py` | new `excluded_object_ids` parameter (R3): planning-only exclusion of the held object. |
| `robot_moveit/world/remote_pick_world.json` | **new** — the world fixture (`robot_world`'s shipped seed + `remote_1` at the verified pick pose). |
| `setup.py`, `package.xml` | ship `world/*.json`; `grasp_sequence` entry point; deps. |
| `test/test_grasp_sequence.py` | **new** — acceptance test against the real `moveit_execution.launch.py`, plus pure unit tests for the pad geometry. |
| `test/test_moveit_execution.py` | `_ExecutionStack` gained three overridable hooks + `_bring_up_stack(domain_id, stack_cls=…)` so the new suite reuses its DDS hygiene. No behaviour change for the existing suite. |

No new interface package (R1): the only graph additions are clients for two
standard services plus the sim's `GetBodyState`.

## 2. The pipeline (R5/R8)

`set_goal_constraints` → `exclude_from_scene` → `pre_grasp` → `open_jaws` →
**`align`** (servo) → `dwell` → **`close`** (walk-in) + measure → `lift` →
`carry` → `settle` → measure → restore.

* Every arm goal goes through `cartesian_goal` (MoveIt plan →
  `FollowJointTrajectory`) and is expressed **at the pads' midpoint**, not the
  wrist tip (`goal_offset`, §5d).
* The jaws are commanded by a direct `std_msgs/Float64MultiArray`
  `[column_lift, left_gripper, right_gripper]` publish to
  `/arm_gripper_position_controller/commands` (R8); `column_lift` is read live
  and held.
* The grasped object is **excluded** from the planning scene for the grasp's
  duration (R3) — exclusion, not attachment: never welded, never attached,
  `held_by` never written (§6).
* `get_planning_scene` must be asked for components (the default bitmask 0
  returns an empty scene, which reads exactly like "the world is empty").

## 3. The per-stage in-sim trace (the required table)

One run of the **production** sequencer (`GraspSequencer` methods, driven by
`/tmp/i155_probe25.py`), domain 162, `moveit_execution.launch.py nav:=false`.
Every number is read from the **sim** (`GetBodyState`) or the controller's own
`/joint_states`; "pads_close" is the fingertip-pads' midpoint evaluated at the
walk-in's stop angle (§5c). Sources: `/tmp/i155-probe25-final.trace`,
`/tmp/i155-probe25-final.log`.

| Stage | base x,y (m) | arm joints (sim `/joint_states`) | jaws (driven, mirror) | pads_close = pads' midpoint at the close angle (m) | `remote_1` (m) | \|pads_close − remote\| |
|---|---|---|---|---|---|---|
| idle | −0.00625, −0.00124 | 0.0000, 0.0394, −0.0184, −0.0028, 0.0000 | 0.0009, −0.0008 | (0.34995, −0.18581, 0.65041) | (0.25156, −0.24619, 0.65888) | 0.1157 |
| set_goal_constraints | −0.00625, −0.00124 | 0.0000, 0.0394, −0.0184, −0.0028, 0.0000 | 0.0009, −0.0007 | (0.34995, −0.18582, 0.65041) | same | 0.1157 |
| exclude_from_scene | −0.00624, −0.00124 | 0.0000, 0.0394, −0.0184, −0.0027, 0.0000 | 0.0009, −0.0007 | (0.34996, −0.18583, 0.65041) | same | 0.1157 |
| pre_grasp | −0.00763, −0.00170 | 0.1254, 1.5855, 1.6210, −0.0542, −0.2233 | −0.0001, 0.0000 | (0.24841, −0.25042, 0.77542) | same | 0.1167 |
| open_jaws | −0.00765, −0.00169 | 0.1256, 1.5870, 1.6259, −0.0666, −0.2243 | −1.2998, 1.2979 | (0.24830, −0.25043, 0.77543) | same | 0.1167 |
| **align** | −0.00827, −0.00151 | 0.1257, 1.2645, 2.2564, −1.1738, −0.1928 | −1.4999, 1.4999 | (0.24825, −0.24679, 0.65682) | same | **0.0039** |
| dwell | −0.00827, −0.00152 | 0.1257, 1.2646, 2.2563, −1.1740, −0.1928 | −1.4999, 1.4999 | (0.24814, −0.24677, 0.65681) | same | 0.0040 |
| **close** | **−0.00318, +0.02767** | 0.1256, 1.2646, 2.2562, −1.1737, −0.1923 | −0.2695, 0.2699 | (0.30268, −0.15216, 0.65680) | (0.25399, −0.15398, 0.66027) | **0.0488** |
| lift | −0.00296, +0.02738 | 0.1506, 1.5947, 2.1016, −0.5695, −0.2242 | −0.2644, 0.2643 | (0.29269, −0.16226, 0.71586) | (0.26554, −0.16831, 0.65888) | 0.0634 |
| carry | −0.00295, +0.02736 | 0.1500, 2.1005, 2.4995, −0.1450, −0.2242 | −0.2644, 0.2643 | (0.29269, −0.16226, 0.71586) | (0.26554, −0.16831, 0.65888) | 0.0634 |

`remote_1`'s start = the fixture pose exactly (no roll/sink, §5c). Commands per
goal (from the node's own log) are the joint vectors in
`/tmp/i155-probe25-final.log` ("Cartesian goal -> joint state (residual …)").

### Where the gap appears

**At `close`.** The alignment lands the pads 3.9 mm from the object's centre
(jaw-axis component 0.7 mm — see §5d). Between `dwell` and `close` the **base
moves 2.9 cm and yaws ~15°** while the arm's joints are essentially unchanged
(max 0.0005 rad), so the pads — rigidly attached to the arm — sweep **9.4 cm**
across the object. The object is dragged along (it moves 9.2 cm in y, i.e. with
the pads) and then **slips out during the lift**: after the lift its z is back at
its resting height (0.65888) and it does not move again during the carry.
Everything after the close is a consequence of that one event.

Size of the gap: **≈ 5–9 cm of pad-vs-object displacement introduced by the close
itself**, against a pinch budget of ~5 mm.

## 4. Candidate causes, each measured

**1. Does the sequencer command the base?** **No.** A subscriber on
`/base_velocity_controller/commands` during a whole run receives **zero
messages** (`/tmp/i155-probe23.log`: `--- base cmd topic: []`), and nothing in
`src/robot_moveit` creates a publisher for it. The base's motion is not commanded
by this PR.

**2. Is the base-frame goal transform right?** **Yes.** With the constraints set,
requesting a point lands the sim's *achieved* wrist on the *requested* point in
the base frame to **2.1 mm** (`/tmp/i155-probe26.log`, refine off and on), i.e.
the FK model and the sim agree in `base_link`; the transform is the exact inverse
of the measured base pose. The old "17 cm" was not a transform error.

**3. Is the fixture where the plan assumes?** **Yes at rest** — `remote_1` reads
`(0.25156, −0.24619, 0.65888)`, its written pose, to 0.0 mm, and it does not
sink or roll (the sim's derived support pad is under it, top 0.64891).
Separately: with the jaws *open*, the approach sometimes nudges the object
(observed 1.5–3.2 cm in a minority of runs). The alignment servo targets the
object's **measured** position, so it follows that drift rather than assuming the
fixture.

**4. Is the approach orientation right (R5)?** **Yes, to ~13°.** The pads'
midpoint is driven onto the object's centre (4 mm), and at the close the jaws
straddle the object's **thin** axis: the object's extent along the jaw axis is
**5.64 cm** against 5.0 cm for a perfectly perpendicular grip — i.e. the jaw axis
is ~13° off the object's thin axis, exactly the wedge the earlier notes flagged.
The measured walk-in stop angle (−0.2703, §5c) reproduces that 5.64 cm from the
URDF jaw geometry, which is a second, independent confirmation that the jaws are
on the thin axis.

**5. Is the joint vector reachable *and achieved*?** **This was the open-loop
error, and it is fixed.** Measured (`/tmp/i155-probe26.log`): with the bare grid
the achieved tip is up to **1.9 cm** off the request (the grid's spacing is tens
of centimetres, so the nearest cell is whatever it is, and a 5 mm change in the
request can flip to a cell 2 cm the other way). With the local refinement on, the
same requests achieve **0.0–2.2 mm** (e.g. request `z+5 mm` → residual 0.069 m
without, 0.000 m with, achieved error 6.8 mm → 2.2 mm).

## 5. The fixes this run added (all in-scope, all evidenced)

**(a) A local refinement of the FK grid winner.** `ik_refine_iterations`
(default 0 = byte-for-byte the old behaviour) runs a shrinking pattern search
from the winning cell, keeping the axis constraints and the position tolerance.
The sequence sets 12. Without it the pinch cannot place 20 mm pads.

**(b) A position-first ranking when a preference is set.** The preference used to
win outright, so a cell sitting a full tolerance (2 cm) off the request could beat
one 1 mm off it. It is now a *family gate* (`ORIENTATION_GATE_RAD` = 0.5 rad, so
the ~180° wrist-roll flip is still excluded) plus a small tie-break; position
dominates inside the family.

**(c) Goals are measured at the pads, not the wrist (`goal_offset`).** The pads
sit ~0.15 m out along the goal link's +x, so a tilt of θ moves them 0.15·θ — an
orientation error of a few degrees is *centimetres* of pad misplacement, which is
why the earlier servo oscillated. With `goal_offset = PAD_MID_OFFSET` the search
optimises the point that actually has to close on the part. This is what took the
alignment from 20–60 mm of wandering to **4 mm on the first iteration**.

**(d) The pad geometry is derived, not guessed.** `pad_midpoint` composes the
URDF's jaw pivots `(0.05, 0.03337, ±0.05)` with the fingertip boxes
`(0.0962, 0, ∓0.045)` the MJCF emits: at q=0 it reproduces the URDF's own grasp
reference `(0.1462, 0.03337, 0)` exactly, and it rotates the pads to *any* angle
so the alignment can aim at where they *will* be (the walk-in stops at ≈ −0.27,
not at the nominal −0.1 — a 4.7 mm difference along the grip axis that would
otherwise bias the pinch vertically). Unit-tested without a robot.

**(e) A contact-detecting walk-in close.** A single command to a near-closed
angle leaves the actuator's whole standing error on the part (its 3 N·m limit is
~30 N at the pad). `close_on_object` instead walks the joint in — coarse steps to
−0.30 rad (the pads still ~1 cm clear of a 50 mm part), then 0.006 rad steps —
and declares contact when the joint **lags the command by 0.006 rad**, i.e. the
pads are pressing with ~6 N. Then it holds `contact + 0.006` rad as the preload.
A stronger preload was tried (0.030 rad, ~30 N): it made the slip **worse**
(drift 63 mm vs 55 mm), which is the opposite of a friction-limited grip — see §7.

**(f) An alignment clamp.** Corrected goals stay within 4 cm of the point the
caller verified as reachable; the constrained search's feasible set near the
grasp is thin enough that a 2 cm nudge can leave it entirely.

## 6. What the run proves about acceptance 3 (no attach)

Unchanged and re-verified every run: the derived MJCF has **no `<equality>`**,
the `remote_1` body is **free-jointed**, and the live world document's `held_by`
is still `None`. The exclusion in (R3) is planning-only: it edits MoveIt's scene
mirror, not the sim body and not the world document. The test asserts all three
off the artifacts the run itself produced.

## 7. The remaining blocker: the grasp's own reaction displaces the sim's base

**Measurement (reproducible, this worktree).** With the pads aligned to 3.9 mm
and the arm holding its pose (joint deltas ≤ 0.0005 rad), the walk-in close moves
the base **from (−0.00318, +0.02827) to (−0.00296, +0.02738)** … i.e. the
2.9 cm translation and ~15° yaw happen **between `dwell` and `close`**
(`/tmp/i155-probe25-final.trace`; a 4 Hz trace of the same event,
`/tmp/i155-probe27.log`, shows the base at `(−0.0107, +0.0020)` before the close
and `(+0.0337, +0.0264)` 0.44 s after it, with the yaw going 0.5° → 6.1° and on
to +15.4°). The arm-mounted pads therefore sweep 9.4 cm; the object is dragged
9.2 cm and is out of the grip (48 mm off-centre) by the time the jaws settle.

**The control that names the cause.** The *same* walk-in close — same pose, same
jaw travel (−1.5 → 0 rad, ~60 steps), same duration — run with the gripper
**6 cm above the object** so the jaws close on air, moves the base
**0.00000 m and 0.000°**: before `(-0.04786, -0.08275, -0.00051) yaw 5.621`,
after `(-0.04786, -0.08275, -0.00051) yaw 5.621`
(`/tmp/i155-probe30c.log`, probe 30 phase A). So the base's displacement is not
the jaw's motion, not the arm's pose, and not this PR's commands — it is the
**reaction of the grasp contact itself**, transmitted through the object into the
robot.

**Why a contact reaction of a few newtons moves it that far** (read from the
derived model, `~/.ros/sisyphus_derived_scene.xml`, and the launch's controller
config — no meshes read):
* the base is a `<freejoint name="base_free"/>` on the 6 kg `base_link` body
  (`diaginertia 0.1 0.1 0.1`, so yaw inertia 0.1 kg·m²);
* its only actuation is `base_velocity_controller`
  (`velocity_controllers/JointGroupVelocityController` over the 3 omni wheel
  joints, `src/robot_bringup/params/controllers.yaml:95-101`), which drives
  MuJoCo `<velocity kv=10>` wheel actuators — a **velocity damping**, not a pose
  hold, and the wheels' roller DOFs are passive hinges;
* so the base has no restoring force at all: any net contact reaction integrates
  into a permanent translation + yaw. The observed pad sweep (9.4 cm at 0.3 m
  radius → 0.31 rad) needs only ≈0.2 N·m·s of impulse — the yaw DOF is
  effectively free.

This is the same *class* of finding the previous run reported, but with a
different, narrower, and now controlled trigger: not "the base drifts by itself"
(it does not — 6 s idle is flat to 0.001 mm, and no-contact closes are exactly
0.00000 m) but "**a real grasp contact pushes the unheld base**". A friction
pinch requires sustained normal force through the part, so this is unavoidable
from the ROS side.

**Where the fix belongs (all outside #155's owned paths, R2/R9 closed):**
`src/robot_description/` (the `base_free` joint / a base-pose hold, and the wheel
actuators in `mjcf/overlay.xml`) and/or `src/robot_bringup/`
(`params/controllers.yaml`: the base controller needs a *pose* hold for
manipulation, not a velocity damping). Without one, PR-C's chore cannot work
either — it has to move the base.

## 8. Acceptance-2 maxima (measured from the sim, R7)

The gate's own printout, `test_grasp_sequence.py::test_grasp_holds_through_lift_and_carry`
(one run of the real stack, module-scoped fixture, 129.3 s of sequence):

| Quantity | Measured | Limit |
|---|---|---|
| pads vs the object at the end of the alignment | **0.0039 m** | – |
| object in the gripper frame, after close | **0.1788 m / 119.7°** | – |
| object in the gripper frame, after carry | **0.2755 m / 128.3°** | – |
| **drift through lift + carry** | **0.0968 m / 8.6°** | 0.015 m / 15° |
| object world displacement | **0.0174 m** | ≥ 0.10 m |

The drift is ~97 mm because the grip is broken at the close (§7), not because the
friction coefficient is marginal: the object ends the carry 1.7 cm from where it
was picked — barely moved, and at its resting height. Loosening the tolerance
would not make this a grasp.

Module verdict: `1 failed, 9 passed` (the failure is this one, unweakened; the 9
include the five new pure pad-geometry tests and the "jaws stalled on the
object" contact assertion).

## 9. Deliberate deviations and notes for the red-team

* **R1 deviation (unchanged).** #149 R3 wanted a public `pick_and_place` action;
  that needs `robot_moveit_ros_interfaces`, which #155 does not own. PR-B ships
  the capability as an in-package library + a thin `std_msgs` node; the public
  action is PR-C's. The manager posts this as an issue follow-up.
* **R2 premise.** The four in-scope retention levers are all command-side, and
  one of them (the close target) turned out to be *actively wrong* as specified:
  "the pads first touch at about −0.25 rad, so commanding further toward closed
  leaves a standing position error" assumed a small error, but commanding to
  −0.1 rad asks for a 1.9 cm gap around a 5.6 cm part, i.e. the actuator's full
  3 N·m (~30 N) — measured to be *worse* for retention (§5e), because it throws
  the base around (§7). Worth attacking: R2(a)'s premise, not just its numbers.
* **The base compensation is honest but second-order.** `move_to_world` reads the
  sim's base pose per goal; with the base moving mid-close it cannot help, and it
  sometimes makes a goal unreachable in the base frame (the search then falls
  back to the nominal frame, logged, never silent). It is a workaround for a
  static `world -> base_link`; the real fix is the base hold (§7).
* **Reachability of the carry offsets was probed, not assumed**
  (`/tmp/i155-probe29.log`): `−0.12 m` in x is NOT reachable at this height
  (`−0.10 m` is), which is why `CARRY_OFFSET` is `(−0.10, 0, 0.06)`; the object
  then travels ~0.117 m, just past acceptance 2's 0.10 m.
* **`test_grasp_sequence.py::test_grasp_holds_through_lift_and_carry` is expected
  to FAIL** until §7 is resolved. It is deliberately not weakened; it now also
  asserts that the jaws *stalled on the object* (a close that never stalls means
  the pads shut on air).
* Probe scripts and their logs are under `/tmp/i155-probe*` / `/tmp/i155_*`; they
  are not part of the deliverable.
