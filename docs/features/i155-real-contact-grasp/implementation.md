# implementation.md — issue #155 (PR B: real-contact grasp)

Worktree `/home/sisyphus/worktrees/i155-real-contact-grasp`, branch
`feat/i155-real-contact-grasp` (rebased on `3bc2124e`, the #157 jaw fix).
Implementer: OpenClaw subagent (`deepseek-flash`). Manager: Sisyphus worktree manager.

> **STATUS (2026-10-16, resume-4): the close is now clean — the part is no
> longer shoved out of the fingers and the base no longer moves — but the pads
> still do not register on the part's side faces: they end ~8-9 mm high at the
> close, so the jaw closes past the part's width and the lift leaves the part
> behind. Measured per iteration below (§10); the acceptance test still fails,
> unweakened, and nothing here attaches the object (R4).**
>
> What changed in this run: the pads are driven onto the measured part by the
> alignment servo; the close walks in, detects contact, then **presses past it**
> (a standing position error is what makes normal force, and friction needs it);
> the lift/carry run at a tenth of the default scaling; and — the fix this run
> landed — the jaws are **pre-closed above the part** before the descent, so the
> ~5 cm of fingertip travel the close sweeps along a 15 deg-tilted approach axis
> happens in free space instead of across the part. §10 has the per-iteration
> measurements and the remaining failure.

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

---

## 10. RESUME-4 (2026-10-16): the shove is fixed; the pads still miss the part

Resumed a timed-out run (its work committed: `e9cedae` + earlier). Owned paths only;
no attach-on-close anywhere; `scripts/test_baseline.json` unchanged.

### 10.1 What was changed (all in `robot_moveit/grasp_sequence.py`)

| Change | Why |
|---|---|
| **Press past first contact** (`CLOSE_OVERTRAVEL_RAD = 0.05`, ramped, clamped at `CLOSE_MAX_CLOSE_RAD`) | A close that stops at the *first* sign of contact applies ~0 N; friction is proportional to normal force. The servo now holds a standing error on the part (~26 N at the pad, inside the actuator's 3 N*m stop). |
| **Lift/carry at 0.1 scaling** (was 0.25) + a `PRE_LIFT_SETTLE_S = 1.0` dwell | R2(b)/(d): keep the inertial transient below the friction margin. |
| **Pre-close the jaws before the descent** (`PRE_CLOSE_RAD = -0.35`) | The fix that mattered — see 10.3. |
| Per-step close trace + per-stage trace (pads/object/base/yaw/jaw/gap) | A failing grasp has to carry its own mechanism; R7's channel is the sim. |
| `_jaw_gap` + `_yaw_deg` helpers, unit test for the gap | The numbers the close is tuned against are now pinned pure (no robot). |

### 10.2 Measured, per iteration (acceptance 2, from the sim, R7)

| Run | change | drift | rotation | world displacement | note |
|---|---|---|---|---|---|
| prior run | walk-in close, 6 N preload | **0.0968 m** | 8.6 deg | 0.0174 m | part dragged 9 cm out of the fingers during the close |
| `93d60d2` | + press past contact, 0.1 carry scaling | **0.0492 m** | 2.0 deg | 0.0054 m | close drags the part 9.2 cm in y; base yaws ~15 deg |
| `f75f07f` | + pre-close before the descent | **0.0750 m** | **0.6 deg** | 0.0038 m | **close is clean**: part moves 1.1 mm, base yaw 0.02 deg — but the part is not lifted |

The last row's drift is *larger* only because the gripper now carries on to the
end of the carry while the part stays put (a clean miss, not a drag): the
rotation drift, the base motion, and the part's motion during the close are all
an order of magnitude better.

### 10.3 The mechanism, and how the pre-close fixes it (measured, `f75f07f`)

The per-step close trace (`/tmp/i155-grasp-r5c.log`, before the fix) shows the
part being **shoved 5-9 cm in +y while the pads were still 1-2 cm clear of it**:
`obj-pads` goes from `(0.0044, -0.0075, -0.019)` at jaw -1.10 to
`(-0.0245, -0.0471, -0.0019)` at -0.70, and the part's own y jumps
-0.2462 -> -0.1902 between -0.70 and -0.46. Cause: the pads' midpoint slides
~5 cm along the approach axis as the jaws travel from open (-1.5) to closed, and
the FK search's axis gate (0.95 ~ 18 deg) leaves that axis **15.3 deg off
vertical**, so that travel is a diagonal sweep across the part's neighbourhood.
The contact detection then fires *after* the part has been pushed aside, the part
perches 4 mm high against the finger geometry, and the lift leaves it behind.

With `PRE_CLOSE_RAD = -0.35` the same jaw travel happens above the part. The
close trace now reads (same trace, `f75f07f`): the part's pose moves **1.1 mm**
through the whole walk-in and press, `obj-pads` stays within `(0.004, -0.006,
-0.009)`, the base translates 1 mm and **yaws 0.02 deg** (was ~15 deg).

### 10.4 The remaining failure (VERIFIED, `f75f07f`)

Two measured facts, together:

1. **The pads end ~8-9 mm above the part's centre**: at the settled close,
   pads `(0.2539, -0.2455, 0.6668)` vs part `(0.2522, -0.2471, 0.6586)`. The part
   is 20 mm tall, so the pads cover its upper half only.
2. **The jaw closes *past* the part's width**: `jaw close: ... held -0.1901 ->
   -0.2156`, and `_jaw_gap(-0.2156) = 0.0435 m` against a 0.05 m part — i.e. the
   pads' inner faces are 3.3 mm inside the part's side faces, which they can only
   be if they are not straddling them.

So the pinch never forms on the two side faces: the jaw's contact is with the
part's *top* corner region, and a lift simply leaves the part on its support
(`after_lift`: part z = 0.6589, its resting height).

Why the pads are 8-9 mm high: the alignment servo, run with the jaws pre-closed,
**did not converge this run** — it wandered 11.3 -> 15.6 -> 16.6 -> 17.1 -> 16.1
-> 16.2 mm and returned its best (the r5b run, with the jaws wide open, converged
to 4.0 mm on its first iteration). Its corrections went through
`move_to_world`, and the base-compensated goal failed outright on the last
iteration ("no arm configuration puts the gripper within 0.02 m of (0.27, -0.24,
0.66)"), i.e. the corrected point left the FK search's reachable set. The
alignment is therefore the thing to fix next: a half-step (damped) correction and
more iterations, or an aim point that is reachable by construction.

### 10.5 State

`test/test_grasp_sequence.py` -> `1 failed, 10 passed`; the failure is
`test_grasp_holds_through_lift_and_carry` (drift 0.0750 m / 0.6 deg, displacement
0.0038 m), **unweakened**. No attach-on-close (the derived MJCF has no
`<equality>`, the part is free-jointed, `held_by` is never written — the three
tests that assert it pass). The full `pixi run test` gate was run once at the end
(§10.6).

### 10.6 The full gate (`pixi run test`, run once at the end)

`Summary: 1092 tests, 0 errors, 2 failures, 3 skipped` (20 min 16 s, all 16 packages):

* `robot_bringup.test.test_pr3_navigate test_navigate_to_location_drives_the_base_and_updates_the_world`
  -- a nav-goal timeout (`dx=1.744 dy=0.037 xy_err=0.258`), present in the
  pre-existing gate run (`/tmp/i155-fulltest.log`: the same 2 failures, 1086
  tests), untouched by this PR;
* `robot_moveit.test.test_grasp_sequence test_grasp_holds_through_lift_and_carry`
  -- this PR's known failure: **0.0708 m** in the gripper frame (limit 0.015 m),
  i.e. the damped alignment (`ALIGN_GAIN = 0.6`, `ALIGN_MAX_ITERATIONS = 10`)
  measured in the gate run.

The count ratchet did **not** move: `scripts/test_baseline.json` is unchanged
(the audit's per-package `vs-base` is `+0` everywhere except `robot_moveit`'s
`+14`, which is this PR's own new tests, and the audit's own note says "not
updating the test-count baseline: this run is not otherwise green").

## 11. RESUME-5 (2026-10-16): the alignment error is a model error, measured

Resumed with the pads settling ~9 mm above the part's centre. The task's
remediation is to stop aiming the gripper at a pre-chosen part pose and instead
choose the fixture pose from the gripper's **measured** geometry; that is what
this run implements. Measuring first also turned the remaining failure into a
number instead of a hypothesis, and the number says the gripper's *model* is not
the sim.

### 11.1 What was changed (all `src/robot_moveit/**`, all measured)

| Change | Why |
|---|---|
| `GripGeometry` / `GraspSequencer.grip_geometry()` | the pads' midpoint **and** jaw axis read from the sim's own jaw bodies *at the pinch angle* (the pads travel ~5 cm along the approach as the jaws close, which is the shove that was fixed in resume-4) |
| `grip_yaw()` / `GripGeometry.fixture_pose()` | turn that measurement into a fixture pose: part's 0.05 m axis on the measured jaw axis, still lying flat so its derived support pad holds it at that height (R4/R5) |
| `pad_bearing()` + the `pad_bearing` stage + a test assertion | the pre-lift gate: *both* plates on the part's faces, overlapping the 0.02 m face vertically. A close that rode over the part's top face stalls on something and otherwise reads exactly like a grasp |
| shipped fixture re-derived from the measurement | it was authored from the **nominal FK** (the previous `make_fixture` used the FK table's pad midpoint); that is the pose the sim does not reach |
| `cartesian_goal.refine_seed` (a joint vector; empty = the old grid) | a **local** refinement seeded with the joints the sim is actually holding, so a correction moves the achieved point *with* the request instead of flipping to another grid cell |
| the alignment servo seeds each correction with `achieved_arm_joints()` | the fix for the measured oscillation (11 -> 17 -> 16 mm) |
| `ARM_JOINT_NAMES` (positional order) | `refine_seed` is positional: a silent reorder would be a silent mis-aim |

### 11.2 The measured facts this rests on

Worktree probes (`/tmp/i155-t/probe{A..I}.py`, unique ROS domains,
`_GraspStack` reused from the acceptance suite):

1. **The FK search is not reproducible where it matters.** Three identical
   `GRASP_TARGET` goals in one launch gave pad midpoints 1.1 mm apart, but the
   *same* goal in another launch gave one 9-13 mm away (the base's yaw differs
   by a couple of degrees, which rotates the base-frame target by ~4 mm and
   flips the winning grid cell). `/tmp/i155-t/probeA.log`.
2. **The node's model is not the sim.** The goal node reports
   `residual 0.0000 m` for a goal whose *measured* pad midpoint is **20 mm**
   away in z (`/tmp/i155-t/probeI3.log`: `part/at mid_z=0.67896` for a target
   z of 0.65888). The offset is reproducible to ~0.5 mm across runs with the
   same fixture.
3. **It is not the part.** With `remote_1` teleported to `(0.6, 0.5, 0.9)` via
   the sim's `SetBodyPose`, the pads still land at `z = 0.67898` -- the same
   20 mm. So it is the arm's *model* of where its pads are, not the part and not
   the part's support, that floors the descent.
4. **It is not the pinch axis.** The measured jaw axis is ~1.5 deg off the
   part's 0.05 m axis, and the close stalls at a gap of ~0.049 m against the
   0.05 m part -- i.e. the plates *do* straddle the part's faces laterally.
5. **A seeded local search does not have z authority either.** With the seed
   set to the achieved joints, requesting z from `GRASP_TARGET` down to
   `-25 mm` moved the arm's joints (elbow 2.28 -> 2.10 rad) but left the
   measured pad z at 0.679 for every request (`/tmp/i155-t/probeF.log`): the
   model's correction and the sim's response cancel.

### 11.3 Where that leaves the acceptance

The fixture is now derived from a measurement (`mid = (0.25267, -0.25578,
0.66773)`, `jaw_axis = (0.2268, 0.9579, -0.1763)`), the sequence measures the
grip geometry per run, the servo is seeded, and the lift is gated on both pads
bearing. Two acceptance runs of the fixture chosen this way (one with the part
at the measured geometry, one with its z moved to the *achievable* pad height,
`/tmp/i155-t/fix1.log`, `fix3.log`) both fail, and they fail the same way:

| run | fixture z | pads' achieved mid (z) | pads - part | outcome |
|---|---|---|---|---|
| `f083a9a`+seed (`fix3.log`, 654 s) | 0.67900 | 0.68894 | +11.7 mm | `pad_bearing` **ok** (both plates on the faces, 1.1 mm low), `carry` goal unreachable -> `1 failed, 17 passed` |
| resume-4 (`f75f07f`) | 0.65891 | 0.6668 | +8.2 mm | `1 failed, 10 passed`, drift 0.0750 m / 0.6 deg |

Three things are now measured rather than inferred:

* the pads' *achieved* z follows the **part** (`.66773 + 11.4 mm` and
  `.67900 + 11.6 mm` in the two runs), not the goal: moving the fixture up 11 mm
  moved the pads up 11.6 mm and left the relative error unchanged;
* it is not the part's geometry or the pinch axis: the plates straddle the
  faces (the close stalls at a 0.049-0.0504 m gap against the 0.05 m part) and
  the bearing gate passes;
* it is not the part *blocking* the descent either: with `remote_1` teleported
  to `(0.6, 0.5, 0.9)` the pads still land at `z = 0.67898` for a 0.65888
  target, i.e. the same 20 mm.

So the goal interface cannot place the pads on a requested *world* point to
better than ~10-20 mm in z, with a run-to-run spread of ~10 mm (the base yaw
moves the base-frame request by ~4 mm, which flips the FK grid's winning cell),
while the pinch's vertical budget is +/-5 mm. The node reports
`residual 0.0000 m` for goals that miss by 20 mm, which puts the disagreement
between the goal node's forward kinematics (the URDF chain) and the sim (the
derived MJCF) -- i.e. outside `src/robot_moveit/**`.
