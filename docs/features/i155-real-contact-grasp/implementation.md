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

---

## 12. RESUME-6 (2026-10-16): no model mismatch; the search was the fault, and it is fixed

Resumed to settle the URDF-vs-MJCF question with one direct experiment, then to
make the search converge. Both were done. The model is **not** the problem; the
search had three concrete defects (all in `cartesian_goal.py`, all fixed), and
the remaining failure is in the *contact physics*, with numbers.

### 12.1 Experiment 1 -- URDF FK vs the sim, same joint vector (NOT a mismatch)

Probe `/tmp/i155x/probeFK.py` (+ `/tmp/i155x/probe1b.py` for the per-pad form),
log `/tmp/i155-FK2.log` / `/tmp/i155-1b.log`. Method: bring up the real stack,
put the arm at a known joint vector, then for that **same** vector print, side by
side, the URDF chain's FK of the wrist/jaw links -- `/compute_fk` on move_group,
which loads the same `robot_description` the goal node's `MoveItPy` does -- and
the sim's `GetBodyState` world pose of the same bodies, expressed in `base_link`
with the sim's own measured base pose:

| joint vector (right arm, sim `/joint_states`) | link | URDF FK (base_link) | sim (base_link) | d_pos | d_rot |
|---|---|---|---|---|---|
| rest, all ~0 (0.0000, 0.0634, -0.0181, -0.0019, 0.0016) | `right_wrist_roll_link` | (0.38384, -0.17900, 0.81406) | (0.38408, -0.17957, 0.81412) | 0.6 mm | 0.12 deg |
| | `right_gripper_upper_jaw_link` | (0.35459, -0.12901, 0.76153) | (0.35520, -0.13003, 0.76167) | 1.2 mm | 0.21 deg |
| | `right_gripper_lower_jaw_link` | (0.35490, -0.22901, 0.76137) | (0.35595, -0.23023, 0.76126) | 1.6 mm | 0.19 deg |
| grasp-like (0.12556, 1.27852, 2.24604, -1.17800, -0.19471) | `right_wrist_roll_link` | (0.27283, -0.20873, 0.81775) | (0.27282, -0.20874, 0.81775) | **0.0 mm** | 0.00 deg |
| | `right_gripper_upper_jaw_link` | (0.25756, -0.16711, 0.75335) | (0.25755, -0.16713, 0.75335) | **0.0 mm** | 0.00 deg |
| | `right_gripper_lower_jaw_link` | (0.24126, -0.26394, 0.77227) | (0.24124, -0.26396, 0.77227) | **0.0 mm** | 0.00 deg |
| grasp-like + jaws at the pinch angle (-0.27381 / mirror 0.28001) | the three links | as above | as above | 0.6-1.3 mm | 0.16-0.24 deg |

Per-pad (the numbers the pinch actually lives on, computed the same way in both
chains from the two jaw link frames + `PAD_*_LOCAL`), same vector, in the world:

| jaws | pad | sim | URDF (world) | delta |
|---|---|---|---|---|
| ~0 | upper | (0.34403, -0.18136, 0.66808) | (0.34272, -0.18025, 0.66797) | 1.71 mm |
| | lower | (0.34402, -0.19142, 0.66820) | (0.34245, -0.19008, 0.66806) | 2.07 mm |
| -0.28 | upper | (0.35238, -0.16416, 0.66930) | (0.35238, -0.16415, 0.66930) | **0.01 mm** |
| | lower | (0.34976, -0.23052, 0.66937) | (0.34975, -0.23051, 0.66937) | **0.01 mm** |

**Verdict: the URDF chain and the derived MJCF agree to <= 2.1 mm on every link
and pad, at every configuration tested, and the jaw kinematics reproduces to
0.01 mm at the pinch angle.** There is no model mismatch. `src/robot_description`
is not implicated by this. (The `right_gripper_base_link` body does not exist in
the MJCF -- it is baked away as an identity child of `right_wrist_roll_link` --
which is exactly why the sequence reads the gripper via its wrist-roll body.)

### 12.2 The search was the fault: three defects, all measured, all fixed

**D1 -- `refine_seed` was parsed as a 3-vector (`67930af`).** `refine_seed` went
through `_as_offset`, which returns `None` unless the array is exactly three
numbers. A seed is one number per arm joint (**five**), so it was discarded on
every call: the seeded "continuous local solve" resume-5 believed it had **never
ran at all** -- every goal silently fell back to the quantised FK grid (visible
in the logs as an absent `seeded joint goal` line). New `_as_seed` (any length,
empty/garbage = no seed); `goal_offset` keeps `_as_offset` (a point on the tool).
Unit test pins both.

**D2 -- the local solve was gated on the grid already being in tolerance
(`0aedf9e`).** The pattern-search polish ran only `if best_distance <= 0.02 m`.
The failing case is precisely the one where the constrained grid's nearest sample
is *outside* it: measured, the base-compensated goal the alignment asks for came
back `best residual 0.0232 m (tolerance 0.02)` -> `status 3` -> `move_to_world`
fell back to the **nominal base frame**, silently reintroducing the base's own
pose (~1-2.6 cm) into every goal. The DLS now runs on the grid winner
unconditionally.

**D3 -- a seed's axis gate was the strict grid gate (`ab9cb83`).** The seed *is*
the sim's `/joint_states`. Under gravity the position servos settle a few degrees
off the commanded pose, so the strict gate can be just outside at the seed --
measured: `seeded joint vector [0.1001, 1.2645, 2.0981, -1.1146, -0.2139]
violates the approach/grasp axes` with quality 0.93 against a 0.95 gate. Refusing
it handed every correction back to the grid (a full 537k-candidate sweep *per
iteration*). Now a seed is accepted down to `SEED_AXIS_MIN_DOT = 0.85` and the
descent is held to **no worse than the seed's own axis quality**, so a real
configuration can never be made worse; the strict gate still applies to every
grid-resolved goal.

**The continuous solve itself (`2bf54ad`).** `_solve` is a damped-least-squares
descent on the `goal_offset` point (the pads' midpoint) -- the same algorithm
`robot_backends`' IK uses on this arm: a forward-difference numeric Jacobian of
the position error, Levenberg-Marquardt damping, joint-bound clamping, the seed
as a candidate (so it can never return something worse). It replaces the
quantised pattern search in the seeded path and polishes the grid winner too.

**Also fixed: `GripGeometry` ignored its own jaw delta** (the flake8 `F841`
surfaced it). The pads were measured at the current jaw angle instead of the
pinch angle the class documents.

### 12.3 Measured effect (all from the real stack, acceptance module)

| run | configuration | align pads vs part | drift (limit 0.015 m / 15 deg) | world displacement (need >= 0.10 m) | module |
|---|---|---|---|---|---|
| acc4 (`0aedf9e`) | D1+D2 | 9.6 -> 7.7 mm over 10 iterations, still closing | (not reached) | (not reached) | killed externally |
| acc7 (`ab9cb83`+`5c863e2`) | +D3, 16 iterations | 16.2 -> **7.7 mm** over 16, plateau | **0.0130 m** / 20.5 deg | 0.0332 m | 1 failed, 17 passed (161 s) |
| acc8 (`b01f5b7`) | harder press (0.09 rad) | pads closed *through* the part (gap 0.0349 vs 0.050) | 0.0156 m / 17.9 deg | 0.0260 m | 1 failed, 17 passed (175 s) |

In acc7 the sequence ran to completion for the first time with a *real* contact:
the close stalls at a **0.0495 m gap around a 0.050 m part**, both pads bear on
the faces (`pad_bearing` passes), the object sits **(-3.5, +1.3, -3.4) mm** from
the pads' midpoint, and the jaw holds a 0.031 rad standing error (a real
squeeze, not air). The base -- the thing that ruined every earlier run -- stays
at yaw -2.9 deg (was -15 deg).

### 12.4 The remaining failure, with its measured signature

The part is **not lifted**. At `after_lift` the pads have climbed **10 mm up the
part's faces** (pads 13.6 mm above the part's centre, was 3.4 mm at the close)
while the part is **still at its resting height** (`z = 0.6676` vs the fixture
0.66773), and it has been dragged 33 mm and rotated 20.5 deg. So the pads are on
the right faces, on the part, and still cannot hold it.

Two measured levers behave in opposite directions, which names the mechanism:

* **0.05 rad of press** (`CLOSE_OVERTRAVEL_RAD`) -> the pads straddle the part
  cleanly (gap 0.0495) but the normal force is too small to lift 0.15 kg;
* **0.09 rad** -> the pads close *through* the part's faces (measured gap
  0.0349, i.e. **15 mm inside** a 0.050 m part) and shove it out sideways
  (obj-pads goes to (-1.6, -15.9, -17.8) mm).

That is the signature of the **soft pad/part contact** the derived MJCF gives:
`<default><geom friction="1.0 0.4 0.02" solref="0.01 1.0" priority="1"/>`.
The pads answer extra jaw travel with *penetration*, not with squeezing, so the
hold force cannot be set by the jaw angle -- the one command-side lever R2 gave
this PR. The rotation adds a second, independent cause: the `remote_1` geom's
friction triple is **`1 0.005 0.0001`** (slide / spin / roll), i.e. torsional
friction ~0, so the part rotates 20.5 deg between the plates essentially freely
(that is `robot_description`'s `DEFAULT_FRICTION = (1.0, 0.005, 0.0001)`, whose
own comment calls it ESTIMATED, and which this branch does not touch).

**Where a fix belongs (still outside #155's owned paths):**
`src/robot_description/` (the pad/part contact `solref`/`condim`, and the
`DEFAULT_FRICTION` spin+roll terms) and/or the friction of the object, which
`robot_world`'s `WorldObject` cannot express (it has no friction field -- checked:
`document.py` carries only `object_id`, `label`, `pose`, `graspable`, `held_by`),
so the fixture this PR ships cannot set it either.

### 12.5 Environment note (cost three runs)

Three of this session's acceptance runs were **SIGKILLed mid-sequence**: all
seven launched nodes die with `exit code -9` within the same second (launch log:
`~/.ros/log/2026-10-16-04-13-11-*/launch.log`, and again at 04:24:14 and
04:35:15), while nothing in this worktree was doing it. That is the signature of
the harness's own orphan reaper: `_reap_orphans()`
(`test/test_moveit_execution.py`) scans **every** process and SIGKILLs any whose
cmdline names this worktree -- so *any* other probe or launch in
`/home/sisyphus/worktrees/i155-real-contact-grasp` (a manager probe, a
concurrent suite) kills a live run. It is not a defect this PR introduces; it is
why a `pixi run test`-class run in this worktree is not currently reproducible
unless nothing else touches it for ~10 minutes.

### 12.6 State

`test/test_grasp_sequence.py` -> `1 failed, 17 passed`; the failure is
`test_grasp_holds_through_lift_and_carry` on the **rotation** drift
(0.0130 m / 20.5 deg against 0.015 m / 15 deg; translation drift now *passes*)
and on the world displacement (0.0332 m vs the required 0.10 m). Unweakened. No
attach-on-close anywhere (the three acceptance-3 tests pass). The full
`pixi run test` gate was **not** re-run: the acceptance test is not green, and a
20-minute gate run is not reproducible in this worktree while another process
can reap it (see 12.5). `scripts/test_baseline.json` unchanged.

## 13. Resume-7 (2026-10-19) — RULING M17 pad friction; the lift is blocked by contact compliance

### 13.1 The authorised change

RULING M17 allowed exactly one out-of-scope edit: the **gripper pad** collision
geoms' friction in `src/robot_description`. It is implemented in
`robot_description/mjcf_model.py` (`_set_gripper_pad_friction`, called from
`_build_merged_mjcf`, so **every** path carries it: `load_mjcf_model`,
`load_mjcf_model_with_scene` and the file the sim loads via
`write_mjcf_model`). The four pad box geoms under
`<side>_gripper_upper_jaw_link` / `<side>_gripper_lower_jaw_link` are rewritten
to:

```
<geom size="0.01 0.01 0.005" pos="0.0962 0 ±0.045" type="box"
      condim="6" friction="1.1 0.05 0.002"/>
```

* **Which geoms bear.** From the derived MJCF: each jaw link carries a mesh
  shell (`Fixed_Jaw`/`Moving_Jaw`; local AABB `|z| >= 0.01 m` off the grip
  plane, `x <= 0.0114 m`) and the 20 x 20 x 10 mm pad box (`x 0.086-0.106 m`,
  at the grip plane). Only the box can touch a part held between the jaws, so
  only the four boxes are rewritten. The jaw *shell* keeps the overlay default
  (asserted in `test_gripper_pad_boxes_carry_explicit_rubber_friction`), which
  is the proof the `<default>` itself was not edited -- the default is
  inherited by wheels, floor and objects.
* **Values (ESTIMATED, in the code comment).** sliding `1.1` -- dry rubber/TPU
  on ABS/PC is typically mu 0.8-1.2; the high but ordinary end for a compliant
  pad, and above the part's own 1.0 so the contact maximum is the pad's.
  torsional `0.05` (10x the part's 0.005) and rolling `0.002` (20x its 0.0001):
  rubber resists twist/roll far more than plastic, and the observed 20.5 deg
  free rotation of the part implicates exactly those dimensions.
  `condim="6"` is **required** for the last two to exist: at the previous
  `condim=3` MuJoCo ignores them whatever the triple says (measured with a
  two-body probe: equal `priority` -> the contact takes the element-wise MAX of
  the triples and the MAX condim).

### 13.2 Measured effect

The close is unchanged and clean: gap **0.0497-0.0498 m** around a 0.050 m
part, both pads bear, part within (-9.4, +3.1, -3.5) mm of the pads' midpoint;
translation drift **0.0069-0.0071 m** (passes). The lift still fails (13.4).

### 13.3 In-scope fixes found while driving the lift (all kept)

Driving the lift to the point where the friction could be judged exposed four
`robot_moveit` defects; each is a real defect, each now has a test or a
measured trace, and none weakens an assertion:

1. **`cartesian_goal` returned SUCCESS for goals it did not reach.** The
   seeded local solve returned whatever it found, *whatever the residual*. A
   60 mm lift request executed as a **0.3 mm** move and reported success. It now
   falls back to the global FK grid when the residual is outside
   `goal_tolerance_m` (measured: the same lift then executes 57 mm).
2. **A raw Gauss-Newton step can be right in position and 18.5 deg wrong in
   orientation.** Added a backtracking line search in `_solve` (damping alone
   does not shrink such a step: at these Jacobians the damping term is
   negligible next to `J^T J`). The alignment now converges to residual
   **0.0000 m on every iteration** (it used to stall and fall back to the
   ~10-minute full grid).
3. **`orientation_hold_rad` (opt-in)** caps how far a seeded descent may rotate
   the tool from the seed's orientation. The grasp sequence turns it on (5 deg)
   for the lift and carry only; the alignment leaves it off because it corrects
   position and must re-orient.
4. **`measure_lift_origin`.** The alignment's returned *goal* had walked 4 cm
   away from the pads the arm actually achieved (the servo hit its correction
   clamp), so "lift 0.06 m" from that goal was really a 7.8 mm rise. The
   lift/carry are now anchored on the **measured** pads' midpoint. They also
   walk in three short legs each (20 mm up; 33 mm left) so every goal stays
   inside what the orientation-holding local solve can reach from the pose the
   arm is actually at. LIFT scaling 0.1 -> 0.5 (the soft friction is viscous;
   a slow lift accumulates slip for longer -- measured offline).

With all of that the lift executes **exactly as intended**:

| | pads z | jaw axis | object z | object in eef | drift |
|---|---|---|---|---|---|
| after close | 0.6713 | (0.2948, 0.9556, -0.0034) | 0.6677 | 0.1613 m / 108.9 deg | -- |
| after lift (3 legs) | **0.7305** (+59.2 mm) | (0.2984, 0.9544, -0.0060) (**0.2 deg** change) | **0.6677** (rest) | -- | -- |
| after carry | -- | -- | 0.6677 | 0.2360 m / 113.4 deg | **0.0747 m / 4.5 deg** |

(The rows above are one run; the final module run (155 s) reproduces the same
shape: drift 0.0747 m / 4.5 deg, world displacement 0.0050 m.)

### 13.4 The blocker, measured (M17 item 2: STOP)

The part is **not lifted** even though the pads rise 59 mm with the pinch
orientation perfectly preserved. Replaying the *same* zero-tilt lift offline in
the exact derived scene (`~/.ros/sisyphus_derived_scene.xml`, same base pose,
same arm seed, same jaw preload) reproduces it: pads 0.6723 -> 0.7279
(+55.6 mm), object **0.6677 -> 0.6677**.

Per-step contact trace from that replay:

| pads risen | pad-part contacts | total normal | total tangential |
|---|---|---|---|
| 0 mm | 3 | 40.9 N | 10.5 N |
| +18 mm | **0** | 0 | 0 |
| +38 mm | 0 | 0 | 0 |
| +55 mm | 0 | 0 | 0 |

The pads do press hard at the close (the jaw is pushed from -0.2633 back to
-0.2454), and contact then **disappears after ~18 mm of rise**: the pads slide
up the part's 20 mm-tall faces and off it, leaving the part on its support.
Raising the pad's sliding coefficient from 1.0 to 1.1 (and enabling torsion +
rolling) does not change the outcome; the hold is not limited by the coefficient
but by the **soft tangential constraint** of the derived model's contact
(`overlay.xml`: `<default><geom ... solref="0.01 1.0">`). Per RULING M17 item 2
this is the STOP condition, and `solref` was **not** touched.

**What M17 did buy (kept):** the pads are now a physically-labelled material
and the contact carries torsional/rolling dimensions; the close and drift are as
good as before; and the four `robot_moveit` defects above are fixed and
measured, so any future contact-parameter decision starts from a grasp that
*reaches the lift exactly as commanded* instead of one whose lift silently did
nothing.

### 13.5 State

`test_grasp_sequence.py`: **1 failed, 17 passed in 155 s**; the failure is
`test_grasp_holds_through_lift_and_carry` on the drift (0.0747 m / 4.5 deg
against 0.015 m / 15 deg) and the world displacement (0.0050 m vs the required
0.10 m) -- unweakened. No attach-on-close. `scripts/test_baseline.json`
unchanged (the full `pixi run test` gate was not run: the acceptance test is not
green; the new `robot_description` test will raise its package count 96 -> 97
when the gate is next run). `src/robot_description` changes: the pad friction
only (+ its unit test), all in `mjcf_model.py`/`test/test_mjcf_model.py`.

## 14. Resume-8 (2026-10-19) — RULING M18 per-pad `solref`; bounded attempt exhausted, the part still does not lift

### 14.1 The authorised change

RULING M18 allowed exactly one further out-of-scope edit: the **pad geoms'**
contact stiffness, and nothing else. Implemented in
`robot_description/mjcf_model.py`:

* `_GRIPPER_PAD_SOLREF = (0.002, 1.0)` (line 333), stamped by the same
  per-geom rewrite that carries the M17 friction (`_set_gripper_pad_contact`,
  formerly `_set_gripper_pad_friction`; called from `_build_merged_mjcf`, so
  every path carries it). The four pad box geoms in the derived MJCF now read:

  ```
  <geom size="0.01 0.01 0.005" pos="0.0962 0 ±0.045" type="box"
        condim="6" friction="1.1 0.05 0.002" solref="0.002 1"/>
  ```

* **Justified as the pad material, not a tuning knob** (comment in the code):
  rubber/TPU moulded over the jaw's rigid plastic backing. `solref =
  (0.002, 1.0)` is a **2 ms** constraint time constant (~500 Hz contact
  resonance) with critical damping. For E ~ 3-10 MPa over a rigid backing and
  a ~0.1-0.2 kg effective mass, k = m / tc^2 ~ 2.5-5e4 N/m -- a
  millimetre-class deflection at the tens-of-newtons pinch load, the right
  order for rubber/TPU on rigid plastic. **ESTIMATED**, like the other sim
  constants.
* **Nothing else touched.** The global `<default>` and `overlay.xml:55`
  (`solref="0.01 1.0"`) are unchanged; the object's geoms are unchanged; no
  other sim contact is affected. `test_gripper_pad_boxes_carry_explicit_rubber_contact`
  asserts both halves: the four pad boxes compile to `(0.002, 1.0)` and the
  jaw *shell* meshes beside them keep the overlay `(0.01, 1.0)` (which is the
  proof the default was not edited). Unit test passes.

### 14.2 Measured penetration and peak forces (offline replay, exact derived scene)

Same replay method as the M17 trace (`~/.ros/sisyphus_derived_scene.xml`, the
file the sim actually loaded in the test run below; same base pose, arm seed
and jaw preload; zero-tilt vertical pad lift). Per-step contact trace gives:

| | M17 (`solref 0.01 1.0`) | M18 (`solref 0.002 1.0`) |
|---|---|---|
| peak pad-part normal force | 50.9 N | **68.7 N** |
| peak tangential force | 20.5 N | **45.8 N** |
| peak penetration | 3.10 mm | **7.09 mm** |
| peak ft/fn | 1.10 (saturated) | **1.10 (saturated)** |
| part rise | 0.0 mm | **0.0 mm** |

The friction ratio sits exactly at the `mu = 1.1` cap in both cases: the
contact is **sliding**, and the coefficient is not what limits it. Stiffening
the constraint raised the normal force and the penetration but did not change
the outcome: the pads still climb the part's 20 mm-tall faces and off it.

**Implication for M18 item 2.** 7.09 mm of penetration on a 10 mm-thick pad is
70 % compression under 69 N -- not credible for rubber/TPU over a rigid
backing. At these effective masses MuJoCo's soft-constraint time constant maps
to a much lower contact stiffness than the material's k would, so reaching
mm-scale penetration would need a `solref` well below 1 ms. That is the
"model, not the number" signal M18 calls out: the residual failure is in the
grasp geometry / approach, not in a plausible pad stiffness.

### 14.3 The real stack (the gate): unchanged failure, rotation worse

`test_grasp_sequence.py` (full module, this worktree, after `pixi run build`):
**1 failed, 17 passed in 180.31 s**. The failure is
`test_grasp_holds_through_lift_and_carry`, unweakened:

* the sequence completed and the close still stalls on the part (the
  pad-bearing check passes: both pads on opposite faces);
* drift **0.0709 m / 18.5 deg** (limits 0.015 m / 15 deg) -- translation about
  the same as M17, rotation **worse** (4.5 -> 18.5 deg: the stiffer contact
  feeds more reaction into the position-controlled arm);
* world displacement **0.0031 m** (need >= 0.10 m): the part is left on its
  support, exactly as in M17.

### 14.4 Stop condition (M18 item 3)

**Bounded attempt used; the part does not lift.** Per M18: no iteration, no
scope widening to pad geometry, no assertion/tolerance changed, no
attach-on-close. The measured penetration shows a stiffer pad would not be
credible, so the remaining lever is the model (pad/face geometry relative to
the 20 mm part height, or the approach), which is a manager/design decision.

### 14.5 State

`pixi run build` green (19 packages). The pad unit test passes. The acceptance
module is red (1 failed, 17 passed). The full `pixi run test` gate was **not**
run (it is the green-path gate; the acceptance test is red). `scripts/test_baseline.json`
unchanged; on a green gate it would rise `robot_description` 96 -> 97 from the
pad-contact test.

## 15. Resume-9 (2026-10-19) — RULING M19: M18 reverted, pad raised along the lift axis; bounded attempt exhausted, the part still does not lift

### 15.1 The M18 revert (RULING M19 item 1)

The per-pad `solref = (0.002, 1.0)` is removed; the four pad boxes again
inherit the overlay default `(0.01, 1.0)` (`mjcf/overlay.xml:55`). The M17
friction is untouched: the derived pad geom reads

```
<geom size="0.015 0.01 0.005" pos="0.0962 0 ±0.045" type="box"
      condim="6" friction="1.1 0.05 0.002"/>
```

`_set_gripper_pad_contact` is back to `_set_gripper_pad_friction`
(`mjcf_model.py:333`, called at `:603`); it stamps friction + condim and
nothing else, so the pad keeps whatever `solref` its default gives. The
module docstring records why M18 was reverted (7.09 mm penetration on a
10 mm pad = 70 % compression, and rotation worse at 18.5 deg).

### 15.2 The pad geometry (RULING M19 item 2)

**One edit: `src/robot_description/urdf/gripper.xacro:128`** —
`fingertip_x 0.02 -> 0.03` (the fingertip box is 30 x 20 x 10 mm). Nothing
else: `fingertip_y` (20 mm width), `fingertip_z` (10 mm thickness), the jaw
shell meshes, the arm, the mount, the joint limits and the grip aperture are
unchanged. Derived MJCF pad boxes: `size="0.015 0.01 0.005"`, x span
0.0812-0.1112 m.

**Which axis, determined from the derived MJCF, not assumed.** At the verified
grasp configuration (the M17/M18 replay pose: base + arm + jaws), the pad
box's world axes are:

| pad local axis | half-extent | world direction | |up| |
|---|---|---|---|
| x (along the finger) | 0.01 -> **0.015** | (0.43, 0.11, -0.90) | **0.896** |
| y (width/tuck) | 0.01 | (-0.88, 0.27, -0.39) | 0.387 |
| z (thickness/pinch) | 0.005 | (0.20, 0.96, 0.22) | 0.217 |

So the lift/vertical axis is the pad's **local x** — the finger's long axis —
and the 20 mm pad face that the part's 20 mm-tall faces bear on is the x-y
plane. The M19 ruling's "10 mm tall" is the pad's *thickness* (local z, the
pinch axis), not its lift-axis extent; the lift-axis extent was already
20 mm. Growing z was not an option: z is the closed-gap axis, so 5 mm more
thickness would shift each pad's inner face 5 mm inward and silently change
the **grip aperture**. The one dimension that adds engagement along the lift
axis without touching the aperture is x. This grows the contact face from
20 x 20 mm to 30 x 20 mm — the "keep the 20x20 mm footprint unless justified"
clause is used, and the justification is the same one that makes the change
physical at all: the pad lies along the *finger*, and a real SO-101 finger's
pad band is most of its inner face (the jaw is ~0.1 m long; the pad sits
0.046 m from the pivot). **ESTIMATED**, like every other sim constant; D26
makes the fingertip a swappable link (fin-ray upgrade path), so pad geometry
is a designed degree of freedom.

**No new collision.** `mj_geomDistance` on the derived scene against every
other right-gripper geom, at jaw angles -1.5 / -0.35 / -0.28 / -0.2454 / 0:
no negative distance anywhere. The closest pad-to-anything at the closed
angle is 42 mm (pad-to-opposite-pad) and 42 mm (pad-to-wrist box); at fully
closed (q=0) the two pads touch at exactly 0.0 (their faces are designed to
meet) and the nearest other geom is the wrist box at 27.5 mm (was 29.8 mm at
20 mm pads). The approach is unaffected (the pads are narrower, not wider,
in the pinch direction).

### 15.3 Measured outcome — the part still does not lift

`test_grasp_sequence.py` (full module, this worktree, built): **1 failed, 17
passed in 200.26 s**. The sequence completed; the pad-bearing check passed
(the close still stalls on the part); the failure is
`test_grasp_holds_through_lift_and_carry`, unweakened:

```
object in the gripper frame: after close 0.1681 m / 106.8 deg;
after carry 0.2372 m / 124.3 deg; drift 0.0691 m / 17.5 deg;
world displacement 0.0009 m; sequence 161.4 s
```

| | M17 | M18 | **M19** |
|---|---|---|---|
| drift translation | 0.0747 m | 0.0709 m | **0.0691 m** |
| drift rotation | 4.5 deg | 18.5 deg | **17.5 deg** |
| world displacement | 0.0050 m | 0.0031 m | **0.0009 m** |

Limits: drift <= 0.015 m / 15 deg, displacement >= 0.10 m. The part is still
left on its support (0.9 mm of displacement), so **the pad height did not
change the outcome**. This is consistent with the M17 trace's mechanism: the
pad/part contact runs at the friction cap (`ft/fn = 1.10`, i.e. sliding), and
Coulomb friction does not depend on contact area, so a longer pad delays the
geometric loss of contact but does not stop the part sliding down between the
pads. Extra pad height can only help a contact that is *held* and running out
of face; this one is sliding.

### 15.4 Stop condition (RULING M19 item 5)

**Bounded attempt used; the part does not lift.** Per M19: no iteration, no
further scope widening, no assertion or tolerance changed, no
attach-on-close. The branch is not green; the full `pixi run test` gate was
**not** run (it is the green-path gate). `scripts/test_baseline.json` is
unchanged; on a green gate `robot_description` would rise 96 -> 97 from the
pad-contact test. Next step is the manager's: re-scope PR-B with the
grasp/contact model as a documented follow-up (the friction constraint is
sliding, which is not a geometry problem).

### 15.5 State

`pixi run build` green (19 packages). Pad unit test green
(`test_mjcf_model.py`, 13 passed) asserting: pad friction/condim, the
30x20x10 mm pad size, the pad's default `solref (0.01, 1.0)`, and the jaw
shell's overlay defaults. Acceptance module red as above. Docs-only changes
alongside it. No PR opened.
