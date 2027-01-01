# Base tip-over stability envelope — pre-purchase measurements (issue #186)

Companion to `src/robot_backends/test/test_base_stability.py` (PRs #205 and #218
plus the 0.15 kg static payload row; CI `test.yml` run `52412849405` and
`nightly.yml` run `52412856647` green on #205; #218 `test.yml` run `52415403555`
green and its `nightly.yml` run `52415403021` reporting `robot_backends/pytest.xml:
125 tests, 0 errors, 0 failures, 0 skipped` — that `nightly` run had 2 unrelated
pre-existing flaky `pick_and_place` failures on unmodified `main` grasp code,
tracked in #162). Nothing on this page replaces physical bench
verification before hardware purchase.

> **Travel reconciliation note (#185):** sweep tables below were originally
> measured with model travel `0.0–1.20 m` (column literals `0.3/0.6/1.2`).
> Issue #185 reconciles model travel to `0.00–0.45 m` on the BOM 600 mm rail
> and updates the test column tuples to span `0.0–0.45 m` with identical
> bounds; run IDs above cite the pre-reconciliation green runs.

## What CI asserts (hard pass/fail bounds, not report-only)

Every tested cell runs on the in-process MuJoCo model with a static floor
plane (`FLOOR_BODIES`), auto-reset **disabled** on the private test model
(so a solver blowup can never silently call `mj_resetData` and fake a calm
result), and fails unless **all** of the following hold simultaneously:

| Bound | Value | Meaning |
|---|---|---|
| `max_tilt` | `< 5.0°` | Peak `base_link` tilt angle at any timestep in the cell |
| `min_margin_m` | `>= 0.010 m` | Minimum signed CoM XY margin inside the 3-wheel-centre support triangle over the whole cell (CoM never leaves support polygon; ≥ 10 mm margin at closest approach) |
| `abs(col_end - column)` | `<= 0.02 m` | Column actually stayed at its commanded height (within 2 cm at end; `col_min`/`col_max` also traced) |
| `blowup` / `warnings` | empty | No non-finite state, no `qacc > 1e6` blowup, zero MuJoCo `data.warning` entries |

## Tested matrix and status

### Static sweep (`test_stability_envelope_static_columns_reaches_and_payloads`)

36 cells = all combinations of:

- **Column height:** `0.0 m` (lower endpoint, covered in #218), `0.3 m`, `0.6 m`
  (mid), `1.2 m` (max model travel) — together covering the issue's exact
  `(0.0, mid, max)` endpoints with `0.0` and `1.2` tested at all poses.
  Specifically: `0.0` column is swept in the corner test (6 cells at payloads
  `0.0`/`0.5 kg`), and `0.3/0.6/1.2 m` are swept here at all 4 payloads below.
- **Arm pose:** `both_zero` (all arm joints `0`), `both_reach` (both arms at
  35 % of `shoulder_lift` and `elbow_flex` joint range), `left_reach` (left arm
  at 35 % reach, right arm at zero).
- **Held payload on left wrist:** `0.0 kg`, **`0.15 kg`**, `0.25 kg`, `0.5 kg`
  (exact issue Ask payload set including `0.15 kg`; applied as steady downward
  `m*g` force on `left_wrist_roll` and included in whole-body CoM weighting).
- **Profile:** 0.4 s settle then 1.0 s hold; base wheel velocity targets `0`.

### Forward acceleration sweep (`test_stability_envelope_forward_base_accel_stays_upright`)

12 cells = all combinations of:

- **Column height:** `0.3 m`, `1.2 m`
- **Arm pose:** `both_zero`, `both_reach`, `left_reach`
- **Held payload:** `0.0 kg`, `0.25 kg`
- **Accel profile:** 0.6 s trapezoidal horizontal `+x` external force pulse on
  base (`0.2 s` ramp to peak, `0.2 s` plateau, `0.2 s` ramp down) at peak
  `1.0 m/s²` times total robot+payload mass, then `1.0 s` settle.

### Remaining envelope corners (`test_stability_envelope_yaw_lateral_braking_and_corners_upright`, PR #218)

32 additional cells verified green on **both** PR `test.yml` and full `nightly`
(`robot_backends` 125 tests, 0 failures on `nightly` run `52415403021`):

- **Column `0.0 m` static (6 cells):** `both_zero`/`both_reach`/`left_reach` ×
  `0.0` and `0.5 kg` payload at `column = 0.0 m` lower travel endpoint.
- **Yaw transients (8 cells):** column `0.3`/`1.2 m` × `both_zero`/`both_reach` ×
  payload `0.0`/`0.25 kg`, 0.6 s trapezoidal yaw torque pulse targeting
  angular accel `2.0 rad/s²` on representative `I_eff = 0.08·M` (`I_eff` kg·m²
  per kg of effective mass).
- **Lateral `+y` accel (12 cells):** column `0.3`/`0.6`/`1.2 m` × `both_reach`/
  `left_reach` × payload `0.0`/`0.25 kg` at `1.0 m/s²` peak lateral accel
  (also covers `0.6 m` column dynamically).
- **Braking / reverse `−x` accel (2 cells):** column `0.3`/`1.2 m`, `both_reach`,
  `0.25 kg` payload at `-1.0 m/s²` reverse accel.
- **`0.5 kg` dynamic forward accel (4 cells):** column `0.6`/`1.2 m` ×
  `both_zero`/`both_reach` at `0.5 kg` payload and `1.0 m/s²` forward accel.

**Result: every cell above enforces the strict pass/fail table bounds and passed
CI.** For `0.15 kg` static cells added with this note update, CI runs on this PR
(`test.yml` + `nightly.yml`) verify them with the identical bounds.

## Envelope boundaries NOT claimed by this matrix

Do not extrapolate the table to conditions outside the tested cells:

- Accel rates **above `1.0 m/s²`** linear (`2.0 rad/s²` yaw torque accel above),
  payloads **above `0.5 kg`**, or combinations like `0.5 kg` payload under
  lateral `+y` accel at `1.2 m` column (only forward `0.5 kg` at `0.6`/`1.2 m`
  was added in #218; static `0.5 kg` passed everywhere).
- Sim-to-real shift: real chassis mass/CoM height, tyre/roller contact friction
  and real STS3215 servo holding stiffness are not the in-process stand-in values.

## Important model limitations discovered during #186 (pre-purchase and sim roadmap facts)

1. **Placeholder actuator damping caused silent sim auto-reset.**
   `overlay.xml` ships `<position kp="100"/>` with **no `kv`/`dampratio`**
   (deliberately omitted so `dfki-ric`'s classifier does not fall back to
   plugin PID). On tiny gripper-jaw inertias, an undamped `kp=100` spring has
   `ω_n·dt > 2` and diverges numerically within ~50–150 steps, which makes
   MuJoCo call `mj_resetData` (`mjDSBL_AUTORESET` default on). `mj_resetData`
   **zeroes `data.ctrl`** and resets `qpos` to `qpos0`. After reset, `ctrl == qpos`
   on position actuators so no further blowup occurs and the column sits at
   `0`. Consequence: the earlier pre-#205 column hold test (only checking base
   tilt) could pass on a **reset, collapsed column at `0`**.
2. **Column static gravity droop at placeholder gain.** Even without
   instability, `kp=100` N/m on the ~5.2 kg lifted column+arms mass droops
   ~`0.5 m` (`1.2` target settled at ~`0.686 m` when unassisted). A real
   ball-screw lift with the selected 20 mm-lead SFS1620 and E7 fail-safe brake
   has far higher effective stiffness/holding than that placeholder spring but is
   backdrivable unpowered (the brake holds it). PR #205's sweep therefore applies
   test-private servo holds on its in-memory model only (`implicitfast`
   integrator, explicit viscous damping on position actuators, and a stiff
   damped column PD hold `kp=20000, kv=1000`), keeping production `overlay.xml`
   byte-identical. Real STS3215 column torque/lead holding stiffness and arm
   servo stiffness must replace these placeholders in sim roadmap #4 before
   servo sag itself is claimed verified.
3. **Stand-in chassis inertial and bare wheel hubs in this model.**
   `_wrap_base_freejoint` adds `<inertial mass="6.0" diaginertia="0.1 0.1 0.1">`
   stand-in values (PR2 teleport seam, not a weighed chassis), and
   `load_mjcf_model_with_scene` does not add the rim rollers used by the
   drivable `write_mjcf_model` path. These bounds are **in-process model bounds**,
   not bench-verified hardware ratings.

## Provisional safe operating envelope (software caps until bench check)

In-process sim now passes static `0.5 kg` at all column heights and dynamic
forward `0.5 kg` / `1.0 m/s²`, lateral `0.25 kg` / `1.0 m/s²`, braking and yaw
pulses under the strict bounds above. Because chassis inertial and wheel
contact in this in-process model are still stand-ins (below), keep these
conservative **pre-bench hardware** command caps until physical bench runs
confirm them:

- **Base moving (`NavigateToLocation` / `navigate_to`):** cap `column_lift` at
  **`<= 0.6 m`** and linear accel at **`<= 0.5 m/s²`** with arms above `both_zero`
  or payload `> 0.15 kg` (all well inside CI-certified cells with margin below
  the tested `1.0 m/s²` limit). Full `0.6–1.2 m` column only at standstill or
  gentle straight motion (`<= 0.3 m/s²`) until real-chassis bench check.
- **Payload while moving:** cap held payload assumptions at **`<= 0.25 kg`**
  until real SO-101 pinch retention and real base mass/grip are bench-verified
  (#162/#192 and bench test), even though `0.5 kg` passed in-process forward
  dynamics.
- **Column lift speed:** respect URDF `column_lift_velocity` **`0.015 m/s`**
  capability / `limits.yaml` **`0.012 m/s`** policy (v1.2 #185 decision:
  STS3215 on 20 mm-lead SFS1620; ~30 s full 0.45 m stroke, vs the rejected
  3.75 mm/s 5 mm-lead configuration).

## Pre-purchase geometry and BOM recommendations (link to #187)

1. **Keep heavy mass low and centred in the support triangle.** Mount the
   battery and any ballast inside the triangle of the three wheel contact
   centres, low in the chassis (not high on the column): the static CoM front
   margin at full `1.2 m` column with arms at zero is already small (~3.1 cm
   reported in `spec.md` #80), so adding high forward mass at `1.2 m` directly
   eats static tip margin.
2. **Confirm rail block / screw mass before order.** BOM candidate `HGR20`
   `600 mm` rail + `SFS1620` 20 mm-lead screw + four blocks + motor bracket puts
   several kg into the mast base — favourable for static base stability if fixed
   at chassis level (`column_rail` bottom), unfavourable if hung high on a
   moving carriage. Keep screw drive mass at the chassis base, not the carriage.
   The `600 mm` rail / ~`0.50 m` usable stroke vs `0.45 m` model travel is
   reconciled (#185); a `0.45 m` real stroke also limits maximum column height
   at which the robot can be driven.
3. **Hardware E-stop and power cutoff** (BOM v1.1 E1) are independent of tip
   envelope: a dynamic tip risk must not rely on software velocity ramping
   alone to stop base motion.
