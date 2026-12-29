# Base tip-over stability envelope — pre-purchase measurements (issue #186)

Companion to `src/robot_backends/test/test_base_stability.py` (merged in PR
#205; CI `test.yml` run `52412849405` and `nightly.yml` run `52412856647` both
green on commit `6f4704b`). Nothing on this page replaces physical bench
verification before hardware purchase.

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

27 cells = all combinations of:

- **Column height:** `0.3 m`, `0.6 m`, `1.2 m` (full model travel `0–1.2 m`)
- **Arm pose:** `both_zero` (all arm joints `0`), `both_reach` (both arms at
  35 % of `shoulder_lift` and `elbow_flex` joint range), `left_reach` (left arm
  at 35 % reach, right arm at zero)
- **Held payload on left wrist:** `0.0 kg`, `0.25 kg`, `0.5 kg` (applied as
  steady downward `m*g` force on `left_wrist_roll` and included in whole-body
  CoM weighting)
- **Profile:** 0.4 s settle then 1.0 s hold; base wheel velocity targets `0`.

**Result: all 27 cells passed CI on both tiers** (`max_tilt < 5°`,
`min_margin >= 10 mm`, column held within 20 mm, zero warnings/blowups).

### Forward acceleration sweep (`test_stability_envelope_forward_base_accel_stays_upright`)

12 cells = all combinations of:

- **Column height:** `0.3 m`, `1.2 m`
- **Arm pose:** `both_zero`, `both_reach`, `left_reach`
- **Held payload:** `0.0 kg`, `0.25 kg`
- **Accel profile:** 0.6 s trapezoidal horizontal `+x` external force pulse on
  base (`0.2 s` ramp to peak, `0.2 s` plateau, `0.2 s` ramp down) at peak
  `1.0 m/s²` times total robot+payload mass, then `1.0 s` settle.

**Result: all 12 cells passed CI on both tiers** under the same four bounds.

## Not yet certified by this matrix (tracked follow-up before closing #186)

Do **not** read the table above as certifying these untested corners:

- Base **yaw transients** and braking / negative-`x` accel and **lateral (`+y`/`−y`)
  accel** (only forward `+x` accel was swept in #205).
- Dynamic accel at **`column = 0.6 m`**, at **`payload = 0.5 kg`**, or at accel
  rates above `1.0 m/s²` (`omni_base_controller` accel caps vs measured wheel
  slip need a matched ramp test).
- Sim-to-real shift: real chassis mass/COM, tyre/roller friction and STS3215
  holding stiffness are not the in-process stand-in values below.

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
   `RM1605` ball-screw lift has far higher effective stiffness / self-locking
   behaviour than that placeholder spring. PR #205's sweep therefore applies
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

Until physical bench validation confirms real chassis mass, CoM height and
wheel grip, treat the following as **preliminary conservative command caps**
for the `RobotBackend` / `omni_base_controller` layer, not hardware ratings:

- **Base moving (`NavigateToLocation` / `navigate_to`):** limit `column_lift`
  command to **`<= 0.6 m`** and keep base linear accel `<= 0.5 m/s²` while
  arms are above `both_zero` or carrying > 0.15 kg. Only command `0.6–1.2 m`
  column at standstill (arms unextended or payload `<= 0.25 kg` below the
  `1.2 m` + `0.25 kg` cells verified above).
- **Payload while moving:** cap held payload command assumptions at **`0.25 kg`**
  until `0.5 kg` dynamic accel cells and lateral/yaw transients pass CI and
  SO-101 real-pinch retention is verified (#162 / #192). Static `0.5 kg` passed
  at all three column heights tested.
- **Column lift speed under load:** respect URDF `column_lift_velocity`
  (`0.25 m/s` currently marked ESTIMATED in `column.xacro` — verify against
  real ball-screw + STS3215 drive on bench, since real multi-turn `STEP` mode
  speed is set by motor step rate per second).

## Pre-purchase geometry and BOM recommendations (link to #187)

1. **Keep heavy mass low and centred in the support triangle.** Mount the
   battery and any ballast inside the triangle of the three wheel contact
   centres, low in the chassis (not high on the column): the static CoM front
   margin at full `1.2 m` column with arms at zero is already small (~3.1 cm
   reported in `spec.md` #80), so adding high forward mass at `1.2 m` directly
   eats static tip margin.
2. **Confirm rail block / screw mass before order.** BOM candidate `HGR20`
   `600 mm` rail + `RM1605` screw + four blocks + motor bracket puts several
   kg into the mast base — favourable for static base stability if fixed at
   chassis level (`column_rail` bottom), unfavourable if hung high on a
   moving carriage. Keep screw drive mass at the chassis base, not the carriage.
   Reconcile the `600 mm` rail / ~`0.50 m` usable stroke vs `1.2 m` URDF travel
   mismatch under **#185** before ordering — a `0.5 m` real stroke also reduces
   maximum column height at which the robot can be driven.
3. **Hardware E-stop and power cutoff** (BOM v1.1 E1) are independent of tip
   envelope: a dynamic tip risk must not rely on software velocity ramping
   alone to stop base motion.
