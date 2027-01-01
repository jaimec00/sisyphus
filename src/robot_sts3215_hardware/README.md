# `robot_sts3215_hardware` — STS3215 `ros2_control` interface and bench bring-up

C++ `ros2_control` `SystemInterface` plugin (`robot_sts3215_hardware/St3215System`)
for Feetech STS3215 serial bus servos (issue #196). Pure protocol/safety/column
models are compiled into both the plugin and `libsts3215_safety_ctypes.so`, which
fast-tier pytest exercises via `ctypes` with **zero hardware and zero skips**.

## What is implemented and CI-verified today

* **16 physical servos, 2 state-only mimics (18 URDF joints).**
  `<side>_gripper_mirror` joints are linkage mirrors (`mimic_of` + `mimic_multiplier`
  `-1.0`), must declare **no** command interfaces (load fails closed if they do),
  never receive bus writes, and mirror measured state (`mimic_state`) on read.
  Duplicate `(bus, servo_id)` pairs are rejected at `on_init`.
* **Operating modes (`Mode` register 33, set on bus open, fail-closed on error):**
  * wheels (`base_*_wheel`): `mode=velocity` -> Feetech mode `1`, writes `Goal_Speed`
    addr `46` (sign-mag bit 15), SI `rad/s` converted via `4095 / (2*pi)`;
  * column (`column_lift`): `mode=step` -> Feetech mode `3` (`STEP`), writes
    relative step deltas to addr `42` (sign-mag bit 15) in exact step-quantised
    SI increments, chunked to `<= max_linear_step_m` (default `0.02 m`, one
    revolution) per control cycle. Required because one single-turn revolution
    on the selected `20 mm` SFS1620 lead is `20 mm` of column travel (`22.5`
    motor revolutions across the `0.45 m` model travel).
    **Bench caveat (D29):** `20 mm` screw lead is the v1.2 selected-part
    decision — measure the delivered screw pitch and direction on the bench
    before enabling travel;
  * arms and driven grippers: `mode=position` -> Feetech mode `0` (position),
    writes `Goal_Position` addr `42`.
* **Position STEP multi-turn integration and anchor (`initial_position`).**
  On serial read, single-turn `Present_Position` (addr `56`, bit 15 sign-mag)
  deltas are unwrapped across `0/4095` (`d in (-2048, 2048]`) and integrated into
  `pos_state_` starting from `<param name="initial_position">` (default in
  `sts3215.ros2_control.xml` is `0.3 m`).
  **Non-negotiable bench rule:** STEP-mode column position state is relative to
  `initial_position` at serial `configure()` time. It is **not** absolute across
  power cycles. Home the column to its physical limit switch *before* starting
  position controllers on it, and set `initial_position` to the post-homing
  measured position (or start with column at the measured home reference).
* **Watchdog and safe reset/hold (`sts3215_safety.hpp`):**
  * `CommandWatchdog` (`watchdog_timeout_s` default `0.2 s`, `max_comm_errors`
    default `3`): starts in `kInit` and allows **no** motion until a fresh command
    sequence after reset arrives inside the deadline.
  * Trip conditions: deadline exceeded without fresh command, `comm_error_streak`
    >= `max_comm_errors`, or invalid watchdog parameters. Trip is **latched** —
    late commands never clear it.
  * On trip (`force_trip` / watchdog trip): wheel velocity joints are commanded
    `0.0` rad/s (never left driving on last Twist); position/STEP joints hold
    **measured** position clamped to `[soft_min, soft_max]` (never jump to seed).
  * `on_activate` / `reset_to_hold` = hold current measured positions (`pos_cmd =
    pos`, `vel_cmd = 0.0`) and require a command sequence strictly greater than
    `write_seq_` at reset before running. `on_deactivate` dispatches a best-effort
    safe stop (`tripped=1` semantics: zero wheel velocity + measured hold) before
    closing serial ports.
  * Soft clamps: position/STEP commands clamped to `[soft_min, soft_max]`; velocity
    commands clamped to `[-max_velocity, +max_velocity]`; soft limits sit strictly
    inside mechanical endstops (`column_lift` `0.005..0.445 m` inside `0.0..0.45 m`).
* **C++ column homing and limit-switch core (`column_safety.hpp`).**
  * `unwrap_single_turn_delta` / `MultiTurnTracker`: exact C++ parity with
    `robot_hardware_sts3215.mapping` (`reanchor()` absorbs `0x0A` turn-count
    resets without integrating a turn jump).
  * `endstop_clamp_position_m` / `endstop_clamp_velocity_mps`: limit-switch stop
    handling — a pressed switch blocks motion *into* the endstop while still
    allowing retreat *away* from it; both switches pressed (wiring fault) holds
    measured position / zero velocity; non-finite values are refused.
  * `ColumnHomingMachine`: `idle -> seek_fast -> backoff -> seek_slow -> homed`
    with `fault` on any phase/total timeout, backwards clock, non-finite sample,
    stuck switch after full backoff, or excessive seek travel without switch.
    Fault always outputs `0.0 m/s` immediately. Approaching with switch already
    pressed starts in `backoff`.
    *Bench note:* the homing machine and endstop clamps are unit-tested pure C++
    cores (cross-checked tick-by-tick against the Python reference); wiring E2
    physical switch GPIO into the homing loop at bring-up is a bench integration
    step (switch electrical interface depends on chosen GPIO/MCU front end).
* **What is NOT yet done:** physical hardware has not been purchased or
  bench-commissioned; there is no direct Python `RealBackend` skill adapter on
  `robot_mcp` yet (`--backend ros` targets ROS sim). STS3215 current/torque
  feedback (`present_load` addr 60 sign_bit 10 vs `present_current` addr 69) is
  read-capable on the bus but **not** calibrated to Newtons yet — jaw normal
  force limits (`gripper.max_force: 40 N`) require bench load-cell calibration
  before real contact force claims (#189).

## Bus and URDF configuration (`sts3215.ros2_control.xml`)

Default 3-bus plan (`hardware-bom.md`):

| Bus key | Serial bus | Servo IDs | Joints |
|---|---|---|---|
| `left_arm` | USB-TTL adapter A | `11`–`16` | left arm 5 joints + `left_gripper` (mirror is state-only) |
| `right_arm` | USB-TTL adapter B | `21`–`26` | right arm 5 joints + `right_gripper` (mirror is state-only) |
| `base_column` | USB-TTL adapter C | `31`–`34` | 3 wheels (`31,32,33`) + `column_lift` (`34`) |

Hardware `<param>` values for `St3215System`:

| Param | Default | Meaning |
|---|---|---|
| `transport` | `fake` | `fake` (in-memory CI transport) or `serial` (POSIX termios serial) |
| `watchdog_timeout_s` | `0.2` | command deadline (s), must be > 0 |
| `max_comm_errors` | `3` | consecutive serial read/write failure streak that trips |
| `baudrate` | `1000000` | serial baud rate |
| `serial_port` | `""` | fallback serial device path for all buses |
| `port_<bus_key>` | `serial_port` | per-bus device override: `port_left_arm`, `port_right_arm`, `port_base_column` |
| `max_linear_step_m` | `0.02` | max column STEP chunk in metres per write tick |

Joint `<param>` values: `servo_id`, `bus`, `mode` (`velocity` | `position` |
`step`), `direction` (`±1`), `soft_min`, `soft_max`, `max_velocity`,
`lead_m_per_rev` (column, default `0.020`), `zero_servo_steps` (revolute joints,
default `2048`), `initial_position` (position/STEP anchor), and on mirrors
`mimic_of`, `mimic_multiplier`, `mimic_offset`.

For real launches use `/dev/serial/by-id/...` paths (never raw `/dev/ttyUSB*`
indices, which reorder on reconnect) and refuse duplicate device paths across
bus keys.

## Bench bring-up order (hardware-in-the-loop, operator present)

**External non-negotiables before applying servo power:**

1. **Physical E-stop (`E1`) wired fail-safe:** NC mushroom-button coil holding a
   DC-rated contactor/relay; E-stop contact in its **NO** contacts interrupts
   **12 V servo power**. Pressing E-stop, wire break, or power loss drops servo
   12 V regardless of software (`hardware-bom.md` E1). Never pass servo current
   through the E-stop button contacts.
2. **Current-limited bench PSU** sized below stall ceilings during first tests
   (single servo stall `2.7 A` @ 12 V; bus ceilings: arm `16.2 A`, base+column
   `10.8 A`). For a single-servo bench test set PSU current limit to **~`2–3 A`**;
   for a single arm bus test start at **`4–6 A`** (never rely on the robot's
   onboard supply for first bench tests).
3. **One servo at a time on the bus for re-ID.** Factory kits ship overlapping IDs
   (commonly `1`–`6`). Chaining un-re-ID'd kits causes bus collisions and can
   write two servos to the same ID.
4. **Ball-screw column drop hazard:** a ball screw can backdrive under gravity
   when torque is off. The selected 20 mm lead makes this worse than 5 mm;
   **E7 fail-safe brake is required** (normally closed, 12 V coil on the switched
   servo bus, >=0.5 N·m) and must be tested engaged before first power-on. Until
   E7 is fitted, keep the column supported/clamped before releasing torque and
   never leave it unsupported. `--torque-off-on-exit` is off by default in the
   HIL tool (holds measured position instead); prefer PSU/E-stop cutoff.

### Step-by-step bench sequence

1. Plug **one** STS3215 into one USB-TTL adapter, common GND with the current-limited
   12 V PSU, adapter DIP/jumper set for TTL single-bus half-duplex (per adapter
   manual). User in `dialout` group (or udev rule) for serial access.
2. Dry-run self-check of the installed HIL script (no serial port opened):

   ```bash
   ros2 run robot_sts3215_hardware hil_sts3215_smoke.py --self-test
   ```

3. Read-only scan (no motion, no torque writes):

   ```bash
   ros2 run robot_sts3215_hardware hil_sts3215_smoke.py \
     --action scan --port /dev/serial/by-id/usb-FTDI_... \
     --i-am-present-with-estop --psu-current-limit-a 3.0 --scan-min 1 --scan-max 20
   ```

4. Re-ID that single servo to its planned bus ID (script verifies on the wire that
   **exactly one** ID responds before writing; disables torque addr 40 first;
   never sends factory reset `0x06`):

   ```bash
   ros2 run robot_sts3215_hardware hil_sts3215_smoke.py \
     --action reid --port /dev/serial/by-id/usb-FTDI_... \
     --i-am-present-with-estop --psu-current-limit-a 3.0 \
     --confirm-single-servo-connected --new-id 11
   ```

   Repeat for every servo (`11`–`16` left arm, `21`–`26` right arm, `31`–`34` base/
   column), one at a time, then chain each bus and run read-only `scan` to confirm
   all expected IDs and unique IDs on that bus.
5. Tiny bounded position jog on one **position-mode** (`Mode` register `33 == 0`)
   arm/gripper servo (`jog` refuses wheel IDs `31`–`33`, refuses any servo whose
   live mode register is not `0`, caps `|delta_deg| <= 10`, steps `<= 1°` by default,
   aborts on `> 350` step tracking error, returns to start position and holds
   measured position on exit):

   ```bash
   ros2 run robot_sts3215_hardware hil_sts3215_smoke.py \
     --action jog --port /dev/serial/by-id/usb-FTDI_... \
     --i-am-present-with-estop --psu-current-limit-a 5.0 \
     --servo-id 11 --delta-deg 3 --step-deg 1
   ```

6. **Column STEP mode and homing bench verification:**
   * Put column servo `34` in STEP mode (`Mode` register `33 = 3`, done by plugin
     `configure()` on open).
   * Measure effective serial sync-read + write cycle rate on Bus C (`4` servos).
     Multi-turn unwrap requires `< 0.5` motor rev (`2048` steps = `10 mm` linear
     on 20 mm lead) per read sample: `ColumnHomingMachine` defaults
     `fast = 0.012 m/s` (15 mm/s max no-load; ~0.6 rev/s) move `~0.012` rev
     (`~50` steps) per `20 ms` tick at `50 Hz` (>100× under half-turn). Verify
     sustained poll rate on the bench and construct `ColumnHomingMachine` with
     lower speeds if the measured screw drive differs; the E7 normally-closed
     brake must release before motion and engages automatically when the
     switched 12 V bus drops.
   * Verify E2 bottom limit switch input transitions 0 -> 1 reliably by hand before
     commanding motion; run `seek_fast -> backoff -> seek_slow` toward the bottom
     switch with a watchdog armed and E-stop hand ready. On `homed`, record switch
     edge position, set `initial_position` to the post-homing position and verify
     soft limits `[0.005, 0.445]` inside mechanical stops (`0.0` / `0.45`).
   * Verify limit-switch stop handling: with bottom switch pressed, commands into
     the switch are clamped to measured/zero velocity while retreat commands are
     accepted (`endstop_clamp_position_m` / `endstop_clamp_velocity_mps`).
   * Feetech `0x0A` turn-count reset is safe for calibration if needed (preserves
     EEPROM ID/limits — **never** `0x06`); call `MultiTurnTracker::reanchor` after
     any turn-count reset so no whole-turn jump is integrated.
7. `ros2_control` serial bring-up with `controller_manager` (`ros2_control_node`):
   * Expand robot URDF with `<ros2_control>` block (`sts3215.ros2_control.xml`),
     set `transport=serial`, `port_left_arm` / `port_right_arm` /
     `port_base_column` to `/dev/serial/by-id/...` paths and verified `soft_min`/
     `soft_max`/`initial_position` values.
   * `on_activate` holds measured position and zero wheel velocity; command
     controllers only after verifying joint state readback matches measured
     positions. Physical E-stop must be tested by operator during idle hold to
     confirm 12 V power actually drops at the servo bus.

## CI verification (no hardware, no skips)

Fast tier (`test.yml`, `BUILD_TESTING=OFF` safe via unconditional
`enable_testing()` + `ament_add_pytest_test`) runs:

* `test_safety_core_ctypes.py` — C++ clamps, mimic state mapping, watchdog states,
  safe commands, sync write/read golden packet vectors via `ctypes`.
* `test_column_safety_ctypes.py` — C++ `MultiTurnTracker` (`90`-revolution round
  trip + `reanchor` + Python parity), `endstop_clamp_*` and `ColumnHomingMachine`
  (happy path, stuck switch, missing switch, phase/total timeouts, backwards
  clock, non-finite, invalid params, restart — cross-checked against Python
  reference tick-by-tick).
* `test_ros2_control_launch_fake.py` — real `controller_manager` `ros2_control_node`
  + spawners loading `St3215System` on `transport=fake` through full lifecycle,
  mimic refusal cases, domain bands `< 232`.
* `test_hil_smoke_dryrun.py` — installed HIL script `--self-test`, subprocess
  interlock refusals (exit 2 before serial), byte-for-byte protocol parity with
  `robot_hardware_sts3215.protocol`, fake serial bus re-ID/jog safety checks.
