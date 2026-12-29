# Hardware BOM — first body (v1.1, pre-purchase readiness draft)

**Status: candidate parts list — revised v1.1 on 2026-12-28 (roadmap #197 / #187).**
This is a candidate list for a first physical robot matching the body the sim
models. It is not a purchase declaration. Remaining software work comes before
a hardware purchase (see `spec.md` / tracker #197): wiring the skill API to the
physical stack behind safety, perception/localization without sim ground truth,
chore guards and hardware control/watchdog seams, and open sim reliability items.

**Price provenance rule (D29):** rows 1–6 below carry prices checked 2026-12-18
(USD US retail, before tax/shipping). Rows added in v1.1 (**E1–E6** below) carry
**unverified price allowances or TBD quotes** — they are budget placeholders to
size the order, **not** checked retail quotes; verify live prices and links
before ordering. Nothing on this list has been purchased.

## Candidate list

| # | Part | Qty | Unit | Subtotal | Where / notes |
|---|---|---:|---:|---:|---|
| 1 | **SO-ARM101 (SO-101) arm kit** — 6-DOF follower arm: 6× 12 V STS3215 servos, servo driver board, 3D-printed structural parts, cables | 2 | $295 | $590 | Seeed "SO-ARM101 Pro Unassembled Bundle" (seeedstudio.com/SO-ARM101-Pro-Unassembled-Bundle.html). Kits are sold as a leader+follower pair — one bundle gives one 12 V follower arm (what the model is) plus one 7.4 V leader arm (keep for teleop or spare). The "Pro Kit" ($299) is the pre-assembled variant; the "Pro Servo Motor Kit" ($189) drops the printed parts (if you print them yourself). |
| 2 | **LeKiwi Kit (12 V)** — 3-omniwheel holonomic base: 3× STS3215 30 kg servos, 3× 100 mm omni wheels, 12 V 4500 mAh battery, 12→5 V DC-DC, 3D-printed base parts, cables | 1 | $175 | $175 | Seeed (seeedstudio.com/Lekiwi-Kit-p-6501.html) — in stock. Does **not** include a Raspberry Pi or camera. |
| 3 | **Column: linear-rail kit** — 2× HGR20 600 mm rails, 1× RM1605 600 mm ball screw (BF12/BK12, DSG16H nut housing, coupling), 4× HGH20CA blocks | 1 | $80.98 | $80.98 | Amazon B08Q38744X. This kit is **600 mm**. The model column travel is **0.00–1.20 m**. Those are not the same number. |
| 4 | **STS3215 12 V 30 kg servo** — column drive (1) + spare (1) | 2 | ~$25 | ~$50 | Same servo as the arms/base (single bus). Seeed STS3215-30KG-Serial-Servo or RobotShop (~$32). |
| 5 | **Orbbec Gemini 335** — head RGB-D camera | 1 | $264 | $264 | B&H 100100476 (RobotShop $304). Can be deferred until the perception path is built — the sim runs on ground-truth poses. |
| 6 | **Column carriage, arm mounts, fingertip pads** — 3D-printed bracketry (or a print service) + fasteners/wire | 1 | ~$50 | ~$50 | Print at home or a service; the fingertip is a swappable link — the stock flat pads are in the model, a shaped pad is a later swap. |

**Core robot rows 1–6 total (Dec 18 prices):** ~$1,210 (arms + base + column +
camera + misc); without the camera ~$950. The cheaper arms variant (Pro Servo
Motor Kit $189, own printing) saves ~$210.

## v1.1 bring-up additions (safety, power, homing, localization, wiring)

Prices below are **ESTIMATED allowances or TBD** — not live-checked quotes
(D29). Buy them or equivalents before powering the assembled robot.

| ID | Item | Qty | Allowance / status | Why it is required before bring-up |
|---|---|---:|---|---|
| **E1** | **Hardware E-stop & servo power cutoff** — emergency-stop mushroom button + DC-rated relay/contactor (or fused disconnect loop) interrupting **12 V servo bus power** (not only software torque-off), plus master fuse holder and blade fuses sized per branch | 1 set | **ESTIMATED ~$40–$80 allowance** (unverified) | Software `SafetyLayer` is not a physical safety barrier. One hard power cut must de-energise all arm/base/column motors on operator press, on cable pull or on comms loss relay drop. |
| **E2** | **Column limit / homing switches & mechanical end stops** — 3 switches (bottom limit, top limit, home/index) + brackets and mechanical hard-stop bumpers on rail ends | 1 set | **ESTIMATED ~$20–$40 allowance** (unverified) | STS3215 ball-screw drive position is relative/multi-turn after power-on; without homing switches and end stops the lift can drive into hard stops or lose position after power cycle. GPIO/UART endstop read path documented in Real bring-up issue #196. |
| **E3** | **IMU for base attitude & angular velocity** — 9-axis MEMS IMU module (e.g. BNO085/BNO086 or BMI088 class breakout; exact part chosen before order) mounted rigidly on base frame | 1 | **ESTIMATED ~$20–$50 allowance** (unverified) | Sim uses `ground_truth_odom` (sim body pose). Omniwheel slip is proven in sim (#132/#137), so wheel-only odometry drifts; IMU gyro + accel fusion gives yaw rate and gravity reference on the real base. |
| **E4** | **Localization sensor choice — pick A or B before order** — **A (preferred):** 2D 360° LiDAR (RPLIDAR / LD19 class) for `sensor_msgs/LaserScan` + AMCL on the derived/static map; **B (RGB-D only):** keep Orbbec Gemini 335 and run RGB-D visual/depth odometry + SLAM (no LiDAR bought, higher CPU cost, no scan AMCL until tested) | 1 | **LiDAR: TBD (~$100–$200 class unverified); Option B: $0 extra if camera kept** | Nav2 today runs with ground-truth `map == odom` and "no scan (D36)". Real hardware needs a tested localization source that matches the URDF optical/base frames. See roadmap #195 for sim non-ground-truth localization tests that pick A vs B **before** purchase. |
| **E5** | **12 V servo bus supply & power budget** — for bench bring-up: current-limited **12 V bench PSU (≥20 A class recommended, verify sizing below)** + branch fuses; onboard LeKiwi 12 V 4500 mAh battery for untethered later | 1 | **ESTIMATED ~$60–$120 bench PSU allowance** (unverified; $0 if suitable bench supply already owned — **not** assumed without checking) | LeKiwi battery is specced in kit for a 3-servo base; powering 13 additional arm/column servos from it without current budget can brown-out or trip voltage sag. |
| **E6** | **Servo bus / USB-TTL driver topology & cables** — **3 serial bus chains** recommended (see bus plan below) instead of one 16-servo chain: 3 USB-to-TTL STS3215 bus boards (arm kits include 2 boards; add **1** matching 12 V-capable driver board + spare TTL cable set) | +1 board | **ESTIMATED ~$15–$35 allowance** (unverified) | Replaces "one bus, 16 servos" physical daisy chain with 3 clean chains (arms separate from base/column), isolating a stalled arm bus from base wheel commands and simplifying ID ranges. |

**Original 6-line total stays ~$1,210 (camera incl.) / ~$950 (no camera).** The
v1.1 additions add an unverified allowance on the order of **~$255–$495** with
LiDAR (or **~$155–$295** with RGB-D-only localization and existing bench PSU).
These allowances are planning numbers, **not** checked retail totals — re-quote
every line before purchase.

### Power budget (engineering estimate — verify against Feetech STS3215 datasheet before order)

- Feetech STS3215 stall-current datasheet figure is **not recorded in this repo**
  and is **not invented here** (`TBD datasheet check`). Typical 30 kg·cm serial
  bus servos draw on the order of **~1–2.5 A under stall** (ESTIMATED class,
  verify). Nominal chore current is lower but simultaneous grasp + lift stalls
  are the sizing case.
- Budget rule: size the **12 V arm/column branch** so a plausible simultaneous
  multi-joint effort event (several joints near stall on two arms + column)
  cannot sag the rail below the STS3215 brown-out threshold: with 13 arm/column
  servos, budget **12 V / 20–30 A peak branch capacity** (allowance math, verify
  datasheet), fused per chain (arm L, arm R, base+column). Bench bring-up uses a
  current-limited PSU set conservatively and E1 in series.
- If using LeKiwi 12 V battery later: measure peak voltage sag under a
  loaded lift+carry before untethered runs; do not share thin DC-DC logic 5 V
  rails with servo supply (keep logic supply isolated and fused).

### Electrical bus topology vs model's "one bus" wording

`spec.md` models 16 actuated joints (16 physical STS3215 servos, gripper linkage
mirror modelled separately in URDF). **Electrically**, v1.1 recommends **three
physical TTL serial buses** (logical robot model unchanged):

| Bus | Servos | Count | Bus IDs (chosen non-overlapping plan — re-ID on bench one servo at a time before chaining) |
|---|---|---:|---|
| **Bus A — left arm** | left arm joints 1–5 + left gripper | 6 | `11`–`16` (factory kits ship overlapping IDs, typically `1`–`6`: re-ID first!) |
| **Bus B — right arm** | right arm joints 1–5 + right gripper | 6 | `21`–`26` |
| **Bus C — base + column** | 3 omniwheel drives + 1 column lift | 4 | wheels `31`, `32`, `33` (map explicitly to URDF `base_left_wheel`, `base_back_wheel`, `base_right_wheel` in driver config), column lift `34` |

- Each bus has its own USB-TTL adapter/board and GND common to its 12 V rail
  (star ground return to PSU, not through laptop ground loops).
- Servo operating modes differ by bus: arm joints and driven grippers in position
  mode (`Mode` register address `33` value `0`), base wheels in velocity mode
  (`value 1`), and the ball-screw column in **Feetech `STEP` mode (`value 3`)**
  because single-turn position mode spans one screw lead only (5 mm at nominal
  RM1605 pitch -> 120 revolutions for 600 mm, 240 for 1.2 m — see #185). The
  STS3215 mode values `0=position, 1=velocity, 2=pwm, 3=step` and register map
  are verified against Feetech's control table (`rustypot` STS3215 definition):
  `Goal_Position` address `42` (2 B sign-magnitude bit 15), `Goal_Speed` address
  `46` (2 B sign-magnitude bit 15), `Present_Position` address `56` (2 B sign-mag
  bit 15), `Torque_Enable` address `40`. Keep wheels on Bus C separate from arm
  position buses so a stalled arm bus never delays wheel velocity commands.
- **Column homing, turn-count reset and soft limits (implemented in pure core
  `robot_hardware_sts3215` on PR #213, wired into `ros2_control` / driver launch
  under #196):** home on the physical min limit switch (`seek fast -> backoff
  -> seek slow` to switch edge, then record offset; phase/total timeouts and
  stuck-switch detection command `0.0` m/s velocity on fault). Feetech
  `0x0A` resets the servo's internal turn count (preserving EEPROM ID and
  position limits — never `0x06` factory reset). Soft position limits sit
  strictly inside mechanical hard stops (`hard_min < soft_min <= soft_max <
  hard_max`, nominal `5 mm` margin inside endstops); relative `STEP` commands
  are chunk-bounded (`<= 20 mm` per command) and require measured position.
- All 16 IDs are single-address unique **within** their bus; `RosRobotBackend` /
  `ros2_control` hardware interface (#196) maps URDF joint names to
  `(serial_port, servo_id, mode, direction_sign, homing_offset)` in one config
  table rather than assuming global bus-wide numeric IDs.

## What is not on this list

- **Compute** — no onboard computer is listed for a first bring-up. An onboard
  Pi 5 is an optional later add.
- **PiPER arms** — a later payload upgrade; the SO-101 arm is a swappable
  macro.
- **Wrist cameras, microphone, suction** — deferred.
- **Tools, filament, bench 12 V supply** — assume you have them; a bench supply
  is optional (the LeKiwi kit ships a battery).

## Fit with the model

- **One bus, 16 servos** — 2 arms × 6 (5 joints + gripper) + 3 base wheels + 1
  column = **16× Feetech STS3215** on one TTL bus. Everything else is passive
  (rails, ball screw, printed parts).
- **Arm** — SO-101, 5 revolute + 1 gripper (6 DOF), ~0.4 m reach, ~0.25–0.5 kg
  payload. Gripper = stock parallel-jaw, the arm's 6th DOF.
- **Base** — LeKiwi 3-omniwheel holonomic, `base_radius = 0.125 m`,
  `wheel_radius = 0.05 m` (the URDF's numbers, from LeRobot's `lekiwi.py`).
- **Column** — single STS3215 on a linear rail, one prismatic joint
  `column_lift`. Model travel is 0.00–1.20 m. The candidate rail kit is 600 mm.
- **Camera** — one head-mounted RGB-D on `column_top`, REP-103 optical frame
  (the frame exists in the URDF).

## Open points

- **SO-ARM101 kit contents differ by variant** (servo-only vs bundle vs
  pre-assembled; 12 V follower vs 7.4 V leader parts) — confirm the two arms
  are the **12 V STS3215 follower** configuration (6 per arm), matching the
  URDF/MJCF.
- The rail kit's block count (4× HGH20CA) is what a linear-rail column uses;
  the printed carriage must match HGH20CA mounting.
- **600 mm rail vs 1.20 m model travel** — a 600 mm rail cannot provide 1.20 m
  of travel. Reconcile those numbers before any purchase.
- Prices/stock move — re-check the links above before ordering.
- **Before ordering, close:** column rail stroke reconciliation (#185 — 600 mm
  kit vs 1.20 m model travel and ball-screw revolution count / multi-turn servo
  mode); LiDAR vs RGB-D-only localization choice (#195); Feetech STS3215
  datasheet stall current and multi-turn position limit; exact `E1`–`E6` retail
  quotes; SO-101 base mount plate / HGR20 4-block carriage mounting holes.
- Nothing is ordered yet.
