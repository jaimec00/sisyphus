# Hardware BOM — first body (v1.2, pre-purchase decisions locked)

**Status: candidate parts list — revised v1.2 on 2026-12-31 (roadmap #197 / #187).**
This is a candidate list for a first physical robot matching the body the sim
models. It is not a purchase declaration. v1.2 closes the remaining pre-purchase
engineering decisions: column drivetrain (20 mm-lead SFS1620 + STS3215 + E7
fail-safe brake), torso riser hardware for the 0.50 m shoulder height, arm /
gripper keep-vs-upgrade, and onboard compute timing. Remaining work before
ordering is quote verification, bench measurement checks and the physical bench
bring-up itself (see `spec.md` / tracker #197).

**Price provenance rule (D29):** rows 1, 2, 4, 5 and 6 carry prices checked
2026-12-18 (USD US retail, before tax/shipping); row 3's rail/block split is a
v1.2 allowance built around the 2026-12-31 GTPBAO SFS1620 listing ($167.48 CAD
on Amazon.ca — verify USD quote), and row 7 is an allowance. Rows added in
v1.1/v1.2 (**E1–E10** below) carry **verified quotes where stated or unverified
allowances/TBD quotes** — they are budget placeholders to size the order,
**not** checked retail quotes; verify live prices and links before ordering.
Nothing on this list has been purchased.

**Order-day quote refresh (2027-01-01):** see
[`first-body-build-guide.md`](first-body-build-guide.md) for the linked
part-by-part order sheet, current prices/stock, assembly steps and software
bring-up gaps. It supersedes older allowances where they differ (notably E7 is
now the ATO 1 N·m 24 VDC power-off brake + 12 V→24 V boost, E8 Pico 2, E9
Adafruit FT232H, E10 powered USB hub, and row 7 includes 2040 extrusion stock
and corner brackets).

## Candidate list

| # | Part | Qty | Unit | Subtotal | Where / notes |
|---|---|---:|---:|---:|---|
| 1 | **SO-ARM101 (SO-101) arm kit** — 6-DOF follower arm: 6× 12 V STS3215 servos, servo driver board, 3D-printed structural parts, cables | 2 | $295 | $590 | Seeed "SO-ARM101 Pro Unassembled Bundle" (seeedstudio.com/SO-ARM101-Pro-Unassembled-Bundle.html). Kits are sold as a leader+follower pair — one bundle gives one 12 V follower arm (what the model is) plus one 7.4 V leader arm (keep for teleop or spare). The "Pro Kit" ($299) is the pre-assembled variant; the "Pro Servo Motor Kit" ($189) drops the printed parts (if you print them yourself). |
| 2 | **LeKiwi Kit (12 V)** — 3-omniwheel holonomic base: 3× STS3215 30 kg servos, 3× 100 mm omni wheels, 12 V 4500 mAh battery, 12→5 V DC-DC, 3D-printed base parts, cables | 1 | $175 | $175 | Seeed (seeedstudio.com/Lekiwi-Kit-p-6501.html) — in stock. Does **not** include a Raspberry Pi or camera. |
| 3 | **Column rails + ball screw: HGR20 600 mm rails/blocks + SFS1620 600 mm 20 mm-lead ball screw** — 2× HGR20 600 mm rails, 4× HGH20CA blocks, 1× SFS1620 16 mm diameter / **20 mm lead** 600 mm ball screw with nut, BK12/BF12 supports, coupling | 1 | ~$230 allowance | ~$230 | Splits the earlier RM1605 5 mm-lead kit (rejected: 3.75 mm/s, hardware-bom decision below). GTPBAO SFS1620 600 mm listing $167.48 on Amazon.ca (CAD, checked 2026-12-31; **verify a USD quote and exact 600 mm stock**); HGR20 600 mm 2-rail + 4-block set ~$60–80 allowance. Model column travel **0.00–0.45 m** matches `0.45 travel + 0.08 carriage + 0.07 overtravel = 0.60 m` mast length. Nominal ~0.50 m usable stroke and actual 20 mm lead are **unverified — measure delivered screw on bench before order/build**. |
| 4 | **STS3215 12 V 30 kg servo** — column drive (1) + 2 spares (arm/gripper/column) | 3 | ~$25 | ~$75 | Same servo as the arms/base (single bus). Seeed STS3215-30KG-Serial-Servo or RobotShop (~$32). Kept on the column because it reuses the tested STEP/homing/hardware-interface stack; 20 mm lead gives 15 mm/s. |
| 5 | **Orbbec Gemini 335** — head RGB-D camera | 1 | $264 | $264 | B&H 100100476 (RobotShop $304). Can be deferred until the perception path is built — the sim runs on ground-truth poses. |
| 6 | **Column carriage, arm mounts, gripper brackets, fingertip pads** — 3D-printed bracketry (or a print service) + fasteners/wire, including the jaw hinge bosses, fingertip struts and compliant pad prints | 1 | ~$50 | ~$50 | Print at home or a service; the fingertip is a swappable link — the stock flat pads are in the model, a shaped pad is a later swap. The hinge-boss/fingertip-strut geometry now in `gripper.xacro` is part of this printed set. |
| 7 | **Torso riser + arm crossbar** — 0.50 m structural riser (2020 extrusion or printed/machined plate) + 0.48 m crossbar + gussets/fasteners | 1 | ~$50 allowance | ~$50 | Required by the physical 0.50 m `shoulder_offset_z` gap between `column_top` and the shoulder mounts now modeled as `torso_link` (was missing geometry; arms floated in renders). Fabricate from the `torso.xacro` dimensions and measure the real build; ~$50 is an allowance, not a dated quote. |

**Core robot rows 1–7 total (allowance):** ~$1,434 (arms + base + revised
column + camera + printed brackets + torso riser); without the camera ~$1,170.
The cheaper arms variant (Pro Servo Motor Kit $189, own printing) saves ~$210.

## v1.1 bring-up additions (safety, power, homing, localization, wiring)

Component quotes below were **checked online on 2026-12-28/29 UTC** against the
linked vendor/distributor pages (D29 — dated quotes, not timeless truths):
quoted figures **exclude shipping and local tax/duties unless stated**, and
single low-cost boards/switches are shipping-dominated. `E5`'s exact `>=20 A`
PSU SKU quote and all shipping/duty charges remain **TBD at order day** —
re-open every link and re-confirm SKU variant, stock and landed total before
purchase. Buy these or verified equivalents before powering the robot.

| ID | Item | Qty | Allowance / status | Why it is required before bring-up |
|---|---|---:|---|---|
| **E1** | **Hardware E-stop & servo power cutoff** — emergency-stop mushroom button + DC-rated relay/contactor (or fused disconnect loop) interrupting **12 V servo bus power** (not only software torque-off), plus master fuse holder and blade fuses sized per branch | 1 set | **Verified parts $23.49** (mxuteuk `HB2-BS544` **2NC** mushroom E-stop **$9.99** + Nilight `50003R` 5-pack 12V 40A/30A relays w/ harness **$13.50**, NO contacts rated **40 A @ 14 VDC**) + ~$8–12 fuses/holders; landed est. **~$40–$55** incl. shipping (fuse & shipping exact TBD). Links: [mxuteuk store](https://www.amazon.com/stores/mxuteuk/page/71641D73-D49A-4743-A359-799D9ED475C3), [Hz-JTSS station $19.99](https://us.amazon.com/dp/B07W8T7BNF), [Nilight 50003R](https://amazon.com/dp/B0748F1JK4) / [spec](https://nilight.com/products/5-pack-nilight-automotive-relay-harness-set-5-pin-30-40a-12v-spdt-with-interlocking-relay-socket-wiring-harness-2-years-warranty) | Software `SafetyLayer` is not a physical safety barrier. One hard power cut must de-energise all arm/base/column motors on operator press, on cable pull or on comms loss relay drop. |
| **E2** | **Column limit / homing switches & mechanical end stops** — 3 switches (bottom limit, top limit, home/index) + brackets and mechanical hard-stop bumpers on rail ends | 1 set | **Verified switches $7.83** (3× Omron/Aratas `SS-5GL2` SPDT lever microswitches at **$2.61** each on DigiKey US; `SS-5GL-2` $2.19, 10-pack $21.60) — SPDT gives COM/NO/**NC** for failsafe NC wiring; + 3D-printed brackets/bumpers (in row 6 bracketry) -> landed est. **~$15–$25**. Link: [DigiKey SS-5GL2](https://www.digikey.com/en/products/detail/aratas-formerly-omron-components/SS-5GL2/137204) | STS3215 ball-screw drive position is relative/multi-turn after power-on; without homing switches and end stops the lift can drive into hard stops or lose position after power cycle. GPIO/UART endstop read path documented in Real bring-up issue #196. |
| **E3** | **IMU for base attitude & angular velocity** — 9-axis MEMS IMU module — **chosen part:** SparkFun VR IMU Breakout **BNO086** (Qwiic, SKU `SEN-22857`), mounted rigidly on base frame | 1 | **Verified $34.95** — SparkFun VR IMU Breakout **BNO086 (Qwiic)** SKU `SEN-22857`, listed **in stock** (9-axis accel/gyro/mag, I²C/SPI/UART, 25.4×30.48 mm; add Qwiic/I²C cable ~$4–6 if not on hand). Link: [SparkFun BNO086](https://www.sparkfun.com/sparkfun-vr-imu-breakout-bno086-qwiic.html) | Sim uses `ground_truth_odom` (sim body pose). Omniwheel slip is proven in sim (#132/#137), so wheel-only odometry drifts; IMU gyro + accel fusion gives yaw rate and gravity reference on the real base. |
| **E4** | **Localization sensor plan — DECIDED for v1 purchase: buy Option A (LD19 2D LiDAR) + buy `E3` BNO086 IMU** — A: LDROBOT LD19 (`sensor_msgs/LaserScan` + AMCL on derived/static map); B (RGB-D-only base visual odometry/SLAM) **deferred** — Orbbec Gemini 335 is kept for manipulation perception (#194), not primary base localization | 1 | **Option A verified examples:** LDROBOT **LD19 $99.00** ([Sunhokey](https://sunhokey.cn/products/dtof-lidar-ld19); secondary street range ~$40–$70 cited on [mechsen](https://mechsen.com/best-lidar-sensor-for-robots)) or Slamtec **RPLIDAR A1M8** ~**$94.05** after coupon on Amazon / **$110.01** on Amazon.de ([Amazon search](https://www.amazon.com/rplidar-a1m8), [Amazon.de WayPonDEV B0C9CB2Z29](https://amazon.de/-/en/WayPonDEV-Slamtec-RPLIDAR-A1M8-Scanner/dp/B0C9CB2Z29)) -> **Option A ~$94–$110 verified** (A1M8 coupon price fluctuates; confirm list price at checkout). **Option B: $0 extra** if RGB-D camera kept. | Replaces `ground_truth_odom` on hardware with `robot_localization` EKF (`3.8.3` already locked in `pixi.lock`) fusing wheel odometry `/odom` + `E3` BNO086 gyro, plus AMCL (`nav2-amcl` `1.3.12` already locked) on LD19 `LaserScan` for global map-pose correction. Sim non-ground-truth evidence: `wheel_odom` (no ground truth) navigated to `kitchen` on CI (#237, run `52434884494`), but with pre-registered localization budgets `loc_err_xy <= 0.60 m` / `loc_err_yaw <= 35°` — too coarse to rely on wheel encoders alone around furniture on a real floor, and LiDAR AMCL is lighter and more deterministic on low-texture walls than RGB-D visual SLAM. #195 validates the sim EKF/AMCL profiles in CI; that software validation does not leave sensor selection open. |
| **E5** | **12 V servo bus supply & power budget** — bench **12 V PSU (`>=20 A` minimum / `>=30 A` preferred class, sizing tiers below)** + branch fuses; onboard LeKiwi 12 V 4500 mAh battery for untethered later | 1 | **Verified $217.72** — Circuit Specialists **CSI3020SW** (`0–30 V` voltage-adjustable switching bench supply rated `20 A` max; fetched page HTTP 200 on 2026-12-29, listed **10 In Stock, ready to be shipped**, free shipping listed on orders over $149). Link: [CSI3020SW](https://www.circuitspecialists.com/CSI3020SW.html). **CC-current-limit honesty:** distributor page confirms voltage adjustability and 20 A rating but **does not state an adjustable CC current-limit knob** — do not rely on supply CC limiting unless verified on a bench CC-CV unit; always combine branch fuses + software `Torque_Limit` (register 48) caps + `E1` NC-cutoff contactor. **$0** if a suitable `>=20 A` PSU is already owned (**verify amperage label, not assumed**). **Warning:** cheap `30V/10A` adjustable units (e.g. NICE-POWER `SPS-C3010` **$36.53**, [Amazon B0CDW12H3X](https://amazon.com/NICE-POWER-Adjustable-Switching-Regulated-Adjustments/dp/B0CDW12H3X)) are **10 A max and undersized** for full base+column bus (`10.8 A` all-stall). | LeKiwi battery is specced in kit for a 3-servo base; powering 13 additional arm/column servos from it without current budget can brown-out or trip voltage sag. |
| **E6** | **Servo bus / USB-TTL driver topology & cables** — **3 serial bus chains** recommended (see bus plan below) instead of one 16-servo chain: 3 USB-to-TTL STS3215 bus boards (arm kits include 2 boards; add **1** matching 12 V-capable driver board + spare TTL cable set) | +1 board | **Board price verified $4.99–$5.00** — **preferred matching arm-kit board:** Seeed **Servo Driver Board for LeRobot** SKU `100011625` **$5.00** ([Seeed](https://www.seeedstudio.com/Servo-Driver-Board-for-LeRobot-p-6685.html), `5–12 V DC` screw-terminal input, USB/UART jumper — **not** the ESP32 XIAO variant); alt. Waveshare **Bus Servo Adapter (A)** **$4.99** ([Waveshare](https://www.waveshare.com/bus-servo-adapter-a.htm), USB-C+UART, `9–12.6 V`). Landed ~**$15–$25** incl. shipping (single-board shipping dominates). | Replaces "one bus, 16 servos" physical daisy chain with 3 clean chains (arms separate from base/column), isolating a stalled arm bus from base wheel commands and simplifying ID ranges. |
| **E7** | **Fail-safe column brake** — normally-closed spring-applied electromagnetic brake on the ball-screw input/coupling, **>=0.5 N·m** holding torque, 12 V coil powered from the switched after-`E1` servo bus (de-energised = braked) | 1 | **~$80 allowance** — 0.5 N·m NEMA17-class brake modules list around $60–$85 (e.g. StepperOnline 17BK05 family is 24 V coil; choose a **12 V coil** equivalent or add a small isolated 12 V→24 V boost on the switched bus); exact shaft coupling/adapter **TBD on bench**. Verify holding torque > reflected gravity torque (~0.11 N·m at 20 mm lead, ~2.8–3.4 kg moving + 0.5 kg payload). | A vertical ball screw backdrives under gravity when the servo is unpowered/tripped: cutting 12 V via `E1` must engage a mechanical brake, not let the arm-loaded carriage drop. Coil on the switched bus makes E-stop/comm-loss/torque-off fail-safe brake automatically. |
| **E8** | **Limit-switch USB input interface** — dedicated small USB-serial GPIO board for the three E2 NC switches (e.g. Raspberry Pi Pico/Pico 2 or Arduino Nano-class, NOT the Pi 4/Cecilia host), with headers/USB cable | 1 | **~$15 allowance** (e.g. Pico 2 ~$5–7 + headers/cable; verify final SKU). 3.3 V NC switches with pull-ups; host reads NO/NC state at >=50 Hz and feeds `ColumnHomingMachine` with >=5 ms debounce. Later onboard mini-PC may read the same switches natively via GPIO. | E2 switches have no host port otherwise: tethered bench bring-up needs a real digital input path for `ColumnHomingMachine` before powered lift motion. The Pi 4 is not a controller host for this robot. |
| **E9** | **IMU USB-I2C interface** — USB-to-I2C/Qwiic bridge for the BNO086 (e.g. Adafruit FT232H Breakout or equivalent) + Qwiic/STEMMA cable | 1 | **~$25 allowance** (bridge ~$15–20 + cable ~$4–6). Later onboard mini-PC can use native I2C; keep the USB bridge for bench/tethered EKF bring-up. | E3 BNO086 is I²C/SPI/UART; a tethered laptop has no native I²C header, so without this bridge the IMU cannot feed `robot_localization` EKF during first bench tests. |
| **E10** | **Powered USB hub + cables** — 7-port powered USB 3 hub + USB-C/USB-A/2.0 cables and strain relief for 3 servo bus boards + E8 + E9 + LiDAR + camera | 1 | **~$40 allowance** (hub ~$25–35 + cables ~$10–15; $0 if already owned). | Seven USB endpoints on a laptop; unpowered hub and thin cables brown out / drop serial under servo current spikes. Powered hub also isolates bench host ports. |

**Core rows 1–7 total (v1.2 allowances):** ~$1,434 (camera incl.) / ~$1,170
(no camera); the original v1.1 6-line total was ~$1,210 / ~$950 before the
column-lead and torso-riser changes.
For v1.1/v1.2 additions, summing the verified pre-shipping component quotes above:

- **`E1`+`E2`+`E3`+`E6` verified electronics only:** `$23.49 + $7.83 + $34.95 + $5.00 = $71.27` (`$79.27` including the `$8.00` mid-estimate for `E1` fuses/holders — fuses remain an allowance, not a dated SKU quote).
- **Localization buy plan (`E3` BNO086 `$34.95` already in the `$71.27` above + `E4` Option A LD19 `$99.00`):** adds **`$99.00`** over that base set -> **$170.27** verified parts (`$178.27` with `$8` fuse allowance).
- **v1.2 safety/interface additions (`E7` brake ~$80, `E8` endstop interface ~$15, `E9` IMU USB-I2C ~$25, `E10` powered hub ~$40):** adds **~$160 allowance** (not dated SKU quotes; coupling/coil/SKU TBD) -> **$330.27** parts (`$338.27` with fuse allowance) before `E5`.
- **With owned suitable `>=20 A` bench PSU ($0 extra):** **$330.27** parts (**$338.27** with fuse allowance) + shipping/tax on the non-PSU items (estimated `$35–$65` landed shipping/tax allowance, not a quote).
- **With verified `E5` `CSI3020SW` PSU (`$217.72`):** `$330.27 + $217.72 =` **$547.99** parts (**$555.99** with fuse allowance) before tax (`CSI3020SW` page lists free shipping on orders over $149; other rows' shipping remains estimated). If operator substitutes a `>=30 A` CC-CV bench PSU, use its own dated quote in place of `$217.72`.

**Approximate landed first-body budget (v1.2, with verified E5 PSU):** core
rows 1–7 `~$1,434` + electronics/brake/interfaces/PSU `~$548` + shipping/tax
allowance `$35–$65` = **~$2,020–$2,050** before optional onboard compute.
With an owned `>=20 A` bench PSU it is **~$1,770–$1,830**. Onboard compute is
deferred (see decision log below). All non-verified prices/allowances must be
re-quoted at order day per D29.

#### `E1` / `E5` / `E6` safety & electrical verification notes (pre-purchase)

- **`E1` de-energize-to-trip wiring (non-negotiable):** wire the E-stop **NC**
  contact(s) in series with the **relay coil supply** (12 V, tens of mA) and use
  the relay's **NO contact** to interrupt the **12 V servo bus power**. Under
  this topology pressing the E-stop, a broken/disconnected E-stop coil wire,
  cable pull, or loss of controller/relay drive power **all de-energise the
  12 V servo bus** (fail-safe drop-out). **Never run servo bus current through
  the E-stop button contacts themselves** — button ratings quoted (`3–10 A` AC
  class; lower at DC) are far below 12 V DC bus stall current (`43.2 A` across
  16 servos). Automotive SPDT relays here are interposing/cutoff relays; if an
  operator-certified safety relay/contactor is required for an application,
  substitute an appropriately rated DC contactor and update E1 quote.
- **`E5` PSU sizing math:** verified stall current per ST-3215-C018 is
  **`2.7 A`** (`hardware-bom.md` table above). Bus C alone (3 wheels + 1 column)
  all-stall is `4 × 2.7 A = 10.8 A` (> `10 A` cap of common `30V/10A` bench
  units); all 16 servos all-stall is **`43.2 A`** (`2.7 A × 16`). Therefore:
  three consistent sizing tiers apply everywhere in this BOM (row `E5`,
  `Power budget` and this note):
  - **Tier 1 (preferred full-headroom):** **12 V rated >=30 A** (`>=360 W`)
    bench supply — covers a full 6-servo arm bus all-stall (`16.2 A`) plus
    base/column operating current simultaneously with margin.
  - **Tier 2 (accepted minimum full-robot bench with caps):** **12 V rated
    >=20 A continuous** (such as quoted `CSI3020SW`) — covers Bus C all-stall
    (`10.8 A`) or one arm bus all-stall (`16.2 A`) alone, but arm all-stall
    plus column stall (`16.2 + 2.7 = 18.9 A`) leaves only `1.1 A` margin;
    therefore requires per-servo `Torque_Limit` (register 48) caps on arms,
    software **branch power sequencing / avoiding simultaneous stall across
    all 16 servos**, and E1 hardware cutoff.
  - **Tier 3 (single-bus bench only, not full robot):** a 10 A current-limited
    supply set to `12.0 V` and `3.5 A` limit is acceptable **only for one
    isolated single-bus / few-servo bench test** (column stall `2.7 A` leaves
    margin) and must be labelled bench-only until replaced.
  Plus per-branch blade fuses on every tier: never rely on an infinite-current
  or un-fused supply.
- **`E6` board voltage check:** Seeed `100011625` spec lists `5–12 V DC` input
  (nominal 12 V ceiling) vs Waveshare Bus Servo Adapter (A) `9–12.6 V`. Keep the
  regulated servo PSU set to **`12.0 V` nominal (max `12.0–12.2 V`, verify
  unloaded/floating voltage is not >12.2 V before connecting driver board)** and
  confirm Seeed board input capacitor/terminal rating on the bench wiki page
  before first power-on.
- **Localization software availability (for E3/E4 & #195):** `pixi.lock` already
  locks **`ros-jazzy-robot-localization` `3.8.3`** and **`ros-jazzy-nav2-amcl`
  `1.3.12`** on both `linux-64` and `linux-aarch64` from `robostack-jazzy`
  (transitive deps of `ros-jazzy-navigation2` already in `pixi.toml`) — EKF
  (`robot_localization` EKF fusing wheel odometry + E3 IMU) and `AMCL` can be
  tested in CI **without any `pixi.toml` or `pixi.lock` change**.

### Verified STS3215 datasheet specifications (ST-3215-C018, 12 V class) and column speed check (20 mm lead selected)

Source: Feetech official wiki model page for **ST-3215-C018** (`doc revision A/0`,
<https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main>,
linking Feetech official datasheet rev A/0, checked from wiki 2026-10-02 and
re-read 2026-12-29). These are **manufacturer electrical/mechanical specs**, not
retail price quotes (prices above still follow D29).

| Spec | Manufacturer value @ 12 V | Consequence for this robot |
|---|---|---|
| No-load speed | `0.222 s / 60°` (`≈ 0.75 rev/s` = `~45 rpm`) | A rotary hobby servo turns slowly at the output shaft — critical for the ball-screw lift below. |
| Peak stall torque | `30 kg·cm` (`≈ 2.94 N·m`) | Short-duration comparison limit only, **not** a continuous rating. |
| Rated (continuous class) torque | `10 kg·cm` (`≈ 0.98 N·m`) | Continuous duty sizing must stay near this, not 30 kg·cm. |
| Stall current | **`2.7 A` @ 12 V** | Replaces earlier unverified `~1–2.5 A` estimate. Bus sizing must use `2.7 A` per servo. |
| No-load running current | `180 mA` @ 12 V | Light-load current baseline; stall sizing is what dominates PSU/fuse peaks. |
| Operating / input voltage | Datasheet table `4–14 V`; wiki key-spec table `9–12.6 V` (wiki flags website `4–14` vs PDF `12` discrepancy as *claims requiring confirmation*) | Use a **regulated `12.0 V`** nominal supply (inside every listed range). Avoid >12.6 V peaks (e.g. unregulated charger/float rails) unless datasheet range confirmed. **Confirm all arm/base kit links are the 12 V STS3215 variant, not the 7.4 V / 19.5 kg·cm variant**, before order. |
| Encoder / limit angle / ID | 12-bit magnetic (`0–4095` = 4096 steps/rev); limit angle `NO limit`; IDs `0–253` | Matches `4096` steps/rev and bus IDs up to `253` (`254` broadcast). Multi-turn travel needs homing + turn-count handling (`0x0A`), not raw 1-turn position alone. |
| Backlash | `≤ 0.5°` (datasheet table) | Screw angular lash ≈ `0.028 mm` on the selected 20 mm lead — small, but coupling/spline lash still needs homing against one direction. |

### Power budget (now using verified `2.7 A` stall current)

- Physical servo count is **16 STS3215 servos total**: **12 arm/gripper** (6 per
  arm) + **1 column** (position/`STEP` class) + **3 base wheels** (velocity class).
- Absolute worst-case simultaneous stall current is `16 × 2.7 A = 43.2 A`.
  Per-bus simultaneous stall ceilings under the 3-bus plan are:
  - Bus A (left arm, 6 servos): `6 × 2.7 A = 16.2 A`.
  - Bus B (right arm, 6 servos): `6 × 2.7 A = 16.2 A`.
  - Bus C (3 wheels + 1 column, 4 servos): `4 × 2.7 A = 10.8 A`.
- Bench supply recommendation: same three tiers as `E5 PSU sizing math` above —
  **`>=30 A` (Tier 1 preferred)** or **`>=20 A` minimum (Tier 2, such as verified
  `$217.72` `CSI3020SW`, only with per-servo `Torque_Limit` / current caps and
  branch sequencing during bring-up)**; `10 A` is Tier 3 single-bus bench-only.
  If CC current-limit adjustability on the chosen PSU is not datasheet-verified,
  treat PSU overload protection as unverified CC and rely on `Torque_Limit` caps
  plus fuses and the `E1` cutoff relay. Use branch fuses per chain sized to wire gauge and
  connector rating (verify AWG and fuse DC rating before order), master E-stop
  cutoff E1 in series, and cap `Torque_Limit` (register 48) on arms during early
  bring-up so a jammed joint cannot draw repeated `2.7 A` stalls on 6 joints at once.
- If using LeKiwi 12 V battery later: confirm pack chemistry/full-charge voltage
  (a 3S Li-ion pack charges to `12.6 V` — at the top of the wiki's `9–12.6 V` summary
  range) and measure peak voltage sag under loaded lift+carry before untethered
  runs; keep logic 5 V rails isolated and fused.

### Column drivetrain decision — 20 mm-lead SFS1620 + STS3215 + E7 brake (CLOSED #185)

**Decision (2026-12-31):** keep the STS3215 column servo and switch the ball
screw from the rejected RM1605 **5 mm** lead to an **SFS1620 16 mm×20 mm-lead**
600 mm ball screw. Rejected alternatives: direct STS3215 on 5 mm lead
(`3.75 mm/s`, `~120 s` full stroke, untenable), and a 24 V stepper/CAN drive
(new supply, driver and controller code; unnecessary once lead is 4× larger).
Keeping the 16-servo STS3215 bus preserves the tested `Sts3215System` STEP
mode, multi-turn tracker and homing core.

With verified STS3215 no-load speed `0.222 s/60°` (`≈ 0.75 rev/s`):

- Linear no-load column speed = `0.75 rev/s × 0.020 m/rev = 0.015 m/s`
  (`15 mm/s`, slower under load).
- Screw steps per metre: `4096 / 0.020 = 204,800 steps/m` (`204.8 steps/mm`;
  `1 step ≈ 4.88 µm`). One `20 mm` STEP chunk is exactly one motor revolution
  (`4096` steps).
- `0.45 m` full stroke = `22.5` screw revolutions = `92,160` encoder steps ->
  **`~30 s`** no-load; a typical `0.10 m` lift = `5` revolutions -> **`~6.7 s`**.
- Torque check: lifting ~`2.9 kg` moving assembly + `0.5 kg` payload (`~33 N`)
  through a 20 mm screw at ~90% efficiency needs
  `τ = 33 × 0.020 / (2π × 0.9) ≈ 0.12 N·m`, against `0.98 N·m` rated /
  `2.94 N·m` stall STS3215 torque — **~8× rated margin**. A 20 mm-lead ball
  screw is strongly backdrivable, so **E7 fail-safe brake is required** and
  always engages when the switched 12 V bus drops; vertical drop torque at the
  screw is `~0.11 N·m`, so the `>=0.5 N·m` brake has ~4.5× margin.
- Model/policy values are now reconciled to hardware: URDF
  `column_lift_velocity = 0.015 m/s` (capability), `limits.yaml`
  `velocity.column = 0.012 m/s` (policy, strictly below capability, 80% of
  no-load), homing defaults `fast = 0.012`, `slow = 0.004`, `phase_timeout =
  60 s`, `total_timeout = 180 s`, `max_seek_travel = 0.60 m` (full-stroke
  homing from the top takes `~37 s` at fast speed, inside the 60 s phase).
- **Bench checks before flashing values:** measure delivered screw lead
  (confirm 20 mm), direction sign, and that the nut/housing clears the 600 mm
  rail carriage for `>=0.465 m` usable stroke. A 20 mm lead may have higher
  friction/heat at speed; confirm actuator temperature and current while lifting
  rated payload. If the delivered SFS1620 differs, recompute these numbers
  rather than inheriting them.

### First-body hardware decisions locked (v1.2, 2026-12-31)

- **Torso riser / arm mounts (new row 7):** add a `torso_link` from `column_top`
  to shoulder height (`0.50 m`) with a crossbar at `z = 0.50 m` and a front face
  that overlaps the head-camera housing. This was missing geometry in the URDF:
  the 0.50 m `shoulder_offset_z` and 0.05 m camera mount were rigid fixed-joint
  frames with empty air between them. The physical part is a 0.50 m 2020/2040
  extrusion or printed/machined plate + 0.48 m crossbar and gussets, row 7
  (`~$50` allowance). Photo/render confirmation is tracked with the torso link
  tests; bench-verify fabricated height matches `torso.xacro`.
- **Arms / grippers (kept, not upgraded):** keep 2× SO-ARM101 Pro kits
  (`$590`) and stock parallel jaws. Rejected AgileX PiPER (listed `$1,999` per
  arm + `~$200` gripper each, ~`$4,400` pair) for first body: it is a stronger
  arm (1.5 kg payload, 626 mm reach, 0.1 mm vendor-claimed repeatability), but
  swapping it would invalidate the SO-101 URDF/MJCF, IK, MoveIt configuration,
  grasp tests and simulated demos — large software rework before a first
  physical body. Record PiPER as the first upgrade if bench tests prove SO-101
  payload (`~0.5 kg` Seeed spec) or repeatability blocks chores. Add two spare
  STS3215 12 V servos (row 4 qty 3) and print compliant fin-ray fingertip pads
  from the existing tip macro when needed; keep `40 N` jaw-force cap as an
  uncalibrated bench target until load-cell calibration (Kt/current→torque).
- **Compute / tethering:** first bench bring-up uses an existing laptop/bench
  PC over USB serial (`/dev/serial/by-id/...`) and tethered power; **do not**
  use the Pi 4 (Cecilia) as the robot's real-time sim/controller host. Defer an
  onboard N100/N150 mini-PC (`~$180–$250` allowance) until untethered trials;
  it has more ROS 2/Nav2/perception headroom than a Pi 5 at similar kit cost.
- **Sensors / base / host interfaces (unchanged parts + new E8–E10):**
  Orbbec Gemini 335 (`$264` allowance) for manipulation perception, LD19
  LiDAR + BNO086 IMU for non-ground-truth base localization, LeKiwi 12 V base
  and 3-bus electrical plan as in v1.1. Because first bench bring-up is
  tethered to a laptop, add the missing host interfaces: **E8** dedicated
  USB-serial GPIO board (Pico/Arduino class) for the three E2 NC limit switches,
  **E9** USB-to-I2C/Qwiic bridge for BNO086, **E10** powered USB hub + cables.
  These are not the Pi 4/Cecilia host.
- **Spare/print kit:** E6 extra USB-TTL board + spare TTL cable set, row 6
  print set includes jaw hinge bosses/fingertip struts; add spare STS3215s
  (row 4 qty 3).

### Electrical bus topology vs model's "one bus" wording

`spec.md` models 16 actuated joints (16 physical STS3215 servos, gripper linkage
mirror modelled separately in URDF). **Electrically**, v1.1 recommends **three
physical TTL serial buses** (logical robot model unchanged):

| Bus | Servos | Count | Bus IDs (chosen non-overlapping plan — re-ID on bench one servo at a time before chaining) |
|---|---|---:|---|
| **Bus A — left arm** (`left_arm` bus key in `default_robot_mapping()`) | left arm joints 1–5 + left gripper | 6 | `11`–`16` (factory kits ship overlapping IDs, typically `1`–`6`: re-ID first!) |
| **Bus B — right arm** (`right_arm` bus key in `default_robot_mapping()`) | right arm joints 1–5 + right gripper | 6 | `21`–`26` |
| **Bus C — base + column** (`base_column` in `default_robot_mapping()`) | 3 omniwheel drives + 1 column lift | 4 | `31` = `base_left_wheel`, `32` = `base_back_wheel`, `33` = `base_right_wheel`, `34` = `column_lift` |

- Each bus has its own USB-TTL adapter/board and GND common to its 12 V rail
  (star ground return to PSU, not through laptop ground loops).

**Complete 16-servo ID map — 1:1 with `default_robot_mapping()` in
`src/robot_hardware_sts3215/robot_hardware_sts3215/mapping.py` (not illustrative):**

| Bus key (`open_multibus_serial_hub` `bus_ports` key) | Servo ID | URDF joint name | `OperatingMode` (`Mode` addr 33) | Commanded on bus? |
|---|---:|---|---|---|
| `left_arm` | `11` | `left_shoulder_pan` | `POSITION` (`0`) | Yes |
| `left_arm` | `12` | `left_shoulder_lift` | `POSITION` (`0`) | Yes |
| `left_arm` | `13` | `left_elbow_flex` | `POSITION` (`0`) | Yes |
| `left_arm` | `14` | `left_wrist_flex` | `POSITION` (`0`) | Yes |
| `left_arm` | `15` | `left_wrist_roll` | `POSITION` (`0`) | Yes |
| `left_arm` | `16` | `left_gripper` | `POSITION` (`0`) | Yes (sole left gripper servo) |
| `left_arm` | — (`servo_id=None`) | `left_gripper_mirror` | mirror of `left_gripper` | **No** — `mimic_multiplier=-1.0` derived state only |
| `right_arm` | `21` | `right_shoulder_pan` | `POSITION` (`0`) | Yes |
| `right_arm` | `22` | `right_shoulder_lift` | `POSITION` (`0`) | Yes |
| `right_arm` | `23` | `right_elbow_flex` | `POSITION` (`0`) | Yes |
| `right_arm` | `24` | `right_wrist_flex` | `POSITION` (`0`) | Yes |
| `right_arm` | `25` | `right_wrist_roll` | `POSITION` (`0`) | Yes |
| `right_arm` | `26` | `right_gripper` | `POSITION` (`0`) | Yes (sole right gripper servo) |
| `right_arm` | — (`servo_id=None`) | `right_gripper_mirror` | mirror of `right_gripper` | **No** — `mimic_multiplier=-1.0` derived state only |
| `base_column` | `31` | `base_left_wheel` | `VELOCITY` (`1`) | Yes |
| `base_column` | `32` | `base_back_wheel` | `VELOCITY` (`1`) | Yes |
| `base_column` | `33` | `base_right_wheel` | `VELOCITY` (`1`) | Yes |
| `base_column` | `34` | `column_lift` | `STEP` (`3`) | Yes (homed, soft `[0.005, 0.445]` m inside hard `[0.00, 0.45]` m) |

- Physical servo total: **6 + 6 + 4 = 16**; mirror joints total: **2**
  (`servo_id=None`, never written to the bus) -> 18 URDF entries total, matching
  `validate_mapping` (rejects duplicate servo IDs on one bus and physical+mimic
  collisions).
- `open_multibus_serial_hub(bus_ports)` takes the explicit mapping
  `{'left_arm': port_A, 'right_arm': port_B, 'base_column': port_C}` and
  **refuses duplicate serial device paths** across bus names. On the bench use
  persistent `/dev/serial/by-id/<serial-number>` symlinks (not volatile
  `/dev/ttyUSB*` indices) so arm and base chains can never swap ports silently.
- **Serial transport / SDK choice (#196):** pin **`pyserial = ">=3.5,<4"` from
  `conda-forge`** (verified `3.5` `noarch` package available on `conda-forge`,
  BSD-3-Clause; `pixi.toml` already has `conda-forge` channel) and drive our own
  unit-tested `robot_hardware_sts3215.protocol` / `driver.Sts3215Bus` framing over
  `serial.Serial(..., baudrate=1_000_000, timeout=0, write_timeout=0.2)`
  (`PySerialTransport` adapter in `serial_transport.py` and multi-bus
  `Sts3215MultiBusBridge` in `bridge.py`). `pyserial` **is now pinned in `pixi.toml` and locked in `pixi.lock`** on
  both `linux-64` and `linux-aarch64` via #234 (merged `ceb6a16`; lockfile
  solved on CI only, never on the dev Pi). **Why not PyPI `feetech-servo-sdk==1.0.0`:** checked PyPI JSON
  metadata shows it is a **third-party repack by `vertigra`/`Adam-Software`**
  (2022-11-08, sdist-only no wheel, `requires_dist: null` missing its `pyserial`
  dependency, `UNLICENSE` metadata), and official `ftservo/FTServo_Python` has no
  root `setup.py`/`pyproject.toml` to pin cleanly as a git package. Because our
  protocol codec is already tested against verified STS3215 register/sign-mag
  vectors, `pyserial` alone avoids all three packaging traps (optional bench
  cross-check with `scservo_sdk` can be installed manually on the bench only).
- Servo operating modes differ by bus: arm joints and driven grippers in position
  mode (`Mode` register address `33` value `0`), base wheels in velocity mode
  (`value 1`), and the ball-screw column in **Feetech `STEP` mode (`value 3`)**
  because single-turn position mode spans one screw lead only (20 mm on the
  selected SFS1620 -> 30 revolutions for 600 mm screw length, **22.5 revolutions
  for the reconciled 0.45 m model travel** — see #185 and multi-turn math
  below). The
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

### Column drive math, endstop stack-up and homing plan (#185)

**Ball-screw lead and step conversion** (`ColumnScrewModel` in
`robot_hardware_sts3215.mapping`, unit-tested in #213):

- Selected lead `lead_m_per_rev = 0.020 m/rev` (`SFS1620` = 16 mm nominal
  diameter, **20 mm lead**), encoder `4096 steps/rev`:
  - `steps_per_metre = 4096 / 0.020 = 204,800 steps/m` (`204.8 steps/mm`;
    `1 step ≈ 4.88 µm`).
  - Displacement `delta_m` -> signed screw steps `round(direction * delta_m *
    steps_per_metre)`; joint metres from screw steps is the exact inverse.
  - Revolutions for stroke `s` = `s / lead_m_per_rev`:
    - `0.45 m` full reconciled travel = **`22.5` revolutions** = `92,160` encoder steps.
    - `0.30 m` default `start_column_height` = `15` revolutions = `61,440` steps.
    - Full `600 mm` screw length = `30` revolutions (never traversed — software
      travel ends at `0.45 m`).
  - **UNVERIFIED — bench-verify before purchase/build:** confirm the delivered
    SFS1620 is **20 mm lead** (not 5/10 mm), nut mounting matches the 600 mm
    rail/carriage, and measure carriage travel for exactly one screw revolution
    before flashing `lead_m_per_rev` or `direction` (`+1`/`-1`).

**Operating mode & multi-turn position tracking (verified register map):**

- Column runs in Feetech **`STEP` mode (`operating_mode` addr `33` = `3`)**
  because position mode (`0`) commands a single-turn angle only, while a
  `0.45 m` stroke spans `22.5` screw revolutions. In `STEP` mode, `goal_position`
  (addr `42`, sign-mag bit 15) commands **relative step deltas**; `plan_bus_writes`
  splits every relative move into chunks of at most `MAX_STEP_CHUNK_M = 0.02 m`
  (`20 mm`, `4,096` steps per chunk — exactly one screw revolution) so a single
  command can never request an unbounded slew.
- `present_position` (addr `56`, **2 bytes**, sign-magnitude bit 15 per
  `rustypot` STS3215 table) is a **single-turn** reading modulo `4096`.
  Multi-turn height is tracked in software by `MultiTurnTracker` using
  `unwrap_single_turn_delta` (shortest circular difference on `0..4095`).
  - **Sampling-rate constraint:** shortest-delta unwrap is unambiguous only if
    the screw turns **less than half a revolution per read period**. At 45 rpm
    (`0.75 rev/s`) half a turn takes `~0.67 s`; the `ros2_control` state loop at
    `50–100 Hz` has >60× margin (**verify effective serial poll rate per bus on
    bench**, including 4-servo Bus C sync-read cycle time).
  - On homing switch-edge latch (and only there), issue Feetech **turn-count
    reset `0x0A`** (`INST_RESET_TURN_COUNT` — zeroes internal turn count without
    touching EEPROM ID or position limits; **never send `0x06` parameter
    restore**), then call `MultiTurnTracker.reanchor(raw_position)` so
    accumulated steps do not jump by a whole turn on the next sample.

**Mechanical stack-up along column coordinate `q` (metres, upward +z):**

Strict order, from bottom to top (`hard_min = 0.00`, `hard_max = 0.45` equal URDF
`column.min/max_height` in `limits.yaml` because the `policy == capability`
gate in `test_description.py` pins them equal):

```text
bottom bumper contact (~-0.015) < hard_min (0.000) < bottom switch trip (~0.002)
  < soft_min (0.005) < ... normal work range (start 0.30) ...
  < soft_max (0.445) < top switch trip (~0.448) < hard_max (0.450)
  < top bumper contact (~+0.465)
```

- `soft_min = 0.005`, `soft_max = 0.445` in `mapping.py` are **5 mm inside**
  `hard_min`/`hard_max` so normal post-homing motion never touches a limit
  switch; clamping uses `clamp_target` against `soft_min`/`soft_max` on the
  hardware path while `SafetyLayer` and URDF enforce `0.00`/`0.45` policy/capability.
- **Bottom and top limit switches** (BOM row **E2**, first of the 3 switches;
  the 3rd E2 switch is a redundant home/index fiducial only if single-switch
  repeatability proves insufficient — bench check) are mounted so their trip
  edges sit **between `soft_min`/`soft_max` and `hard_min`/`hard_max`** — which is
  exactly where `ColumnHomingMachine` expects the min switch ("between `soft_min`
  and the mechanical endstop").
- **Mechanical endstop bumpers** (E2 rail-end hard-stop bumpers / screw collar
  stops) are placed **outside** `hard_min`/`hard_max` with **>=15 mm clearance**
  to software travel limits (and outside the switch trip points by >=10 mm), so
  switch trip always precedes metal-on-metal contact and a bumper is never part
  of normal positioning.
- **Electrical & debounce plan:** wire all three E2 switches **normally-closed
  (NC, series failsafe loop or individually pulled-up GPIO inputs)** so a broken
  wire or disconnected connector reads as "switch tripped / stop" rather than
  "clear to drive". Software debounce `>= 5 ms` on switch state transitions,
  independent of software limits; **physical E-stop (`E1`)** cuts 12 V servo bus
  power externally to all software. **UNVERIFIED:** exact switch model, contact
  bounce time, bracket placement offsets and measured bumper-to-switch spacing
  must be measured on the bench (`NC` polarity, repeatability over 20 cycles,
  and actual clearance numbers recorded back here) before powered motion.

**Homing sequence and required timeout overrides (`ColumnHomingMachine`):**

1. **Preconditions:** watchdog armed (`CommandWatchdog`), bus comms healthy, no
   hard fault active. If min switch reads tripped **before** `start()`, machine
   enters backoff first (or faults as stuck-switch if backoff fails to clear it —
   never drives further down into an already-tripped switch).
2. **`seek_fast`:** drive toward min switch (`switch_dir = -1.0`, default) at
   `fast_speed_mps` until min switch asserts.
3. **`backoff`:** reverse direction for `backoff_m = 0.01 m` off the switch until
   switch clears (verifies switch releases and establishes backoff reference).
4. **`seek_slow`:** re-approach slowly at `slow_speed_mps` (`< fast_speed_mps`);
   on switch rising edge latch position, command `0.0 m/s` immediately, issue
   `0x0A` turn-count reset + `MultiTurnTracker.reanchor(...)`, record the switch
   edge offset as the homing reference and enter **`homed`**. Only after
   `is_homed` is `True` are normal soft limits enabled for motion.
5. **Fault handling (any phase):** `phase_timeout_s` exceeded, `total_timeout_s`
   exceeded, backwards clock, non-finite measured position, or switch stuck
   asserted through backoff -> enter `fault` and command **`0.0 m/s` velocity
   immediately** (never continue driving into an endstop on a missing/stuck
   switch). Recovery requires clearing fault and restarting homing from a safe
   position.
- **Defaults updated for the 20 mm-lead decision:** `ColumnHomingMachine`
  defaults are now `fast_speed_mps=0.012` (80% of the 0.015 m/s no-load speed),
  `slow_speed_mps=0.004`, `backoff_m=0.01`, `phase_timeout_s=60.0`,
  `total_timeout_s=180.0`, `max_seek_travel_m=0.60`. Homing from the top
  (`q ≈ 0.445 m`) to the min switch (`~0.002 m`) travels `~0.443 m`, taking
  `~37 s` at `0.012 m/s` (inside the 60 s phase and 180 s total). The earlier
  old `0.05 m/s` default was a 5 mm-lead placeholder and would stall/fault. Recompute
  these from measured no-load/under-load speed on the bench if the delivered
  screw or servo differs. The E7 brake must be released before motion and can
  hold the carriage when homing starts from power-on; verify brake release time
  before `seek_fast`.

## What is not on this list

- **Compute** — no onboard computer is in the first bench order; bring-up is
  tethered to an existing laptop over USB serial. Defer an N100/N150 mini-PC
  (`~$180–$250` allowance) until untethered trials. Do not use the Pi 4
  (Cecilia) as the robot's real-time/simulation host.
- **PiPER arms** — the recorded first payload/accuracy upgrade path if bench
  testing proves SO-101 limits; not part of the first order (see decision log).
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
- **Column** — single STS3215 on HGR20 linear rails with a **20 mm-lead
  SFS1620** ball screw, one prismatic joint `column_lift`, plus E7 fail-safe
  brake. Model travel is **0.00–0.45 m**; linear speed capability **0.015 m/s**
  (policy cap `0.012 m/s`), reconciled to hardware (#185).
- **Camera** — one head-mounted RGB-D on `column_top`, REP-103 optical frame
  (the frame exists in the URDF).

## Open points

- **SO-ARM101 kit contents differ by variant** (servo-only vs bundle vs
  pre-assembled; 12 V follower vs 7.4 V leader parts) — confirm the two arms
  are the **12 V STS3215 follower** configuration (6 per arm), matching the
  URDF/MJCF.
- The rail kit's block count (4× HGH20CA) is what a linear-rail column uses;
  the printed carriage must match HGH20CA mounting.
- **600 mm rail vs model travel — RESOLVED for stroke (#185):** model travel is
  now **0.00–0.45 m** everywhere (URDF, `limits.yaml`, BOM, `spec.md`, tests).
  Still **measure actual carriage travel between blocks/nut housing on the
  physical kit before purchase** to confirm usable stroke >= ~0.465 m needed
  to reach `hard_max` + top bumper clearance without binding.
- Prices/stock move — re-check the links above before ordering.
- **Localization sensor choice & dated row quotes — CLOSED for purchase plan:**
  `E3` BNO086 (`$34.95`) and `E4` Option A LD19 (`$99.00`) are chosen with
  explicit buy/defer rationale above, `E5` has a dated in-stock quote
  (`CSI3020SW` `$217.72`, CC-knob caveat stated honestly), and `E1`/`E2`/`E6`
  already carry dated SKU quotes; `pyserial` lockfile status is current (#234).
- **Closed by v1.2 (2026-12-31):** column **actuator/speed/lead** decision
  (#185 — SFS1620 20 mm lead + STS3215 + E7 fail-safe brake; 15 mm/s capability,
  0.012 m/s policy cap, homing defaults updated); torso riser/arm-mount
  geometry and BOM row 7; arm/gripper keep-vs-upgrade (keep SO-101 Pro, PiPER
  recorded as later upgrade); onboard compute disposition (tethered first,
  mini-PC later); localization sensor choice (LD19 + BNO086); tethered host
  interface gaps E8 (limit-switch USB GPIO), E9 (IMU USB-I2C), E10 (powered
  USB hub).
- **Before ordering, still open (bench/order-day checks, not missing decisions):**
  re-quote the SFS1620 600 mm + HGR20 rail/block split and verify **20 mm lead**
  and usable stroke on the delivered kit (>= ~0.465 m); confirm 12 V STS3215
  (ST-3215-C018 class) SKU on every arm/base kit link; confirm E7 brake SKU /
  12 V coil and coupling adapters + holding torque margin; confirm E8/E9/E10
  interface SKUs and fit; confirm E5 PSU current-limit behavior;
  fabricate/measure torso riser from `torso.xacro`; print/verify gripper hinge
  bosses, fingertip struts and compliant pads; #195 EKF+AMCL sim profile
  validation on CI (software profile, sensors chosen); SO-101 base mount
  plate / HGR20 4-block carriage holes.
- Nothing is ordered yet.
