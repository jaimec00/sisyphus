# First body — linked order sheet, assembly and software bring-up

**Researched 2027-01-01 (D29: dated quotes, not timeless truths).** This is the
actionable companion to [`hardware-bom.md`](hardware-bom.md) v1.2 and
[`spec.md`](spec.md). Prices are USD retail before shipping/tax unless marked;
one listing is CAD and noted. Links and stock change — re-check at checkout.
All purchases remain human actions; nothing here is ordered automatically.

## 1. Linked order sheet (all parts)

### Core robot

| # | Part | Qty | Price each | Link | Notes |
|---|---|---:|---:|---|---|
| 1 | Seeed SO-ARM101 Pro Unassembled Bundle (leader + follower, printed parts included; one 12 V follower arm per bundle) | 2 | $295.00 | https://www.seeedstudio.com/SO-ARM101-Pro-Unassembled-Bundle.html | $590 total; keep leader arms for teleop/spares. Confirm the follower is the 12 V STS3215 variant (`E26070901`). |
| 2 | Seeed LeKiwi Kit (12 V) base | 1 | $179.00 | https://www.seeedstudio.com/Lekiwi-Kit-p-6501.html | Includes 3× STS3215 base servos, 3 omniwheels, 12 V 4500 mAh battery, DC-DC, printed base, motor board. No Pi/camera. |
| 3a | GTPBAO SFS1620 600 mm ball screw, 16 mm dia / **20 mm lead**, BK12/BF12 supports + nut | 1 | CA$167.48 (~US$120) | https://www.amazon.ca/GTPBAO-SFS1620-Diameter-Machined-Robotics/dp/B0GZ29JTLP | CAD listing; verify a USD quote / exact 600 mm 20 mm-lead stock before ordering. Measure delivered lead and travel on the bench. |
| 3b | VEVOR HGR20 600 mm linear rail kit, 2 rails + 4 HGH20CA blocks (kit also includes an RM1605 screw/nut; keep as spare or sell) | 1 | $82.90 | https://www.amazon.com/VEVOR-2PCS-Linear-Rail/dp/B0H4LJ3HTV | Rails/blocks only are needed; the extra RM1605 screw is unused (5 mm lead rejected). |
| 4 | Feetech STS3215 12 V 30 kg servo (C047) — column drive + 2 spares | 3 | $22.00 | https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html | RobotShop lists 12 V STS3215 at ~$31.71 if Seeed stock/coupon varies. |
| 5 | Orbbec Gemini 335 RGB-D camera | 1 | $264.00 | https://store.orbbec.com/products/gemini-335 | Includes USB-C cable, tripod/head. B&H listing (100100476) was out of stock at check. |
| 6 | 3D-printed bracket/fastener/wire set + TPU compliant pads | 1 | ~$50 allowance | — (print at home or service) | Covers carriage-to-block adapter, motor/brake brackets, camera/LiDAR/IMU mounts, hinge bosses/fingertip struts, metric screws/nuts, wire, ferrules, heat-shrink. Optional TPU 95A 1 kg ~$17.59: https://www.amazon.com/dp/B0DWJMY7JJ |
| 7a | 2040 V-slot aluminium extrusion, 500 mm, 2-pack (riser + crossbar stock) | 1 | $26.99 | https://www.amazon.com/Aluminum-Extrusion-European-Standard-Anodized/dp/B08X4NH88C | Cut one as the 0.50 m riser, one to 0.48 m for the crossbar. |
| 7b | 2040 V-slot aluminium extrusion, 600 mm, 2-pack (mast backbone) | 1 | $21.99 | https://www.amazon.com/Aluminum-Extrusion-European-Standard-Anodized/dp/B0BGHCWVMW | One carries the HGR20 rails/BK/BF12; second is spare or stiffener. |
| 7c | 2020/2040 corner bracket + M5 T-nut/screw kit, 12 sets | 1 | $14.99 | https://www.amazon.com/Bracket-Connector-Aluminum-Extrusion-Profile/dp/B0CMP991H1 | Extra brackets okay; also buy a few M4/M5/M3 screws for rails/blocks (row 6 allowance). |

**Core subtotal:** ~**$1,415.87** (camera included; ~$1,152 without camera).

### Safety, power, sensors and host interfaces

| ID | Part | Qty | Price | Link | Notes |
|---|---|---:|---:|---|---|
| E1a | mxuteuk HB2-BS544 22 mm E-stop, **2NC** | 1 | $9.99 | https://www.amazon.com/dp/B08ZK91DLS | Wire NC contact in relay-coil circuit; relay NO contacts cut 12 V bus. Never pass servo bus current through button. |
| E1b | Nilight 50003R 5-pin 40 A/30 A 12 V relay + socket harness (5-pack) | 1 | $13.50 | https://www.amazon.com/dp/B0748F1JK4 | Use one for the 12 V main cutoff (spares for E7/aux). |
| E1c | Inline blade-fuse holders + 30 A/10 A/5 A fuse assortment | 1 set | ~$10 allowance | https://www.amazon.com/s?k=inline+blade+fuse+holder+30A+kit | One branch fuse per bus/chain; verify DC rating and wire gauge. |
| E2 | Omron/Aratas SS-5GL2 SPDT lever microswitch (3 switches) | 3 | $2.61 each ($7.83) | https://www.digikey.com/en/products/detail/aratas-formerly-omron-components/SS-5GL2/137204 | NC wiring for bottom/top limit + optional home/index; brackets/bumpers printed (row 6). |
| E3a | SparkFun VR IMU Breakout BNO086 (Qwiic, SEN-22857) | 1 | $34.95 | https://www.sparkfun.com/sparkfun-vr-imu-breakout-bno086-qwiic.html | Mount rigidly on base; I²C address 0x4B. |
| E3b | SparkFun Qwiic cable 100 mm (or 200 mm) | 1 | $1.95 | https://www.sparkfun.com/qwiic-cable-100mm.html | Connect IMU to E9 FT232H. |
| E4 | LDROBOT STL-19P DTOF LiDAR kit (LD19 family; includes USB adapter, cables, ROS1/ROS2 SDK) | 1 | $69.00 | https://www.robotshop.com/products/lidarmagic-ldrobot-stl-19p-dtof-lidar-sensor-kit-360-12m-10hz-5000hz-uart-60k-lux-ros1-ros2 | In stock at check; cheaper than LD19 at Sunhokey ($99, https://sunhokey.cn/products/dtof-lidar-ld19). Confirm ROS 2 driver config for STL-19P (`ldlidar_stl_ros2` supports LD19/LD06/STL-27L; validate model/scan). |
| E5 | Circuit Specialists CSI3020SW bench PSU, 0–30 V / 20 A | 1 | $217.72 | https://www.circuitspecialists.com/csi3020sw | Listed 10 in stock, free shipping over $149. Tier 2 minimum; Tier 1 CSI3030SW 30 A is $311.06 (backorder): https://www.circuitspecialists.com/CSI3030SW . $0 if you already own a verified ≥20 A supply. |
| E6 | Seeed Servo Driver Board for LeRobot (extra third TTL board, SKU 100011625) + spare TTL cable set | +1 board | $5.00 + ~$10 cables | https://www.seeedstudio.com/Servo-Driver-Board-for-LeRobot-p-6685.html | Arm kits include 2 boards; add one for the 3rd bus. |
| E7a | ATO 1 N·m 24 VDC electromagnetic power-off (fail-safe) brake | 1 | $129.99 | https://ato.com/1-nm-electromagnetic-power-off-brake | Spring-applied, engages on power loss; 1 N·m is ~9× the ~0.11 N·m gravity torque at 20 mm lead. Shaft adapter/coupling to BK12/ball-screw input TBD (row 6). |
| E7b | 12 V→24 V 1 A DC-DC boost converter (powers E7a coil from switched 12 V bus) | 1 | $20.00 | https://lilly-electronics.com/products/12v-to-24v-1a-2a-3a-power-converter-dc-dc-boost-module-12v-variable-24v-booster | Input from after-E1 12 V servo bus so E-stop/comm loss drops brake power and engages brake. |
| E8 | SparkFun Raspberry Pi Pico 2 with pre-soldered headers + micro-USB data cable | 1 | $6.60 + ~$4 | https://www.sparkfun.com/raspberry-pi-pico-2-with-headers.html | Dedicated USB-serial GPIO reader for E2 switches (3.3 V, NC pull-ups). Not the robot host; not Cecilia. |
| E9 | Adafruit FT232H Breakout (USB-C, STEMMA QT, I²C/SPI/GPIO) | 1 | $14.95 | https://www.adafruit.com/product/2264 | USB-to-I²C bridge for BNO086 on the bench laptop. |
| E10 | UGREEN 7-in-1 powered USB 3.0 hub (5× USB-A + 2× USB-C, 24 W adapter) + cables | 1 | $29.99 + ~$10 cables | https://www.amazon.com/UGREEN-Powered-Ports-5xUSB-2xUSB-C/dp/B0GWMF7RMP | Powers/daisy-chains 3 servo boards + E8 + E9 + LiDAR + camera. |

**Electronics/interfaces subtotal (with E5 PSU):** ~**$596.97**.
**Approximate order total:** ~**$2,012.84** before shipping/tax (allow
~$50–$120 shipping/tax; one CAD quote). With an owned suitable ≥20 A PSU,
subtract $217.72 -> ~$1,795 before shipping/tax.

**Deferred/not ordered:** onboard N100/N150 mini-PC (~$180–$250 when
untethered); PiPER arm upgrade (~$4,400 pair) only if bench tests prove SO-101
payload/repeatability inadequate; wrist cameras/suction/microphone.

## 2. Mechanical assembly order (hands-on estimate ~1.5–3 days + print time)

### Before touching hardware
1. **Print/prepare row-6 parts**: verify SO-101 kit includes printed structures
   (if you chose the $189 servo-only kit, print them); print carriage-to-HGH20
   adapter, BK12/BF12 mast brackets, motor/brake mount, camera mount, IMU/LiDAR
   mounts, gripper hinge bosses/fingertip struts and TPU compliant pads.
   Dry-fit before assembly. Print time ~1–2 days on a typical FDM printer.
2. **Tools**: hex drivers (1.5/2/2.5/3 mm), small torque screwdriver, cutters,
   crimper + ferrules, multimeter, soldering iron, heat-shrink, zip ties, thread
   locker, bench vise/clamps. Bench PSU, E-stop/relay, fuses, current limit.
3. **Label every harness and servo ID** before bundling.

### Base (LeKiwi)
1. Assemble the 12 V LeKiwi base per Seeed/LeRobot instructions: mount 3
   omniwheels + 3 base STS3215s, battery tray, DC-DC, base plates, motor driver
   board.
2. Do **not** power the bus yet. Keep the base battery disconnected during
   initial servo ID work; use the current-limited bench PSU.
3. Re-ID the base servos one at a time to `31` (left), `32` (back), `33`
   (right) using the bench scan/re-ID sequence below.

### Arms
1. Assemble both SO-101 follower arms with 12 V STS3215 servos (6 each; five
   joints + gripper). Keep leader arms separate for teleoperation/spares.
2. Re-ID left arm servos one at a time: `11` shoulder_pan, `12`
   shoulder_lift, `13` elbow_flex, `14` wrist_flex, `15` wrist_roll, `16`
   gripper. Right arm: `21`–`26` in the same order.
3. Zero/horn alignment per SO-101/LeRobot calibration guide; test each servo
   unloaded on the bench PSU before mounting printed arms.
4. Mount the hip/shoulder brackets and grippers; check jaw travel and swap
   fingertip pads if using compliant/TPU pads.

### Column + torso
1. Bolt the two HGR20 rails parallel on the 600 mm 2040 mast backbone (or
   machined plate) with the measured centre spacing for HGH20CA blocks. Mount
   BK12/BF12 end supports square at each end; install the SFS1620 20 mm-lead
   screw, ball nut and DSG/nut housing; check smooth travel with no binding.
2. Bolt the carriage plate to all four HGH20CA blocks and the ball-nut housing.
   Verify full carriage stroke ≥0.45 m plus clearance for bumpers/switches.
3. Mount the 12 V STS3215 column servo (`34`) with a coupling to the screw
   input; fit the **E7 fail-safe brake** on the input/coupling with its shaft
   adapter. Confirm brake locks the screw by hand when de-energised and releases
   cleanly at 24 V.
4. Mount E2 bottom/top limit switches and mechanical end-stop bumpers so switch
   trip is inside travel and metal-to-metal contact is outside; wire NC.
5. Fasten the mast backbone to the chassis deck centred over the base.
6. Bolt the 0.50 m 2040 riser to `column_top` carriage; bolt the 0.48 m crossbar
   at shoulder height with corner brackets; mount both arm bases at
   y = ±0.18 m, z = 0.50 m, facing +x; mount head camera at the front face (its
   optical frame now points +x forward); mount LiDAR and IMU on base with rigid
   brackets. Confirm torso/crossbar does not block camera or arm travel.

### Wiring and safety (do before first powered motion)
1. **E1 fail-safe cutoff**: E-stop NC contacts in series with the 12 V relay
   coil circuit; relay NO contacts switch the 12 V servo bus. Add branch fuses
   for each bus/chain. Confirm pressing E-stop or pulling power de-energises the
   whole servo bus.
2. **E7 brake**: feed E7b boost from the switched 12 V bus (after E1). On E-stop
   or power loss the brake must engage and hold the carriage. Test by hand with
   column loaded/blocked before relying on it.
3. **3 TTL buses**: left arm on adapter A, right arm on B, base+column on C;
   common ground/star ground; never connect 5 V logic to servo bus; use
   `/dev/serial/by-id/...` symlinks (record serial numbers).
4. **E8 Pico**: wire three E2 NC switches with 3.3 V pull-ups to GPIOs; Pico
   USB to host; verify debounce ≥5 ms and fail-safe open-wire = tripped.
5. **E9 FT232H + BNO086**: Qwiic cable; confirm 3.3 V I²C and address 0x4B;
   mount IMU flat on base. **E4 LiDAR**: USB adapter and udev rule. **E5
   camera**: USB-C to powered E10 hub with all other USB devices.
6. Strain-relieve all moving cables (column/arm loops) and keep servo/brake
   power wires away from logic/USB where practical.

## 3. Bench bring-up (software-controlled order)

Follow [`robot_sts3215_hardware/README.md`](../../src/robot_sts3215_hardware/README.md)
exactly; summary:
1. PSU current limit 2–3 A single-servo test, 4–6 A single arm bus; verify
   E-stop and brake manually.
2. Serial scan on one servo with `hil_sts3215_smoke.py --action scan`; re-ID
   one servo at a time; never send factory reset `0x06`.
3. Bounded jog on a 12 V arm/gripper servo (`--action jog`), verify tracking
   and measured hold.
4. Mount column; verify E2 switch transitions by hand; run
   `seek_fast -> backoff -> seek_slow` homing with E-stop hand ready; record
   switch-edge position, soft limits `0.005..0.445 m`, `lead_m_per_rev = 0.020`,
   `initial_position`; test brake release before motion and brake engagement on
   E-stop.
5. `ros2_control` serial bench test: load `St3215System` with `transport=serial`,
   3 `/dev/serial/by-id` ports, verified IDs/directions/soft limits; verify
   controller activation holds measured positions and zero wheels; test E-stop
   under idle hold.
6. Add limit-switch/IMU/LiDAR drivers per section 4, then move to supported
   low-speed tethered tests.

## 4. Software wiring — what exists vs what still needs building

**Already in repo and CI-tested:** 16-servo bus mapping/protocol, `St3215System`
ros2_control plugin (fake transport only), watchdog/safe hold, column STEP math
+ homing state machine, HIL scan/re-ID/jog tool, Mock/MuJoCo/ROS sim backends,
Nav2/MoveIt sim launch, world store, safety layer, MCP skill tools and the ROS
bringup/sim tests. See `spec.md`.

**Remaining integration work before a real robot moves (ordered):**

1. **Real hardware launch/config** (not in repo yet): expand a real URDF using
   `src/robot_sts3215_hardware/urdf/sts3215.ros2_control.xml` instead of the
   hardcoded `MujocoSystem` block in `robot_description/urdf/ros2_control.xacro`;
   launch `ros2_control_node` + `controller_manager` with the 3 serial ports and
   the same controller names MoveIt/Nav2 expect. Add a hardware launch file
   with `use_sim_time:=false`.
2. **Endstop input bridge (E8)**: a small ROS 2 node (or `ros2_control` GPIO
   service) reads the Pico serial NC-switch states at ≥50 Hz and feeds the
   `ColumnHomingMachine` + endstop clamps. The pure homing C++ core is tested
   but **not wired to physical switch input** yet; wire it into
   `St3215System`/column command path and add a bench HIL test.
3. **IMU driver (E3/E9)**: BNO086 driver/node publishing `/imu` (`sensor_msgs/
   Imu`) and feeding the existing `robot_localization` EKF; add IMU to
   `robot_nav/params/nav.yaml` fusion config (currently sim has no IMU and E3
   is an empty seam).
4. **LiDAR driver + AMCL (E4)**: bring up `ldlidar_stl_ros2` (or alternate
   driver for STL-19P) on `/scan`, configure AMCL map/initial pose, and verify
   wheel+IMU EKF fusion. Sim non-ground-truth profile already exists; hardware
   launch still needs the driver and real sensor TF/mount extrinsics.
5. **Physical backend seam**: keep `robot_mcp --backend ros` over
   `RosRobotBackend`/`Ros2Gateway`; verify all skills work against hardware
   controllers/MoveIt without sim-only `GetBodyState` paths, or add a thin
   `RealBackend` adapter behind `RobotBackend` if the ROS gateway needs
   hardware-specific actions. `reset` remains disabled outside sim.
6. **Calibration**: measure `lead_m_per_rev` (20 mm) and direction; joint zero
   offsets/directions for all 16 servos; jaw current→force Kt/load-cell
   calibration for the 40 N cap; camera intrinsics + hand-eye/TF; IMU mounting
   rotation; LiDAR pose; battery/voltage-sag and E-stop/brake tests.
7. **Hardware-in-the-loop safety/tests**: bench smoke tests for E-stop, brake,
   homing, watchdog and limit-switch faults; keep them manual/bench-only (no
   hardware skips in audited suites). Current CI has no physical hardware.

**Rough remaining effort after parts arrive:** mechanical assembly + wiring
1.5–3 days (plus printing); first powered bench bring-up 1–2 days; hardware
launch + endstop bridge + IMU/LiDAR drivers + calibration 1–3 weeks depending
on ROS driver hiccups; MCP/perception/manipulation hardening continues in
parallel.

## 5. MCP usability testing now (do not wait for hardware)

MCP usability is independent of the physical body: the same `robot_mcp` stdio
server and tool schemas drive Mock, in-process MuJoCo and `--backend ros` sim.
Start a **pre-hardware MCP evaluation loop** now:

- Run a real LLM agent (or scripted policy) against `python -m robot_mcp
  --backend ros` on the ROS MuJoCo stack, or `--backend mujoco` for quick
  loops; record every tool call/result with the existing structured schema.
- Score: task success (navigate + pick/place one remote, then multi-object
  table chores), number of tool calls/turns to completion, invalid-argument or
  unknown-tool rate, recovery after refusals (`out_of_reach`, `rejected`,
  `grasp_failed`), safety-layer clamp/rejection behavior, and wall/sim latency.
- Use fixed seeds/world states and compare prompt/tool-description revisions
  head-to-head. Treat MCP ergonomics (observation fields, failure codes,
  idempotent actions, no hidden state) as the thing to improve before adding
  hardware; then run the exact same eval against the physical backend once the
  hardware launch exists.
