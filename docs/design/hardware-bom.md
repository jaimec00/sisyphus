# Hardware BOM — first body (v1)

**Status: recommended — ready to buy (2026-12-18).** This is the parts list for
the first physical robot — the body the sim already models (D26, D29, D31, D39).
Prices are USD, US retail, checked 2026-12-18, before tax/shipping.

## Why now — the sim gate is met

The classical first chore now works end-to-end on the same geometry and the same
servo ecosystem this list buys:

- **MoveIt pick-and-place complete** — PR1 + PR2 (planning/execution), PR-A
  (physical world), **PR-B (#155, PR #165 — the real-contact pinch holds through
  lift + carry)**, **PR-C (#149, PR #166 — the `pick_and_place` action: grasp →
  lift → carry → lower → release → verify)** all merged.
- Full gate green (1135 tests, 0 failures, 3 known `#154` xfails); the
  acceptance numbers are measured on the real ROS 2 stack, not asserted.
- The body in the URDF/MJCF is exactly this ecosystem (D26): one Feetech
  STS3215 bus, LeKiwi base, linear-rail column, 2× SO-101 arms, stock SO-101
  parallel-jaw gripper with a swappable fingertip.

## Buy list

| # | Part | Qty | Unit | Subtotal | Where / notes |
|---|---|---:|---:|---:|---|
| 1 | **SO-ARM101 (SO-101) arm kit** — 6-DOF follower arm: 6× 12 V STS3215 servos, servo driver board, 3D-printed structural parts, cables | 2 | $295 | $590 | Seeed "SO-ARM101 Pro Unassembled Bundle" (seeedstudio.com/SO-ARM101-Pro-Unassembled-Bundle.html). Kits are sold as a leader+follower pair — one bundle gives one 12 V follower arm (what the model is) plus one 7.4 V leader arm (keep for teleop — D22 — or spare). The "Pro Kit" ($299) is the pre-assembled variant; the "Pro Servo Motor Kit" ($189) drops the printed parts (if you print them yourself). |
| 2 | **LeKiwi Kit (12 V)** — 3-omniwheel holonomic base: 3× STS3215 30 kg servos, 3× 100 mm omni wheels, 12 V 4500 mAh battery, 12→5 V DC-DC, 3D-printed base parts, cables | 1 | $175 | $175 | Seeed (seeedstudio.com/Lekiwi-Kit-p-6501.html) — in stock. Does **not** include a Raspberry Pi or camera. |
| 3 | **Column: linear-rail kit** — 2× HGR20 600 mm rails, 1× RM1605 600 mm ball screw (BF12/BK12, DSG16H nut housing, coupling), 4× HGH20CA blocks | 1 | $80.98 | $80.98 | Amazon B08Q38744X (the Nori-style 600 mm Z-lift: D26/D31 — travel 1.20 m in the URDF, mast longer than travel). |
| 4 | **STS3215 12 V 30 kg servo** — column drive (1) + spare (1) | 2 | ~$25 | ~$50 | Same servo as the arms/base (single bus). Seeed STS3215-30KG-Serial-Servo or RobotShop (~$32). |
| 5 | **Orbbec Gemini 335** — head RGB-D camera (D26 penciled target; D3 needs metric depth) | 1 | $264 | $264 | B&H 100100476 (RobotShop $304). Can be deferred until the perception path is built — the sim runs on ground-truth poses. |
| 6 | **Column carriage, arm mounts, fingertip pads** — 3D-printed bracketry (or a print service) + fasteners/wire | 1 | ~$50 | ~$50 | Print at home or a service; the fingertip is a swappable link (D26) — the stock flat pads are in the model, a shaped pad is a later swap. |

**Estimated total: ~$1,210** (arms + base + column + camera + misc). Without the
camera, ~$950. The cheaper arms variant (Pro Servo Motor Kit $189, own
printing) saves ~$210.

## What is NOT in this buy

- **Compute** — the laptop is the gateway and the robot-side service (D11, D21,
  D41): no Pi is needed for the first bring-up (USB to the servo driver board,
  as LeRobot itself does). An onboard Pi 5 is an optional later add.
- **PiPER arms** — the later payload upgrade (D39); the SO-101 arm is a
  swappable macro, so this is a drop-in, not a re-buy.
- **Wrist cameras, microphone, suction** — explicitly deferred (D26).
- **Tools, filament, bench 12 V supply** — assume you have them; a bench supply
  is optional (the LeKiwi kit ships a battery).

## Fit with the model (what the list must satisfy)

- **One bus, 16 servos** — 2 arms × 6 (5 joints + gripper) + 3 base wheels + 1
  column = **16× Feetech STS3215** on one TTL bus (D26). Everything else is
  passive (rails, ball screw, printed parts).
- **Arm** — SO-101, 5 revolute + 1 gripper (6 DOF), ~0.4 m reach, ~0.25–0.5 kg
  payload (D39). Gripper = stock parallel-jaw, the arm's 6th DOF.
- **Base** — LeKiwi 3-omniwheel holonomic, `base_radius = 0.125 m`,
  `wheel_radius = 0.05 m` (the URDF's numbers, from LeRobot's `lekiwi.py`, D29).
- **Column** — single STS3215 on a linear rail, one prismatic joint
  `column_lift`, travel 0.00–1.20 m in the URDF (D31).
- **Camera** — one head-mounted RGB-D on `column_top`, REP-103 optical frame
  (D26; the frame exists in the URDF).

## Open points to check at checkout

- **SO-ARM101 kit contents differ by variant** (servo-only vs bundle vs
  pre-assembled; 12 V follower vs 7.4 V leader parts) — confirm the two arms you
  get are the **12 V STS3215 follower** configuration (6 per arm), matching the
  URDF/MJCF.
- The rail kit's block count (4× HGH20CA) is what the Nori-style column uses;
  the printed carriage must match HGH20CA mounting.
- Prices/stock move — re-check the links above before ordering.
- Nothing is ordered yet: the purchase is a decision for Jaime (D22/no
  outbound actions without a go-ahead).
