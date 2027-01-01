# Sisyphus — Project Overview

Build an **autonomous household-chore robot**: an LLM brain driving a cheap,
extendable dual-arm mobile manipulator, on ROS 2, developed sim-first. Target
chores include dishes, organizing, cleaning up, folding clothes, and eventually
vacuuming. The design optimizes for LLM operability over raw speed.

This file owns the goal, current status, open questions, and next steps.
Current robot facts live in [`spec.md`](spec.md). The candidate parts list
lives in [`hardware-bom.md`](hardware-bom.md). Coding rules live in
[`../../AGENTS.md`](../../AGENTS.md).

## Where things live
| You want… | Read |
|---|---|
| **What the robot currently is** — body, seams, sim stack, gaps | [`spec.md`](spec.md) |
| **How the body was built** — URDF/MJCF roadmap | [`urdf-mjcf-pr-breakdown.md`](urdf-mjcf-pr-breakdown.md) |
| **Candidate parts for a first body** | [`hardware-bom.md`](hardware-bom.md) |
| **Linked order sheet, assembly and software wiring guide** | [`first-body-build-guide.md`](first-body-build-guide.md) |
| How to work in this repo | [`../../AGENTS.md`](../../AGENTS.md) |

## Reality check
Even well-funded commercial humanoids still rely on human teleoperation for
many of these tasks. Laundry-folding remains an industry-wide unsolved
benchmark. The near-term win is the skill API and sim loop working
end-to-end, plus classical pick-and-place of rigid objects. Full autonomy on
every target chore is beyond the current scope.

Most of the software stack is reused: MoveIt 2, Nav2, MuJoCo, ROS 2. The
custom parts are the skill API and MCP surface, the safety layer, perception
to scene JSON, the robot description, and the prompt that lets an LLM drive
the robot. The extendable column and fragile-object grasping are the hard
custom risks.

## Status
- **Landed:** skill/observation seam, safety layer, Mock backend, MuJoCo
  backend, `robot_mcp`, `robot_world` JSON store and ROS 2 query service,
  `robot_description` with URDF/MJCF body, MuJoCo sim bringup, Nav2 base
  navigation, and MoveIt pick-and-place.
- **Sim chore:** the sim has a classical pick-and-place of one remote
  (`pick_and_place`: grasp, lift, carry, lower, release, verify).
- **Not built:** physical hardware launch/Real adapter (serial ROS 2 control,
  endstop input bridge, IMU/LiDAR drivers, calibration), perception-fed
  manipulation, and multi-object/left-arm coverage beyond `remote_1`. No
  hardware purchased.
- **BOM:** [`hardware-bom.md`](hardware-bom.md) v1.2 records the pre-purchase
  decisions (20 mm-lead SFS1620 column + E7 fail-safe brake, torso riser row 7,
  SO-101 keep vs PiPER upgrade path, tethered first bring-up / deferred mini-PC).
  Bench/order-day checks remain; no hardware is purchased.

## Open questions
- **Brain LLM choice** (which hosted model) and when to consider a
  self-hosted finetune.
- **Which chore** to build the first end-to-end learned skill for.
- **Fragile-object grip:** whether a compliant fingertip swap is enough, or
  whether force sensing is needed.
- **Payload:** SO-101 is the modeled first arm (~0.4 m reach, ~0.25–0.5 kg).
  PiPER stays a later upgrade if a chore needs more payload.
- **Nori Bot** (arXiv 2605.16537) remains unread. The column is a linear-rail
  STS3215 lift authored in this repo; no dimension is taken from that paper.
- **Column travel vs rail length:** reconciled to **0.00–0.45 m** model travel
  on the 600 mm rail kit (#185) across URDF, `limits.yaml`, BOM, `spec.md` and
  tests. **Closed (v1.2, 2026-12-31):** keep the STS3215 and switch to a
  **20 mm-lead SFS1620** ball screw (15 mm/s no-load, ~30 s full stroke,
  0.012 m/s policy cap, ~8x rated torque margin) plus **E7 fail-safe brake**;
  reject 5 mm lead (3.75 mm/s) and 24 V stepper/CAN drive (new controller/supply).

## Next steps
v1.2 of [`hardware-bom.md`](hardware-bom.md) closes the pre-purchase engineering
decisions (column 20 mm-lead SFS1620 + E7 brake, torso riser row 7, SO-101 keep
/ PiPER upgrade path, tethered first bring-up). The next high-ROI step is
**ordering the first body** once order-day quotes and bench-order checks are
confirmed, then executing the documented bench bring-up (E-stop/brake, single
servo re-ID, column homing, serial `ros2_control`); software work that remains
(physical `RealBackend` adapter, perception-fed manipulation, multi-object
coverage) can continue while parts ship rather than blocking purchase.

**Parallel now (do not wait for hardware):** run MCP usability evaluations in
sim (Mock/MuJoCo/`robot_mcp --backend ros`) with real LLM tool calls and fixed
scenarios; measure task success, turns, refusal recovery and latency, and fix
tool schemas/prompt before physical integration. The linked order sheet,
assembly sequence and remaining software checklist are in
[`first-body-build-guide.md`](first-body-build-guide.md).
