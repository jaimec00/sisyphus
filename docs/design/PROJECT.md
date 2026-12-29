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
- **Not built:** Real backend, perception beyond a skeleton, wiring the
  operator skills to the Nav2/MoveIt ROS stack. No hardware purchased.
- **BOM:** [`hardware-bom.md`](hardware-bom.md) is a candidate parts list.
  Remaining software work comes before a hardware purchase.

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
  tests. Remaining pre-purchase column decision: direct STS3215 on a 5 mm lead
  yields only ~3.75 mm/s (45 rpm), so actuator / gear ratio must be chosen (see
  `hardware-bom.md` speed check and homing timeout overrides).

## Next steps
Remaining software work comes before a hardware purchase:

1. **Real backend** behind the same `RobotBackend` interface.
2. **Perception** that emits structured scene data with coordinates.
3. **Wire the operator skills** to the classical Nav2/MoveIt ROS stack.
4. **Open sim issues**, including server-side chore guards and the column
   travel versus 600 mm rail mismatch.
5. After that software work, revisit the candidate BOM and a first physical
   body.
