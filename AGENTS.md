# AGENTS.md — Sisyphus household-robot

Coding guide for this repository. Current robot facts live in the design docs
named below. Read those before non-trivial work.

## What this is
Sisyphus is an autonomous household-chore robot: an LLM brain driving a mobile
manipulator with a holonomic base, an extendable column, and two arms. The
stack is ROS 2 Jazzy, developed sim-first in MuJoCo. The brain commands skills
(goals and poses). Planning, inverse kinematics, and motion live below that
API.

## Where current facts live
- `docs/design/spec.md` — what the robot currently is: body, seams, sim stack,
  and what is not built yet.
- `docs/design/PROJECT.md` — goal, current status, open questions, and next
  steps.
- `docs/design/hardware-bom.md` — candidate parts list for a first physical
  body. Nothing on that list has been purchased.

## Environment and commands
The environment is pixi with RoboStack (`robostack-jazzy`). Work inside
`pixi shell` after install.

```bash
pixi install
vcs import src < robot.repos   # when the vendored sources are missing
pixi run build                 # colcon build --symlink-install
pixi run test                  # fast suite (PR gate)
pixi run test-nightly          # also Nav2 / MoveIt / bringup stack launches
```

Python (rclpy) is the primary language. C++ is reserved for a custom
controller or MCU firmware. The stack is headless; Foxglove
(`foxglove_bridge`) is the visualizer.

## Architectural invariants
1. **The skill API is the seam.** The brain commands skills (goals and poses).
   Inverse kinematics and planning live below the API.
2. **Backend abstraction.** Mock, Sim (MuJoCo), and Real sit behind one
   interface. New code works against Mock first.
3. **The safety layer is never bypassed.** It clamps or rejects illegal
   commands.
4. **Perception emits structured scene data with coordinates.**
5. **Reuse MoveIt 2, Nav2, and MuJoCo** as dependencies.

## Working rules
- Match the surrounding style.
- Tests must exercise the behavior.
- Commit in small increments.
- Secrets are never committed.
- One change per pull request.
- Tests run on CI: GitHub Actions runs `pixi run test`.
