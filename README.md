# Sisyphus

An autonomous household-chore robot: an LLM brain driving a mobile manipulator
(holonomic base, extendable column, two arms), built on **ROS 2 Jazzy** and
developed **sim-first** in MuJoCo.

The repository holds the skill API, safety layer, Mock and MuJoCo backends,
robot description, world store, Nav2 and MoveIt stacks, and the sim bringup.
A Real backend is not built. Perception is a skeleton. The brain skill path is
not wired to the Nav2/MoveIt ROS stack. No hardware has been purchased.

See [`docs/design/spec.md`](docs/design/spec.md) for what the robot currently
is, [`docs/design/PROJECT.md`](docs/design/PROJECT.md) for the goal and open
questions, and [`docs/design/hardware-bom.md`](docs/design/hardware-bom.md)
for the candidate parts list.

## Layout
- `src/robot_*` — ROS 2 packages for the brain assets, skills, safety,
  backends, perception, description, world store, navigation, MoveIt, MCP
  tools, and bringup.
- `docs/design/` — current robot state, project status, candidate BOM, and
  historical PR breakdowns.
- `AGENTS.md` — coding guide: invariants, commands, and working rules.

## Getting started
Requires [pixi](https://pixi.sh). ROS 2 Jazzy is provided via RoboStack.

```bash
pixi install
vcs import src < robot.repos   # when the vendored sources are missing
pixi run build                 # colcon build --symlink-install
pixi run test                  # colcon test + results + zero-test guard
pixi run render-sim-video      # MP4 of the in-process MuJoCo apartment demo
pixi run render-ros-sim-video  # MP4 of the ROS MuJoCo pick-and-place chore
```

`pixi run render-sim-video` writes `artifacts/sim-demo.mp4` by default.
`pixi run render-ros-sim-video` writes `artifacts/ros-chore.mp4`. That clip
records the ROS simulation while the `pick_and_place` action grasps, carries,
and places the remote.
Pass a path with
`pixi run bash -c 'source install/setup.bash && python scripts/render_sim_video.py --output /tmp/sim-demo.mp4'`.
Rendering is headless: the script uses MuJoCo's offscreen renderer and, when
`MUJOCO_GL` is unset, selects OSMesa if `libOSMesa` is installed, otherwise
EGL. Install the software GL library with `sudo apt-get install -y libosmesa6`
on a machine that has neither a GPU EGL device nor a display.

`pixi run test` runs the workspace suite through
[`scripts/check_test_integrity.py`](scripts/check_test_integrity.py), which
prints a per-package table of collected tests and **fails** if any package
produced no result file, collected zero tests, or skipped every test it
collected — `colcon test` alone reports all three as green. Every package
whose `package.xml` this repo tracks is audited (`COLCON_IGNORE` grants no
exemption); packages imported into `src/` from elsewhere are listed but not
required to have tests. It also **ratchets** each package against the count of
tests it ran last time (`scripts/test_baseline.json`), so a suite cannot
quietly shrink — by deletion or by `@pytest.mark.skip`. That floor keeps
itself: a green run raises it and leaves the updated file to be committed with
the tests that grew it, while *lowering* one is deliberate
(`ALLOW_TEST_DECREASE=1 pixi run test`). Use `pixi run test-audit` to re-read
the last run's results, with their age, without re-running anything — it never
writes.

Tests run on CI: GitHub Actions installs the stack and runs `pixi run test`
(`.github/workflows/test.yml`).

## License
MIT — see [`LICENSE`](LICENSE).
