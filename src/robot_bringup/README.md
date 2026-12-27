# robot_bringup

Bringup: launch files (Python) + params (YAML) for the assembled robot.

This package launches the robot description, the world service, and the MuJoCo
sim:

```sh
ros2 launch robot_bringup robot.launch.py
```

This starts `robot_state_publisher` (against the *installed*
`robot_description`, resolved through the ament index -- no source-tree
fallback) and its standard companion `joint_state_publisher`, so the
full link tree -- including the movable-joint frames (wheels, `column_lift`,
arm joints) -- is published and observable in TF. Launch files and params are
installed via ament and exercised end-to-end by `test/test_tf_tree.py`.

`mujoco.launch.py` brings up the MuJoCo ROS sim. Nav2 and MoveIt have their
own packages. See `docs/design/spec.md` for the current robot state.
