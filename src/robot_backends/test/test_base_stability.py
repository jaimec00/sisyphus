# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Issue #80: the extended-column, arm-forward pose stays upright in MuJoCo.

The in-process scene model is free-jointed and, as shipped, has no floor, so
this regression splices the same static floor plane the ROS sim uses.  The
representative pose is full column travel (1.20 m) with both arms at joint
zero, which puts the wrists forward of the base.  A 2 s hold on that pose
must keep the base tilt under :data:`MAX_TILT_DEG`.
"""

import math

import mujoco
import numpy as np

from robot_description.mjcf_model import FLOOR_BODIES, load_mjcf_model_with_scene

#: Full model column travel, metres (``column.xacro`` ``max_column_height``).
COLUMN_HEIGHT_M = 1.20
#: Hold duration for the upright check, seconds.
HOLD_SECONDS = 2.0
#: Stated tip-angle limit, degrees.  Measured hold tilt on this pose is
#: well under 1 deg; a tip-over runs past 40 deg.  5 deg sits above contact
#: chatter and below a fall.
MAX_TILT_DEG = 5.0

_ARM_JOINTS = (
    'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll')
_WHEEL_JOINTS = (
    'base_left_wheel', 'base_back_wheel', 'base_right_wheel')


def _joint_qposadr(model, name):
    """Return the qpos address of the joint named ``name``."""
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    assert joint_id >= 0, name
    return int(model.jnt_qposadr[joint_id])


def _actuator_id(model, name):
    """Return the actuator id named ``name``, or -1 if the model has none."""
    return int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name))


def _set_joint(model, data, name, value):
    """Write ``value`` into the joint qpos and its position actuator, if any."""
    data.qpos[_joint_qposadr(model, name)] = value
    actuator_id = _actuator_id(model, name)
    if actuator_id >= 0:
        data.ctrl[actuator_id] = value


def _base_tilt_deg(data, body_id):
    """Return the angle between ``base_link`` +z and world +z, in degrees."""
    rotation = data.xmat[body_id].reshape(3, 3)
    cosine = float(np.clip(rotation[2, 2], -1.0, 1.0))
    return math.degrees(math.acos(cosine))


def _home_extended_forward(model, data):
    """Place the free base at the origin, column up, arms at joint zero."""
    mujoco.mj_resetData(model, data)
    free_adr = _joint_qposadr(model, 'base_free')
    data.qpos[free_adr:free_adr + 7] = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    _set_joint(model, data, 'column_lift', COLUMN_HEIGHT_M)
    for side in ('left', 'right'):
        for suffix in _ARM_JOINTS:
            _set_joint(model, data, f'{side}_{suffix}', 0.0)
        gripper = f'{side}_gripper'
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, gripper)
        open_qpos = float(model.jnt_range[joint_id, 0])
        _set_joint(model, data, gripper, open_qpos)
        _set_joint(model, data, f'{gripper}_mirror', -open_qpos)
    for wheel in _WHEEL_JOINTS:
        actuator_id = _actuator_id(model, wheel)
        if actuator_id >= 0:
            data.ctrl[actuator_id] = 0.0
    mujoco.mj_forward(model, data)


def test_extended_column_arm_forward_pose_stays_upright():
    """Full column and forward arms must not tip past the stated angle.

    Loads the in-process free-jointed model with a floor, holds the
    representative pose for :data:`HOLD_SECONDS`, and asserts the base tilt
    stays under :data:`MAX_TILT_DEG`.
    """
    model = load_mjcf_model_with_scene(FLOOR_BODIES)
    data = mujoco.MjData(model)
    _home_extended_forward(model, data)

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    assert body_id >= 0
    steps = int(round(HOLD_SECONDS / float(model.opt.timestep)))
    max_tilt = 0.0
    for _ in range(steps):
        mujoco.mj_step(model, data)
        tilt = _base_tilt_deg(data, body_id)
        assert math.isfinite(tilt), 'base tilt became non-finite during the hold'
        max_tilt = max(max_tilt, tilt)

    assert max_tilt < MAX_TILT_DEG, (
        'extended-column arm-forward pose tilted %.3f deg, limit %.1f deg'
        % (max_tilt, MAX_TILT_DEG))
