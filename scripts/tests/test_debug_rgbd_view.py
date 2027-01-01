# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Temporary diagnostic for the offscreen head-camera render."""

import os
from pathlib import Path

os.environ['MUJOCO_GL'] = 'osmesa'

import mujoco  # noqa: E402
import numpy as np  # noqa: E402


def test_debug_camera_view(tmp_path):
    """Fail with camera/render stats so CI logs show what the head sees."""
    from robot_description.mjcf_model import write_mjcf_model
    from robot_perception.rgbd_core import (
        DEFAULT_CAMERA_NAME,
        inject_head_camera,
        render_rgbd_frame,
    )

    xml_text = write_mjcf_model(
        str(Path(tmp_path) / 'scene.xml'), base_free_joint=True)
    injected = inject_head_camera(xml_text, fovy_deg=50.0)
    model = mujoco.MjModel.from_xml_string(injected)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, 120, 160)
    try:
        rgb, depth = render_rgbd_frame(
            model, data, renderer, DEFAULT_CAMERA_NAME)
        cam_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_CAMERA, DEFAULT_CAMERA_NAME)
        site_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_SITE, 'head_camera_site')
        cam_pos = data.cam_xpos[cam_id].tolist()
        cam_mat = data.cam_xmat[cam_id].reshape(3, 3).tolist()
        site_pos = data.site_xpos[site_id].tolist()
        col_top = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, 'column_top')
        geoms = []
        for g in range(model.ngeom):
            if model.geom_bodyid[g] == col_top:
                geoms.append((
                    mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g),
                    int(model.geom_type[g]),
                    data.geom_xpos[g].tolist(),
                    model.geom_size[g].tolist(),
                ))
        raise AssertionError(
            'rgb min/max/mean=%s/%s/%s depth min/max/mean=%s/%s/%s '
            'cam_pos=%s cam_mat=%s site_pos=%s col_top=%s geoms=%s'
            % (rgb.min(), rgb.max(), rgb.mean(), depth.min(), depth.max(),
               depth.mean(), cam_pos, cam_mat, site_pos,
               data.xpos[col_top].tolist(), geoms))
    finally:
        renderer.close()
