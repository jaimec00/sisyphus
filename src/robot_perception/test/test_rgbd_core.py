# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure unit tests for pinhole math, MJCF camera injection and RGB-D packing.

No ROS graph and no GL context is needed here: models are compiled and run
through ``mj_forward`` only. Offscreen rendering and live ROS publishing are
covered in ``test_rgbd_bridge_launch.py`` (nightly tier on CI OSMesa).
"""

import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest

from robot_perception.rgbd_core import (
    build_camera_info_msg,
    build_image_msgs,
    collect_batch_futures,
    DEFAULT_CAMERA_NAME,
    free_joint_bodies,
    hinge_joint_names,
    inject_head_camera,
    Intrinsics,
    pinhole_intrinsics,
    pixel_to_optical_point,
    quat_from_mat,
    quat_mul,
    quat_normalize,
    quat_to_mat,
    write_free_joint_pose,
)


@pytest.fixture(scope='module')
def derived_xml(tmp_path_factory):
    """Return one real derived drivable MJCF XML string for the module."""
    from robot_description.mjcf_model import write_mjcf_model
    path = tmp_path_factory.mktemp('rgbd_mjcf') / 'derived.xml'
    return write_mjcf_model(str(path), base_free_joint=True)


def test_pinhole_intrinsics_match_upstream_formula_and_k_p():
    intr = pinhole_intrinsics(320, 240, 45.0)
    expected_fy = 120.0 / math.tan(math.radians(22.5))
    assert math.isclose(intr.fx, expected_fy, rel_tol=1e-12)
    assert math.isclose(intr.fy, expected_fy, rel_tol=1e-12)
    assert intr.cx == 160.0 and intr.cy == 120.0
    assert intr.k() == [intr.fx, 0.0, 160.0, 0.0, intr.fy, 120.0, 0.0, 0.0, 1.0]
    assert intr.p() == [intr.fx, 0.0, 160.0, 0.0,
                        0.0, intr.fy, 120.0, 0.0,
                        0.0, 0.0, 1.0, 0.0]


def test_pinhole_intrinsics_rejects_invalid_dimensions_and_fov():
    for width, height, fovy in ((0, 240, 45.0), (320, 0, 45.0),
                                (320, 240, 0.0), (320, 240, 180.0),
                                (320, 240, -10.0)):
        with pytest.raises(ValueError):
            pinhole_intrinsics(width, height, fovy)


def test_pixel_to_optical_point_center_offset_and_invalid_depth():
    intr = pinhole_intrinsics(320, 240, 60.0)
    centre = pixel_to_optical_point(intr.cx, intr.cy, 2.0, intr)
    assert centre == (0.0, 0.0, 2.0)
    u = intr.cx + intr.fx * 0.5
    v = intr.cy + intr.fy * 0.25
    pt = pixel_to_optical_point(u, v, 2.0, intr)
    assert math.isclose(pt[0], 1.0, abs_tol=1e-12)
    assert math.isclose(pt[1], 0.5, abs_tol=1e-12)
    assert math.isclose(pt[2], 2.0, abs_tol=1e-12)
    for bad in (0.0, -1.0, float('nan'), float('inf')):
        assert pixel_to_optical_point(160, 120, bad, intr) is None


def test_quaternion_hamilton_and_matrix_conversions_roundtrip():
    assert quat_to_mat((0.0, 1.0, 0.0, 0.0)) == [
        [1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
    q = quat_normalize((0.9, 0.1, -0.2, 0.3))
    m = quat_to_mat(q)
    back = quat_from_mat(m)
    dot = abs(sum(a * b for a, b in zip(q, back)))
    assert math.isclose(dot, 1.0, abs_tol=1e-9)
    ident = quat_mul((1.0, 0.0, 0.0, 0.0), q)
    assert math.isclose(ident[0], q[0] / math.sqrt(sum(v * v for v in q)),
                        abs_tol=1e-9)


def test_inject_head_camera_is_pure_and_adds_one_camera(derived_xml):
    snapshot = str(derived_xml)
    assert ET.fromstring(derived_xml).findall('.//camera') == []

    injected = inject_head_camera(derived_xml, fovy_deg=50.0)

    assert derived_xml == snapshot
    root_new = ET.fromstring(injected)
    cams = root_new.findall('.//camera')
    assert len(cams) == 1
    assert cams[0].get('name') == DEFAULT_CAMERA_NAME
    assert float(cams[0].get('fovy')) == pytest.approx(50.0)
    assert len(root_new.findall('.//site')) == len(
        ET.fromstring(derived_xml).findall('.//site'))


def test_inject_head_camera_missing_site_raises_value_error(derived_xml):
    with pytest.raises(ValueError, match='no <site'):
        inject_head_camera(derived_xml, site_name='nonexistent_site')


def test_compiled_camera_optical_axes_match_rep103_site(derived_xml):
    injected = inject_head_camera(derived_xml, fovy_deg=45.0)
    model = mujoco.MjModel.from_xml_string(injected)
    assert int(model.ncam) == 1
    data = mujoco.MjData(model)

    # Lift column to non-zero value to prove camera rides the mount cleanly.
    col_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'column_lift')
    data.qpos[int(model.jnt_qposadr[col_id])] = 0.5
    mujoco.mj_forward(model, data)

    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, DEFAULT_CAMERA_NAME)
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, 'head_camera_site')
    r_cam = data.cam_xmat[cam_id].reshape(3, 3)
    r_site = data.site_xmat[site_id].reshape(3, 3)

    # Camera OpenGL frame -> optical frame: x same, y negated, -z_view == +z_opt.
    assert np.allclose(r_cam[:, 0], r_site[:, 0], atol=1e-5)
    assert np.allclose(r_cam[:, 1], -r_site[:, 1], atol=1e-5)
    assert np.allclose(-r_cam[:, 2], r_site[:, 2], atol=1e-5)
    assert np.allclose(data.cam_xpos[cam_id], data.site_xpos[site_id], atol=1e-5)


def test_build_image_msgs_encodings_steps_and_roundtrip():
    rgb = np.arange(36, dtype=np.uint8).reshape(4, 3, 3)
    depth = np.arange(12, dtype=np.float32).reshape(4, 3) + 1.0
    color, dmsg = build_image_msgs(rgb, depth, None, 'head_camera_optical_frame')
    assert color.height == 4 and color.width == 3
    assert color.encoding == 'rgb8' and color.step == 9 and color.is_bigendian == 0
    assert bytes(color.data) == rgb.tobytes()
    assert dmsg.encoding == '32FC1' and dmsg.step == 12 and dmsg.is_bigendian == 0
    assert len(dmsg.data) == 48
    back = np.frombuffer(dmsg.data, dtype='<f4').reshape(4, 3)
    assert np.allclose(back, depth)


def test_build_camera_info_msg_layout_and_frame():
    from builtin_interfaces.msg import Time as RosTime
    intr = Intrinsics(width=160, height=120, fx=120.0, fy=120.0, cx=80.0, cy=60.0)
    stamp = RosTime(sec=3, nanosec=7)
    info = build_camera_info_msg(intr, stamp, 'head_camera_optical_frame')
    assert info.header.frame_id == 'head_camera_optical_frame'
    assert info.header.stamp.sec == 3 and info.header.stamp.nanosec == 7
    assert info.height == 120 and info.width == 160
    assert info.distortion_model == 'plumb_bob'
    assert list(info.k) == intr.k()
    assert list(info.p) == intr.p()
    assert list(info.d) == [0.0] * 5


def test_write_free_joint_pose_and_joint_maps_match_ros_conventions(derived_xml):
    model = mujoco.MjModel.from_xml_string(derived_xml)
    data = mujoco.MjData(model)
    free_map = {body: jid for jid, body in free_joint_bodies(model)}
    hinge_names = [name for _adr, name in hinge_joint_names(model)]
    assert 'base_link' in free_map
    assert 'column_lift' in hinge_names

    jid = free_map['base_link']
    yaw = 0.6
    # ROS quaternion order is (x, y, z, w): pure yaw about z by ``yaw``.
    ros_q = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    write_free_joint_pose(model, data, jid, (1.2, -0.4, 0.1), ros_q)
    mujoco.mj_forward(model, data)

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    assert np.allclose(data.xpos[body_id], (1.2, -0.4, 0.1), atol=1e-9)
    # MuJoCo data.xquat order is (w, x, y, z).
    assert np.allclose(
        data.xquat[body_id],
        (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)), atol=1e-9)

    col_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'column_lift')
    with pytest.raises(ValueError):
        write_free_joint_pose(model, data, col_jid, (0, 0, 0), (0, 0, 0, 1))


class _FakeFuture:
    """Minimal future double with controllable completion."""

    def __init__(self):
        self._done = False
        self.cancelled = False

    def done(self):
        """Return whether the future is complete."""
        return self._done

    def cancel(self):
        """Mark cancelled and record that cancellation happened."""
        self.cancelled = True
        return True

    def complete(self):
        """Mark complete without cancelling."""
        self._done = True


def test_collect_batch_futures_returns_immediately_when_all_done():
    """No sleeping and no cancelling when every future is already done."""
    futures = {'a': _FakeFuture(), 'b': _FakeFuture()}
    for f in futures.values():
        f.complete()

    def _no_sleep(_s):
        raise AssertionError('sleep must not be called when all done')

    done, missing = collect_batch_futures(futures, 0.5, sleep=_no_sleep)
    assert set(done) == {'a', 'b'} and missing == []
    assert all(not f.cancelled for f in futures.values())


def test_collect_batch_futures_uses_one_shared_deadline_and_cancels_rest():
    """Late and missing keys share one window; only unfinished are cancelled."""
    futures = {'a': _FakeFuture(), 'b': _FakeFuture(), 'c': _FakeFuture()}
    clock = {'t': 100.0}

    def _sleep(seconds):
        clock['t'] += seconds
        if clock['t'] >= 100.03:
            futures['a'].complete()
        if clock['t'] >= 100.11:
            futures['b'].complete()

    done, missing = collect_batch_futures(
        futures, 0.2, monotonic=lambda: clock['t'], sleep=_sleep)
    assert set(done) == {'a', 'b'}
    assert missing == ['c']
    assert futures['c'].cancelled and futures['c'] not in done.values()
    assert not futures['a'].cancelled and not futures['b'].cancelled
    assert clock['t'] <= 100.2 + 1e-6
