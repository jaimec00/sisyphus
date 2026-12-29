# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure pinhole, MJCF camera-injection and RGB-D rendering helpers.

Why injection lives only in the Python model copy: the C++ ``dfki-ric``
``mujoco_ros2_control`` plugin spawns ``MujocoDepthCamera`` for every MJCF
``<camera>`` element, and that class calls ``eglInitialize`` in its
constructor, which aborts on headless CI (``overlay.xml`` keeps ``ncam=0``
for that reason). The Python ``mujoco.Renderer`` path with OSMesa works
headless on CI (``render_sim_video.py`` proves it), so this module injects
a ``<camera>`` into an **in-memory Python string** and never writes it back
to the sim's MJCF file.

Frame conventions (REP-103 optical frame):
* Optical frame (``head_camera_optical_frame`` / ``head_camera_site``):
  ``+X`` right, ``+Y`` down, ``+Z`` forward (viewing direction).
* MuJoCo ``<camera>`` frame: ``+X`` right, ``+Y`` up, ``-Z`` viewing
  direction (OpenGL convention).
* Therefore ``R_site_from_cam = R_x(180 deg) = diag(1, -1, -1)``: a pinhole
  point in optical coordinates is ``((u - cx)/fx * d, (v - cy)/fy * d, d)``.
"""

from __future__ import annotations

import ctypes.util
from dataclasses import dataclass
import math
import os
import time
import xml.etree.ElementTree as ET

if not os.environ.get('MUJOCO_GL', '').strip():
    os.environ['MUJOCO_GL'] = (
        'osmesa' if ctypes.util.find_library('OSMesa') else 'egl')

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

__all__ = [
    'DEFAULT_CAMERA_NAME',
    'DEFAULT_FOVY_DEG',
    'DEFAULT_SITE_NAME',
    'Intrinsics',
    'build_camera_info_msg',
    'collect_batch_futures',
    'build_image_msgs',
    'inject_head_camera',
    'free_joint_bodies',
    'hinge_joint_names',
    'pinhole_intrinsics',
    'pixel_to_optical_point',
    'quat_from_mat',
    'quat_mul',
    'quat_to_mat',
    'render_rgbd_frame',
    'write_free_joint_pose',
]

DEFAULT_FOVY_DEG = 45.0
DEFAULT_SITE_NAME = 'head_camera_site'
DEFAULT_CAMERA_NAME = 'head_rgbd_cam'


@dataclass(frozen=True)
class Intrinsics:
    """Pinhole intrinsics (square pixels unless constructed directly)."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    def k(self) -> list[float]:
        """Row-major ``3x3`` K matrix matching upstream ``CameraInfo.k``."""
        return [self.fx, 0.0, self.cx,
                0.0, self.fy, self.cy,
                0.0, 0.0, 1.0]

    def p(self) -> list[float]:
        """Row-major ``3x4`` P matrix matching upstream ``CameraInfo.p``."""
        return [self.fx, 0.0, self.cx, 0.0,
                0.0, self.fy, self.cy, 0.0,
                0.0, 0.0, 1.0, 0.0]


def pinhole_intrinsics(width: int, height: int, fovy_deg: float) -> Intrinsics:
    """Compute intrinsics matching ``MujocoDepthCamera`` square-pixel formula.

    ``fy = (height / 2) / tan(fovy / 2)``, ``fx = fy``, ``cx = width / 2``,
    ``cy = height / 2`` (verified in upstream ``mujoco_depth_camera.cpp``).
    """
    if int(width) != width or int(height) != height or width < 2 or height < 2:
        raise ValueError(f'width and height must be ints >= 2, got {width}x{height}')
    if not math.isfinite(float(fovy_deg)) or not (0.0 < float(fovy_deg) < 180.0):
        raise ValueError(f'fovy_deg must lie in (0, 180), got {fovy_deg!r}')
    w, h = int(width), int(height)
    fy = (h / 2.0) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    return Intrinsics(width=w, height=h, fx=fy, fy=fy, cx=w / 2.0, cy=h / 2.0)


def pixel_to_optical_point(u: float, v: float, depth_m: float,
                           intr: Intrinsics) -> tuple[float, float, float] | None:
    """Backproject pixel ``(u, v)`` at metric depth ``depth_m`` into optical frame.

    Returns ``None`` for non-finite or non-positive depth (no 3D point exists
    behind the camera or at infinity without a range). Pure.
    """
    d = float(depth_m)
    if not math.isfinite(d) or d <= 0.0:
        return None
    x = (float(u) - intr.cx) / intr.fx * d
    y = (float(v) - intr.cy) / intr.fy * d
    return (x, y, d)


def quat_normalize(q) -> tuple[float, float, float, float]:
    """Normalize a ``(w, x, y, z)`` quaternion; raise ValueError if zero/nan."""
    vals = tuple(float(v) for v in q)
    norm = math.sqrt(sum(v * v for v in vals))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError(f'invalid quaternion {q!r}')
    return tuple(v / norm for v in vals)


def quat_mul(a, b) -> tuple[float, float, float, float]:
    """Hamilton product of two ``(w, x, y, z)`` quaternions (MuJoCo order)."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_to_mat(q) -> list[list[float]]:
    """3x3 rotation matrix (rows of lists) from ``(w, x, y, z)`` quaternion."""
    w, x, y, z = quat_normalize(q)
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
         2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
         2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
         1.0 - 2.0 * (x * x + y * y)],
    ]


def quat_from_mat(m) -> tuple[float, float, float, float]:
    """Convert 3x3 rotation matrix to ``(w, x, y, z)`` quaternion (Shepperd)."""
    m00, m01, m02 = float(m[0][0]), float(m[0][1]), float(m[0][2])
    m10, m11, m12 = float(m[1][0]), float(m[1][1]), float(m[1][2])
    m20, m21, m22 = float(m[2][0]), float(m[2][1]), float(m[2][2])
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m21 - m12) / s
        y = (m02 - m20) / s
        z = (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        w = (m21 - m12) / s
        x = 0.25 * s
        y = (m01 + m10) / s
        z = (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        w = (m02 - m20) / s
        x = (m01 + m10) / s
        y = 0.25 * s
        z = (m12 + m21) / s
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        w = (m10 - m01) / s
        x = (m02 + m20) / s
        y = (m12 + m21) / s
        z = 0.25 * s
    return quat_normalize((w, x, y, z))


def inject_head_camera(mjcf_xml: str, *,
                       site_name: str = DEFAULT_SITE_NAME,
                       camera_name: str = DEFAULT_CAMERA_NAME,
                       fovy_deg: float = DEFAULT_FOVY_DEG) -> str:
    """Return a new MJCF string with a fixed ``<camera>`` matching ``site``.

    ``site`` is REP-103 optical; the ``<camera>`` is given the local rotation
    ``R_site * R_x(180 deg)`` so its OpenGL viewing axis ``-z_cam`` coincides
    with optical ``+z_site`` and image-up ``+y_cam`` with optical ``-y_site``.
    Position is copied from ``site`` in the parent body's frame. Pure (input
    string is not mutated or written anywhere).
    """
    pinhole_intrinsics(8, 8, fovy_deg)  # validates fovy range
    root = ET.fromstring(mjcf_xml)
    found = None
    for parent in root.iter():
        for child in list(parent):
            if child.tag == 'site' and child.get('name') == site_name:
                found = (parent, child)
                break
        if found is not None:
            break
    if found is None:
        raise ValueError(f'MJCF has no <site name={site_name!r}> to anchor camera')
    parent, _site_el = found

    # Compute exact local pos/quat relative to the containing body via MuJoCo
    # FK on the unmodified model (no Euler-sequence convention guessing).
    model = mujoco.MjModel.from_xml_string(mjcf_xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
    if parent.tag == 'worldbody':
        body_id = 0
    else:
        body_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, parent.get('name', ''))
        if body_id < 0:
            raise ValueError(f'unknown parent body for site {site_name!r}')

    r_parent = data.xmat[body_id].reshape(3, 3)
    r_site = data.site_xmat[site_id].reshape(3, 3)
    r_rel = r_parent.T @ r_site
    p_rel = r_parent.T @ (data.site_xpos[site_id] - data.xpos[body_id])
    # Rx(pi): +x stays +x, +y flips to -y, +z flips to -z.
    r_x180 = np.diag([1.0, -1.0, -1.0])
    r_cam = r_rel @ r_x180
    quat = quat_from_mat(r_cam.tolist())

    cam = ET.Element('camera', {
        'name': camera_name,
        'pos': ' '.join(f'{float(v):.12g}' for v in p_rel),
        'quat': ' '.join(f'{float(v):.12g}' for v in quat),
        'fovy': f'{float(fovy_deg):.12g}',
    })
    index = list(parent).index(_site_el)
    parent.insert(index + 1, cam)
    return ET.tostring(root, encoding='unicode')


def render_rgbd_frame(model, data, renderer, camera_name: str = DEFAULT_CAMERA_NAME):
    """Render one RGB (H, W, 3) uint8 + depth (H, W) float32 pair from ``model``.

    Caller owns ``renderer`` (a ``mujoco.Renderer`` created with desired
    ``height``/``width``). Depth is metric metres along optical Z from MuJoCo's
    offscreen depth render. Pure with respect to ROS (no messages touched).
    """
    renderer.disable_depth_rendering()
    renderer.update_scene(data, camera=camera_name)
    rgb = np.array(renderer.render(), dtype=np.uint8, copy=True)

    renderer.enable_depth_rendering()
    renderer.update_scene(data, camera=camera_name)
    depth = np.array(renderer.render(), dtype=np.float32, copy=True)
    renderer.disable_depth_rendering()
    return rgb, depth


def build_image_msgs(rgb, depth, stamp, frame_id: str):
    """Build ``(color_Image, depth_Image)`` ROS messages (rgb8 / 32FC1 LE)."""
    from sensor_msgs.msg import Image

    rgb_arr = np.ascontiguousarray(rgb, dtype=np.uint8)
    depth_arr = np.ascontiguousarray(depth, dtype='<f4')
    h, w = int(rgb_arr.shape[0]), int(rgb_arr.shape[1])

    color = Image()
    color.header.stamp = stamp
    color.header.frame_id = frame_id
    color.height = h
    color.width = w
    color.encoding = 'rgb8'
    color.is_bigendian = 0
    color.step = w * 3
    color.data = rgb_arr.tobytes()

    dmsg = Image()
    dmsg.header.stamp = stamp
    dmsg.header.frame_id = frame_id
    dmsg.height = h
    dmsg.width = w
    dmsg.encoding = '32FC1'
    dmsg.is_bigendian = 0
    dmsg.step = w * 4
    dmsg.data = depth_arr.tobytes()
    return color, dmsg


def build_camera_info_msg(intr: Intrinsics, stamp, frame_id: str):
    """Build ``sensor_msgs/CameraInfo`` matching upstream K/P/D layout."""
    from sensor_msgs.msg import CameraInfo

    info = CameraInfo()
    info.header.stamp = stamp
    info.header.frame_id = frame_id
    info.height = intr.height
    info.width = intr.width
    info.distortion_model = 'plumb_bob'
    info.k = list(intr.k())
    info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
    info.p = list(intr.p())
    return info


def write_free_joint_pose(model, data, joint_id: int, position, ros_quat_xyzw):
    """Write ROS pose into a MuJoCo FREE joint's qpos ``[x,y,z, qw,qx,qy,qz]``.

    Converts ROS ``(x, y, z, w)`` quaternion order to MuJoCo ``(w, x, y, z)``
    and normalizes. Pure array write (caller runs ``mj_forward``).
    """
    if int(model.jnt_type[int(joint_id)]) != int(mujoco.mjtJoint.mjJNT_FREE):
        raise ValueError(f'joint id {joint_id} is not a FREE joint')
    qx, qy, qz, qw = ros_quat_xyzw
    wxyz = quat_normalize((qw, qx, qy, qz))
    adr = int(model.jnt_qposadr[int(joint_id)])
    data.qpos[adr:adr + 3] = [float(v) for v in position]
    data.qpos[adr + 3:adr + 7] = list(wxyz)


def free_joint_bodies(model) -> list[tuple[int, str]]:
    """Return ``[(joint_id, body_name), ...]`` for all FREE joints (incl. base)."""
    out = []
    for j in range(int(model.njnt)):
        if int(model.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE):
            body_id = int(model.jnt_bodyid[j])
            body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
            out.append((j, str(body_name)))
    return out


def hinge_joint_names(model) -> list[tuple[int, str]]:
    """Return ``[(qpos_adr, joint_name), ...]`` for non-FREE 1-DOF joints."""
    out = []
    for j in range(int(model.njnt)):
        if int(model.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE):
            continue
        adr = int(model.jnt_qposadr[j])
        jname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j)
        out.append((adr, str(jname)))
    return out


def collect_batch_futures(futures_by_key, timeout_s, *,
                          monotonic=time.monotonic, sleep=time.sleep):
    """Wait once for already-dispatched futures under ONE shared deadline.

    Sequential per-key waits stack N timeout windows when several peers fail
    to answer; batching futures and waiting on all of them under one deadline
    bounds the whole round to ``timeout_s`` seconds. Returns
    ``(done_dict, sorted_unfinished_keys)``; unfinished futures are cancelled
    and never included in ``done_dict``.
    """
    if timeout_s < 0:
        raise ValueError(f'timeout_s must be >= 0, got {timeout_s!r}')
    deadline = float(monotonic()) + float(timeout_s)
    while True:
        missing = sorted(k for k, f in futures_by_key.items() if not f.done())
        if not missing:
            return dict(futures_by_key), []
        remaining = deadline - float(monotonic())
        if remaining <= 0.0:
            for key in missing:
                futures_by_key[key].cancel()
            done = {k: f for k, f in futures_by_key.items() if f.done()}
            return done, missing
        sleep(min(0.005, remaining))
