# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Headless RGB-D camera bridge publishing ``Image``/``CameraInfo`` from MuJoCo.

Uses ``mujoco.Renderer`` with OSMesa (software OpenGL, no GPU/EGL needed on
CI) on a **private Python copy** of the sim's derived MJCF with an injected
``<camera>`` matching ``head_camera_site`` (the C++ sim's MJCF on disk is
never modified, so ``dfki-ric`` never sees a ``<camera>`` and never starts its
EGL-dependent ``MujocoDepthCamera``).

Every tick syncs this mirror's ``qpos`` from live sim telemetry:
* non-free joints from ``/joint_states``;
* every FREE joint (the base and free-jointed world objects) from
  ``/mujoco_get_body_state`` via ``GetBodyState``.

If any body-state query fails or times out, the frame is skipped (no torn
poses published). Uses ``MultiThreadedExecutor`` so timer callback blocking
waits are serviced by sibling executor threads.
"""

from __future__ import annotations

import ctypes.util
import os
import time

if not os.environ.get('MUJOCO_GL', '').strip():
    os.environ['MUJOCO_GL'] = (
        'osmesa' if ctypes.util.find_library('OSMesa') else 'egl')

import mujoco  # noqa: E402
from mujoco_ros2_control.srv import GetBodyState  # noqa: E402
import rclpy  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from robot_perception.rgbd_core import (  # noqa: E402
    build_camera_info_msg,
    build_image_msgs,
    collect_batch_futures,
    DEFAULT_CAMERA_NAME,
    DEFAULT_FOVY_DEG,
    DEFAULT_SITE_NAME,
    free_joint_bodies,
    hinge_joint_names,
    inject_head_camera,
    pinhole_intrinsics,
    render_rgbd_frame,
    write_free_joint_pose,
)
from sensor_msgs.msg import CameraInfo, Image, JointState  # noqa: E402

__all__ = ['HeadlessRgbdBridgeNode', 'main']

DEFAULT_MJCF = os.path.join(os.path.expanduser('~'), '.ros',
                            'sisyphus_derived_scene.xml')


class HeadlessRgbdBridgeNode(Node):
    """Render ``head_camera`` RGB + depth from sim state over OSMesa."""

    def __init__(self) -> None:
        """Declare parameters, create pub/sub/clients and lazy GL renderer."""
        super().__init__('headless_rgbd_bridge')
        self.declare_parameter('mjcf_path', DEFAULT_MJCF)
        self.declare_parameter('site_name', DEFAULT_SITE_NAME)
        self.declare_parameter('camera_name', DEFAULT_CAMERA_NAME)
        self.declare_parameter('frame_id', 'head_camera_optical_frame')
        self.declare_parameter('topic_prefix', '/head_camera')
        self.declare_parameter('joint_state_topic', '/joint_states')
        self.declare_parameter('body_state_service', '/mujoco_get_body_state')
        self.declare_parameter('width', 320)
        self.declare_parameter('height', 240)
        self.declare_parameter('fovy_deg', DEFAULT_FOVY_DEG)
        self.declare_parameter('publish_rate', 5.0)
        self.declare_parameter('service_timeout_s', 0.5)

        self._mjcf_path = os.path.expanduser(
            str(self.get_parameter('mjcf_path').value))
        self._site_name = str(self.get_parameter('site_name').value)
        self._camera_name = str(self.get_parameter('camera_name').value)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._width = int(self.get_parameter('width').value)
        self._height = int(self.get_parameter('height').value)
        self._fovy_deg = float(self.get_parameter('fovy_deg').value)
        self._service_timeout_s = float(
            self.get_parameter('service_timeout_s').value)
        publish_rate = float(self.get_parameter('publish_rate').value)
        topic_prefix = str(self.get_parameter('topic_prefix').value).rstrip('/')
        joint_topic = str(self.get_parameter('joint_state_topic').value)
        body_service = str(self.get_parameter('body_state_service').value)

        self._intr = pinhole_intrinsics(self._width, self._height, self._fovy_deg)
        self._model = None
        self._data = None
        self._renderer = None
        self._hinges = []
        self._free_joints = []
        self._joint_map = {}
        self._busy = False
        self._logged_first_frame = False

        self._group = ReentrantCallbackGroup()
        self._color_pub = self.create_publisher(
            Image, f'{topic_prefix}/color/image_raw', 10)
        self._depth_pub = self.create_publisher(
            Image, f'{topic_prefix}/depth/image_raw', 10)
        self._color_info_pub = self.create_publisher(
            CameraInfo,
            f'{topic_prefix}/color/camera_info', 10)
        self._depth_info_pub = self.create_publisher(
            CameraInfo,
            f'{topic_prefix}/depth/camera_info', 10)
        self.create_subscription(
            JointState, joint_topic, self._on_joint_state, 20,
            callback_group=self._group)
        self._body_client = self.create_client(
            GetBodyState, body_service, callback_group=self._group)
        self.create_timer(1.0 / max(publish_rate, 0.1), self._on_timer,
                          callback_group=self._group)

    @property
    def renderer(self):
        """Return owned ``mujoco.Renderer`` (or None before model load)."""
        return self._renderer

    def _on_joint_state(self, msg) -> None:
        for name, pos in zip(msg.name, msg.position):
            self._joint_map[name] = float(pos)

    def _ensure_model(self) -> bool:
        if self._model is not None:
            return True
        try:
            with open(self._mjcf_path, 'r', encoding='utf-8') as handle:
                xml_text = handle.read()
        except OSError as exc:
            self.get_logger().warn(f'MJCF file not ready ({self._mjcf_path}): {exc}')
            return False
        injected = inject_head_camera(
            xml_text, site_name=self._site_name, camera_name=self._camera_name,
            fovy_deg=self._fovy_deg)
        model = mujoco.MjModel.from_xml_string(injected)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        renderer = mujoco.Renderer(model, self._height, self._width)
        self._model = model
        self._data = data
        self._renderer = renderer
        self._hinges = hinge_joint_names(model)
        self._free_joints = free_joint_bodies(model)
        self.get_logger().info(
            f'RGB-D bridge model ready: {len(self._free_joints)} free bodies, '
            f'camera {self._camera_name!r} -> {self._frame_id!r}')
        return True

    def _read_body_poses_batch(self, body_names):
        """Query all ``body_names`` concurrently; return ``(poses, errors)``."""
        poses = {}
        errors = {}
        if not body_names:
            return poses, errors
        if not self._body_client.service_is_ready():
            if not self._body_client.wait_for_service(
                    timeout_sec=self._service_timeout_s):
                for name in body_names:
                    errors[name] = 'service not ready'
                return poses, errors

        futures = {}
        for name in body_names:
            req = GetBodyState.Request()
            req.body_name = name
            futures[name] = self._body_client.call_async(req)

        done, missing = collect_batch_futures(
            futures, self._service_timeout_s)
        for name in missing:
            errors[name] = 'response timeout'
        for name, future in done.items():
            try:
                response = future.result()
            except Exception as exc:  # noqa: BLE001 - report transport error
                errors[name] = f'{type(exc).__name__}: {exc}'
                continue
            if response is None or not response.success:
                msg = getattr(response, 'message', 'no response')
                errors[name] = f'refused ({msg})'
                continue
            p = response.pose.position
            q = response.pose.orientation
            poses[name] = ((float(p.x), float(p.y), float(p.z)),
                           (float(q.x), float(q.y), float(q.z), float(q.w)))
        return poses, errors

    def _sync_qpos(self):
        """Sync mirror qpos from live sim; return ``(ok, detail_message)``."""
        for adr, jname in self._hinges:
            if jname in self._joint_map:
                self._data.qpos[adr] = self._joint_map[jname]
        names = [body_name for _jid, body_name in self._free_joints]
        poses, errors = self._read_body_poses_batch(names)
        if errors:
            first = sorted(errors.items())[0]
            return False, (f'{len(errors)}/{len(names)} body poses failed '
                           f'(first {first[0]!r}: {first[1]})')
        for joint_id, body_name in self._free_joints:
            pos, quat = poses[body_name]
            write_free_joint_pose(self._model, self._data, joint_id, pos, quat)
        mujoco.mj_forward(self._model, self._data)
        return True, 'ok'

    def _on_timer(self) -> None:
        if self._busy:
            return
        self._busy = True
        try:
            if not self._ensure_model():
                return
            t0 = time.monotonic()
            ok, detail = self._sync_qpos()
            t1 = time.monotonic()
            if not ok:
                self.get_logger().warn(
                    f'RGB-D frame skipped ({t1 - t0:.3f}s sync): {detail}',
                    throttle_duration_sec=2.0)
                return
            rgb, depth = render_rgbd_frame(
                self._model, self._data, self._renderer, self._camera_name)
            t2 = time.monotonic()
            stamp = self.get_clock().now().to_msg()
            color_msg, depth_msg = build_image_msgs(
                rgb, depth, stamp, self._frame_id)
            color_info = build_camera_info_msg(
                self._intr, stamp, self._frame_id)
            depth_info = build_camera_info_msg(
                self._intr, stamp, self._frame_id)
            self._color_pub.publish(color_msg)
            self._depth_pub.publish(depth_msg)
            self._color_info_pub.publish(color_info)
            self._depth_info_pub.publish(depth_info)
            if not self._logged_first_frame:
                self._logged_first_frame = True
                self.get_logger().info(
                    f'RGB-D first frame published ({self._width}x{self._height}): '
                    f'sync={t1 - t0:.3f}s render={t2 - t1:.3f}s')
            elif t2 - t1 > 2.0:
                self.get_logger().warn(
                    f'RGB-D slow render: {t2 - t1:.3f}s',
                    throttle_duration_sec=10.0)
        except Exception as exc:  # noqa: BLE001 - timer must not kill node silently
            self.get_logger().error(
                f'RGB-D timer error: {type(exc).__name__}: {exc}')
        finally:
            self._busy = False


def main(args=None) -> None:
    """Run bridge node under a ``MultiThreadedExecutor``."""
    rclpy.init(args=args)
    node = HeadlessRgbdBridgeNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.renderer is not None:
            node.renderer.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
