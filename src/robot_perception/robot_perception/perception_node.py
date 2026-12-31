# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Depth-to-world perception node (#194).

Consumes a depth image + ``CameraInfo``, backprojects valid pixels, transforms
the optical-frame points to the configured world frame via TF at the image
timestamp, clusters points above a known support plane, tracks clusters with
``ObjectTracker``, and writes the tracked object poses into ``robot_world`` via
the ``AddObject`` / ``UpdateObjectPose`` world services (never file edits).

All geometric and filtering logic lives in the pure modules
(``rgbd_core``, ``depth_objects``, ``world_sync``); this file is the thin ROS
shell: subscriptions, TF lookup, service calls, parameters, executor.
"""

from __future__ import annotations

import json
import math
import threading
import time

from geometry_msgs.msg import Pose as RosPose
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from robot_perception.depth_objects import (
    backproject_depth,
    detect_clusters_on_support,
    ObjectTracker,
    quat_xyzw_to_matrix,
    transform_points,
)
from robot_perception.rgbd_core import Intrinsics
from robot_perception.world_sync import PerceptionWorldSync
from robot_world import WorldDocument
from robot_world_ros_interfaces.srv import (
    AddObject,
    GetWorld,
    UpdateObjectPose,
)
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

__all__ = ['DepthPerceptionNode', 'main']

DEFAULT_DEPTH_TOPIC = '/head_camera/depth/image_raw'
DEFAULT_INFO_TOPIC = '/head_camera/depth/camera_info'
DEFAULT_WORLD_SERVICE = '/world_query/get_world'
DEFAULT_UPDATE_SERVICE = '/world_query/update_object_pose'
DEFAULT_ADD_SERVICE = '/world_query/add_object'
DEFAULT_TARGET_FRAME = 'world'


def _depth_array_from_message(message):
    """Decode a ``sensor_msgs/Image`` depth payload into a float32 2-D array."""
    if message.encoding == '32FC1':
        dtype = '>f4' if message.is_bigendian else '<f4'
        data = np.frombuffer(bytes(message.data), dtype=dtype)
        return data.reshape(message.height, message.width).astype(
            np.float32, copy=False)
    if message.encoding == '16UC1':
        dtype = '>u2' if message.is_bigendian else '<u2'
        data = np.frombuffer(bytes(message.data), dtype=dtype)
        return (data.reshape(message.height, message.width).astype(np.float32)
                * 0.001)
    raise ValueError(f'unsupported depth encoding {message.encoding!r}')


def _intrinsics_from_info(info, width, height):
    """Build pinhole ``Intrinsics`` from a ``CameraInfo`` message."""
    k = list(info.k)
    if len(k) != 9:
        raise ValueError('CameraInfo.k must have 9 entries')
    fx, fy, cx, cy = float(k[0]), float(k[4]), float(k[2]), float(k[5])
    if not all(math.isfinite(v) for v in (fx, fy, cx, cy)):
        raise ValueError('CameraInfo.k contains non-finite values')
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError('CameraInfo focal lengths must be positive')
    return Intrinsics(width=int(width), height=int(height),
                      fx=fx, fy=fy, cx=cx, cy=cy)


def _pose_message(position_xyz, orientation_xyzw):
    """Build a ``geometry_msgs/Pose`` from position/orientation tuples."""
    message = RosPose()
    message.position.x = float(position_xyz[0])
    message.position.y = float(position_xyz[1])
    message.position.z = float(position_xyz[2])
    message.orientation.x = float(orientation_xyzw[0])
    message.orientation.y = float(orientation_xyzw[1])
    message.orientation.z = float(orientation_xyzw[2])
    message.orientation.w = float(orientation_xyzw[3])
    return message


class DepthPerceptionNode(Node):
    """ROS wrapper around the pure depth clustering/tracking/world-sync core."""

    def __init__(self):
        """Declare parameters and create subscriptions, TF and service clients."""
        super().__init__('depth_perception')
        self.declare_parameter('depth_topic', DEFAULT_DEPTH_TOPIC)
        self.declare_parameter('camera_info_topic', DEFAULT_INFO_TOPIC)
        self.declare_parameter('world_service', DEFAULT_WORLD_SERVICE)
        self.declare_parameter('update_pose_service', DEFAULT_UPDATE_SERVICE)
        self.declare_parameter('add_object_service', DEFAULT_ADD_SERVICE)
        self.declare_parameter('target_frame', DEFAULT_TARGET_FRAME)
        self.declare_parameter('support_top_z', 0.62773)
        self.declare_parameter('min_depth_m', 0.05)
        self.declare_parameter('max_depth_m', 10.0)
        self.declare_parameter('min_height_m', 0.008)
        self.declare_parameter('max_height_m', 0.30)
        self.declare_parameter('cell_m', 0.02)
        self.declare_parameter('min_points', 25)
        self.declare_parameter('max_xy_extent_m', 0.35)
        self.declare_parameter('max_clusters', 32)
        self.declare_parameter('gate_distance_m', 0.08)
        self.declare_parameter('alpha', 0.45)
        self.declare_parameter('max_step_m', 0.04)
        self.declare_parameter('max_misses', 3)
        self.declare_parameter('min_confidence', 0.2)
        self.declare_parameter('associate_radius_m', 0.08)
        self.declare_parameter('deadband_m', 0.005)
        self.declare_parameter('heartbeat_period_s', 1.0)
        self.declare_parameter('label_prefix', 'perceived_object')
        self.declare_parameter('tf_timeout_s', 1.0)
        self.declare_parameter('service_timeout_s', 5.0)

        self._depth_topic = str(
            self.get_parameter('depth_topic').value)
        info_topic = str(self.get_parameter('camera_info_topic').value)
        self._world_service = str(
            self.get_parameter('world_service').value)
        update_service = str(
            self.get_parameter('update_pose_service').value)
        add_service = str(self.get_parameter('add_object_service').value)
        self._target_frame = str(
            self.get_parameter('target_frame').value)
        self._support_top_z = float(
            self.get_parameter('support_top_z').value)
        self._min_depth_m = float(self.get_parameter('min_depth_m').value)
        self._max_depth_m = float(self.get_parameter('max_depth_m').value)
        self._min_height_m = float(self.get_parameter('min_height_m').value)
        self._max_height_m = float(self.get_parameter('max_height_m').value)
        self._cell_m = float(self.get_parameter('cell_m').value)
        self._min_points = int(self.get_parameter('min_points').value)
        self._max_xy_extent_m = float(
            self.get_parameter('max_xy_extent_m').value)
        self._max_clusters = int(self.get_parameter('max_clusters').value)
        self._tf_timeout_s = float(self.get_parameter('tf_timeout_s').value)
        self._service_timeout_s = float(
            self.get_parameter('service_timeout_s').value)
        heartbeat = float(self.get_parameter('heartbeat_period_s').value)

        self._tracker = ObjectTracker(
            gate_distance_m=float(self.get_parameter('gate_distance_m').value),
            alpha=float(self.get_parameter('alpha').value),
            max_step_m=float(self.get_parameter('max_step_m').value),
            max_misses=int(self.get_parameter('max_misses').value))
        self._sync = PerceptionWorldSync(
            min_confidence=float(
                self.get_parameter('min_confidence').value),
            associate_radius_m=float(
                self.get_parameter('associate_radius_m').value),
            deadband_m=float(self.get_parameter('deadband_m').value),
            heartbeat_period_s=heartbeat,
            label_prefix=str(self.get_parameter('label_prefix').value))

        self._group = ReentrantCallbackGroup()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._latest_info = None
        self._busy_lock = threading.Lock()
        self._busy = False
        self._last_log = {}
        self._frames = 0
        self._updated_objects = 0
        self._depth_sub = self.create_subscription(
            Image, self._depth_topic, self._on_depth, 10,
            callback_group=self._group)
        self._info_sub = self.create_subscription(
            CameraInfo, info_topic, self._on_info, 10,
            callback_group=self._group)
        self._world_client = self.create_client(
            GetWorld, self._world_service, callback_group=self._group)
        self._update_client = self.create_client(
            UpdateObjectPose, update_service, callback_group=self._group)
        self._add_client = self.create_client(
            AddObject, add_service, callback_group=self._group)
        self.get_logger().info(
            'depth_perception up: depth=%s world=%s target=%s support_top_z=%.4f'
            % (self._depth_topic, self._world_service, self._target_frame,
               self._support_top_z))

    def _on_info(self, message):
        self._latest_info = message

    def _log_throttled(self, key, period, message, level='info'):
        now = time.monotonic()
        if now - self._last_log.get(key, -1e9) < float(period):
            return
        self._last_log[key] = now
        logger = self.get_logger()
        getattr(logger, level)(message)

    def _call(self, client, request, timeout):
        """Call a service while sibling executor threads pump callbacks."""
        deadline = time.monotonic() + float(timeout)
        while not client.service_is_ready():
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.02)
        future = client.call_async(request)
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            return None
        try:
            return future.result()
        except Exception:  # noqa: BLE001 - transport failure reported by caller
            return None

    def _on_depth(self, message):
        with self._busy_lock:
            if self._busy:
                return
            self._busy = True
        try:
            self._process_frame(message)
        except Exception as exc:  # noqa: BLE001 - bad frame must not kill node
            self._log_throttled('frame_error', 1.0,
                                f'depth frame skipped: {exc}', 'warn')
        finally:
            with self._busy_lock:
                self._busy = False

    def _process_frame(self, message):
        info = self._latest_info
        if info is None:
            self._log_throttled(
                'no_info', 2.0, 'waiting for CameraInfo before processing depth')
            return
        if int(info.width) != int(message.width) or int(info.height) != int(
                message.height):
            self._log_throttled(
                'size_mismatch', 2.0,
                'CameraInfo/depth dimensions differ; dropping frame')
            return
        try:
            depth = _depth_array_from_message(message)
            intr = _intrinsics_from_info(info, message.width, message.height)
        except ValueError as exc:
            self._log_throttled('decode_error', 2.0, f'bad depth/CameraInfo: {exc}',
                                'warn')
            return

        stamp = Time.from_msg(message.header.stamp)
        try:
            transform = self._tf_buffer.lookup_transform(
                self._target_frame, message.header.frame_id, stamp,
                timeout=Duration(seconds=self._tf_timeout_s))
        except Exception as exc:  # noqa: BLE001 - TF not ready for this stamp
            self._log_throttled(
                'tf_error', 1.0,
                f'no TF {self._target_frame}<-{message.header.frame_id} at '
                f'image stamp: {exc}', 'warn')
            return

        rotation_q = transform.transform.rotation
        rotation = quat_xyzw_to_matrix(
            (rotation_q.x, rotation_q.y, rotation_q.z, rotation_q.w))
        translation = transform.transform.translation
        translation = (float(translation.x), float(translation.y),
                       float(translation.z))

        points_opt, _uv = backproject_depth(
            depth, intr, min_depth_m=self._min_depth_m,
            max_depth_m=self._max_depth_m)
        if points_opt.shape[0] == 0:
            detections = []
        else:
            world_points = transform_points(points_opt, rotation, translation)
            detections = detect_clusters_on_support(
                world_points, support_top_z=self._support_top_z,
                min_height_m=self._min_height_m,
                max_height_m=self._max_height_m, cell_m=self._cell_m,
                min_points=self._min_points,
                max_xy_extent_m=self._max_xy_extent_m,
                max_clusters=self._max_clusters)
        tracks = self._tracker.update(detections)

        response = self._call(
            self._world_client, GetWorld.Request(),
            timeout=self._service_timeout_s)
        if response is None:
            self._log_throttled(
                'world_error', 2.0,
                f'world query {self._world_service} unavailable/timed out',
                'warn')
            return
        try:
            document = WorldDocument.from_dict(json.loads(response.world_json))
        except (ValueError, TypeError) as exc:
            self._log_throttled('world_parse', 2.0,
                                f'world document refused: {exc}', 'warn')
            return
        known = {
            obj.object_id: (obj.pose.position.x, obj.pose.position.y,
                            obj.pose.position.z)
            for obj in document.objects
        }
        plan = self._sync.plan(tracks, known, now_s=time.monotonic())
        committed = []
        for update in plan.updates:
            pose = _pose_message(update.position_xyz, update.orientation_xyzw)
            if update.is_new:
                request = AddObject.Request()
                request.object_id = update.object_id
                request.label = update.label
                request.pose = pose
                request.graspable = bool(update.graspable)
                result = self._call(
                    self._add_client, request,
                    timeout=self._service_timeout_s)
            else:
                request = UpdateObjectPose.Request()
                request.object_id = update.object_id
                request.pose = pose
                result = self._call(
                    self._update_client, request,
                    timeout=self._service_timeout_s)
            if result is not None and bool(result.success):
                committed.append(update.object_id)
                self._updated_objects += 1
                self._log_throttled(
                    'write_%s' % update.object_id, 0.5,
                    'perception wrote %s pose %s'
                    % (update.object_id, update.position_xyz))
            else:
                error = getattr(result, 'error', 'no response')
                self._log_throttled(
                    'write_err_%s' % update.object_id, 2.0,
                    'world write refused for %s: %s'
                    % (update.object_id, error), 'warn')
        if committed:
            self._sync.note_committed(committed)
        self._frames += 1


def main(args=None):
    """Run the depth perception node on a MultiThreadedExecutor."""
    rclpy.init(args=args)
    node = DepthPerceptionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
