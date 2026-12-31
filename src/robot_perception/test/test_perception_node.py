# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Tests for the depth perception ROS node (#194).

Fast unit tests cover the pure message-decoding helpers; the nightly ROS test
launches the real world-query service and ``depth_perception`` node, publishes
synthetic noisy-pose depth/CameraInfo over a static TF, and verifies the
estimated object poses are written into ``robot_world`` via its services.
"""

import math
import os
import signal
import subprocess
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest


def test_depth_array_decodes_float32_and_uint16_payloads():
    from robot_perception.perception_node import _depth_array_from_message

    f32 = np.array([[0.5, 0.75], [1.0, 2.0]], dtype='<f4')
    msg = SimpleNamespace(
        encoding='32FC1', is_bigendian=0, height=2, width=2,
        data=f32.tobytes())
    out = _depth_array_from_message(msg)
    assert out.shape == (2, 2)
    np.testing.assert_allclose(out, f32)

    u16 = np.array([[500, 750], [1000, 2000]], dtype='<u2')
    msg16 = SimpleNamespace(
        encoding='16UC1', is_bigendian=0, height=2, width=2,
        data=u16.tobytes())
    np.testing.assert_allclose(
        _depth_array_from_message(msg16), u16.astype(np.float32) * 0.001)

    with pytest.raises(ValueError, match='unsupported depth encoding'):
        _depth_array_from_message(SimpleNamespace(
            encoding='rgb8', is_bigendian=0, height=1, width=1, data=b''))


def test_intrinsics_from_info_uses_camera_info_k_and_validates():
    from robot_perception.perception_node import _intrinsics_from_info

    info = SimpleNamespace(k=[120.0, 0.0, 80.0, 0.0, 120.0, 60.0,
                              0.0, 0.0, 1.0])
    intr = _intrinsics_from_info(info, 160, 120)
    assert (intr.width, intr.height) == (160, 120)
    assert (intr.fx, intr.fy, intr.cx, intr.cy) == (120.0, 120.0,
                                                    80.0, 60.0)
    with pytest.raises(ValueError, match='focal lengths'):
        _intrinsics_from_info(
            SimpleNamespace(k=[0.0, 0.0, 0.0, 0.0, 120.0, 60.0, 0, 0, 1]),
            160, 120)
    with pytest.raises(ValueError, match='9 entries'):
        _intrinsics_from_info(SimpleNamespace(k=[1.0, 2.0]), 10, 10)


PERCEPTION_TEST_DOMAIN = '206'


def _require_tool(name):
    from shutil import which
    path = which(name)
    assert path is not None, f'required tool not found: {name}'
    return path


def _spawn(args, env, logs):
    process = subprocess.Popen(
        args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        env=env, start_new_session=True)
    thread = threading.Thread(
        target=_pump_stdout, args=(process.stdout, logs), daemon=True)
    thread.start()
    return process, os.getpgid(process.pid), thread


def _pump_stdout(stream, sink):
    for line in iter(stream.readline, ''):
        sink.append(line)


def _stop(process, group, reader):
    if process is None:
        return
    try:
        os.killpg(group, signal.SIGTERM)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(group, signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            pass
    reader.join(timeout=2.0)


def _rotation(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


@pytest.mark.nightly
def test_depth_perception_publishes_noisy_estimates_to_world(tmp_path):
    """Depth + CameraInfo + noisy TF -> tracked poses written via world services."""
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from robot_perception.rgbd_core import (
        build_camera_info_msg,
        pinhole_intrinsics,
        quat_from_mat,
    )
    from robot_world import WorldDocument
    from robot_world.storage import write_document
    from robot_world_ros_interfaces.srv import GetWorld
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import StaticTransformBroadcaster

    live_path = os.path.join(str(tmp_path), 'perception_world.json')
    ident = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
    doc = WorldDocument.from_dict({
        'world_schema_version': 1,
        'start_location': 'charger',
        'locations': {
            'charger': {'position': {'x': 0.0, 'y': 0.0, 'z': 0.0},
                        'orientation': ident}},
        'objects': [
            {'object_id': 'mug_1', 'label': 'mug', 'graspable': True,
             'held_by': None,
             'pose': {'position': {'x': 0.05, 'y': 0.04, 'z': 0.75},
                      'orientation': ident}},
            {'object_id': 'book_1', 'label': 'book', 'graspable': True,
             'held_by': None,
             'pose': {'position': {'x': -0.10, 'y': -0.07, 'z': 0.76},
                      'orientation': ident}},
        ],
    })
    write_document(live_path, doc)

    env = dict(os.environ, ROS_DOMAIN_ID=PERCEPTION_TEST_DOMAIN,
               FASTDDS_BUILTIN_TRANSPORTS='UDPv4', PYTHONUNBUFFERED='1')
    world_logs, perception_logs = [], []
    world_proc = perception_proc = None
    context = executor = node = None
    prev_domain = os.environ.get('ROS_DOMAIN_ID')
    prev_transport = os.environ.get('FASTDDS_BUILTIN_TRANSPORTS')
    try:
        world_proc, world_group, world_reader = _spawn(
            [_require_tool('ros2'), 'run', 'robot_world_ros',
             'world_query_node', '--ros-args',
             '-p', f'world_state_path:={live_path}'], env, world_logs)
        perception_proc, perception_group, perception_reader = _spawn(
            [_require_tool('ros2'), 'run', 'robot_perception',
             'depth_perception', '--ros-args',
             '-p', 'use_sim_time:=false',
             '-p', 'support_top_z:=0.70',
             '-p', 'depth_topic:=/test_perception/depth/image_raw',
             '-p', 'camera_info_topic:=/test_perception/depth/camera_info',
             '-p', 'target_frame:=world',
             '-p', 'min_height_m:=0.012',
             '-p', 'cell_m:=0.015',
             '-p', 'associate_radius_m:=0.12',
             '-p', 'deadband_m:=0.002',
             '-p', 'heartbeat_period_s:=10.0',
             '-p', 'service_timeout_s:=2.0',
             '-p', 'tf_timeout_s:=0.5'], env, perception_logs)

        os.environ['ROS_DOMAIN_ID'] = PERCEPTION_TEST_DOMAIN
        os.environ['FASTDDS_BUILTIN_TRANSPORTS'] = 'UDPv4'
        context = rclpy.Context()
        rclpy.init(context=context)
        node = Node('perception_test_probe', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)

        intr = pinhole_intrinsics(160, 120, 60.0)
        rot_true = np.diag([1.0, -1.0, -1.0])
        tra_true = np.array([0.0, 0.0, 1.30])
        rng = np.random.default_rng(123)
        rnoise = rng.normal(0.0, math.radians(0.2), size=3)
        tnoise = rng.normal(0.0, 0.002, size=3)
        rot_est = _rotation(*rnoise) @ rot_true
        tra_est = tra_true + tnoise
        qw, qx, qy, qz = quat_from_mat(rot_est)
        broadcaster = StaticTransformBroadcaster(node)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = node.get_clock().now().to_msg()
        tf_msg.header.frame_id = 'world'
        tf_msg.child_frame_id = 'head_camera_optical_frame'
        tf_msg.transform.translation.x = float(tra_est[0])
        tf_msg.transform.translation.y = float(tra_est[1])
        tf_msg.transform.translation.z = float(tra_est[2])
        tf_msg.transform.rotation.x = float(qx)
        tf_msg.transform.rotation.y = float(qy)
        tf_msg.transform.rotation.z = float(qz)
        tf_msg.transform.rotation.w = float(qw)
        broadcaster.sendTransform(tf_msg)

        depth_pub = node.create_publisher(
            Image, '/test_perception/depth/image_raw', 10)
        info_pub = node.create_publisher(
            CameraInfo, '/test_perception/depth/camera_info', 10)

        def _depth_image(boxes):
            support_dist = 0.60
            depth = np.full((intr.height, intr.width), support_dist,
                            dtype=np.float32)
            us = np.arange(intr.width, dtype=np.float64)
            vs = np.arange(intr.height, dtype=np.float64)
            uu, vv = np.meshgrid(us, vs)
            for cx, cy, wx, wy, height in boxes:
                z = support_dist - float(height)
                xw = (uu - intr.cx) / intr.fx * z
                yw = -((vv - intr.cy) / intr.fy * z)
                inside = ((np.abs(xw - cx) <= wx / 2.0)
                          & (np.abs(yw - cy) <= wy / 2.0))
                depth[inside] = float(z)
            return depth

        moved = (0.09, 0.06)
        boxes = [
            (moved[0], moved[1], 0.06, 0.05, 0.05),
            (-0.10, -0.07, 0.06, 0.05, 0.06),
        ]
        depth = _depth_image(boxes)
        world_client = node.create_client(GetWorld, '/world_query/get_world')
        deadline = time.monotonic() + 20.0
        while not world_client.service_is_ready() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        assert world_client.service_is_ready(), (
            'world_query service never came up\n%s' % ''.join(world_logs[-40:]))

        def _query():
            future = world_client.call_async(GetWorld.Request())
            query_deadline = time.monotonic() + 3.0
            while not future.done() and time.monotonic() < query_deadline:
                executor.spin_once(timeout_sec=0.05)
            if not future.done():
                return None
            import json
            return WorldDocument.from_dict(
                json.loads(future.result().world_json))

        updated = None
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            stamp = node.get_clock().now().to_msg()
            image = Image()
            image.header.stamp = stamp
            image.header.frame_id = 'head_camera_optical_frame'
            image.height = intr.height
            image.width = intr.width
            image.encoding = '32FC1'
            image.is_bigendian = 0
            image.step = intr.width * 4
            image.data = depth.tobytes()
            info = build_camera_info_msg(
                intr, stamp, 'head_camera_optical_frame')
            depth_pub.publish(image)
            info_pub.publish(info)
            for _ in range(4):
                executor.spin_once(timeout_sec=0.05)
            current = _query()
            if current is not None:
                mug = current.find_object('mug_1')
                if (mug is not None
                        and math.hypot(mug.pose.position.x - moved[0],
                                       mug.pose.position.y - moved[1]) <= 0.03):
                    updated = current
                    break
        assert updated is not None, (
            'perception never wrote the moved mug_1 pose into robot_world\n'
            'perception log tail:\n%s\nworld log tail:\n%s'
            % (''.join(perception_logs[-40:]), ''.join(world_logs[-40:])))
        names = {obj.object_id for obj in updated.objects}
        assert names == {'mug_1', 'book_1'}, (
            'association minted/removed objects: %r' % sorted(names))
        mug = updated.find_object('mug_1')
        book = updated.find_object('book_1')
        assert math.dist(
            (mug.pose.position.x, mug.pose.position.y, mug.pose.position.z),
            (moved[0], moved[1], 0.75)) <= 0.03
        assert math.dist(
            (book.pose.position.x, book.pose.position.y, book.pose.position.z),
            (-0.10, -0.07, 0.76)) <= 0.03
        from robot_world.storage import read_document
        on_disk = read_document(live_path).find_object('mug_1')
        assert math.hypot(on_disk.pose.position.x - moved[0],
                          on_disk.pose.position.y - moved[1]) <= 0.03
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if context is not None:
            context.try_shutdown()
        if perception_proc is not None:
            _stop(perception_proc, perception_group, perception_reader)
        if world_proc is not None:
            _stop(world_proc, world_group, world_reader)
        if prev_domain is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = prev_domain
        if prev_transport is None:
            os.environ.pop('FASTDDS_BUILTIN_TRANSPORTS', None)
        else:
            os.environ['FASTDDS_BUILTIN_TRANSPORTS'] = prev_transport
