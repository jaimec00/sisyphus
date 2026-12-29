# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Nightly offscreen GL and live ROS RGB-D bridge verification on CI.

Marked ``nightly``: PR fast CI runs ``test_rgbd_core.py`` while full tier on
GitHub Actions runs these real OSMesa render and sim-bridge integration tests.
Neither test skips: CI installs ``libosmesa6`` in ``ci-setup.sh`` and OSMesa is
verified to render headless there, so a skip would hide a broken renderer.
"""

import multiprocessing
import os
import signal
import subprocess
import threading
import time
import traceback

import numpy as np
import pytest

pytestmark = pytest.mark.nightly

# Bind MuJoCo's GL backend to OSMesa before anything in this process imports mujoco.
if not os.environ.get('MUJOCO_GL', '').strip():
    os.environ['MUJOCO_GL'] = 'osmesa'

BRIDGE_TEST_DOMAIN = '170'


def _require_tool(name):
    from shutil import which
    path = which(name)
    assert path is not None, f'required tool not found: {name}'
    return path


def _pump_stdout(stream, sink):
    for line in iter(stream.readline, ''):
        sink.append(line)


def _spawn(args, env, logs):
    process = subprocess.Popen(
        args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        env=env, start_new_session=True)
    thread = threading.Thread(
        target=_pump_stdout, args=(process.stdout, logs), daemon=True)
    thread.start()
    return process, os.getpgid(process.pid), thread


def _stop(process, group, reader):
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


def _offscreen_render_worker(out_dir, out_q):
    """Spawned child: bind OSMesa before importing mujoco, render one frame."""
    os.environ['MUJOCO_GL'] = 'osmesa'
    try:
        from robot_description.mjcf_model import write_mjcf_model
        from robot_perception.rgbd_core import (
            DEFAULT_CAMERA_NAME,
            inject_head_camera,
            render_rgbd_frame,
        )
        import mujoco
        import numpy as np

        xml_text = write_mjcf_model(
            os.path.join(out_dir, 'scene.xml'), base_free_joint=True)
        injected = inject_head_camera(xml_text, fovy_deg=50.0)
        model = mujoco.MjModel.from_xml_string(injected)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        renderer = mujoco.Renderer(model, 120, 160)
        try:
            rgb, depth = render_rgbd_frame(
                model, data, renderer, DEFAULT_CAMERA_NAME)
        finally:
            renderer.close()

        checks = {
            'rgb_shape_dtype': (rgb.shape == (120, 160, 3)
                                and rgb.dtype == np.uint8),
            'depth_shape_dtype': (depth.shape == (120, 160)
                                  and depth.dtype == np.float32),
            'rgb_contrast': int(np.max(rgb)) > int(np.min(rgb)),
            'depth_finite': bool(np.all(np.isfinite(depth))),
            'depth_visible_geometry': float(np.max(depth)) > 0.5,
        }
        if not all(checks.values()):
            raise AssertionError(f'offscreen RGB-D checks failed: {checks}')
        out_q.put(('ok', f'checks passed: {checks}'))
    except Exception:  # noqa: BLE001 - forward full child traceback to parent
        out_q.put(('error', traceback.format_exc()))


def test_offscreen_renderer_produces_valid_rgbd_on_osmesa(tmp_path):
    """Spawned interpreter renders RGB-D on OSMesa (isolated from import order)."""
    ctx = multiprocessing.get_context('spawn')
    out_q = ctx.Queue()
    proc = ctx.Process(
        target=_offscreen_render_worker, args=(str(tmp_path), out_q))
    proc.start()
    proc.join(timeout=90.0)
    if proc.is_alive():
        proc.kill()
        proc.join(timeout=10.0)
        raise AssertionError('offscreen OSMesa render subprocess timed out (>90s)')
    try:
        status, detail = out_q.get(timeout=5.0)
    except Exception as exc:  # noqa: BLE001 - report child exitcode if queue empty
        raise AssertionError(
            f'offscreen worker exited without result: exitcode={proc.exitcode} '
            f'({exc!r})') from exc
    assert status == 'ok' and proc.exitcode == 0, (
        f'offscreen OSMesa worker failed (exitcode={proc.exitcode}):\n{detail}')


def test_ros_bridge_publishes_rgb_depth_and_camera_info_from_live_sim(tmp_path):
    """Sim bringup + bridge node publish valid rgb8, 32FC1 and CameraInfo."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image

    mjcf_path = os.path.join(str(tmp_path), 'sim_scene.xml')
    env = dict(os.environ, ROS_DOMAIN_ID=BRIDGE_TEST_DOMAIN, MUJOCO_GL='osmesa')
    launch_logs = []
    bridge_logs = []
    sim_proc = bridge_proc = None
    context = None
    executor = None
    node = None
    try:
        sim_proc, sim_group, sim_reader = _spawn(
            [_require_tool('ros2'), 'launch', 'robot_bringup', 'mujoco.launch.py',
             'use_sim_time:=true', 'world_objects:=true',
             f'mjcf_path:={mjcf_path}'], env, launch_logs)
        bridge_proc, bridge_group, bridge_reader = _spawn(
            [_require_tool('ros2'), 'run', 'robot_perception',
             'headless_rgbd_bridge', '--ros-args',
             '-p', 'use_sim_time:=true', '-p', 'width:=160', '-p', 'height:=120',
             '-p', 'publish_rate:=5.0', '-p', 'service_timeout_s:=2.0',
             '-p', f'mjcf_path:={mjcf_path}',
             '-p', 'topic_prefix:=/test_rgbd_head'], env, bridge_logs)

        # Match probe context's DDS domain to sim + bridge: sim/bridge got
        # ROS_DOMAIN_ID via a copied env dict above, so os.environ in this
        # test process still had default domain until set here.
        prev_domain = os.environ.get('ROS_DOMAIN_ID')
        os.environ['ROS_DOMAIN_ID'] = BRIDGE_TEST_DOMAIN
        context = rclpy.Context()
        rclpy.init(context=context)
        node = Node('rgbd_bridge_probe', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)

        received = {'color': [], 'depth': [], 'info': []}
        node.create_subscription(
            Image, '/test_rgbd_head/color/image_raw',
            lambda m: received['color'].append(m), 10)
        node.create_subscription(
            Image, '/test_rgbd_head/depth/image_raw',
            lambda m: received['depth'].append(m), 10)
        node.create_subscription(
            CameraInfo, '/test_rgbd_head/color/camera_info',
            lambda m: received['info'].append(m), 10)

        deadline = time.monotonic() + 120.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
            if all(received[k] for k in ('color', 'depth', 'info')):
                break
            if sim_proc.poll() is not None or bridge_proc.poll() is not None:
                break

        assert all(received[k] for k in ('color', 'depth', 'info')), (
            'did not receive all RGB-D topics within timeout '
            '(sim_rc=%r bridge_rc=%r)\n--- sim tail ---\n%s\n--- bridge tail ---\n%s'
            % (sim_proc.poll(), bridge_proc.poll(),
               ''.join(launch_logs)[-4000:], ''.join(bridge_logs)[-4000:]))

        color = received['color'][-1]
        depth = received['depth'][-1]
        info = received['info'][-1]
        assert color.encoding == 'rgb8' and color.width == 160 and color.height == 120
        assert color.step == 160 * 3 and len(color.data) == 160 * 120 * 3
        assert depth.encoding == '32FC1' and depth.step == 160 * 4
        assert len(depth.data) == 160 * 120 * 4
        assert info.width == 160 and info.height == 120 and info.k[0] > 0.0
        assert info.header.frame_id == 'head_camera_optical_frame'
        assert color.header.frame_id == depth.header.frame_id == info.header.frame_id

        dvals = np.frombuffer(bytes(depth.data), dtype='<f4')
        assert np.all(np.isfinite(dvals)), 'live depth stream contains NaN/inf'
        assert float(np.median(dvals)) > 0.2, (
            'median depth implausibly small: %.3f' % float(np.median(dvals)))
        assert float(np.max(dvals) - np.min(dvals)) > 0.05, 'depth stream is flat'
    finally:
        if bridge_proc is not None:
            _stop(bridge_proc, bridge_group, bridge_reader)
        if sim_proc is not None:
            _stop(sim_proc, sim_group, sim_reader)
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if context is not None:
            context.try_shutdown()
        if prev_domain is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = prev_domain
