#!/usr/bin/env python3
# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Record the ROS MuJoCo pick-and-place chore to an MP4.

This launches the same execution stack the acceptance test uses:
``robot_moveit/moveit_execution.launch.py`` against the shipped ``remote``
fixture, then drives the public ``pick_and_place`` action.  Frames are
rendered from the live sim state, so the arm motion, the pinch, and the
carry are the simulator's, not an interpolation between teleports.

Usage (from the repo root, after ``pixi run build``)::

    pixi run render-ros-sim-video
    pixi run bash -c 'source install/setup.bash &&
        python scripts/render_ros_sim_video.py --output /tmp/ros-chore.mp4'

The default output is ``artifacts/ros-chore.mp4``.  Generated videos stay
out of git.
"""

from __future__ import annotations

import argparse
import ctypes.util
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time

_REPO_ROOT = Path(__file__).resolve().parent.parent

if not os.environ.get('MUJOCO_GL', '').strip():
    if ctypes.util.find_library('OSMesa'):
        os.environ['MUJOCO_GL'] = 'osmesa'
    else:
        os.environ['MUJOCO_GL'] = 'egl'

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

DEFAULT_OUTPUT = _REPO_ROOT / 'artifacts' / 'ros-chore.mp4'
DERIVED_MJCF = Path.home() / '.ros' / 'sisyphus_derived_scene.xml'
FIXTURE = (
    _REPO_ROOT / 'src' / 'robot_moveit' / 'world' / 'remote_pick_world.json')

#: Hand-off target from the pick-and-place acceptance test.
TARGET_POSITION = (0.150, -0.25578, 0.66773)
TARGET_ORIENTATION = (0.702334, -0.082016, -0.082016, 0.702334)

STACK_READY_TIMEOUT_S = 420.0
ACTION_TIMEOUT_S = 480.0
_MIN_VIDEO_BYTES = 1024

#: Free joints whose pose is read from the sim body of the same stem.
_FREE_BODIES = (
    ('base_free', 'base_link'),
    ('mug_1_free', 'mug_1'),
    ('plate_1_free', 'plate_1'),
    ('bowl_1_free', 'bowl_1'),
    ('book_1_free', 'book_1'),
    ('cup_1_free', 'cup_1'),
    ('remote_1_free', 'remote_1'),
)


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse the output path and frame size."""
    parser = argparse.ArgumentParser(
        description=(
            'Record the ROS MuJoCo pick-and-place chore to an MP4.'))
    parser.add_argument(
        '--output', '-o', type=Path, default=DEFAULT_OUTPUT,
        help=f'MP4 path to write (default: {DEFAULT_OUTPUT})')
    parser.add_argument('--fps', type=int, default=12)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument(
        '--domain-id', type=int, default=47,
        help='ROS_DOMAIN_ID for the launched stack (default: 47)')
    return parser.parse_args(argv)


def _require_even(name: str, value: int) -> int:
    """Return ``value`` if it is a positive even integer."""
    if value < 2 or value % 2:
        raise ValueError(f'{name} must be an even integer >= 2, got {value}')
    return value


def _ffmpeg_command(output: Path, width: int, height: int, fps: int) -> list[str]:
    """Return an ffmpeg argv that encodes raw RGB frames to H.264."""
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg is None:
        raise RuntimeError('ffmpeg is required to write the MP4')
    return [
        ffmpeg, '-y',
        '-f', 'rawvideo', '-pix_fmt', 'rgb24',
        '-s', f'{width}x{height}', '-r', str(fps),
        '-i', '-', '-an',
        '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
        '-movflags', '+faststart',
        str(output),
    ]


def _draw_caption(frame: np.ndarray, caption: str) -> np.ndarray:
    """Burn ``caption`` into the frame when OpenCV is available."""
    if not caption:
        return frame
    try:
        import cv2
    except ImportError:
        return frame
    painted = np.array(frame, copy=True)
    cv2.putText(
        painted, caption, (16, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
        (255, 255, 255), 2, cv2.LINE_AA)
    return painted


def _launch_stack(world_path: Path, domain_id: int, log_path: Path):
    """Start the MoveIt execution stack on ``domain_id``."""
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = str(domain_id)
    log = open(log_path, 'w', encoding='utf-8')
    process = subprocess.Popen(
        [
            'ros2', 'launch', 'robot_moveit', 'moveit_execution.launch.py',
            f'world_state_path:={world_path}',
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=True,
    )
    return process, log


def _stop_stack(process: subprocess.Popen) -> None:
    """Stop the launch process group."""
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=10)


class _SimView:
    """Mirror the live ROS sim into a local MuJoCo model for rendering."""

    def __init__(self, node, model_path: Path):
        from mujoco_ros2_control.srv import GetBodyState
        from sensor_msgs.msg import JointState

        self._node = node
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self.model.vis.headlight.ambient[:] = 0.55
        self.model.vis.headlight.diffuse[:] = 0.85
        self.model.vis.headlight.specular[:] = 0.15
        self._joints: dict[str, float] = {}
        self._body_client = node.create_client(
            GetBodyState, '/mujoco_get_body_state')
        node.create_subscription(
            JointState, '/joint_states', self._on_joint_state, 50)
        self._GetBodyState = GetBodyState

    def _on_joint_state(self, message) -> None:
        self._joints.update(zip(message.name, message.position))

    def wait_for_bodies(self, spin, timeout_s: float) -> None:
        """Wait until the sim body-state service is advertised."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            spin(0.1)
            if self._body_client.service_is_ready():
                return
        raise RuntimeError('mujoco_get_body_state is not available')

    def _body_pose(self, name: str, spin):
        if not self._body_client.service_is_ready():
            raise RuntimeError('mujoco_get_body_state is not available')
        request = self._GetBodyState.Request()
        request.body_name = name
        future = self._body_client.call_async(request)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            spin(0.01)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'GetBodyState({name!r}) timed out')
        response = future.result()
        if not response.success:
            raise RuntimeError(
                f'GetBodyState({name!r}) failed: {response.message}')
        pose = response.pose
        return (
            (pose.position.x, pose.position.y, pose.position.z),
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w),
        )

    def sync(self, spin) -> None:
        """Copy the latest joint and free-body state into the render model."""
        spin(0.05)
        for joint_id in range(self.model.njnt):
            if self.model.jnt_type[joint_id] == mujoco.mjtJoint.mjJNT_FREE:
                continue
            name = mujoco.mj_id2name(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
            if name not in self._joints:
                continue
            adr = int(self.model.jnt_qposadr[joint_id])
            self.data.qpos[adr] = float(self._joints[name])
        for joint_name, body_name in _FREE_BODIES:
            joint_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
            if joint_id < 0:
                continue
            position, quat = self._body_pose(body_name, spin)
            adr = int(self.model.jnt_qposadr[joint_id])
            self.data.qpos[adr:adr + 3] = position
            # MuJoCo free-joint quaternions are wxyz; ROS poses are xyzw.
            self.data.qpos[adr + 3:adr + 7] = (
                quat[3], quat[0], quat[1], quat[2])
        mujoco.mj_forward(self.model, self.data)


def _camera(model: mujoco.MjModel) -> mujoco.MjvCamera:
    """Return a fixed camera aimed at the remote pick-and-place area."""
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(model, camera)
    camera.lookat[:] = (0.22, -0.26, 0.70)
    camera.distance = 0.72
    camera.azimuth = 125.0
    camera.elevation = -12.0
    return camera


def _wait_until(predicate, timeout_s: float, message: str, spin) -> None:
    """Spin until ``predicate`` is true or raise."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        spin(0.1)
        if predicate():
            return
    raise RuntimeError(message)


def record_ros_chore(
        output: Path,
        *,
        fps: int = 12,
        width: int = 640,
        height: int = 480,
        domain_id: int = 47,
) -> Path:
    """Launch the ROS sim, run pick-and-place, and write the MP4."""
    import rclpy
    from rclpy.action import ActionClient
    from robot_moveit_ros_interfaces.action import PickAndPlace

    width = _require_even('width', width)
    height = _require_even('height', height)
    if fps < 1:
        raise ValueError(f'fps must be >= 1, got {fps}')
    if not FIXTURE.is_file():
        raise RuntimeError(f'remote fixture is missing: {FIXTURE}')

    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)

    work = Path(tempfile.mkdtemp(prefix='ros-chore-'))
    world_path = work / 'world.json'
    shutil.copyfile(FIXTURE, world_path)
    log_path = work / 'launch.log'
    launched_at = time.time()
    process, log = _launch_stack(world_path, domain_id, log_path)

    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    rclpy.init()
    node = rclpy.create_node('ros_chore_recorder')

    def spin(seconds: float) -> None:
        rclpy.spin_once(node, timeout_sec=seconds)

    encoder = None
    renderer = None
    try:
        _wait_until(
            lambda: (
                DERIVED_MJCF.is_file()
                and DERIVED_MJCF.stat().st_mtime >= launched_at - 1.0),
            STACK_READY_TIMEOUT_S,
            'the sim never wrote its derived MJCF; launch log: '
            + str(log_path),
            spin,
        )
        view = _SimView(node, DERIVED_MJCF)
        view.wait_for_bodies(spin, STACK_READY_TIMEOUT_S)
        action = ActionClient(node, PickAndPlace, 'pick_and_place')
        _wait_until(
            action.server_is_ready,
            STACK_READY_TIMEOUT_S,
            'pick_and_place never became available; launch log: '
            + str(log_path),
            spin,
        )

        camera = _camera(view.model)
        renderer = mujoco.Renderer(view.model, height, width)
        encoder = subprocess.Popen(
            _ffmpeg_command(output, width, height, fps),
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )
        assert encoder.stdin is not None

        caption = 'Pick and place the remote'
        goal = PickAndPlace.Goal()
        goal.object_id = 'remote_1'
        goal.use_target_pose = True
        goal.target_pose.position.x = TARGET_POSITION[0]
        goal.target_pose.position.y = TARGET_POSITION[1]
        goal.target_pose.position.z = TARGET_POSITION[2]
        goal.target_pose.orientation.x = TARGET_ORIENTATION[0]
        goal.target_pose.orientation.y = TARGET_ORIENTATION[1]
        goal.target_pose.orientation.z = TARGET_ORIENTATION[2]
        goal.target_pose.orientation.w = TARGET_ORIENTATION[3]
        goal.arm = 'right'

        def on_feedback(message) -> None:
            nonlocal caption
            stage = message.feedback.stage or 'pick_and_place'
            caption = stage.replace('_', ' ')

        send = action.send_goal_async(goal, feedback_callback=on_feedback)
        _wait_until(send.done, 60.0, 'the pick_and_place goal was not sent', spin)
        handle = send.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('the pick_and_place action rejected the goal')
        result_future = handle.get_result_async()

        frame_period = 1.0 / float(fps)
        started = time.monotonic()
        next_frame = started
        while not result_future.done():
            if time.monotonic() - started > ACTION_TIMEOUT_S:
                raise RuntimeError(
                    'pick_and_place did not finish within '
                    f'{ACTION_TIMEOUT_S:.0f}s')
            view.sync(spin)
            renderer.update_scene(view.data, camera=camera)
            frame = _draw_caption(renderer.render(), caption)
            encoder.stdin.write(np.ascontiguousarray(frame).tobytes())
            next_frame += frame_period
            delay = next_frame - time.monotonic()
            if delay > 0:
                spin(delay)

        # Hold the final pose briefly so the placed remote is visible.
        for _ in range(fps):
            view.sync(spin)
            renderer.update_scene(view.data, camera=camera)
            frame = _draw_caption(renderer.render(), 'done')
            encoder.stdin.write(np.ascontiguousarray(frame).tobytes())

        wrapped = result_future.result()
        result = wrapped.result
        if not result.success:
            raise RuntimeError(
                'pick_and_place failed: '
                f'{result.error} {result.message}')
    finally:
        if renderer is not None:
            renderer.close()
        if encoder is not None:
            encoder.stdin.close()
            stderr = encoder.stderr.read() if encoder.stderr else b''
            code = encoder.wait()
            if code != 0:
                detail = stderr.decode('utf-8', errors='replace').strip()
                raise RuntimeError(f'ffmpeg failed: {detail}')
        node.destroy_node()
        rclpy.shutdown()
        _stop_stack(process)
        log.close()

    if not output.is_file() or output.stat().st_size < _MIN_VIDEO_BYTES:
        raise RuntimeError(f'rendered video is missing or too small: {output}')
    return output


def main(argv: list[str] | None = None) -> int:
    """CLI entry: record the ROS chore and print the output path."""
    args = _parse_args(argv)
    try:
        path = record_ros_chore(
            args.output,
            fps=args.fps,
            width=args.width,
            height=args.height,
            domain_id=args.domain_id,
        )
    except (ValueError, RuntimeError) as exc:
        print(exc, file=sys.stderr)
        return 1
    print(path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
