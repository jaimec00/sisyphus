#!/usr/bin/env python3
# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Render the clear-the-table chore to an MP4.

The clip drives :class:`~robot_backends.MuJoCoBackend` over the shipped
apartment seed, so it needs no ROS graph.  The robot picks up the book and
the cup from the table and sets them on the kitchen counter.  Skills on that
backend teleport or snap joints; this script interpolates the simulator
state between skill endpoints so the robot is visibly moving.

Headless rendering uses MuJoCo's offscreen ``Renderer``.  If ``MUJOCO_GL``
is unset, the script selects OSMesa when ``libOSMesa`` is present, otherwise
EGL.  OSMesa is the software path that works without a GPU or display::

    sudo apt-get install -y libosmesa6

Usage (from the repo root, after ``pixi run build``)::

    pixi run render-sim-video
    pixi run bash -c 'source install/setup.bash &&
        python scripts/render_sim_video.py --output /tmp/sim-demo.mp4'

The default output is ``artifacts/sim-demo.mp4``.  Generated videos stay
out of git.
"""

from __future__ import annotations

import argparse
import ctypes.util
import os
from pathlib import Path
import shutil
import subprocess
import sys

#: Repo root: this file lives in ``<repo>/scripts/``.
_REPO_ROOT = Path(__file__).resolve().parent.parent

# MuJoCo reads MUJOCO_GL when the rendering backend is first imported, so the
# choice has to land before ``import mujoco``.
if not os.environ.get('MUJOCO_GL', '').strip():
    if ctypes.util.find_library('OSMesa'):
        os.environ['MUJOCO_GL'] = 'osmesa'
    else:
        os.environ['MUJOCO_GL'] = 'egl'


def _ensure_workspace_packages() -> None:
    """Put the in-tree ROS-free packages on ``sys.path`` if they are missing.

    ``pixi run test`` does not source ``install/setup.bash`` before the
    workspace-tooling suite, and these packages resolve their data files from
    ``__file__``, so a source-tree import is enough for this script.
    """
    src = _REPO_ROOT / 'src'
    for name in (
            'robot_backends', 'robot_description', 'robot_skills',
            'robot_world'):
        path = str(src / name)
        if path not in sys.path:
            sys.path.insert(0, path)


_ensure_workspace_packages()

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from robot_backends import MuJoCoBackend  # noqa: E402
from robot_skills import (  # noqa: E402
    Grasp,
    NavigateTo,
    Place,
    Pose,
    SkillStatus,
)

#: Default MP4 path, under a gitignored directory.
DEFAULT_OUTPUT = _REPO_ROOT / 'artifacts' / 'sim-demo.mp4'

#: Distinct status when offscreen GL cannot start, so tests can skip cleanly.
EXIT_OFFSCREEN_UNAVAILABLE = 2

#: Tiny files are container headers, not a watchable clip.
_MIN_VIDEO_BYTES = 1024

#: Counter drop used by the clear-the-table chore.  The shipped counter sits
#: at ``(2.15, 0.62, 0.40)``; the near edge, inset onto the top, is
#: ``y = 0.40`` and the release height is just above the counter top.
_COUNTER_DROP_Y = 0.40
_COUNTER_DROP_Z = 0.95
_FIRST_DROP_X = 2.15
_SECOND_DROP_X = 2.00


class OffscreenUnavailable(RuntimeError):
    """Raised when MuJoCo cannot create an offscreen rendering context."""


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse CLI flags for output path, duration, and frame size."""
    parser = argparse.ArgumentParser(
        description=(
            'Render the clear-the-table chore to an MP4 using the '
            'in-process MuJoCo backend (no ROS graph).'))
    parser.add_argument(
        '--output', '-o', type=Path, default=DEFAULT_OUTPUT,
        help=f'MP4 path to write (default: {DEFAULT_OUTPUT})')
    parser.add_argument(
        '--fps', type=int, default=24,
        help='frames per second (default: 24)')
    parser.add_argument(
        '--width', type=int, default=640,
        help='frame width in pixels (default: 640)')
    parser.add_argument(
        '--height', type=int, default=480,
        help='frame height in pixels (default: 480)')
    parser.add_argument(
        '--frames-per-move', type=int, default=28,
        help='interpolated frames for each motion segment (default: 28)')
    parser.add_argument(
        '--hold-frames', type=int, default=10,
        help='still frames held after a grasp or place (default: 10)')
    return parser.parse_args(argv)


def _require_even(name: str, value: int) -> int:
    """Return ``value`` if it is a positive even integer (yuv420p needs even)."""
    if value < 2 or value % 2:
        raise ValueError(f'{name} must be an even integer >= 2, got {value}')
    return value


def _snapshot_qpos(backend: MuJoCoBackend) -> np.ndarray:
    """Copy the backend's current generalized positions."""
    return np.array(backend._data.qpos, copy=True)


def _apply_qpos(backend: MuJoCoBackend, qpos: np.ndarray) -> None:
    """Write ``qpos`` into the sim and refresh body frames."""
    backend._data.qpos[:] = qpos
    mujoco.mj_forward(backend._model, backend._data)


def _nlerp_quat(start: np.ndarray, end: np.ndarray, t: float) -> np.ndarray:
    """Interpolate MuJoCo wxyz quaternions, flipping to the short arc."""
    if float(np.dot(start, end)) < 0.0:
        end = -end
    mixed = (1.0 - t) * start + t * end
    norm = float(np.linalg.norm(mixed))
    if norm == 0.0:
        return start
    return mixed / norm


def _lerp_qpos(
        model: mujoco.MjModel, start: np.ndarray, end: np.ndarray, t: float,
) -> np.ndarray:
    """Interpolate two qpos vectors, nlerping every free-joint quaternion."""
    mixed = (1.0 - t) * start + t * end
    for joint_id in range(model.njnt):
        if model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_FREE:
            continue
        adr = int(model.jnt_qposadr[joint_id])
        mixed[adr + 3:adr + 7] = _nlerp_quat(
            start[adr + 3:adr + 7], end[adr + 3:adr + 7], t)
    return mixed


def _execute_ok(backend: MuJoCoBackend, skill) -> None:
    """Run ``skill`` and raise if the backend refuses it."""
    result = backend.execute(skill)
    if result.status is not SkillStatus.OK:
        raise RuntimeError(
            f'{skill!r} failed: {result.failure_code} {result.reason}')


def _chore_keyframes(
        backend: MuJoCoBackend,
) -> list[tuple[np.ndarray, str, bool]]:
    """Drive clear-the-table and return ``(qpos, caption, hold)`` keyframes.

    ``hold`` asks the renderer to pause on that pose so a grasp or a place
    is readable.  The drop poses match the reachable counter edge used by
    the clear-the-table chore.
    """
    backend.reset()
    frames = [(_snapshot_qpos(backend), 'Clear the table', False)]

    def step(skill, caption: str, hold: bool = False) -> None:
        _execute_ok(backend, skill)
        frames.append((_snapshot_qpos(backend), caption, hold))

    step(NavigateTo('table'), 'Drive to the table')
    step(Grasp('book_1'), 'Pick up the book', hold=True)
    step(NavigateTo('kitchen'), 'Carry the book to the kitchen')
    step(
        Place(Pose.from_xyz(_FIRST_DROP_X, _COUNTER_DROP_Y, _COUNTER_DROP_Z)),
        'Set the book on the counter',
        hold=True,
    )
    step(NavigateTo('table'), 'Return for the cup')
    step(Grasp('cup_1'), 'Pick up the cup', hold=True)
    step(NavigateTo('kitchen'), 'Carry the cup to the kitchen')
    step(
        Place(Pose.from_xyz(_SECOND_DROP_X, _COUNTER_DROP_Y, _COUNTER_DROP_Z)),
        'Set the cup beside the book',
        hold=True,
    )
    return frames


def _brighten_headlight(model: mujoco.MjModel) -> None:
    """Raise the default headlight so the unlit apartment reads on video.

    The derived MJCF ships no ``<light>`` elements, so the offscreen frame
    is otherwise a dim silhouette against black.
    """
    model.vis.headlight.ambient[:] = 0.5
    model.vis.headlight.diffuse[:] = 0.8
    model.vis.headlight.specular[:] = 0.15


def _make_camera(model: mujoco.MjModel, data: mujoco.MjData) -> mujoco.MjvCamera:
    """Return a free camera that follows the mobile base."""
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(model, camera)
    camera.distance = 2.7
    camera.azimuth = 135.0
    camera.elevation = -22.0
    _aim_camera(model, data, camera)
    return camera


def _aim_camera(
        model: mujoco.MjModel, data: mujoco.MjData, camera: mujoco.MjvCamera,
) -> None:
    """Point ``camera.lookat`` at the current base, raised toward the column."""
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    camera.lookat[:] = data.xpos[base_id]
    camera.lookat[2] = float(data.xpos[base_id][2]) + 0.45


def _ensure_offscreen_buffer(
        model: mujoco.MjModel, width: int, height: int,
) -> None:
    """Grow the model's offscreen framebuffer if the requested size needs it."""
    vis = model.vis.global_
    if vis.offwidth < width:
        vis.offwidth = width
    if vis.offheight < height:
        vis.offheight = height


def _open_renderer(
        model: mujoco.MjModel, width: int, height: int,
) -> mujoco.Renderer:
    """Create an offscreen renderer, mapping GL failures to a typed error."""
    _ensure_offscreen_buffer(model, width, height)
    try:
        return mujoco.Renderer(model, height, width)
    except Exception as exc:  # GL backends raise ImportError/RuntimeError
        gl = os.environ.get('MUJOCO_GL', '')
        raise OffscreenUnavailable(
            f'MuJoCo offscreen rendering is unavailable (MUJOCO_GL={gl!r}): '
            f'{exc}. Install libosmesa6 and retry, or set MUJOCO_GL to a '
            f'working backend (osmesa, egl, or glfw).'
        ) from exc


def _ffmpeg_command(output: Path, width: int, height: int, fps: int) -> list[str]:
    """Return an ffmpeg argv that encodes raw RGB frames to H.264 MP4."""
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg is None:
        raise RuntimeError(
            'ffmpeg is required to write the MP4; install it or enter the '
            'pixi environment, which ships ffmpeg')
    return [
        ffmpeg, '-y',
        '-f', 'rawvideo',
        '-pix_fmt', 'rgb24',
        '-s', f'{width}x{height}',
        '-r', str(fps),
        '-i', '-',
        '-an',
        '-c:v', 'libx264',
        '-pix_fmt', 'yuv420p',
        '-movflags', '+faststart',
        str(output),
    ]


def _draw_caption(frame: np.ndarray, caption: str) -> np.ndarray:
    """Burn ``caption`` into the top of ``frame`` when OpenCV is available."""
    if not caption:
        return frame
    try:
        import cv2
    except ImportError:
        return frame
    painted = np.array(frame, copy=True)
    cv2.putText(
        painted, caption, (16, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
        (255, 255, 255), 2, cv2.LINE_AA)
    return painted


def render_sim_video(
        output: Path,
        *,
        fps: int = 24,
        width: int = 640,
        height: int = 480,
        frames_per_move: int = 28,
        hold_frames: int = 10,
) -> Path:
    """Render the clear-the-table chore to ``output`` and return that path.

    ``output``'s parent directory is created if needed.  The written file is
    an H.264 MP4 of the robot picking up the book and the cup and setting
    them on the kitchen counter.
    """
    if fps < 1:
        raise ValueError(f'fps must be >= 1, got {fps}')
    if frames_per_move < 1:
        raise ValueError(
            f'frames_per_move must be >= 1, got {frames_per_move}')
    if hold_frames < 0:
        raise ValueError(f'hold_frames must be >= 0, got {hold_frames}')
    width = _require_even('width', width)
    height = _require_even('height', height)

    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)

    backend = MuJoCoBackend()
    keyframes = _chore_keyframes(backend)
    model = backend._model
    data = backend._data
    _brighten_headlight(model)
    camera = _make_camera(model, data)
    renderer = _open_renderer(model, width, height)

    command = _ffmpeg_command(output, width, height, fps)
    encoder = subprocess.Popen(
        command,
        stdin=subprocess.PIPE,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
    )
    assert encoder.stdin is not None

    def write_pose(qpos: np.ndarray, caption: str) -> None:
        _apply_qpos(backend, qpos)
        _aim_camera(model, data, camera)
        renderer.update_scene(data, camera=camera)
        frame = _draw_caption(renderer.render(), caption)
        encoder.stdin.write(np.ascontiguousarray(frame).tobytes())

    try:
        write_pose(keyframes[0][0], keyframes[0][1])
        for start, end in zip(keyframes, keyframes[1:]):
            for step in range(1, frames_per_move + 1):
                t = step / float(frames_per_move)
                write_pose(
                    _lerp_qpos(model, start[0], end[0], t), end[1])
            if end[2]:
                for _ in range(hold_frames):
                    write_pose(end[0], end[1])
    finally:
        renderer.close()
        encoder.stdin.close()
        stderr = encoder.stderr.read() if encoder.stderr is not None else b''
        returncode = encoder.wait()

    if returncode != 0:
        detail = stderr.decode('utf-8', errors='replace').strip()
        raise RuntimeError(f'ffmpeg failed with exit {returncode}: {detail}')
    if not output.is_file() or output.stat().st_size < _MIN_VIDEO_BYTES:
        size = output.stat().st_size if output.is_file() else 0
        raise RuntimeError(
            f'rendered video is missing or too small: {output} ({size} bytes)')
    return output


def main(argv: list[str] | None = None) -> int:
    """CLI entry: render the demo clip and print the output path."""
    args = _parse_args(argv)
    try:
        path = render_sim_video(
            args.output,
            fps=args.fps,
            width=args.width,
            height=args.height,
            frames_per_move=args.frames_per_move,
            hold_frames=args.hold_frames,
        )
    except OffscreenUnavailable as exc:
        print(exc, file=sys.stderr)
        return EXIT_OFFSCREEN_UNAVAILABLE
    except (ValueError, RuntimeError) as exc:
        print(exc, file=sys.stderr)
        return 1
    print(path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
