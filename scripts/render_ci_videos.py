#!/usr/bin/env python3
# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Render the sim demo videos in CI and emit them as marked base64 blocks.

This is a temporary export helper used to pull headless-rendered MP4s out of
a GitHub Actions run without an artifact-upload workflow step.
"""

from __future__ import annotations

import base64
from pathlib import Path
import subprocess
import sys
import tempfile

_REPO_ROOT = Path(__file__).resolve().parent.parent


def _emit(name: str, path: Path) -> None:
    """Print one MP4 as a marked base64 block on stdout."""
    if not path.is_file():
        print(f'===BEGIN_VIDEO name={name} error=missing===')
        print('===END_VIDEO===')
        return
    encoded = base64.b64encode(path.read_bytes()).decode('ascii')
    print(f'===BEGIN_VIDEO name={name} bytes={path.stat().st_size}===')
    for start in range(0, len(encoded), 76):
        print(encoded[start:start + 76])
    print('===END_VIDEO===')


def _run(label: str, command: list[str]) -> int:
    """Run one render script and return its exit code."""
    print(f'===RENDER {label}===', flush=True)
    completed = subprocess.run(command, check=False)
    print(f'===RENDER_EXIT {label}={completed.returncode}===', flush=True)
    return completed.returncode


def main() -> int:
    """Render both clips into a temp directory and emit base64 blocks."""
    work = Path(tempfile.mkdtemp(prefix='ci-video-'))
    demo = work / 'sim-demo.mp4'
    chore = work / 'ros-chore.mp4'

    _run('sim-demo', [
        sys.executable,
        str(_REPO_ROOT / 'scripts' / 'render_sim_video.py'),
        '--output', str(demo),
        '--fps', '8',
        '--width', '480',
        '--height', '360',
        '--frames-per-move', '24',
    ])
    _emit('sim-demo.mp4', demo)

    _run('ros-chore', [
        sys.executable,
        str(_REPO_ROOT / 'scripts' / 'render_ros_sim_video.py'),
        '--output', str(chore),
        '--fps', '8',
        '--width', '480',
        '--height', '360',
    ])
    _emit('ros-chore.mp4', chore)
    return 0


if __name__ == '__main__':
    sys.exit(main())
