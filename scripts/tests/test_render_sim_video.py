# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The sim video exporter writes a non-empty MP4 of the clear-the-table chore."""

from pathlib import Path
import subprocess
import sys

import pytest

#: ``scripts/render_sim_video.py`` -- the command under test.
_SCRIPT = Path(__file__).resolve().parent.parent / 'render_sim_video.py'

#: Matches ``render_sim_video.EXIT_OFFSCREEN_UNAVAILABLE``.
_EXIT_OFFSCREEN_UNAVAILABLE = 2

#: A container header alone is a few hundred bytes; a real clip is larger.
_MIN_VIDEO_BYTES = 1024


def test_renderer_writes_a_nonempty_mp4(tmp_path):
    """A short offscreen render produces an MP4 larger than a trivial header.

    Offscreen GL is optional on a given machine: if the exporter reports that
    the renderer cannot start, skip rather than fail the suite.
    """
    output = tmp_path / 'sim-demo.mp4'
    completed = subprocess.run(
        [
            sys.executable, str(_SCRIPT),
            '--output', str(output),
            '--fps', '8',
            '--width', '160',
            '--height', '120',
            '--frames-per-move', '2',
            '--hold-frames', '1',
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    if completed.returncode == _EXIT_OFFSCREEN_UNAVAILABLE:
        pytest.skip(
            'MuJoCo offscreen rendering is unavailable: '
            + (completed.stderr.strip() or 'no error text'))
    assert completed.returncode == 0, completed.stderr
    assert output.is_file(), 'renderer did not write the MP4'
    size = output.stat().st_size
    assert size > _MIN_VIDEO_BYTES, (
        f'rendered video is only {size} bytes; expected a non-empty clip')
