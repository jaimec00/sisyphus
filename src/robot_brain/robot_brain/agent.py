# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Loader for the operator prompt that drives ``robot_mcp``.

The brain is not a program in this repo.  Any MCP client can drive the robot
through ``robot_mcp``; this package ships the **operating prompt** that tells
that client how to use the skill API.  This module is the smallest amount of
Python that lets the test suite hold the prompt to the live skill API instead
of to a copy somebody remembered to update.

Nothing here talks to a client, and nothing generates the prompt: prompt
quality is a human deliverable (an LLM has to *operate* this robot well), and
a generated one would read like a schema dump.  What the loader buys is that
``robot_brain``'s tests, and anyone deploying the prompt, name one file rather
than a path spelled out from memory.

The prompt lives *inside* the importable package, following ``robot_safety``'s
``limits.yaml``: a file beside the code is readable from a source checkout and
from a symlink-installed build alike, with no ament index and no ROS graph.
"""

from functools import lru_cache
from importlib import resources

__all__ = [
    'operating_prompt',
    'PROMPT_RESOURCE',
    'RESOURCE_PACKAGE',
]

#: Where the prompt sits inside the package.
RESOURCE_PACKAGE = 'robot_brain'
_RESOURCE_DIRECTORY = 'prompt'

#: The operating prompt.  The filename is a conventional agent-prompt name;
#: any MCP client can load the same file.
PROMPT_RESOURCE = 'AGENTS.md'


def _read(name: str) -> str:
    """Return the text of one shipped asset."""
    resource = resources.files(RESOURCE_PACKAGE) / _RESOURCE_DIRECTORY / name
    return resource.read_text(encoding='utf-8')


@lru_cache(maxsize=1)
def operating_prompt() -> str:
    """Return the operator's operating prompt, verbatim.

    Memoized: it is immutable text, and every drift test asks for it.
    """
    return _read(PROMPT_RESOURCE)
