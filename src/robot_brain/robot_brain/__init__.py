# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The brain: a client-agnostic operator prompt for ``robot_mcp``.

The brain of this robot is *not* a planner loop in this package.  Any MCP
client can drive the skills ``robot_mcp`` exposes; the perceive -> act ->
re-perceive loop is that client's tool-call loop.  What this package owns is
the prompt that makes a generic client *this robot's* operator.

The prompt ships as a file, is loaded through :mod:`robot_brain.agent`, and
is held to the live skill API by this package's tests -- a renamed tool, a new
skill argument or a retuned safety limit fails a test here rather than
confusing an operator in the kitchen.

Pure Python: importing this package neither needs nor starts a ROS graph.

    from robot_brain import operating_prompt
    print(operating_prompt())
"""

from robot_brain.agent import (
    operating_prompt,
    PROMPT_RESOURCE,
)

__all__ = [
    'operating_prompt',
    'PROMPT_RESOURCE',
]
