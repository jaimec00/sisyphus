# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""ROS-track robot backend package (pure gateway-injected core in slice 1)."""

from robot_ros_backend.client_core import RosRobotBackend

__all__ = ['RosRobotBackend']
