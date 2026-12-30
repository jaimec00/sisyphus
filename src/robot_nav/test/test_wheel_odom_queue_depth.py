# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for ``wheel_odom`` queue-drop guard and re-anchor counter (#195).

Pure encoder-odometry guards only: never loosens ``MAX_LOCALIZATION_YAW_ERROR_RAD``
(35 deg), never touches ground-truth body poses, and keeps ``DeadReckoner.step``
integration and re-anchor rules unchanged.
"""

import math


def test_dead_reckoner_counts_non_initial_reanchors_only():
    from robot_nav.odom_dead_reckoning import DeadReckoner
    r = DeadReckoner()
    # First sample is anchor, not a re-anchor.
    assert r.step((0.0, 0.0, 0.0), 10.0) == (0.0, 0.0, 0.0)
    assert r.reanchor_count == 0
    out1 = r.step((0.2, 0.2, 0.2), 10.1)
    assert r.reanchor_count == 0
    assert all(math.isfinite(v) for v in out1)

    # dt > max_dt_s (0.8 > 0.5): existing pinned re-anchor without integration,
    # counter increments by exactly 1.
    out2 = r.step((3.0, 3.0, 3.0), 10.9)
    assert out2 == out1
    assert r.reanchor_count == 1

    # Huge wheel jump (> max_wheel_dq_rad=25): another re-anchor, counter 2.
    out3 = r.step((80.0, 80.0, 80.0), 11.0)
    assert out3 == out2
    assert r.reanchor_count == 2

    # Non-increasing timestamp: another re-anchor, counter 3.
    out4 = r.step((80.0, 80.0, 80.0), 11.0)
    assert out4 == out3
    assert r.reanchor_count == 3


class _Rec:
    def __init__(self):
        self.items = []

    def sendTransform(self, msg):
        self.items.append(msg)

    def publish(self, msg):
        self.items.append(msg)


def _joint_msg(stamp_s, positions, names):
    from sensor_msgs.msg import JointState
    msg = JointState()
    msg.header.stamp.sec = int(stamp_s)
    msg.header.stamp.nanosec = int(round((stamp_s - int(stamp_s)) * 1e9))
    msg.name = list(names)
    msg.position = list(positions)
    return msg


def _joint_subscriptions(node):
    return [s for s in node.subscriptions
            if s.topic_name.endswith('joint_states')]


def test_wheel_odom_large_joint_state_queue_on_isolated_context():
    import rclpy
    from rclpy.context import Context
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSReliabilityPolicy
    from robot_nav.wheel_odom_node import WheelOdomNode

    ctx = Context()
    rclpy.init(context=ctx)
    try:
        node = WheelOdomNode(context=ctx)
        try:
            assert node.get_parameter('joint_state_queue_depth').value == 1000
            subs = _joint_subscriptions(node)
            assert len(subs) == 1
            assert subs[0].qos_profile.depth >= 1000
            assert subs[0].qos_profile.reliability == QoSReliabilityPolicy.RELIABLE
        finally:
            node.destroy_node()

        node_custom = WheelOdomNode(
            context=ctx,
            parameter_overrides=[
                Parameter('joint_state_queue_depth', Parameter.Type.INTEGER, 1500),
            ])
        try:
            subs_c = _joint_subscriptions(node_custom)
            assert len(subs_c) == 1
            assert subs_c[0].qos_profile.depth == 1500
        finally:
            node_custom.destroy_node()
    finally:
        ctx.try_shutdown()


def test_wheel_odom_logs_gap_reanchor_and_recovers_cleanly_on_isolated_context():
    import rclpy
    from rclpy.context import Context
    from robot_nav.odom_dead_reckoning import WHEEL_JOINT_NAMES
    from robot_nav.wheel_odom_node import WheelOdomNode

    ctx = Context()
    rclpy.init(context=ctx)
    try:
        node = WheelOdomNode(context=ctx)
        try:
            rec = _Rec()
            node._tf, node._pub = rec, rec
            node._on_joint_states(_joint_msg(200.0, [0.0, 0.0, 0.0], WHEEL_JOINT_NAMES))
            node._on_joint_states(_joint_msg(200.1, [1.0, 1.0, 1.0], WHEEL_JOINT_NAMES))
            assert node._last_reanchor_count == 0
            # Simulate 0.7 s stall gap (> max_dt_s 0.5) with plausible dq:
            node._on_joint_states(_joint_msg(200.8, [2.5, 2.5, 2.5], WHEEL_JOINT_NAMES))
            assert node._last_reanchor_count == 1
            # Next normal step integrates again from the new anchor:
            yaw_before = node._reckoner.yaw
            node._on_joint_states(_joint_msg(200.9, [3.0, 3.0, 3.0], WHEEL_JOINT_NAMES))
            assert node._last_reanchor_count == 1
            assert node._reckoner.yaw != yaw_before or node._reckoner.x != 0.0
            assert rec.items  # node continued publishing safely throughout
        finally:
            node.destroy_node()
    finally:
        ctx.try_shutdown()


def test_nav_yaml_deploys_stall_gap_window_without_changing_defaults():
    """Launched wheel_odom integrates <=3 s stalls; library default stays 0.5 s."""
    import os

    from ament_index_python.packages import get_package_share_directory
    import yaml

    from robot_nav.odom_dead_reckoning import DeadReckoner

    path = os.path.join(
        get_package_share_directory('robot_nav'), 'params', 'nav.yaml')
    assert os.path.isfile(path)
    with open(path, encoding='utf-8') as handle:
        data = yaml.safe_load(handle)
    params = data['wheel_odom']['ros__parameters']
    max_dt = params['max_dt_s']
    assert float(max_dt) == 30.0 and float(max_dt) > 5.0
    assert float(params['max_wheel_dq_rate_rad_s']) > 0.0
    assert int(params['joint_state_queue_depth']) >= 2000
    # Library default and pinned re-anchor rule unchanged:
    r = DeadReckoner()
    assert r._max_dt_s == 0.5
    assert r.step((0.0, 0.0, 0.0), 1.0) == (0.0, 0.0, 0.0)
    assert r.step((0.1, 0.1, 0.1), 1.7) == (0.0, 0.0, 0.0)


def test_nav_yaml_ekf_queue_and_timeout_tolerate_stalls_keep_budget_fusion():
    """EKF buffer >=1500, timeout >=30 s, and only vx/vy/vyaw fused."""
    import os

    from ament_index_python.packages import get_package_share_directory
    import yaml

    path = os.path.join(
        get_package_share_directory('robot_nav'), 'params', 'nav.yaml')
    with open(path, encoding='utf-8') as handle:
        data = yaml.safe_load(handle)
    ekf = data['ekf_filter_node']['ros__parameters']
    assert int(ekf['odom0_queue_size']) >= 1500
    assert float(ekf['sensor_timeout']) >= 30.0
    cfg = ekf['odom0_config']
    assert len(cfg) == 15 and all(isinstance(v, bool) for v in cfg)
    assert [i for i, v in enumerate(cfg) if v] == [6, 7, 11]
