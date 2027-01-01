# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""#189: command-boundary rate and force enforcement on ``Ros2Gateway``."""

from types import SimpleNamespace

import pytest
from robot_moveit_ros_interfaces.action import PickAndPlace
from robot_moveit_ros_interfaces.srv import CartesianGoal
from robot_nav_interfaces.action import NavigateToLocation
from robot_ros_backend.client_core import RosRobotBackend
from robot_ros_backend.ros_gateway import Ros2Gateway
from robot_ros_backend.safety_bridge import world_sizes_by_label
from robot_safety.command_limits import (
    default_command_guard, JAW_EFFORT_LEVER_M,
)
from robot_safety.layer import SafetyLayer
from robot_safety.limits import SafetyLimits
from robot_safety.state import MotionAxis
from robot_skills import CloseGripper, Side
from robot_world_ros_interfaces.srv import GetWorld
from std_msgs.msg import Float64MultiArray


class _Clock:
    def __init__(self):
        self.t = 0.0

    def mono(self):
        return self.t

    def advance(self, dt):
        self.t += max(0.0, float(dt))


class _Pub:
    def __init__(self, topic, clock):
        self.topic = topic
        self.clock = clock
        self.published = []
        self.stamps = []

    def publish(self, msg):
        self.published.append(msg)
        self.stamps.append(self.clock.mono())


def _make_gateway(command_guard=None, effort_provider=None, estop_provider=None):
    clock = _Clock()
    joints = {'column_lift': 0.30, 'left_gripper': -1.4, 'right_gripper': -0.30}
    pubs = {}

    def action_factory(atype, name):
        assert atype in (NavigateToLocation, PickAndPlace)
        return SimpleNamespace(wait_for_server=lambda timeout_sec=None: False)

    def client_factory(srv_type, name):
        assert srv_type in (CartesianGoal, GetWorld)
        return SimpleNamespace(service_is_ready=lambda: False,
                               wait_for_service=lambda timeout_sec=None: False)

    def pub_factory(mtype, topic):
        assert mtype is Float64MultiArray or topic == '/cmd_vel'
        p = _Pub(topic, clock)
        pubs[topic] = p
        return p

    gw = Ros2Gateway(
        object(),
        joint_states_provider=lambda: dict(joints),
        tf_lookup_frame=lambda frame: (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
        action_client_factory=action_factory,
        client_factory=client_factory,
        publisher_factory=pub_factory,
        monotonic=clock.mono,
        command_guard=command_guard,
        effort_provider=effort_provider,
        estop_provider=estop_provider)
    grip_pub = pubs['/arm_gripper_position_controller/commands']

    def _spin_step(sec):
        # Virtual time advances by sec; controller tracks latest published target
        # at bounded physical speed 0.5 m/s for test convergence:
        clock.advance(sec)
        latest = grip_pub.published[-1].data
        col_target = latest[0]
        col_cur = joints['column_lift']
        step_cap = 0.5 * float(sec)
        if abs(col_target - col_cur) <= step_cap:
            joints['column_lift'] = col_target
        else:
            joints['column_lift'] = col_cur + (step_cap if col_target > col_cur else -step_cap)
        # Jaws track command quickly:
        joints['left_gripper'] = latest[1]
        joints['right_gripper'] = latest[2]

    gw._spin_for = _spin_step
    return gw, joints, grip_pub, clock


def test_extend_column_command_steps_bounded_by_limits_velocity_cap():
    limits = SafetyLimits.defaults()
    guard = default_command_guard(limits)
    v_cap = limits.motion.velocity_cap(MotionAxis.COLUMN)
    gw, joints, pub, _clock = _make_gateway(command_guard=guard)
    # Extend from 0.30 to 0.42 (outside immediate initial step) and back down.
    # Budget scales with the configured column cap (slow v1.2 lift = 0.012 m/s):
    timeout_s = 0.50 / v_cap + 5.0
    ok, reason = gw.extend_column(0.42, timeout_s=timeout_s)
    assert ok is True, reason
    ok2, reason2 = gw.extend_column(0.20, timeout_s=timeout_s)
    assert ok2 is True, reason2

    cols = [m.data[0] for m in pub.published]
    stamps = pub.stamps
    # Every published step from initial measured 0.30 onward obeys rate cap
    # (using effective elapsed window bounded by max_step_dt_s):
    prev = 0.30
    assert abs(cols[0] - prev) <= v_cap * 0.05 + 1e-9
    prev = cols[0]
    for i in range(1, len(cols)):
        dt = stamps[i] - stamps[i - 1]
        allowed_dt = min(max(0.0, dt), guard.max_step_dt_s)
        # Command published after spin with dt elapsed:
        assert abs(cols[i] - prev) <= v_cap * max(allowed_dt, 0.001) + 1e-6, (
            f'step {i}: |{cols[i]} - {prev}| > cap*dt ({v_cap}*{dt})')
        prev = cols[i]
    # Final command reached target (command loop stopped after measured within tol):
    assert abs(joints['column_lift'] - 0.20) <= 0.015


def test_extend_column_without_command_guard_keeps_first_target_publish():
    gw, _joints, pub, _clock = _make_gateway(command_guard=None)

    def _fast_track(sec):
        _clock.advance(sec)
        target = pub.published[-1].data[0]
        _joints['column_lift'] = target

    gw._spin_for = _fast_track
    ok, _ = gw.extend_column(0.45, timeout_s=2.0)
    assert ok is True
    assert list(pub.published[0].data) == [0.45, -1.4, -0.30]


def test_set_gripper_command_over_force_backs_off_on_controller_topic():
    guard = default_command_guard()
    # Provide torque producing ~65 N jaw force (> 40 N limit):
    efforts = {'right_gripper': 65.0 * JAW_EFFORT_LEVER_M,
               'left_gripper': 0.0}
    gw, joints, pub, _clock = _make_gateway(
        command_guard=guard, effort_provider=lambda: dict(efforts))
    ok, reason = gw.set_gripper('right', False, timeout_s=2.0)
    assert ok is False and 'over-force' in reason
    last_jaw_cmd = pub.published[-1].data[2]
    assert last_jaw_cmd < -0.30  # backed off toward open, never closed harder


def test_read_state_force_and_estop_feed_safety_layer_on_ros_backend():
    guard = default_command_guard()
    efforts = {'right_gripper': 60.0 * JAW_EFFORT_LEVER_M,
               'left_gripper': 0.0}
    gw, _joints, _pub, _clock = _make_gateway(
        command_guard=guard, effort_provider=lambda: dict(efforts),
        estop_provider=lambda: False)
    st = gw.read_state()
    assert st['gripper_forces']['right'] == pytest.approx(60.0)
    assert st['estop_engaged'] is False

    # Feed through RosRobotBackend with SafetyLayer gate -> CloseGripper refused:
    from robot_safety.world_guard import WorldFurnitureGuard

    limits = SafetyLimits.defaults()
    guard_w = WorldFurnitureGuard.from_world_objects(
        [], world_sizes_by_label(),
        extra_boxes=tuple(limits.keep_out_boxes))

    class _TelGateway:
        def read_state(self):
            return gw.read_state()

        def get_world_summary(self):
            return [], []

        def set_gripper(self, side_value, open_bool, timeout_s):
            raise AssertionError('over-force close must never reach gateway')

    b = RosRobotBackend(
        _TelGateway(),
        safety_gate=SafetyLayer(limits=limits, collision_guard=guard_w))
    res = b.execute(CloseGripper(Side.RIGHT))
    assert not res.succeeded and 'gripper_overforce' in res.reason
