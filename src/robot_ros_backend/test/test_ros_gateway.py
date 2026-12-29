# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for ``Ros2Gateway`` message/command/timeout rules with fake clients."""

from types import SimpleNamespace

import pytest
from robot_moveit_ros_interfaces.action import PickAndPlace
from robot_moveit_ros_interfaces.srv import CartesianGoal
from robot_nav_interfaces.action import NavigateToLocation
from robot_ros_backend.ros_gateway import Ros2Gateway, to_ros_pose
from robot_skills import Pose
from robot_world import document_text, WorldDocument, WorldObject
from std_msgs.msg import Float64MultiArray


class _VirtualClock:
    """Virtual monotonic clock advanced by fake sleep/spin callbacks."""

    def __init__(self):
        self.t = 0.0

    def mono(self):
        """Return current virtual seconds."""
        return self.t

    def sleep(self, dt):
        """Advance virtual seconds."""
        self.t += max(0.0, float(dt))


class _FakeFuture:
    """Fake future completing either immediately or after N virtual seconds."""

    def __init__(self, value=None, ready=True):
        self._ready = ready
        self._value = value
        self.cancelled = False

    def done(self):
        """Return ready flag."""
        return self._ready

    def result(self):
        """Return stored value."""
        return self._value

    def cancel(self):
        """Record cancellation and return True."""
        self.cancelled = True
        return True


class _FakeGoalHandle:
    """Fake action goal handle with scripted result or never-ending future."""

    def __init__(self, status=4, success=True, error='', message='ok', never=False):
        self.accepted = True
        self.cancels = 0
        if never:
            self._res_fut = _FakeFuture(ready=False)
        else:
            res = SimpleNamespace(success=success, error=error, message=message)
            self._res_fut = _FakeFuture(SimpleNamespace(status=status, result=res), ready=True)

    def get_result_async(self):
        """Return prebuilt result future."""
        return self._res_fut

    def cancel_goal_async(self):
        """Increment cancel counter when timeout triggers cancel."""
        self.cancels += 1


class _FakeServiceClient:
    """Fake service client recording requests and returning queued responses."""

    def __init__(self, response=None, ready=True):
        self.response = response
        self.ready = ready
        self.requests = []
        self.last_fut = None

    def service_is_ready(self):
        """Return configured readiness."""
        return self.ready

    def wait_for_service(self, timeout_sec=None):
        """Return readiness flag without waiting."""
        return self.ready

    def call_async(self, request):
        """Record request and return future (immediate unless response None + never)."""
        self.requests.append(request)
        if self.response is NeverRespond:
            self.last_fut = _FakeFuture(ready=False)
        else:
            self.last_fut = _FakeFuture(self.response, ready=True)
        return self.last_fut


class NeverRespond:
    """Sentinel response type forcing a never-completing future."""


class _FakeActionClient:
    """Fake action client returning scripted goal handle."""

    def __init__(self, handle=None, server_ready=True):
        self.handle = handle if handle is not None else _FakeGoalHandle()
        self.server_ready = server_ready
        self.sent_goals = []
        self.goal_fut_ready = True

    def wait_for_server(self, timeout_sec=None):
        """Return configured server readiness."""
        return self.server_ready

    def send_goal_async(self, goal):
        """Record goal and return goal handle future."""
        self.sent_goals.append(goal)
        return _FakeFuture(self.handle, ready=self.goal_fut_ready)


class _FakePublisher:
    """Collects published messages."""

    def __init__(self):
        self.published = []

    def publish(self, msg):
        """Append published message to list."""
        self.published.append(msg)


def _build_env():
    clock = _VirtualClock()
    joints = {'column_lift': 0.30, 'left_gripper': -1.4, 'right_gripper': -0.3}
    nav = _FakeActionClient(_FakeGoalHandle(status=4, success=True, message='arrived'))
    cart_resp = SimpleNamespace(success=True, message='moved')
    cart = _FakeServiceClient(cart_resp)
    pp = _FakeActionClient(_FakeGoalHandle(status=4, success=True, message='placed'))
    obj = WorldObject(
        object_id='mug_1', label='mug', pose=Pose.from_xyz(0.4, 0.1, 0.7), graspable=True)
    doc = WorldDocument(
        locations={'kitchen': Pose.from_xyz(1.0, 0.0, 0.0), 'table': Pose.from_xyz(0.0, 1.0, 0.0)},
        start_location='kitchen',
        objects=(obj,))
    world = _FakeServiceClient(SimpleNamespace(world_json=document_text(doc)))
    pubs = {}

    def action_factory(atype, name):
        return nav if atype is NavigateToLocation else pp

    def client_factory(srv_type, name):
        if srv_type is CartesianGoal:
            return cart
        return world

    def pub_factory(mtype, topic):
        p = _FakePublisher()
        pubs[topic] = p
        return p

    tf_map = {
        'base_link': (0.1, 0.2, 0.0, 0.0, 0.0, 0.0, 1.0),
        'left_wrist_roll_link': (0.3, 0.4, 0.6, 0.0, 0.0, 0.0, 1.0),
        'right_wrist_roll_link': (0.3, -0.4, 0.6, 0.0, 0.0, 0.0, 1.0),
    }

    gw = Ros2Gateway(
        object(),  # node object; real spin_once never called because spin_fn patched below
        joint_states_provider=lambda: dict(joints),
        tf_lookup_frame=lambda frame: tf_map[frame],
        action_client_factory=action_factory,
        client_factory=client_factory,
        publisher_factory=pub_factory,
        sleep_fn=clock.sleep,
        monotonic=clock.mono,
        server_wait_s=5.0)
    # Patch spin_once via instance method override so no rclpy graph touched:
    gw._spin_once = lambda timeout_sec: clock.sleep(timeout_sec)
    return gw, {'clock': clock, 'joints': joints, 'nav': nav, 'cart': cart,
                'pp': pp, 'world': world, 'pubs': pubs, 'tf_map': tf_map}


def test_to_ros_pose_preserves_point_and_quaternion_fields():
    p = Pose.from_xyz(0.3, -0.4, 0.65)
    m = to_ros_pose(p)
    assert m.position.x == 0.3 and m.position.y == -0.4 and m.position.z == 0.65
    assert m.orientation.w == 1.0 and m.orientation.x == 0.0


def test_read_state_maps_tf_and_measured_joint_positions():
    gw, env = _build_env()
    s = gw.read_state()
    assert s['column_height'] == 0.30
    assert s['jaws'] == {'left': -1.4, 'right': -0.3}
    assert s['base_pose'][:2] == (0.1, 0.2)


def test_get_world_summary_reads_service_and_returns_sorted_locations():
    gw, env = _build_env()
    objs, locs = gw.get_world_summary()
    assert locs == ['kitchen', 'table']
    assert len(objs) == 1 and objs[0]['object_id'] == 'mug_1'
    assert objs[0]['label'] == 'mug' and objs[0]['graspable'] is True
    assert objs[0]['pose'].position.x == 0.4
    assert len(env['world'].requests) == 1


def test_navigate_success_and_timeout_sends_goal_cancel():
    gw, env = _build_env()
    ok, msg = gw.navigate_to_location('kitchen', 20.0)
    assert ok is True and len(env['nav'].sent_goals) == 1
    assert env['nav'].sent_goals[0].location == 'kitchen'

    gh = _FakeGoalHandle(never=True)
    env['nav'].handle = gh
    t0 = env['clock'].t
    ok2, msg2 = gw.navigate_to_location('table', 3.0)
    assert ok2 is False and 'cancel' in msg2
    assert gh.cancels == 1
    assert env['clock'].t - t0 >= 3.0 - 1e-6


def test_navigate_unavailable_server_fails_cleanly():
    gw, env = _build_env()
    env['nav'].server_ready = False
    ok, reason = gw.navigate_to_location('kitchen', 5.0)
    assert ok is False and 'not available' in reason
    assert env['nav'].sent_goals == []


def test_cartesian_goal_builds_exact_request_and_maps_success_and_failure():
    gw, env = _build_env()
    p = Pose.from_xyz(0.25, -0.2, 0.66)
    ok, _msg = gw.cartesian_goal('right', p, 10.0)
    assert ok is True
    req = env['cart'].requests[0]
    assert req.arm == 'right' and req.use_target_pose is True
    assert req.object_id == '' and req.target_pose.position.z == 0.66

    env['cart'].response = SimpleNamespace(success=False, message='out of reach')
    ok2, msg2 = gw.cartesian_goal('left', p, 10.0)
    assert ok2 is False and msg2 == 'out of reach'
    assert env['cart'].requests[-1].arm == 'left'


def test_cartesian_service_timeout_cancels_future_and_returns_false():
    gw, env = _build_env()
    env['cart'].response = NeverRespond
    ok, reason = gw.cartesian_goal('right', Pose.from_xyz(0.2, -0.2, 0.6), 2.0)
    assert ok is False and 'timed out' in reason
    assert env['cart'].last_fut.cancelled is True


def test_set_gripper_preserves_measured_column_and_other_jaw_order():
    gw, env = _build_env()
    # Simulate jaw tracking the last published command triple at 2 rad/s.

    def _track_jaws(sec):
        pub = env['pubs']['/arm_gripper_position_controller/commands']
        if pub.published:
            _c, lt, rt = pub.published[-1].data
            for key, tgt in (('left_gripper', lt), ('right_gripper', rt)):
                cur = env['joints'][key]
                delta = tgt - cur
                step = max(-2.0 * sec, min(2.0 * sec, delta))
                env['joints'][key] = cur + step
        env['clock'].sleep(sec)

    gw._spin_once = _track_jaws
    ok, _ = gw.set_gripper('right', True, 1.0)
    assert ok is True
    pub = env['pubs']['/arm_gripper_position_controller/commands']
    assert len(pub.published) > 3  # repeated publish while polling for arrival
    first = pub.published[0]
    assert isinstance(first, Float64MultiArray)
    # controllers.yaml order: [column_lift, left_gripper, right_gripper]
    assert list(first.data) == [0.30, -1.4, -1.5]
    assert all(list(m.data) == [0.30, -1.4, -1.5] for m in pub.published)

    n_before = len(pub.published)
    ok2, msg2 = gw.set_gripper('left', False, 1.0)
    assert ok2 is True and 'verified closed' in msg2
    # Right jaw is now measured at its open angle (~-1.5); column & target exact.
    assert all(m.data[0] == 0.30 and m.data[1] == 0.0
               for m in pub.published[n_before:])
    right_measured = env['joints']['right_gripper']
    assert all(m.data[2] == pytest.approx(right_measured, abs=1e-6)
               for m in pub.published[n_before:])


def test_set_gripper_unknown_side_refused_without_publish():
    gw, env = _build_env()
    ok, reason = gw.set_gripper('middle', True, 1.0)
    assert ok is False and 'middle' in reason
    assert env['pubs']['/arm_gripper_position_controller/commands'].published == []


def test_set_gripper_open_times_out_when_jaw_never_moves():
    gw, env = _build_env()  # default spin only advances virtual clock; jaw static
    t0 = env['clock'].mono()
    ok, reason = gw.set_gripper('right', True, 2.0)
    assert ok is False
    assert 'not verified open' in reason and 'right_gripper' in reason
    # Ran full 2.0 s budget (did NOT return fake success at 0.1 s sleep).
    assert env['clock'].mono() - t0 == pytest.approx(2.0, abs=1e-6)
    pub = env['pubs']['/arm_gripper_position_controller/commands']
    assert all(list(m.data) == [0.30, -1.4, -1.5] for m in pub.published)


def test_set_gripper_close_verifies_measured_threshold_and_immediate_when_already():
    gw, env = _build_env()
    env['joints']['left_gripper'] = -1.4

    def _close_step(sec):
        env['joints']['left_gripper'] = min(0.0, env['joints']['left_gripper'] + 1.0 * sec)
        env['clock'].sleep(sec)

    gw._spin_once = _close_step
    ok, reason = gw.set_gripper('left', False, 10.0)
    assert ok is True and 'verified closed at' in reason
    assert env['joints']['left_gripper'] > -0.8
    assert env['clock'].mono() < 1.0  # done quickly, far before 10 s timeout

    # Already-open left jaw (-1.45) short-circuits on first check with zero spins.
    env['joints']['left_gripper'] = -1.45
    t_before = env['clock'].mono()
    ok_open, reason_open = gw.set_gripper('left', True, 15.0)
    assert ok_open is True and 'verified open' in reason_open
    assert env['clock'].mono() == t_before


def test_set_gripper_zero_timeout_checks_once_and_never_hangs():
    gw, env = _build_env()
    t0 = env['clock'].mono()
    ok, _ = gw.set_gripper('right', True, 0.0)
    assert ok is False and env['clock'].mono() == t0


def test_extend_column_success_only_on_measured_reach_and_holds_jaws():
    gw, env = _build_env()
    # Simulate column physically tracking to target inside spin_once callback.

    def _fake_spin_step(sec):
        env['joints']['column_lift'] = 0.45
        env['clock'].sleep(sec)
    gw._spin_once = _fake_spin_step

    ok, msg = gw.extend_column(0.45, 5.0)
    assert ok is True and '0.45' in msg
    pub = env['pubs']['/arm_gripper_position_controller/commands']
    assert list(pub.published[0].data) == [0.45, -1.4, -0.3]


def test_extend_column_timeout_never_fakes_success_when_measured_stays():
    gw, env = _build_env()
    # Column never moves from 0.30 m.
    ok, reason = gw.extend_column(0.45, 2.0)
    assert ok is False and 'timed out' in reason and '0.3000' in reason


def test_safe_hold_reset_zeroes_twist_and_holds_measured_positions():
    gw, env = _build_env()
    ok, _ = gw.safe_hold_reset()
    assert ok is True
    vel = env['pubs']['/cmd_vel'].published[-1]
    assert vel.linear.x == 0.0 and vel.angular.z == 0.0
    gp = env['pubs']['/arm_gripper_position_controller/commands'].published[-1]
    assert list(gp.data) == [0.30, -1.4, -0.3]  # measured hold, no seed jump


def test_pick_and_place_goal_switches_pose_vs_object_id_correctly():
    gw, env = _build_env()
    pose = Pose.from_xyz(0.2, -0.25, 0.66)
    ok, _ = gw.pick_and_place(object_id='', pose=pose, side_value='right', timeout_s=10.0)
    assert ok is True
    g1 = env['pp'].sent_goals[-1]
    assert isinstance(g1, PickAndPlace.Goal)
    assert g1.use_target_pose is True and g1.arm == 'right'

    ok2, _ = gw.pick_and_place(object_id='remote_1', pose=None, side_value='right', timeout_s=10.0)
    assert ok2 is True
    g2 = env['pp'].sent_goals[-1]
    assert g2.use_target_pose is False and g2.object_id == 'remote_1'


def test_pick_and_place_forwards_target_location_and_pose_precedence():
    gw, env = _build_env()
    ok, _ = gw.pick_and_place(
        object_id='remote_1', pose=None, side_value='right',
        timeout_s=10.0, target_location='kitchen')
    assert ok is True
    g = env['pp'].sent_goals[-1]
    assert g.use_target_pose is False and g.target_location == 'kitchen'
    # Explicit pose wins and clears target_location:
    ok2, _ = gw.pick_and_place(
        object_id='remote_1', pose=Pose.from_xyz(0.15, -0.25, 0.67),
        side_value='right', timeout_s=10.0, target_location='kitchen')
    assert ok2 is True
    g2 = env['pp'].sent_goals[-1]
    assert g2.use_target_pose is True and g2.target_location == ''
