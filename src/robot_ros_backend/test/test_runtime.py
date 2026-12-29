# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure-fake unit tests for ``RosBackendRuntime`` and ``make_ros_backend``."""

from types import SimpleNamespace

import pytest

from robot_ros_backend.runtime import make_ros_backend, RosBackendRuntime
from robot_skills import Grasp, Side


class _FakeClock:
    def __init__(self):
        self.t = 0.0

    def mono(self):
        """Return current virtual time."""
        return self.t

    def sleep(self, dt):
        """Advance virtual time by ``dt``."""
        self.t += max(0.0, float(dt))


class _FakeNode:
    def __init__(self):
        self.destroyed_subs = []
        self.destroyed_nodes = 0

    def destroy_subscription(self, sub):
        """Record subscription destruction."""
        self.destroyed_subs.append(sub)

    def destroy_node(self):
        """Record node destruction."""
        self.destroyed_nodes += 1


class _FakeListener:
    def __init__(self):
        self.unregistered = 0

    def unregister(self):
        """Record listener unregister."""
        self.unregistered += 1


def _make_rt(monkeypatch=None, **overrides):
    node = overrides.pop('node', None) or _FakeNode()
    clock = overrides.pop('clock', None) or _FakeClock()
    subs = []
    listener = overrides.pop('tf_listener', None) or _FakeListener()
    tf_buffer = overrides.pop('tf_buffer', None) or object()

    def sub_factory(n, cb):
        assert n is node
        subs.append(cb)
        return SimpleNamespace(cb=cb)

    spins = []

    def spin(n, timeout_sec):
        spins.append(timeout_sec)
        clock.t += max(0.0, float(timeout_sec))

    kwargs = {
        'node': node, 'tf_buffer': tf_buffer, 'tf_listener': listener,
        'subscription_factory': sub_factory, 'spin_once_fn': spin,
        'monotonic': clock.mono, 'sleep_fn': clock.sleep,
        'world_frame': 'map', 'tf_timeout_s': 0.5,
    }
    kwargs.update(overrides)
    rt = RosBackendRuntime(**kwargs)
    return rt, node, clock, subs, listener


def test_joint_states_provider_caches_callbacks_and_returns_copy():
    rt, _node, _clock, subs, _listener = _make_rt()
    assert len(subs) == 1
    subs[0](SimpleNamespace(
        name=['column_lift', 'left_gripper', 'right_gripper', 'bad'],
        position=[0.3, -1.4, -0.2, float('nan')]))
    got = rt.joint_states_provider()
    assert got == {'column_lift': 0.3, 'left_gripper': -1.4, 'right_gripper': -0.2}
    got['column_lift'] = 99.0
    assert rt.joint_states_provider()['column_lift'] == 0.3


def test_tf_lookup_frame_returns_7_tuple_in_world_frame():
    calls = []

    def lookup(target, source):
        calls.append((target, source))
        return (1.0, -2.0, 0.5, 0.0, 0.0, 0.0, 1.0)

    rt, _node, _clock, _subs, _listener = _make_rt(lookup_fn=lookup)
    out = rt.tf_lookup_frame('base_link')
    assert out == (1.0, -2.0, 0.5, 0.0, 0.0, 0.0, 1.0)
    assert calls == [('map', 'base_link')]


def test_tf_lookup_frame_retries_transient_failure_then_succeeds():
    state = {'n': 0}

    def lookup(_target, _source):
        state['n'] += 1
        if state['n'] < 3:
            raise RuntimeError('extrapolation future')
        return (0.2, 0.3, 0.4, 0.0, 0.0, 0.0, 1.0)

    rt, _node, clock, _subs, _listener = _make_rt(lookup_fn=lookup)
    out = rt.tf_lookup_frame('base_link')
    assert state['n'] == 3 and out[0] == pytest.approx(0.2)
    assert 0.0 < clock.t <= 0.5


def test_tf_lookup_frame_persistent_failure_raises_and_never_fabricates_pose():
    def lookup(_target, _source):
        raise RuntimeError('frame missing')

    rt, _node, clock, _subs, _listener = _make_rt(
        lookup_fn=lookup, tf_timeout_s=0.2)
    with pytest.raises(RuntimeError, match='map -> base_link'):
        rt.tf_lookup_frame('base_link')
    assert clock.t >= 0.2 - 1e-9


def test_tf_lookup_frame_rejects_blank_frame_and_nonfinite_values():
    rt, _node, _clock, _subs, _listener = _make_rt(
        lookup_fn=lambda _t, _s: (float('nan'), 0, 0, 0, 0, 0, 1),
        tf_timeout_s=0.05)
    with pytest.raises(ValueError):
        rt.tf_lookup_frame('   ')
    with pytest.raises(RuntimeError):
        rt.tf_lookup_frame('base_link')


def test_close_is_idempotent_and_never_destroys_adopted_node():
    rt, node, _clock, _subs, listener = _make_rt()
    rt.close()
    rt.close()
    assert len(node.destroyed_subs) == 1
    assert node.destroyed_nodes == 0  # adopted node belongs to caller
    assert listener.unregistered == 1
    with pytest.raises(RuntimeError, match='closed'):
        rt.tf_lookup_frame('base_link')


def test_owned_node_and_rclpy_context_lifecycle_with_fake_rclpy(monkeypatch):
    import sys
    import types
    import robot_ros_backend.runtime as mod

    made = _FakeNode()
    listener = _FakeListener()
    calls = {'init': 0, 'shutdown': 0, 'spin': 0, 'ok': False}

    fake_rclpy = types.ModuleType('rclpy')

    def _ok():
        return calls['ok']

    def _init():
        calls['init'] += 1
        calls['ok'] = True

    def _shutdown():
        calls['shutdown'] += 1
        calls['ok'] = False

    def _spin(node, timeout_sec):
        assert node is made
        calls['spin'] += 1

    fake_rclpy.ok = _ok
    fake_rclpy.init = _init
    fake_rclpy.shutdown = _shutdown
    fake_rclpy.spin_once = _spin
    monkeypatch.setitem(sys.modules, 'rclpy', fake_rclpy)
    monkeypatch.setattr(mod, '_make_default_tf_buffer', lambda: object())
    monkeypatch.setattr(
        mod, '_make_default_joint_subscription',
        lambda n, cb: SimpleNamespace(cb=cb))

    rt = RosBackendRuntime(
        node_factory=lambda: made, tf_listener=listener,
        lookup_fn=lambda t, s: (0, 0, 0, 0, 0, 0, 1))
    assert calls['init'] == 1 and rt._owns_node is True and rt._owns_rclpy is True
    rt.joint_states_provider()
    assert calls['spin'] == 1  # exercised default _default_spin_once -> fake rclpy
    rt.close()
    rt.close()
    assert calls['shutdown'] == 1
    assert made.destroyed_nodes == 1 and len(made.destroyed_subs) == 1
    assert listener.unregistered == 1


def test_make_ros_backend_wires_gateway_limits_sides_and_opt_in_grasp():
    rt, node, _clock, _subs, _listener = _make_rt()
    captured = {}

    class _FakeGateway:
        def read_state(self):
            return {
                'base_pose': (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
                'column_height': 0.3,
                'jaws': {'left': -1.4, 'right': -0.2},
                'gripper_poses': {
                    'left': (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
                    'right': (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)},
            }

        def get_world_summary(self):
            return ([{'object_id': 'remote_1', 'label': 'remote',
                      'pose': (0.4, -0.2, 0.7, 0.0, 0.0, 0.0, 1.0),
                      'graspable': True}], ['counter'])

        def pick_and_place(self, *, object_id, pose, side_value, timeout_s):
            captured['pp'] = (object_id, pose, side_value, timeout_s)
            return True, 'placed'

    def gw_factory(n, *, tf_lookup_frame, joint_states_provider):
        assert n is node
        assert callable(tf_lookup_frame) and callable(joint_states_provider)
        return _FakeGateway()

    backend, out_rt = make_ros_backend(
        column_limits=(0.0, 0.45), grasp_place_enabled=True,
        grasp_place_timeout_s=123.0, runtime=rt, gateway_factory=gw_factory)
    assert out_rt is rt
    assert backend._column_min == 0.0 and backend._column_max == 0.45
    assert backend._location_timeout_s == 240.0

    res_left = backend.execute(Grasp('remote_1', side=Side.LEFT))
    assert res_left.succeeded is False
    assert 'pp' not in captured  # left refused before any gateway call

    res_right = backend.execute(Grasp('remote_1', side=None))
    assert res_right.succeeded is True
    assert captured['pp'][0] == 'remote_1'
    assert captured['pp'][2] == 'right'
    assert captured['pp'][3] == 123.0


def test_make_ros_backend_preserves_caller_owned_runtime_on_factory_error():
    rt, _node, _clock, _subs, _listener = _make_rt()

    def bad_gw(*args, **kwargs):
        raise RuntimeError('action server construction failed')

    with pytest.raises(RuntimeError, match='action server construction failed'):
        make_ros_backend(runtime=rt, gateway_factory=bad_gw)
    assert rt._closed is False
    rt.close()
