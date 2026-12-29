# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for context-matched pump wiring between runtime and gateway."""

from types import SimpleNamespace

from robot_ros_backend import runtime as rt_mod
from robot_ros_backend.ros_gateway import Ros2Gateway
from robot_ros_backend.runtime import RosBackendRuntime


def test_gateway_custom_spin_once_fn_invoked_without_global_executor():
    """Gateway with explicit pump never touches rclpy global executor."""
    calls = []
    gw = object.__new__(Ros2Gateway)
    gw._node = object()
    gw._spin_once_fn = lambda timeout_sec: calls.append(timeout_sec)
    gw._spin_once(0.05)
    gw._spin_once(0.02)
    assert calls == [0.05, 0.02]


def test_runtime_pump_once_uses_own_spin_hook_and_closed_guard():
    """Runtime pump_once delegates to its own spin hook and respects close()."""
    seen = []
    rt = object.__new__(RosBackendRuntime)
    rt._closed = False
    rt._node = object()
    rt._spin_once = lambda node, timeout_sec: seen.append((node, timeout_sec))
    rt.pump_once(0.12)
    assert seen == [(rt._node, 0.12)]
    rt._closed = True
    rt.pump_once(0.2)
    assert len(seen) == 1


def test_make_ros_backend_default_and_custom_gateway_factories():
    """Default factory receives runtime pump; custom factory keeps 3 kwargs."""
    calls = {}

    def fake_default_gw(node, *, tf_lookup_frame, joint_states_provider, spin_once_fn):
        calls['default'] = (node, spin_once_fn)
        return SimpleNamespace(name='default_gw')

    orig = rt_mod.make_ros2_gateway
    rt_mod.make_ros2_gateway = fake_default_gw
    try:
        fake_rt = SimpleNamespace(
            node=object(), tf_lookup_frame=lambda f: None,
            joint_states_provider=lambda: {}, pump_once=lambda ts: None,
            close=lambda: None)
        backend, out_rt = rt_mod.make_ros_backend(runtime=fake_rt)
        assert out_rt is fake_rt
        assert calls['default'][0] is fake_rt.node
        assert calls['default'][1] == fake_rt.pump_once
        assert backend._gateway is not None

        def custom_factory(node, *, tf_lookup_frame, joint_states_provider):
            assert node is fake_rt.node
            return SimpleNamespace(name='custom_gw')

        b2, _ = rt_mod.make_ros_backend(
            runtime=fake_rt, gateway_factory=custom_factory)
        assert b2._gateway.name == 'custom_gw'
    finally:
        rt_mod.make_ros2_gateway = orig
