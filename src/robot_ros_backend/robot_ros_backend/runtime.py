# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Live ROS graph owner (node, TF listener, joint_states) for ``RosRobotBackend`` (#190).

Keeps every ``rclpy`` / ``tf2_ros`` / ``sensor_msgs`` import lazy inside factory
helpers so unit tests inject fake nodes, buffers and callbacks with zero
``rclpy.init`` and zero DDS graph. Production use goes through
:func:`make_ros_backend`; ``robot_mcp`` ``--backend ros`` calls it lazily and
owns ``runtime.close()`` on exit.

Spin model: ``Ros2Gateway`` pumps the node via ``rclpy.spin_once(node, ...)``
inside action/service waits, and ``joint_states_provider`` / ``tf_lookup_frame``
pump non-blocking or bounded spins before reading telemetry. Callers must
serialize backend calls (``robot_mcp.SkillToolRouter`` already serializes all
backend calls on one lock, so single-threaded ``spin_once`` is never concurrent
with itself).
"""

from __future__ import annotations

import math
import time

from robot_ros_backend.client_core import RosRobotBackend
from robot_ros_backend.ros_gateway import make_ros2_gateway
from robot_skills import Side

__all__ = ['RosBackendRuntime', 'make_ros_backend']


def _default_spin_once(node, timeout_sec: float) -> None:
    from rclpy import spin_once
    spin_once(node, timeout_sec=float(timeout_sec))


def _make_default_tf_buffer():
    from tf2_ros import Buffer
    return Buffer()


def _make_default_tf_listener(tf_buffer, node):
    from tf2_ros import TransformListener
    # spin_thread=False: this runtime's spin_once calls pump /tf callbacks on
    # the same node instead of a second competing background spin thread.
    return TransformListener(tf_buffer, node, spin_thread=False)


def _make_default_joint_subscription(node, callback):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    # Sensor-data QoS (best-effort request) matches both best-effort and
    # reliable publishers under DDS offered-vs-requested compatibility.
    return node.create_subscription(
        JointState, '/joint_states', callback, qos_profile_sensor_data)


def _time_now_zero():
    from rclpy.time import Time
    return Time()


class RosBackendRuntime:
    """Own an ``rclpy`` node, TF buffer/listener and ``/joint_states`` cache."""

    def __init__(self, *, node=None, node_factory=None,
                 tf_buffer=None, tf_listener=None,
                 subscription_factory=None, spin_once_fn=None,
                 lookup_fn=None, monotonic=time.monotonic,
                 sleep_fn=time.sleep, world_frame: str = 'map',
                 node_name: str = 'robot_mcp_ros_backend',
                 tf_timeout_s: float = 5.0) -> None:
        """Create or adopt a node and attach TF and joint-state subscriptions."""
        if float(tf_timeout_s) <= 0.0:
            raise ValueError('tf_timeout_s must be positive')
        if not str(world_frame).strip():
            raise ValueError('world_frame must be non-blank')
        self._mono = monotonic
        self._sleep = sleep_fn
        self.world_frame = str(world_frame)
        self._tf_timeout_s = float(tf_timeout_s)
        self._closed = False
        self._owns_rclpy = False
        self._owns_node = node is None

        if node is None:
            import rclpy
            if not rclpy.ok():
                rclpy.init()
                self._owns_rclpy = True
            if node_factory is not None:
                node = node_factory()
            else:
                from rclpy.node import Node
                node = Node(node_name)
        self._node = node

        if spin_once_fn is not None:
            self._spin_once = spin_once_fn
        elif self._owns_node:
            self._spin_once = _default_spin_once
        else:
            # Adopted external node with no spin hook: caller pumps it.
            self._spin_once = lambda n, timeout_sec: None

        self._tf_buffer = (tf_buffer if tf_buffer is not None
                           else _make_default_tf_buffer())
        self._tf_listener = (tf_listener if tf_listener is not None
                             else _make_default_tf_listener(self._tf_buffer, node))
        self._lookup_fn = lookup_fn
        self._joint_positions: dict[str, float] = {}
        self._joint_efforts: dict[str, float] = {}
        sub_factory = (subscription_factory
                       or _make_default_joint_subscription)
        self._sub = sub_factory(self._node, self._on_joint_states)

    @property
    def node(self):
        """Return the underlying node object."""
        return self._node

    def _on_joint_states(self, msg) -> None:
        """Cache latest named joint positions from one ``JointState`` message."""
        names = getattr(msg, 'name', ()) or ()
        positions = getattr(msg, 'position', ()) or ()
        for name, pos in zip(names, positions):
            try:
                val = float(pos)
            except (TypeError, ValueError):
                continue
            if math.isfinite(val):
                self._joint_positions[str(name)] = val
        efforts = getattr(msg, 'effort', ()) or ()
        for name, eff in zip(names, efforts):
            try:
                ev = float(eff)
            except (TypeError, ValueError):
                continue
            if math.isfinite(ev):
                self._joint_efforts[str(name)] = ev

    def joint_states_provider(self) -> dict[str, float]:
        """Pump one non-blocking spin and return a copy of measured joints."""
        if not self._closed:
            self._spin_once(self._node, timeout_sec=0.0)
        return dict(self._joint_positions)

    def joint_efforts_provider(self) -> dict[str, float]:
        """Pump one non-blocking spin and return measured joint efforts N*m."""
        if not self._closed:
            self._spin_once(self._node, timeout_sec=0.0)
        return dict(self._joint_efforts)

    def pump_once(self, timeout_sec: float = 0.0) -> None:
        """Pump this runtime's node for ``timeout_sec`` with its spin hook.

        Used by ``Ros2Gateway`` so service/action waits spin the exact same
        executor/context as runtime's TF and joint subscriptions (never
        ``rclpy.spin_once``'s global default-context executor).
        """
        if not self._closed:
            self._spin_once(self._node, timeout_sec=float(timeout_sec))

    def _lookup_once(self, target_frame: str, source_frame: str):
        st = self._tf_buffer.lookup_transform(
            target_frame, source_frame, _time_now_zero())
        tr = st.transform.translation
        rot = st.transform.rotation
        return (float(tr.x), float(tr.y), float(tr.z),
                float(rot.x), float(rot.y), float(rot.z), float(rot.w))

    def tf_lookup_frame(self, frame_name: str) -> tuple[float, ...]:
        """Look up ``world_frame -> frame_name`` returning ``(x,y,z,qx,qy,qz,qw)``.

        Retries transient TF exceptions until ``tf_timeout_s`` (pumping the
        node between attempts), then raises ``RuntimeError`` rather than
        fabricating an identity or stale pose.
        """
        target_frame = str(frame_name).strip()
        if not target_frame:
            raise ValueError('frame_name must be non-blank')
        if self._closed:
            raise RuntimeError('RosBackendRuntime is closed')
        deadline = self._mono() + self._tf_timeout_s
        last_exc = None
        attempts = 0
        while True:
            attempts += 1
            try:
                if self._lookup_fn is not None:
                    out = self._lookup_fn(self.world_frame, target_frame)
                    out = tuple(float(v) for v in out)
                else:
                    out = self._lookup_once(self.world_frame, target_frame)
                if len(out) != 7 or not all(math.isfinite(v) for v in out):
                    raise ValueError(f'malformed transform tuple {out!r}')
                return out
            except Exception as exc:  # noqa: BLE001 - TF raises TransformException subclasses
                last_exc = exc
            now = self._mono()
            if now >= deadline or attempts >= 10000:
                break
            step = min(0.05, max(0.0, deadline - now))
            self._spin_once(self._node, timeout_sec=step)
            if self._mono() <= now:
                # Fake/non-blocking spin did not advance clock: advance sleep.
                self._sleep(min(0.01, max(0.0, deadline - self._mono())))
        raise RuntimeError(
            f'TF lookup {self.world_frame} -> {target_frame} failed: {last_exc}')

    def close(self) -> None:
        """Release subscription, TF listener and owned node/context once."""
        if self._closed:
            return
        self._closed = True
        if self._sub is not None and self._node is not None:
            destroy_sub = getattr(self._node, 'destroy_subscription', None)
            if callable(destroy_sub):
                try:
                    destroy_sub(self._sub)
                except Exception:  # noqa: BLE001 - teardown is best-effort
                    pass
        unregister = getattr(self._tf_listener, 'unregister', None)
        if callable(unregister):
            try:
                unregister()
            except Exception:  # noqa: BLE001
                pass
        if self._owns_node and self._node is not None:
            destroy_node = getattr(self._node, 'destroy_node', None)
            if callable(destroy_node):
                try:
                    destroy_node()
                except Exception:  # noqa: BLE001
                    pass
        if self._owns_rclpy:
            import rclpy
            if rclpy.ok():
                rclpy.shutdown()


def make_ros_backend(*, column_limits=(0.0, 1.2),
                     grasp_place_enabled: bool = True,
                     grasp_place_timeout_s: float = 480.0,
                     location_timeout_s: float = 240.0,
                     supported_sides=(Side.RIGHT,),
                     preferred_side: Side = Side.RIGHT,
                     runtime: RosBackendRuntime | None = None,
                     gateway_factory=None, enforce_safety: bool = True,
                     safety_gate=None, command_guard=None):
    """Build ``(RosRobotBackend, RosBackendRuntime)`` on a live ROS graph.

    ``grasp_place_enabled=True`` bridges ``Grasp``/``Place`` to the real-contact
    ``PickAndPlace`` action (still gated by ``SafetyLayer`` in ``robot_mcp``).
    If caller passes an existing ``runtime`` it retains ownership on error;
    otherwise this function closes a runtime it created if wiring fails.
    """
    own_runtime = runtime is None
    rt = runtime if runtime is not None else RosBackendRuntime()
    try:
        if gateway_factory is not None:
            # Injected factory keeps its legacy three-kwarg call signature.
            gw = gateway_factory(
                rt.node,
                tf_lookup_frame=rt.tf_lookup_frame,
                joint_states_provider=rt.joint_states_provider)
        else:
            gw = make_ros2_gateway(
                rt.node,
                tf_lookup_frame=rt.tf_lookup_frame,
                joint_states_provider=rt.joint_states_provider,
                spin_once_fn=rt.pump_once)
        # Command-boundary rate/force guard on direct controller commands (#189)
        # and shared SafetyLayer policy gate on the ROS execution path itself.
        from robot_safety.command_limits import CommandBoundaryGuard
        from robot_safety.limits import SafetyLimits
        from robot_ros_backend.safety_bridge import DynamicWorldSafetyGate

        limits = SafetyLimits.defaults()
        cmd_guard = (command_guard if command_guard is not None
                     else CommandBoundaryGuard(limits.motion))
        cfg_fn = getattr(gw, 'configure_command_safety', None)
        if callable(cfg_fn):
            cfg_fn(
                command_guard=cmd_guard,
                effort_provider=getattr(rt, 'joint_efforts_provider', None))
        if safety_gate is not None:
            gate = safety_gate
        elif enforce_safety and callable(getattr(gw, 'get_world_summary', None)):
            gate = DynamicWorldSafetyGate(gw, limits=limits)
        elif enforce_safety:
            from robot_safety.layer import SafetyLayer
            gate = SafetyLayer(limits=limits)
        else:
            gate = None
        backend = RosRobotBackend(
            gw,
            supported_sides=tuple(supported_sides),
            preferred_side=preferred_side,
            column_limits=(float(column_limits[0]), float(column_limits[1])),
            grasp_place_timeout_s=float(grasp_place_timeout_s),
            location_timeout_s=float(location_timeout_s),
            grasp_place_enabled=bool(grasp_place_enabled),
            safety_gate=gate)
        return backend, rt
    except Exception:
        if own_runtime:
            rt.close()
        raise
