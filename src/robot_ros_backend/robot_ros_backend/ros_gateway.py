# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Concrete gateway seam implementation for ``RosRobotBackend`` on a ROS node.

Bridges ``client_core.RosRobotBackend`` to real ROS 2 interfaces using injected
factories so every conversion, command payload, timeout and cancel rule is
unit-testable with fakes (zero ``rclpy.init``, zero DDS graph, zero real sleeps):

Interfaces used by default:
- ``NavigateToLocation`` action on ``/navigate_to_location`` (semantic_nav)
- ``CartesianGoal`` service on ``/cartesian_goal/cartesian_goal``
- ``PickAndPlace`` action on ``/pick_and_place`` (opt-in via core flag)
- ``GetWorld`` service on ``/world_query/get_world`` (D35 read-only world store)
- ``Float64MultiArray`` commands on ``/arm_gripper_position_controller/commands``
  whose joint order in ``controllers.yaml`` is exactly
  ``[column_lift, left_gripper, right_gripper]`` on a non-latched group
  controller -> every publish writes all three, holding the two untouched
  joints at their **measured** ``/joint_states`` positions and repeating the
  publish (like ``grasp_sequence.set_jaw``) so a dropped sample cannot drop a
  jaw or move the column.
- ``Twist`` zero command on ``/cmd_vel`` for ``safe_hold_reset`` (stop base
  motion immediately; never command seed joint positions).

``action_client_factory(action_type, name)``, ``client_factory(srv_type, name)``
and ``publisher_factory(msg_type, topic)`` default to real ``rclpy`` objects
via :func:`make_ros2_gateway`; unit tests pass pure fakes.
"""

from __future__ import annotations

import json
import math
import time

from geometry_msgs.msg import Pose as RosPose
from geometry_msgs.msg import Twist
from robot_moveit_ros_interfaces.action import PickAndPlace
from robot_moveit_ros_interfaces.srv import CartesianGoal
from robot_nav_interfaces.action import NavigateToLocation
from robot_ros_backend.client_core import _pose_from_xyz_quat
from robot_safety.command_limits import JAW_EFFORT_LEVER_M
from robot_skills import Point, Pose, Quaternion
from robot_world import WorldDocument
from robot_world_ros_interfaces.srv import GetWorld
from std_msgs.msg import Float64MultiArray

__all__ = [
    'Ros2Gateway',
    'make_ros2_gateway',
    'to_ros_pose',
    'STATUS_SUCCEEDED',
]

STATUS_SUCCEEDED = 4

#: Exact joint order of arm_gripper_position_controller in controllers.yaml.
GRIPPER_GROUP_JOINTS = ('column_lift', 'left_gripper', 'right_gripper')

#: Measured jaw angle at or below which an open command is verified (rad).
#: Open target is -1.5 rad; -1.2 matches placement acceptance ('need <= -1.20').
JAW_OPEN_VERIFIED_RAD = -1.2


def to_ros_pose(pose) -> RosPose:
    """Convert ``robot_skills.Pose`` (or 7-tuple) to ``geometry_msgs/Pose``."""
    p = _pose_from_xyz_quat(pose)
    msg = RosPose()
    msg.position.x = float(p.position.x)
    msg.position.y = float(p.position.y)
    msg.position.z = float(p.position.z)
    msg.orientation.x = float(p.orientation.x)
    msg.orientation.y = float(p.orientation.y)
    msg.orientation.z = float(p.orientation.z)
    msg.orientation.w = float(p.orientation.w)
    return msg


class Ros2Gateway:
    """Implement the ``RosRobotBackend`` gateway seam on injected ROS clients."""

    def __init__(self, node, *,
                 joint_states_provider,
                 tf_lookup_frame,
                 action_client_factory,
                 client_factory,
                 publisher_factory,
                 sleep_fn=time.sleep,
                 monotonic=time.monotonic,
                 navigate_action: str = '/navigate_to_location',
                 cartesian_service: str = '/cartesian_goal/cartesian_goal',
                 pick_place_action: str = '/pick_and_place',
                 world_service: str = '/world_query/get_world',
                 gripper_command_topic: str = '/arm_gripper_position_controller/commands',
                 cmd_vel_topic: str = '/cmd_vel',
                 server_wait_s: float = 10.0,
                 jaw_open_threshold_rad: float = -0.8,
                 spin_once_fn=None,
                 command_guard=None, effort_provider=None, estop_provider=None) -> None:
        """Create cached service/action clients and command publishers."""
        self._node = node
        self._joints = joint_states_provider
        self._tf = tf_lookup_frame
        self._sleep = sleep_fn
        self._mono = monotonic
        self._server_wait_s = float(server_wait_s)
        self._spin_once_fn = spin_once_fn
        if not math.isfinite(float(jaw_open_threshold_rad)):
            raise ValueError('jaw_open_threshold_rad must be finite')
        self._jaw_open_threshold_rad = float(jaw_open_threshold_rad)

        self._nav_client = action_client_factory(NavigateToLocation, navigate_action)
        self._cart_client = client_factory(CartesianGoal, cartesian_service)
        self._pp_client = action_client_factory(PickAndPlace, pick_place_action)
        self._world_client = client_factory(GetWorld, world_service)
        self._grip_pub = publisher_factory(Float64MultiArray, gripper_command_topic)
        self._vel_pub = publisher_factory(Twist, cmd_vel_topic)
        self._command_guard = command_guard
        self._effort_provider = effort_provider
        self._estop_provider = estop_provider
        self._world_location_poses = {}

    def configure_command_safety(self, command_guard=None,
                                 effort_provider=None, estop_provider=None) -> None:
        """Attach command-boundary rate/force guard and effort/estop hooks."""
        self._command_guard = command_guard
        self._effort_provider = effort_provider
        self._estop_provider = estop_provider

    def location_poses(self) -> dict:
        """Return cached name -> Pose map from latest ``GetWorld`` summary."""
        return dict(self._world_location_poses)

    def _wait_future(self, future, timeout_s: float) -> bool:
        """Spin node briefly until ``future.done()`` or ``timeout_s`` elapses."""
        deadline = self._mono() + float(timeout_s)
        while not future.done() and self._mono() < deadline:
            remaining = max(0.0, deadline - self._mono())
            self._spin_for(min(0.05, remaining))
        return bool(future.done())

    def _spin_for(self, seconds: float) -> None:
        """Pump executor for ``seconds`` without blocking beyond deadline."""
        end = self._mono() + max(0.0, seconds)
        spun = False
        while self._mono() < end:
            spun = True
            self._spin_once(min(0.02, max(0.001, end - self._mono())))
        if not spun and self._sleep is not None:
            self._sleep(0.0)

    def _spin_once(self, timeout_sec: float) -> None:
        if self._spin_once_fn is not None:
            self._spin_once_fn(timeout_sec)
            return
        from rclpy import spin_once
        spin_once(self._node, timeout_sec=timeout_sec)

    def _call_service(self, client, request, timeout_s: float, label: str):
        """Call service with bounded server wait and future timeout."""
        if not client.service_is_ready():
            if not client.wait_for_service(
                    timeout_sec=min(self._server_wait_s, float(timeout_s))):
                return None, f'{label} service not available within wait budget'
        fut = client.call_async(request)
        if not self._wait_future(fut, timeout_s):
            fut.cancel()
            return None, f'{label} service timed out after {timeout_s:.1f}s'
        resp = fut.result()
        if resp is None:
            return None, f'{label} service returned no response'
        return resp, ''

    def _call_action(self, client, goal_msg, timeout_s: float, label: str):
        """Send action goal and return ``(ok, reason)`` cancelling on timeout."""
        if not client.wait_for_server(
                timeout_sec=min(self._server_wait_s, float(timeout_s))):
            return False, f'{label} action server not available'
        send_fut = client.send_goal_async(goal_msg)
        if not self._wait_future(send_fut, timeout_s):
            return False, f'{label} goal send timed out'
        gh = send_fut.result()
        if gh is None or not gh.accepted:
            return False, f'{label} goal rejected by server'
        res_fut = gh.get_result_async()
        if not self._wait_future(res_fut, timeout_s):
            gh.cancel_goal_async()
            return False, f'{label} timed out after {timeout_s:.1f}s; goal cancel sent'
        wrapped = res_fut.result()
        res = wrapped.result
        status = int(wrapped.status)
        if status == STATUS_SUCCEEDED and getattr(res, 'success', True):
            return True, str(getattr(res, 'message', '') or f'{label} succeeded')
        err = getattr(res, 'error', '') or getattr(res, 'message', '')
        return False, (f'{label} failed (status {status}): {err}'.strip())

    # -- Gateway seam for client_core.RosRobotBackend ------------------------

    def read_state(self) -> dict:
        """Return base pose, column/jaw measured positions and gripper poses."""
        joints = dict(self._joints())
        base_pose = self._tf('base_link')
        left_pose = self._tf('left_wrist_roll_link')
        right_pose = self._tf('right_wrist_roll_link')
        jaws = {
            'left': float(joints.get('left_gripper', 0.0)),
            'right': float(joints.get('right_gripper', 0.0)),
        }
        state = {
            'base_pose': base_pose,
            'column_height': float(joints.get('column_lift', 0.0)),
            'jaws': jaws,
            'gripper_poses': {'left': left_pose, 'right': right_pose},
        }
        if self._estop_provider is not None:
            state['estop_engaged'] = bool(self._estop_provider())
        if self._effort_provider is not None:
            efforts = dict(self._effort_provider() or {})
            lever = (self._command_guard.jaw_lever_m
                     if self._command_guard is not None else JAW_EFFORT_LEVER_M)
            lf, rf = efforts.get('left_gripper'), efforts.get('right_gripper')
            if (lf is not None and rf is not None
                    and math.isfinite(float(lf)) and math.isfinite(float(rf))):
                state['gripper_forces'] = {
                    'left': abs(float(lf)) / lever,
                    'right': abs(float(rf)) / lever,
                }
        return state

    def get_world_summary(self) -> tuple[list[dict], list[str]]:
        """Read world store via ``GetWorld`` (never file edits)."""
        resp, err = self._call_service(
            self._world_client, GetWorld.Request(), self._server_wait_s, 'get_world')
        if resp is None:
            raise RuntimeError(err)
        doc = WorldDocument.from_dict(json.loads(resp.world_json))
        objs = [
            {
                'object_id': o.object_id,
                'label': o.label,
                'pose': o.pose,
                'graspable': bool(getattr(o, 'graspable', True)),
            }
            for o in doc.objects
        ]
        poses_cache = {}
        for name, pose in doc.locations.items():
            p, q = pose.position, pose.orientation
            poses_cache[str(name)] = Pose(
                position=Point(float(p.x), float(p.y), float(p.z)),
                orientation=Quaternion(
                    float(q.x), float(q.y), float(q.z), float(q.w)))
        self._world_location_poses = poses_cache
        return objs, sorted(doc.locations.keys())

    def navigate_to_location(self, location: str, timeout_s: float):
        """Send ``NavigateToLocation`` semantic action goal."""
        goal = NavigateToLocation.Goal()
        goal.location = str(location)
        return self._call_action(
            self._nav_client, goal, timeout_s, f'navigate_to_location({location!r})')

    def cartesian_goal(self, side_value: str, pose, timeout_s: float):
        """Call ``CartesianGoal`` service with explicit world ``pose`` and ``arm``."""
        req = CartesianGoal.Request()
        req.object_id = ''
        req.use_target_pose = True
        req.target_pose = to_ros_pose(pose)
        req.arm = str(side_value)
        resp, err = self._call_service(
            self._cart_client, req, timeout_s, 'cartesian_goal')
        if resp is None:
            return False, err
        return bool(resp.success), str(resp.message or '')

    def pick_and_place(self, *, object_id, pose, side_value, timeout_s,
                       target_location=''):
        """Send ``PickAndPlace`` action goal (explicit pose or named target_location)."""
        goal = PickAndPlace.Goal()
        goal.object_id = str(object_id or '')
        goal.use_target_pose = pose is not None
        goal.target_pose = to_ros_pose(pose) if pose is not None else RosPose()
        goal.target_location = str(target_location or '') if pose is None else ''
        goal.arm = str(side_value)
        return self._call_action(
            self._pp_client, goal, timeout_s, 'pick_and_place')

    def _measured_column_and_jaws(self) -> tuple[float, float, float]:
        joints = dict(self._joints())
        for key in ('column_lift', 'left_gripper', 'right_gripper'):
            if key not in joints or not math.isfinite(float(joints[key])):
                raise RuntimeError(f'missing measured joint {key!r} for hold command')
        return (float(joints['column_lift']), float(joints['left_gripper']),
                float(joints['right_gripper']))

    def _publish_grip_group(self, col: float, left: float, right: float) -> None:
        """Publish `[column_lift, left, right]` three times (non-latched ctrl)."""
        msg = Float64MultiArray()
        msg.data = [float(col), float(left), float(right)]
        for _ in range(3):
            self._grip_pub.publish(msg)

    def set_gripper(self, side_value: str, open_bool: bool, timeout_s: float):
        """Command gripper and poll ``/joint_states`` until verified or timeout.

        Holds ``column_lift`` and the other jaw at their initial measured
        positions on every publish (constant command triple, never ratcheting
        setpoints to sagging telemetry) and repeats the non-latched publish
        each poll step. Reports ``ok=True`` only when the measured jaw angle
        satisfies the matching ``client_core`` state rule:
        - open: ``jaw <= -1.2`` rad (strictly open, also inside open state);
        - closed: ``jaw > jaw_open_threshold_rad`` (default ``-0.8`` rad, the
          exact threshold ``client_core`` uses to classify ``GripperState``).

        Never returns success from a fixed sleep alone. When ``command_guard``
        is attached (#189), jaw position commands are rate-limited at the
        controller topic boundary and closing stops + backs off if estimated
        gripper force exceeds ``max_gripper_force``.
        """
        if side_value not in ('left', 'right'):
            return False, f'unknown gripper side {side_value!r}'
        if self._command_guard is None:
            return self._set_gripper_legacy(side_value, open_bool, timeout_s)
        guard = self._command_guard
        col, left_j, right_j = self._measured_column_and_jaws()
        target = -1.5 if open_bool else 0.0
        jkey = 'left_gripper' if side_value == 'left' else 'right_gripper'
        prev_cmd = left_j if side_value == 'left' else right_j
        dt = 0.05
        cmd_j = guard.step_jaw_position(prev_cmd, target, dt)
        deadline = self._mono() + max(0.0, float(timeout_s))
        last_jaw = None
        while True:
            if not open_bool and self._effort_provider is not None:
                efforts = dict(self._effort_provider() or {})
                eff = efforts.get(jkey)
                if eff is not None and math.isfinite(float(eff)):
                    eff_f = float(eff)
                    if guard.gripper_over_force(eff_f):
                        joints_now = dict(self._joints())
                        cur_j = float(joints_now.get(jkey, prev_cmd))
                        # Back off slightly toward open (-angle) to unload contact.
                        relief_j = max(-1.5, min(0.0, cur_j - 0.05))
                        if side_value == 'left':
                            self._publish_grip_group(col, relief_j, right_j)
                        else:
                            self._publish_grip_group(col, left_j, relief_j)
                        est_n = guard.estimate_jaw_force_n(eff_f)
                        return False, (
                            f'{side_value} gripper over-force on command path: '
                            f'est force {est_n:.2f} N exceeds max_force '
                            f'{guard.max_gripper_force:.1f} N (backed off)')
            if side_value == 'left':
                cmd = (col, cmd_j, right_j)
            else:
                cmd = (col, left_j, cmd_j)
            self._publish_grip_group(cmd[0], cmd[1], cmd[2])
            joints = dict(self._joints())
            jaw = joints.get(jkey)
            if jaw is not None and math.isfinite(float(jaw)):
                last_jaw = float(jaw)
                reached = (last_jaw <= JAW_OPEN_VERIFIED_RAD if open_bool
                           else last_jaw > self._jaw_open_threshold_rad)
                if reached:
                    return True, (
                        f'{side_value} gripper verified '
                        f'{"open" if open_bool else "closed"} at {last_jaw:.4f} rad')
            remaining = deadline - self._mono()
            if remaining <= 0.0:
                break
            t_spin_start = self._mono()
            self._spin_for(min(0.1, remaining))
            elapsed = max(1e-3, self._mono() - t_spin_start)
            prev_cmd = cmd_j
            cmd_j = guard.step_jaw_position(prev_cmd, target, elapsed)

        seen = f'{last_jaw:.4f}' if last_jaw is not None else 'unavailable'
        return False, (
            f'{side_value} gripper not verified '
            f'{"open" if open_bool else "closed"} within {float(timeout_s):.2f}s '
            f'(measured {jkey}={seen} rad)')

    def _set_gripper_legacy(self, side_value: str, open_bool: bool, timeout_s: float):
        """Run legacy gripper loop when command_guard is not attached."""
        col, left_j, right_j = self._measured_column_and_jaws()
        target = -1.5 if open_bool else 0.0
        jkey = 'left_gripper' if side_value == 'left' else 'right_gripper'
        if side_value == 'left':
            cmd = (col, target, right_j)
        else:
            cmd = (col, left_j, target)

        deadline = self._mono() + max(0.0, float(timeout_s))
        last_jaw = None
        while True:
            self._publish_grip_group(cmd[0], cmd[1], cmd[2])
            joints = dict(self._joints())
            jaw = joints.get(jkey)
            if jaw is not None and math.isfinite(float(jaw)):
                last_jaw = float(jaw)
                reached = (last_jaw <= JAW_OPEN_VERIFIED_RAD if open_bool
                           else last_jaw > self._jaw_open_threshold_rad)
                if reached:
                    return True, (
                        f'{side_value} gripper verified '
                        f'{"open" if open_bool else "closed"} at {last_jaw:.4f} rad')
            remaining = deadline - self._mono()
            if remaining <= 0.0:
                break
            self._spin_for(min(0.1, remaining))

        seen = f'{last_jaw:.4f}' if last_jaw is not None else 'unavailable'
        return False, (
            f'{side_value} gripper not verified '
            f'{"open" if open_bool else "closed"} within {float(timeout_s):.2f}s '
            f'(measured {jkey}={seen} rad)')

    def extend_column(self, height_m: float, timeout_s: float):
        """Command `column_lift` position and poll `/joint_states` until reached.

        Holds both grippers at their measured positions on every command; never
        reports success without measured column height reaching within 15 mm.
        When ``command_guard`` is attached (#189) every published column step is
        rate-limited to the ``limits.yaml`` column velocity cap.
        """
        target_h = float(height_m)
        tol = 0.015
        if self._command_guard is None:
            col, left_j, right_j = self._measured_column_and_jaws()
            self._publish_grip_group(target_h, left_j, right_j)
            deadline = self._mono() + float(timeout_s)
            while self._mono() < deadline:
                self._spin_for(min(0.1, max(0.0, deadline - self._mono())))
                now_col, _l, _r = self._measured_column_and_jaws()
                if abs(now_col - target_h) <= tol:
                    return True, f'column height reached {now_col:.4f} m'
            now_col, _l, _r = self._measured_column_and_jaws()
            return False, f'column timed out at {now_col:.4f} m (target {target_h:.4f} m)'

        guard = self._command_guard
        col, left_j, right_j = self._measured_column_and_jaws()
        cmd_h = guard.step_column_position(col, target_h, 0.05)
        self._publish_grip_group(cmd_h, left_j, right_j)
        deadline = self._mono() + float(timeout_s)
        while self._mono() < deadline:
            t0 = self._mono()
            self._spin_for(min(0.1, max(0.0, deadline - self._mono())))
            now_col, _l, _r = self._measured_column_and_jaws()
            if abs(now_col - target_h) <= tol:
                return True, f'column height reached {now_col:.4f} m'
            dt = max(1e-3, self._mono() - t0)
            cmd_h = guard.step_column_position(cmd_h, target_h, dt)
            self._publish_grip_group(cmd_h, left_j, right_j)
        now_col, _l, _r = self._measured_column_and_jaws()
        return False, f'column timed out at {now_col:.4f} m (target {target_h:.4f} m)'

    def safe_hold_reset(self):
        """Stop base motion with zero ``cmd_vel`` and hold measured jaws/column."""
        col, left_j, right_j = self._measured_column_and_jaws()
        self._vel_pub.publish(Twist())
        self._publish_grip_group(col, left_j, right_j)
        return True, 'safe hold: zero cmd_vel and measured column/jaw hold published'


def make_ros2_gateway(
        node, *, tf_lookup_frame, joint_states_provider, spin_once_fn=None) -> Ros2Gateway:
    """Build a production ``Ros2Gateway`` using real ``rclpy`` client classes.

    ``tf_lookup_frame(target_frame) -> (x, y, z, qx, qy, qz, qw)`` and
    ``joint_states_provider() -> dict`` are supplied by the caller's node
    wrapper (which owns the ``TransformListener`` and ``/joint_states``
    subscription); action/service clients and publishers are constructed via
    ``rclpy.action.ActionClient`` and ``node.create_client``/``create_publisher``.
    """
    from rclpy.action import ActionClient

    def _action_factory(action_type, name):
        return ActionClient(node, action_type, name)

    def _client_factory(srv_type, name):
        return node.create_client(srv_type, name)

    def _pub_factory(msg_type, topic):
        return node.create_publisher(msg_type, topic, 10)

    return Ros2Gateway(
        node,
        joint_states_provider=joint_states_provider,
        tf_lookup_frame=tf_lookup_frame,
        action_client_factory=_action_factory,
        client_factory=_client_factory,
        publisher_factory=_pub_factory,
        spin_once_fn=spin_once_fn,
    )
