# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Full-tier `NavigateToLocation` convergence on non-ground-truth localization (#195).

Launches `robot_bringup/mujoco.launch.py` with `localization:=wheel_odom_ekf` and
`nav:=true` (`wheel_odom` (publish_tf=false, `/wheel_odom`) fused by `robot_localization`
`ekf_node` (`vx`,`vy`,`vyaw`) — never reading ground-truth body pose;
``ground_truth_odom` absent and EKF proven sole `/odom` publisher).

Drives the public `/navigate_to_location` action to `nav_hall` and checks:
1. action `success` and world store `start_location == 'nav_hall'` (semantic contract);
2. localization belief (`/odom` pose, and `map -> base_link` TF within tolerance
   of it) vs **verifier-only** ground truth (`GetBodyState('base_link')` read
   solely by this test — never published to the robot) stays within the explicit
   pre-registered wheel-slip uncertainty budget below;
3. ground-truth base physically translated toward nav_hall (never passing on a
   stalled base whose wheels merely spun).

Budgets are explicit constants (never silently loosened). Run with
`pixi run test-nightly` (`nightly.yml` full tier); deselected on fast `test.yml`.
"""

import math
import os
import signal
import subprocess
import threading
import time

import pytest
from robot_nav_interfaces.action import NavigateToLocation
from robot_world import WorldDocument
from robot_world.storage import default_seed_document, document_text
from robot_world_ros_interfaces.srv import GetWorld

pytestmark = pytest.mark.nightly

#: Domain band 176..189 — disjoint from 77, 112-131, 140-175, 190-205 and
#: 210-225 and < 232 FastDDS limit.
DOMAIN_BASE = 176
DOMAIN_SPAN = 14

#: Wall-clock budgets for sim bring-up and one navigate_to_location goal.
STACK_READY_TIMEOUT_S = 420.0
NAV_WALL_TIMEOUT_S = 300.0

#: Explicit pre-registered EKF wheel-velocity fusion uncertainty budget over
#: ~2 m named-location drive under MuJoCo roller slip (to be tightened — never
#: loosened — from measured CI full-tier values on follow-up slices, and input
#: to whether BOM E3 IMU / E4 LiDAR fusion is required before purchase).
MAX_LOCALIZATION_XY_ERROR_M = 0.60
MAX_LOCALIZATION_YAW_ERROR_RAD = math.radians(35.0)

#: Ground-truth minimum physical forward displacement toward nav_hall (m):
#: proves the base itself drove, not merely wheel encoders believing so.
MIN_GROUND_TRUTH_DX_M = 0.80

#: `/odom` topic pose vs TF `map -> base_link` consistency bound (map == odom here).
MAX_TOPIC_TF_DIFF_M = 0.10

STATUS_SUCCEEDED = 4

#: Open-corridor named location added to the test world copy (same safe spot
#: used by the MCP ROS acceptance test). At (1.2, 0.0) there are no overhead
#: support slabs; driving to default 'kitchen' (2.0, 0.0) lets semantic_nav's
#: goal neighbourhood (|y| up to ~0.3) bring the base/mast near the derived
#: floating slab under mug_1 (y[0.36,0.60], z[1.0,1.1]), which physically
#: deflects the base ~45 deg (measured main nightly 52674966651: zero
#: /joint_states gaps, zero re-anchors, ground-truth yaw jumped 4.2 -> 47 deg
#: while odom yaw stayed ~0.4 deg). Acceptance budgets below are unchanged.
TARGET_LOCATION = 'nav_hall'
TARGET_POSITION = (1.2, 0.0)


def _test_world_text():
    """Return the seed world text plus open-corridor ``nav_hall`` location."""
    doc = default_seed_document().to_dict()
    nx, ny = TARGET_POSITION
    doc['locations'][TARGET_LOCATION] = {
        'position': {'x': nx, 'y': ny, 'z': 0.0},
        'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
    }
    return document_text(WorldDocument.from_dict(doc))


def _yaw_from_quat(q) -> float:
    siny = 2.0 * (float(q.w) * float(q.z) + float(q.x) * float(q.y))
    cosy = 1.0 - 2.0 * (float(q.y) * float(q.y) + float(q.z) * float(q.z))
    return math.atan2(siny, cosy)


def _wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _terminate_group(proc, group):
    if proc is None:
        return
    try:
        os.killpg(group, signal.SIGTERM)
    except (ProcessLookupError, PermissionError):
        pass
    try:
        proc.wait(timeout=20)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(group, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            pass
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        try:
            os.killpg(group, 0)
        except ProcessLookupError:
            break
        time.sleep(0.2)


class _WheelEkfStack:
    """Launched `wheel_odom_ekf` sim + Nav2 stack with isolated rclpy probe."""

    def __init__(self):
        self.domain_id = str(DOMAIN_BASE + (os.getpid() % DOMAIN_SPAN))
        self.world_path = os.path.join(
            os.path.expanduser('~'), '.ros',
            f'wheel_odom_ekf_nav_seed_{self.domain_id}_{os.getpid()}.json')
        self.proc = None
        self.group = None
        self.output = []
        self.ctx = None
        self.node = None
        self.executor = None
        self.odom_latest = None
        self.joint_msgs = 0
        self.odom_count = 0
        self.odom_max_gap = 0.0
        self.odom_last_stamp = None
        self.odom_gaps_over_half_s = []
        self.joint_max_gap = 0.0
        self.joint_last_stamp = None
        self.joint_gaps_over_half_s = []

    def logs(self):
        return ''.join(self.output[-1200:])

    def all_logs(self):
        return ''.join(self.output)

    def reanchor_lines(self):
        return [ln.strip()[-180:] for ln in self.output
                if 're-anchor' in ln]

    def __enter__(self):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from sensor_msgs.msg import JointState

        os.makedirs(os.path.join(os.path.expanduser('~'), '.ros'), exist_ok=True)
        with open(self.world_path, 'w', encoding='utf-8') as handle:
            handle.write(_test_world_text())

        env = dict(os.environ, ROS_DOMAIN_ID=self.domain_id,
                   PYTHONUNBUFFERED='1', FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
        self.proc = subprocess.Popen(
            [os.environ.get('ROS2_BIN', 'ros2'), 'launch', 'robot_bringup',
             'mujoco.launch.py', 'use_sim_time:=true', 'nav:=true',
             'localization:=wheel_odom_ekf',
             f'world_state_path:={self.world_path}'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            bufsize=1, env=env, start_new_session=True)
        self.group = os.getpgid(self.proc.pid)

        def _drain():
            for line in iter(self.proc.stdout.readline, ''):
                self.output.append(line)

        threading.Thread(target=_drain, daemon=True).start()

        os.environ['ROS_DOMAIN_ID'] = self.domain_id
        self.ctx = Context()
        rclpy.init(context=self.ctx)
        self.node = Node('wheel_odom_ekf_nav_probe', context=self.ctx)
        self.executor = SingleThreadedExecutor(context=self.ctx)
        self.executor.add_node(self.node)

        def _on_odom(msg):
            p = msg.pose.pose.position
            yaw = _yaw_from_quat(msg.pose.pose.orientation)
            stamp_s = (float(msg.header.stamp.sec)
                       + float(msg.header.stamp.nanosec) * 1e-9)
            self.odom_count += 1
            if self.odom_last_stamp is not None:
                gap = stamp_s - self.odom_last_stamp
                if gap > self.odom_max_gap:
                    self.odom_max_gap = gap
                if gap > 0.5:
                    self.odom_gaps_over_half_s.append(round(gap, 2))
            self.odom_last_stamp = stamp_s
            self.odom_latest = (float(p.x), float(p.y), yaw, stamp_s)

        self.node.create_subscription(Odometry, '/odom', _on_odom, 20)
        self.node.create_subscription(
            JointState, '/joint_states', self._count_joint, 50)

        from mujoco_ros2_control.srv import GetBodyState
        from tf2_ros import Buffer, TransformListener
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(
            self._tf_buffer, self.node, spin_thread=False)
        self._body_client = self.node.create_client(
            GetBodyState, '/mujoco_get_body_state')
        self._world_client = self.node.create_client(GetWorld, '/world_query/get_world')
        return self

    def _count_joint(self, msg):
        stamp_s = (float(msg.header.stamp.sec)
                   + float(msg.header.stamp.nanosec) * 1e-9)
        self.joint_msgs += 1
        if self.joint_last_stamp is not None and stamp_s > 0.0:
            gap = stamp_s - self.joint_last_stamp
            if gap > self.joint_max_gap:
                self.joint_max_gap = gap
            if gap > 0.5:
                self.joint_gaps_over_half_s.append(round(gap, 2))
        if stamp_s > 0.0:
            self.joint_last_stamp = stamp_s

    def __exit__(self, *exc):
        try:
            if self.executor is not None:
                self.executor.shutdown()
            if self.node is not None:
                self.node.destroy_node()
            if self.ctx is not None:
                self.ctx.try_shutdown()
        finally:
            _terminate_group(self.proc, self.group)
            if self.world_path and os.path.exists(self.world_path):
                try:
                    os.unlink(self.world_path)
                except OSError:
                    pass

    def spin_for(self, seconds):
        deadline = time.monotonic() + max(0.0, float(seconds))
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
            if self.proc.poll() is not None:
                raise AssertionError(
                    f'launch exited early rc={self.proc.returncode}:\n{self.logs()}')

    def wait_until(self, predicate, what, timeout_s):
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline:
            self.spin_for(0.2)
            if predicate():
                return
        raise AssertionError(f'timed out waiting for {what}:\n{self.logs()}')

    def lifecycle_is_active(self, node_name):
        from lifecycle_msgs.msg import State
        from lifecycle_msgs.srv import GetState
        client = self.node.create_client(GetState, f'/{node_name}/get_state')
        try:
            if not client.service_is_ready():
                return False
            fut = client.call_async(GetState.Request())
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and not fut.done():
                self.executor.spin_once(timeout_sec=0.05)
            if not fut.done() or fut.result() is None:
                return False
            return (fut.result().current_state.id
                    == State.PRIMARY_STATE_ACTIVE)
        finally:
            self.node.destroy_client(client)

    def base_velocity_controller_active(self):
        from controller_manager_msgs.srv import ListControllers
        client = self.node.create_client(
            ListControllers, '/controller_manager/list_controllers')
        try:
            if not client.service_is_ready():
                return False
            fut = client.call_async(ListControllers.Request())
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and not fut.done():
                self.executor.spin_once(timeout_sec=0.05)
            if not fut.done() or fut.result() is None:
                return False
            return any(
                c.name == 'base_velocity_controller' and c.state == 'active'
                for c in fut.result().controller)
        finally:
            self.node.destroy_client(client)

    def read_world(self):
        from robot_world import WorldDocument
        import json
        fut = self._world_client.call_async(GetWorld.Request())
        self.wait_until(lambda: fut.done(), 'GetWorld response', 30.0)
        resp = fut.result()
        assert resp is not None
        return WorldDocument.from_dict(json.loads(resp.world_json))

    def body_xy_yaw(self, body_name):
        from mujoco_ros2_control.srv import GetBodyState
        req = GetBodyState.Request()
        req.body_name = body_name
        fut = self._body_client.call_async(req)
        self.wait_until(lambda: fut.done(), f'GetBodyState({body_name}) response', 15.0)
        resp = fut.result()
        assert resp is not None and resp.success, f'GetBodyState({body_name}) failed: {resp}'
        p = resp.pose.position
        return (float(p.x), float(p.y), _yaw_from_quat(resp.pose.orientation))


def test_navigate_to_location_under_wheel_odom_ekf_non_ground_truth():
    with _WheelEkfStack() as h:
        from rclpy.action import ActionClient
        from rclpy.time import Time

        h.wait_until(h._world_client.service_is_ready, 'GetWorld service', 60.0)
        doc0 = h.read_world()
        assert TARGET_LOCATION in doc0.locations
        tx = float(doc0.locations[TARGET_LOCATION].position.x)
        ty = float(doc0.locations[TARGET_LOCATION].position.y)

        h.wait_until(lambda: h.odom_latest is not None and h.joint_msgs >= 5,
                     'EKF-filtered /odom stream and /joint_states', 60.0)

        # Prove non-ground-truth localization graph: ground_truth_odom NOT present.
        node_names = set()
        for item in h.node.get_node_names_and_namespaces():
            node_names.add(item if isinstance(item, str) else item[0])
        assert 'ground_truth_odom' not in node_names, (
            f'ground_truth_odom must not run in wheel_odom_ekf: {sorted(node_names)}')
        assert 'wheel_odom' in node_names, (
            f'wheel_odom feed node not in graph: {sorted(node_names)}')
        assert 'ekf_filter_node' in node_names, (
            f'ekf_filter_node not in graph: {sorted(node_names)}')
        # Single TF/topic authority: EKF is sole /odom publisher and sole
        # map->base_link chain broadcaster of odom->base_link (wheel_odom TF off).
        h.wait_until(
            lambda: (h.node.count_publishers('/odom') == 1
                     and h.node.count_publishers('/wheel_odom') == 1),
            'sole EKF /odom publisher and sole raw /wheel_odom publisher', 60.0)

        # Verify live TF odom -> base_link and map -> base_link come up.
        def _tf_ready():
            try:
                return (h._tf_buffer.can_transform('odom', 'base_link', Time())
                        and h._tf_buffer.can_transform('map', 'base_link', Time()))
            except Exception:  # noqa: BLE001 - TF not ready yet
                return False

        h.wait_until(_tf_ready, 'TF odom->base_link and map->base_link', 60.0)

        # Wait for Nav2 lifecycle ACTIVE and base velocity controller active
        # (mirrors test_pr3_navigate.py's proven ladder). semantic_nav's own
        # action server is created in __init__ long before Nav2 finishes
        # activation; bt_navigator action server is also advertised before
        # lifecycle ACTIVE, so checking server_is_ready alone races activation
        # and gets 'Nav2 rejected the navigation goal' (measured run 52432409937).
        for nav_node in ('planner_server', 'controller_server', 'bt_navigator'):
            h.wait_until(
                lambda n=nav_node: h.lifecycle_is_active(n),
                f'{nav_node} lifecycle PRIMARY_STATE_ACTIVE', 120.0)
        h.wait_until(
            h.base_velocity_controller_active,
            'base_velocity_controller active', 120.0)

        client = ActionClient(h.node, NavigateToLocation, '/navigate_to_location')
        try:
            h.wait_until(client.server_is_ready, 'navigate_to_location server', 60.0)
            gx0, gy0, gyaw0 = h.body_xy_yaw('base_link')
            oyaw0 = h.odom_latest[2] if h.odom_latest is not None else 0.0
            start_yaw_err = abs(_wrap_pi(gyaw0 - oyaw0))
            t0_drive = time.monotonic()

            goal = NavigateToLocation.Goal()
            goal.location = TARGET_LOCATION
            send_fut = client.send_goal_async(goal)
            h.wait_until(lambda: send_fut.done(), 'NavigateToLocation goal handle', 60.0)
            gh = send_fut.result()
            assert gh is not None and gh.accepted, 'NavigateToLocation goal rejected'

            res_fut = gh.get_result_async()
            samples = []
            last_sample = [time.monotonic()]

            def _result_done_or_sample():
                if res_fut.done():
                    return True
                now = time.monotonic()
                if now - last_sample[0] >= 2.0:
                    last_sample[0] = now
                    try:
                        _sgx, _sgy, sgyaw = h.body_xy_yaw('base_link')
                        soyaw = (h.odom_latest[2]
                                 if h.odom_latest is not None else 0.0)
                        samples.append((
                            round(now - t0_drive, 1),
                            round(math.degrees(_wrap_pi(sgyaw - gyaw0)), 1),
                            round(math.degrees(_wrap_pi(soyaw - oyaw0)), 1),
                            h.joint_msgs))
                    except Exception:  # noqa: BLE001 - diagnostics only
                        pass
                return False

            try:
                h.wait_until(
                    _result_done_or_sample, 'NavigateToLocation result',
                    NAV_WALL_TIMEOUT_S)
            except Exception:
                gh.cancel_goal_async()
                raise
            wrapped = res_fut.result()
            res = wrapped.result
            h.spin_for(1.0)

            assert wrapped.status == STATUS_SUCCEEDED and res.success, (
                f'NavigateToLocation({TARGET_LOCATION!r}) failed on wheel_odom_ekf: '
                f'status={wrapped.status} success={res.success} '
                f'error={res.error!r}\n{h.logs()[-3000:]}')

            doc_after = h.read_world()
            assert doc_after.start_location == TARGET_LOCATION, (
                f'world start_location {doc_after.start_location!r} != {TARGET_LOCATION}')

            # Measure localization error against verifier-only ground truth.
            h.spin_for(0.5)
            assert h.odom_latest is not None
            ox, oy, oyaw, _stamp = h.odom_latest
            gx, gy, gyaw = h.body_xy_yaw('base_link')
            tf_st = h._tf_buffer.lookup_transform('map', 'base_link', Time())
            tfx, tfy = float(tf_st.transform.translation.x), float(tf_st.transform.translation.y)

            # Topic vs TF consistency (map == odom identity in this profile).
            assert math.hypot(tfx - ox, tfy - oy) <= MAX_TOPIC_TF_DIFF_M, (
                f'map->base_link TF ({tfx:.3f},{tfy:.3f}) disagrees with /odom '
                f'topic ({ox:.3f},{oy:.3f}) by > {MAX_TOPIC_TF_DIFF_M} m')

            loc_err_xy = math.hypot(gx - ox, gy - oy)
            loc_err_yaw = abs(_wrap_pi(gyaw - oyaw))
            gt_err_to_target = math.hypot(gx - tx, gy - ty)
            gt_dx = gx - gx0
            gt_dy = gy - gy0
            gyaw0_deg = math.degrees(gyaw0)
            oyaw_deg = math.degrees(oyaw)
            gyaw_deg = math.degrees(gyaw)
            start_err_deg = math.degrees(start_yaw_err)
            dyaw_deg = math.degrees(_wrap_pi(gyaw - gyaw0))
            reanchor_logs = h.reanchor_lines()
            diag = (
                f'belief=({ox:.3f},{oy:.3f}) yaw={oyaw_deg:.2f}deg '
                f'gt=({gx:.3f},{gy:.3f}) yaw0={gyaw0_deg:.2f}deg '
                f'yaw={gyaw_deg:.2f}deg start_yaw_err={start_err_deg:.2f}deg '
                f'gt_delta=({gt_dx:.3f},{gt_dy:.3f},{dyaw_deg:.1f}deg) '
                f'joint_msgs={h.joint_msgs} '
                f'joint_max_gap={h.joint_max_gap:.2f}s '
                f'joint_gaps>0.5s={h.joint_gaps_over_half_s[-5:]} '
                f'odom_msgs={h.odom_count} '
                f'odom_max_gap={h.odom_max_gap:.2f}s '
                f'reanchor_warns={len(reanchor_logs)} '
                f'last_reanchor={reanchor_logs[-3:]} '
                f'samples={samples[-25:]}')
            print(f'[wheel-odom-ekf-nav] belief=({ox:.4f},{oy:.4f}) tf=({tfx:.4f},{tfy:.4f}) '
                  f'gt=({gx:.4f},{gy:.4f}) target=({tx:.4f},{ty:.4f}) '
                  f'loc_err_xy={loc_err_xy:.4f} m loc_err_yaw_deg={math.degrees(loc_err_yaw):.2f} '
                  f'gt_target_err={gt_err_to_target:.4f} m gt_delta=({gt_dx:.4f},{gt_dy:.4f})',
                  flush=True)

            assert loc_err_xy <= MAX_LOCALIZATION_XY_ERROR_M, (
                f'wheel-odom EKF localization drift {loc_err_xy:.4f} m exceeds explicit '
                f'budget {MAX_LOCALIZATION_XY_ERROR_M} m (odom=({ox:.3f},{oy:.3f}), '
                f'ground truth=({gx:.3f},{gy:.3f}) {diag})')
            assert loc_err_yaw <= MAX_LOCALIZATION_YAW_ERROR_RAD, (
                f'wheel-odom EKF yaw drift {math.degrees(loc_err_yaw):.2f} deg exceeds '
                f'budget {math.degrees(MAX_LOCALIZATION_YAW_ERROR_RAD):.1f} deg '
                f'({diag})')
            assert gt_dx >= MIN_GROUND_TRUTH_DX_M, (
                f'base ground-truth forward motion {gt_dx:.3f} m < {MIN_GROUND_TRUTH_DX_M} m '
                '(wheels may be spinning without driving base)')
        finally:
            client.destroy()
