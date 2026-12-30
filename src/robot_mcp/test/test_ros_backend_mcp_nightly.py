# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Full-tier acceptance for #190: `robot_mcp` MCP tools on live ROS MuJoCo sim.

Brings up `robot_moveit/moveit_execution.launch.py` with `nav:=true` (MuJoCo sim +
ros2_control + Nav2 + `semantic_nav` + move_group + planning scene bridge +
`cartesian_goal` + `pick_and_place`) on its own `ROS_DOMAIN_ID` and drives the
**public `robot_mcp` MCP tools** (`pick_and_place`, `navigate_to`, `get_observation`,
`reset`) against `RosRobotBackend` over `Ros2Gateway`, every call gated by
`SafetyLayer` with `allow_reset=False`.

Deselected on fast `test.yml` via `pytest.mark.nightly`; runs on `nightly.yml`.
Never skips on missing sim packages (`anti-skip` guard): nightly CI builds the
stack, so absence is a real failure with launch log tail.
"""

from collections import deque
import json
import math
import os
import shutil
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_share_directory
import anyio
from mcp.client import Client
from mcp_fixtures import payload
import pytest

pytestmark = pytest.mark.nightly

#: Domain band 210..225 (clear of 110-175 bands in other suites and <232 DDS cap).
DOMAIN_BASE = 210
DOMAIN_SPAN = 16

#: Bring-up budget (wall s) and action budgets matching test_pick_and_place.py.
STACK_READY_TIMEOUT_S = 420.0
CHORE_CLIENT_TIMEOUT_S = 1000.0

#: Proven CI hand-off target and placement bound (unchanged).
TARGET_POSITION = (0.150, -0.25578, 0.66773)
TARGET_ORIENTATION = (0.702334, -0.082016, -0.082016, 0.702334)
PLACE_TOLERANCE_M = 0.030
#: Open-corridor navigation location added to the test world at (1.2, 0.0).
#: Why not default 'kitchen' (2.0, 0): derived per-object support pads are
#: floating slabs at column height (plate_1 pad x[1.83,2.13] y[-0.66,-0.36]
#: z[1.0,1.1], mug_1 pad y[0.36,0.60] z[1.0,1.1]) while static_map marks only
#: 5 cm object squares and forces location cells free (consider_footprint
#: false in nav2.yaml). semantic_nav's kitchen neighborhood (|y| up to ~0.3)
#: can settle base near y=-0.22 where the right shoulder/arm brushes plate_1
#: slab and topples the base (measured on run 52525528266: base ended at
#: x=2.10, y=-0.22, z=0.087 tilted ~76 deg right AFTER nav returned ok).
#: (1.2, 0.0) lies in an open 1.45 m-wide gap (remote_1 pad ends at x=0.373,
#: counter_1 / plate_1 slab start at x>=1.83) with no overhead slabs nearby.
NAV_LOCATION_NAME = 'nav_hall'
NAV_LOCATION_POS = (1.2, 0.0)
#: #190 acceptance asks for non-zero odom / real Nav2 base motion; target is
#: 1.2 m from start, so require >0.7 m displacement (well above zero, robust
#: to semantic_nav neighborhood tolerance) and base staying upright.
MIN_NAV_DISPLACEMENT_M = 0.7
#: Final ground-truth base pose must still be at the named location (Nav2's
#: xy tolerance is 0.10 m; 0.25 m allows settle/servo margin while catching a
#: runaway/overshoot or a stale start_location record).
MAX_NAV_TARGET_ERROR_M = 0.25


def _nav_log_tail(output, max_chars=4000):
    """Return recent navigation-stack log lines for failure diagnostics."""
    tokens = ('semantic_nav', 'ground_truth_odom', 'map_node', 'omni_base',
              'controller_server', 'planner_server', 'bt_navigator',
              'velocity_smoother', 'collision_monitor', 'world_query',
              'lifecycle_manager', 'controller_manager', 'ros2_control')
    lines_in = output.splitlines() if isinstance(output, str) else output
    lines = [line for line in lines_in
             if any(token in line for token in tokens)]
    return '\n'.join(lines[-60:])[-max_chars:]


def _cmd_summary(log, since_t):
    """Return a compact summary of command messages received after ``since_t``."""
    entries = [(t, vals) for t, vals in log if t >= since_t]
    if not entries:
        return 'none'
    nonzero = sum(
        1 for _t, vals in entries if any(abs(v) > 1e-6 for v in vals))
    max_abs = max(max(abs(v) for v in vals) for _t, vals in entries)
    last = entries[-1][1]
    last_text = ','.join('%.3f' % v for v in last)
    return (f'n={len(entries)} nonzero={nonzero} max_abs={max_abs:.3f} '
            f'last=({last_text})')


def _fixture_path():
    return os.path.join(
        get_package_share_directory('robot_moveit'), 'world',
        'remote_pick_world.json')


def _write_combined_world(dest_path):
    """World with navigation-proven seed furniture + remote_pick's remote_1.

    remote_pick_world.json puts counter_1 at y=0.47 (0.60 m box half-y 0.30 ->
    near face y=0.17 m, inside robot_radius 0.20 m at kitchen (2.0, 0)), which
    physically blocks driving to kitchen (measured run 52440748003: MCP
    pick_and_place passed, then kitchen NavigateToLocation timed out).
    default_world.json puts counter_1 at y=0.62 (proven test_pr3/#237 corridor).
    remote_1's support pad is derived from its own pose/orientation only, so
    copying its object entry verbatim keeps its rest pad and grasp geometry
    identical (support top_z unchanged).
    """
    import json
    from robot_world import WorldDocument
    from robot_world.storage import default_seed_document, document_text

    with open(_fixture_path(), encoding='utf-8') as handle:
        rp_doc = json.load(handle)
    remote = next(o for o in rp_doc['objects'] if o['object_id'] == 'remote_1')
    doc = default_seed_document().to_dict()
    assert all(o['object_id'] != 'remote_1' for o in doc['objects'])
    doc['objects'].append(remote)
    nx, ny = NAV_LOCATION_POS
    doc['locations'][NAV_LOCATION_NAME] = {
        'position': {'x': nx, 'y': ny, 'z': 0.0},
        'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
    }
    validated = WorldDocument.from_dict(doc)
    with open(dest_path, 'w', encoding='utf-8') as handle:
        handle.write(document_text(validated))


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


class _StackHarness:
    """Process-group launch + dedicated rclpy probe context on one domain."""

    def __init__(self, domain_id):
        self.domain_id = str(domain_id)
        self.world_path = os.path.join(
            os.path.expanduser('~'), '.ros',
            f'mcp_ros_accept_{self.domain_id}_{os.getpid()}.json')
        self.proc = None
        self.group = None
        self.output = []
        self.ctx = None
        self.node = None
        self.executor = None
        self.runtime = None
        self.joints = {}
        self.odom_latest = None
        self._prev_domain_env = None

    def logs(self):
        return ''.join(self.output[-1200:])

    def __enter__(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from sensor_msgs.msg import JointState

        os.makedirs(os.path.join(os.path.expanduser('~'), '.ros'), exist_ok=True)
        _write_combined_world(self.world_path)
        env = dict(os.environ, ROS_DOMAIN_ID=self.domain_id,
                   PYTHONUNBUFFERED='1', FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
        self.proc = subprocess.Popen(
            [shutil.which('ros2') or 'ros2', 'launch', 'robot_moveit',
             'moveit_execution.launch.py', 'nav:=true', 'use_sim_time:=true',
             f'world_state_path:={self.world_path}'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            bufsize=1, env=env, start_new_session=True)
        self.group = os.getpgid(self.proc.pid)

        def _drain():
            for line in iter(self.proc.stdout.readline, ''):
                self.output.append(line)

        threading.Thread(target=_drain, daemon=True).start()

        # Runtime's default rclpy context must init on the SAME domain env.
        self._prev_domain_env = os.environ.get('ROS_DOMAIN_ID')
        os.environ['ROS_DOMAIN_ID'] = self.domain_id
        self.ctx = Context()
        rclpy.init(context=self.ctx)
        self.node = Node('mcp_ros_accept_probe', context=self.ctx)
        self.executor = SingleThreadedExecutor(context=self.ctx)
        self.executor.add_node(self.node)
        self.joint_velocities = {}

        def _on_joint_states(msg):
            self.joints.update(dict(zip(msg.name, msg.position)))
            if msg.velocity:
                self.joint_velocities.update(
                    dict(zip(msg.name, msg.velocity)))

        self.node.create_subscription(
            JointState, '/joint_states', _on_joint_states, 50)
        from nav_msgs.msg import Odometry
        self.node.create_subscription(
            Odometry, '/odom', self._on_odom, 50)
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Float64MultiArray
        self.cmd_vel_log = deque(maxlen=4000)
        self.cmd_vel_smoothed_log = deque(maxlen=4000)
        self.cmd_vel_nav_log = deque(maxlen=4000)
        self.wheel_cmd_log = deque(maxlen=4000)

        def _twist_cb(log):
            def _cb(msg):
                log.append((time.monotonic(), (
                    float(msg.linear.x), float(msg.linear.y),
                    float(msg.angular.z))))
            return _cb

        for topic, log in (
                ('/cmd_vel', self.cmd_vel_log),
                ('/cmd_vel_smoothed', self.cmd_vel_smoothed_log),
                ('/cmd_vel_nav', self.cmd_vel_nav_log)):
            self.node.create_subscription(
                Twist, topic, _twist_cb(log), 100)
        self.node.create_subscription(
            Float64MultiArray, '/base_velocity_controller/commands',
            lambda msg: self.wheel_cmd_log.append(
                (time.monotonic(), tuple(float(v) for v in msg.data))),
            100)
        return self

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom_latest = (float(p.x), float(p.y))

    def __exit__(self, *exc):
        try:
            if self.runtime is not None:
                try:
                    self.runtime.close()
                except Exception:  # noqa: BLE001 - teardown best effort
                    pass
            if self.executor is not None:
                try:
                    self.executor.shutdown()
                except Exception:  # noqa: BLE001
                    pass
            if self.node is not None:
                self.node.destroy_node()
            if self.ctx is not None:
                self.ctx.try_shutdown()
        finally:
            if self._prev_domain_env is None:
                os.environ.pop('ROS_DOMAIN_ID', None)
            else:
                os.environ['ROS_DOMAIN_ID'] = self._prev_domain_env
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
                    f'ros2 launch exited early rc={self.proc.returncode}:\n{self.logs()[-5000:]}')

    def wait_until(self, predicate, what, timeout_s=STACK_READY_TIMEOUT_S):
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline:
            self.spin_for(0.2)
            if predicate():
                return
        raise AssertionError(f'timed out waiting for {what}:\n{self.logs()[-5000:]}')

    def world_document(self):
        from robot_world_ros_interfaces.srv import GetWorld
        from robot_world import WorldDocument
        client = self.node.create_client(GetWorld, '/world_query/get_world')
        try:
            self.wait_until(client.service_is_ready, 'GetWorld service', 60.0)
            fut = client.call_async(GetWorld.Request())
            self.wait_until(lambda: fut.done(), 'GetWorld response', 30.0)
            return WorldDocument.from_dict(json.loads(fut.result().world_json))
        finally:
            self.node.destroy_client(client)


@pytest.fixture(scope='module')
def harness():
    domain_id = DOMAIN_BASE + (os.getpid() % DOMAIN_SPAN)
    h = _StackHarness(domain_id)
    h.__enter__()
    try:
        from robot_moveit_ros_interfaces.action import PickAndPlace
        from rclpy.action import ActionClient
        from robot_nav_interfaces.action import NavigateToLocation
        from robot_ros_backend.runtime import RosBackendRuntime, make_ros_backend

        doc0 = h.world_document()
        assert any(o.object_id == 'remote_1' for o in doc0.objects)

        pp_client = ActionClient(h.node, PickAndPlace, '/pick_and_place')
        nav_client = ActionClient(h.node, NavigateToLocation, '/navigate_to_location')
        h.wait_until(
            lambda: pp_client.server_is_ready() and nav_client.server_is_ready(),
            'pick_and_place and navigate_to_location action servers')
        pp_client.destroy()
        nav_client.destroy()

        h.wait_until(
            lambda: all(k in h.joints for k in
                        ('column_lift', 'left_gripper', 'right_gripper')),
            'measured joint_states for column and jaws')
        # Adopt harness node h.node (already on h.ctx on OUR domain and already
        # receiving /joint_states), never rclpy's default context: other tests in
        # robot_mcp's shared pytest process may have initialized default context
        # on a different ROS_DOMAIN_ID (measured joint_states=[] for 90 s in
        # run 52446613050). Both runtime and Ros2Gateway pump via h.executor so
        # every spin hits h.ctx/h.node and never global-executor default context.

        def _pump_h_executor(timeout_sec: float) -> None:
            h.executor.spin_once(timeout_sec=float(timeout_sec))

        runtime = RosBackendRuntime(
            node=h.node,
            spin_once_fn=lambda node, timeout_sec: _pump_h_executor(timeout_sec),
            tf_timeout_s=5.0)
        h.runtime = runtime
        backend, _ = make_ros_backend(
            column_limits=(0.0, 0.45), grasp_place_enabled=False,
            grasp_place_timeout_s=480.0, location_timeout_s=360.0,
            runtime=runtime)

        # Warm and verify runtime's own node (joint_states subscription,
        # map->...->wrist TF chain and GetWorld service) before serving MCP
        # calls. Cold DDS discovery / latched TF chain can exceed a first-call
        # budget under full-tier load; warm here with full error diagnostics.
        import traceback
        warm_deadline = time.monotonic() + 90.0
        warm_err = None
        warm_tb = ''
        while time.monotonic() < warm_deadline:
            try:
                js = runtime.joint_states_provider()
                need = {'column_lift', 'left_gripper', 'right_gripper'}
                if not need <= set(js):
                    raise RuntimeError(f'joint_states incomplete: {sorted(js)}')
                obs_warm = backend.get_observation()
                if not obs_warm.objects:
                    raise RuntimeError('warm observation returned 0 objects')
                warm_err = None
                break
            except Exception as exc:  # noqa: BLE001 - retry transient warm-up
                warm_err = exc
                warm_tb = traceback.format_exc()
                h.spin_for(0.2)
        assert warm_err is None, (
            f'RosRobotBackend.get_observation never succeeded in warm-up: '
            f'{warm_err!r}\n{warm_tb}\nlaunch tail:\n{h.logs()[-5000:]}')
        yield h, backend
    finally:
        h.__exit__(None, None, None)


def _pose_dict(xyz, quat):
    return {'x': xyz[0], 'y': xyz[1], 'z': xyz[2],
            'qx': quat[0], 'qy': quat[1], 'qz': quat[2], 'qw': quat[3]}


def test_mcp_tools_over_ros_backend_pick_place_navigate_and_observations(harness):
    h, backend = harness
    captured = {}

    # Verify initial MCP observation agrees with world store and TF before chore.
    async def _run():
        from robot_mcp import build_server
        from robot_mcp.server import default_safety_layer

        server = build_server(backend, default_safety_layer(), allow_reset=False)
        async with Client(server) as client:
            obs_res = await client.call_tool('get_observation', {})
            before_obs = payload(obs_res)
            assert not obs_res.is_error and 'objects' in before_obs, (
                f'get_observation over MCP failed: {before_obs}\n'
                f'launch tail:\n{h.logs()[-4000:]}')
            ids = {o['object_id'] for o in before_obs['objects']}
            doc_before = h.world_document()
            assert {o.object_id for o in doc_before.objects} == ids, (
                'MCP observation object IDs must match robot_world store')
            assert set(before_obs['known_locations']) == set(doc_before.locations.keys())
            base_before = before_obs['robot']['pose']['position']
            bx0, by0 = float(base_before['x']), float(base_before['y'])
            captured['bx0'] = bx0
            captured['by0'] = by0

            # reset is refused at MCP router (hardware-safe ros mode).
            denied = await client.call_tool('reset', {})
            assert payload(denied)['error'] == 'reset_disabled'

            # 1) Real-contact pick-and-place on remote_1 via MCP pick_and_place tool
            #    (gated through SafetyLayer inside server).
            pp_res = await client.call_tool('pick_and_place', {
                'object_id': 'remote_1',
                'pose': _pose_dict(TARGET_POSITION, TARGET_ORIENTATION),
                'side': 'right',
            })
            pp_body = payload(pp_res)
            assert pp_res.is_error is False, pp_body
            assert pp_body['status'] == 'ok', f'{pp_body}\n{h.logs()[-5000:]}'
            assert pp_body['skill']['skill'] == 'pick_and_place'

            # Independent sim body check (verifier only; backend never uses it).
            remote_xyz = _sim_object_xyz(h, 'remote_1')
            assert remote_xyz is not None, 'sim GetBodyState lost remote_1'
            dist = math.dist(remote_xyz, TARGET_POSITION)
            assert dist <= PLACE_TOLERANCE_M, (
                f'real-contact remote_1 ended {dist:.4f} m from target (limit '
                f'{PLACE_TOLERANCE_M}): got {remote_xyz} want {TARGET_POSITION}; '
                f'chore msg={pp_body.get("reason")!r}')

            # Measured right jaw open after placement via /joint_states.
            h.spin_for(0.3)
            jaw = float(h.joints.get('right_gripper', 0.0))
            assert jaw <= -1.2, f'right_gripper not open after placement: {jaw}'

            # 2) navigate_to via MCP -> NavigateToLocation -> Nav2 real base motion
            #    to open-corridor named location (no overhead support slabs).
            from rclpy.time import Time
            from tf2_ros import Buffer, TransformListener

            buf = Buffer()
            listener = TransformListener(buf, h.node, spin_thread=False)
            try:
                h.spin_for(0.5)
                h.wait_until(lambda: h.odom_latest is not None, '/odom sample', 30.0)
                h.wait_until(
                    lambda: bool(buf.can_transform('map', 'base_link', Time())),
                    'map->base_link TF in listener buffer', 30.0)
                odom_start = h.odom_latest
                st_before = buf.lookup_transform('map', 'base_link', Time())
                rot_before = st_before.transform.rotation
                captured['nav_x0'] = float(st_before.transform.translation.x)
                captured['nav_y0'] = float(st_before.transform.translation.y)
                captured['nav_up_z0'] = (
                    1.0 - 2.0 * (float(rot_before.x) ** 2
                                 + float(rot_before.y) ** 2))
                captured['odom_start'] = (float(odom_start[0]),
                                          float(odom_start[1]))
                nav_t0 = time.monotonic()
                nav_res = await client.call_tool(
                    'navigate_to', {'location': NAV_LOCATION_NAME})
                nav_ret_t = time.monotonic()
                captured['nav_elapsed'] = nav_ret_t - nav_t0
                captured['nav_ret_t'] = nav_ret_t
                nav_body = payload(nav_res)
                assert nav_body['status'] == 'ok', (
                    f'{nav_body}\n{_nav_log_tail(h.output)}')
                try:
                    st_ret = buf.lookup_transform('map', 'base_link', Time())
                    captured['nav_ret_x'] = float(
                        st_ret.transform.translation.x)
                    captured['nav_ret_y'] = float(
                        st_ret.transform.translation.y)
                except Exception as exc:  # noqa: BLE001 - diagnostic only
                    captured['nav_ret_x'] = float('nan')
                    captured['nav_ret_y'] = float('nan')
                    captured['nav_ret_err'] = str(exc)
                captured['odom_ret'] = h.odom_latest

                # Let base ramp down and settle before comparing observations,
                # measured in SIM time on fresh transform stamps (not wall
                # iterations that can re-read one cached async ground_truth
                # transform while a GetBodyState response is still pending).
                settle_t0 = time.monotonic()
                settle_deadline = settle_t0 + 20.0
                last_stamp = None
                win_xy = None
                win_stamp = None
                while time.monotonic() < settle_deadline:
                    h.executor.spin_once(timeout_sec=0.1)
                    st_now = buf.lookup_transform('map', 'base_link', Time())
                    stamp_s = (float(st_now.header.stamp.sec)
                               + float(st_now.header.stamp.nanosec) * 1e-9)
                    if last_stamp is not None and stamp_s <= last_stamp + 1e-6:
                        if h.proc.poll() is not None:
                            raise AssertionError(
                                f'launch exited in settle: {h.logs()[-3000:]}')
                        continue  # no new TF sample yet; never count as settled
                    last_stamp = stamp_s
                    xy_now = (float(st_now.transform.translation.x),
                              float(st_now.transform.translation.y))
                    if win_xy is None or math.hypot(
                            xy_now[0] - win_xy[0], xy_now[1] - win_xy[1]) > 0.003:
                        win_xy = xy_now
                        win_stamp = stamp_s
                    elif (stamp_s - float(win_stamp)) >= 1.5:
                        break  # <3 mm motion across >=1.5 s of fresh sim stamps

                captured['settle_elapsed'] = time.monotonic() - settle_t0
                # Read MCP get_observation and live TF back-to-back from the
                # SAME warm buffer before any GetWorld service wait or sleep
                # (run 52583976633 had 5.1 cm discrepancy caused by reading TF
                # seconds after obs after two GetWorld round-trips + 1s spin).
                after_res = await client.call_tool('get_observation', {})
                st_after = buf.lookup_transform('map', 'base_link', Time())
                after_obs = payload(after_res)
                assert not after_res.is_error and 'robot' in after_obs, (
                    f'final get_observation over MCP failed: {after_obs}\n'
                    f'launch tail:\n{h.logs()[-4000:]}')
                ap = after_obs['robot']['pose']['position']
                aq = after_obs['robot']['pose']['orientation']
                captured['obs_x'] = float(ap['x'])
                captured['obs_y'] = float(ap['y'])
                captured['tf_x'] = float(st_after.transform.translation.x)
                captured['tf_y'] = float(st_after.transform.translation.y)
                odom_end = h.odom_latest
                captured['odom_end'] = (float(odom_end[0]),
                                        float(odom_end[1]))
                obs_ids = {o['object_id'] for o in after_obs['objects']}
                doc_now = h.world_document()
                assert obs_ids == {o.object_id for o in doc_now.objects}, (
                    'post-nav observation object IDs diverged from world store')
                captured['up_z'] = 1.0 - 2.0 * (float(aq['x']) ** 2 + float(aq['y']) ** 2)
                captured['odom_delta'] = math.hypot(
                    odom_end[0] - odom_start[0], odom_end[1] - odom_start[1])
                captured['dx'] = float(ap['x']) - bx0
                captured['dy'] = float(ap['y']) - by0
                captured['post_nav_move'] = math.hypot(
                    captured['obs_x'] - captured['nav_ret_x'],
                    captured['obs_y'] - captured['nav_ret_y'])
                captured['cmd_after'] = _cmd_summary(
                    h.cmd_vel_log, nav_ret_t)
                captured['smoothed_after'] = _cmd_summary(
                    h.cmd_vel_smoothed_log, nav_ret_t)
                captured['nav_after'] = _cmd_summary(
                    h.cmd_vel_nav_log, nav_ret_t)
                captured['wheels_after'] = _cmd_summary(
                    h.wheel_cmd_log, nav_ret_t)
                captured['wheel_vel_final'] = {
                    name: h.joint_velocities.get(name)
                    for name in ('base_left_wheel', 'base_back_wheel',
                                 'base_right_wheel')}
            finally:
                del listener

    async def _bounded():
        with anyio.fail_after(CHORE_CLIENT_TIMEOUT_S):
            await _run()

    anyio.run(_bounded)

    captured['body_final'] = _sim_object_xyz(h, 'base_link')
    doc_after = h.world_document()
    assert doc_after.start_location == NAV_LOCATION_NAME, (
        f'world start_location {doc_after.start_location!r} '
        f'not updated to {NAV_LOCATION_NAME}')
    assert NAV_LOCATION_NAME in doc_after.locations
    assert captured['nav_up_z0'] > 0.98, (
        f'base not upright before nav after pick_and_place '
        f'(nav_up_z0={captured["nav_up_z0"]:.3f}, '
        f'nav0=({captured["nav_x0"]:.3f},{captured["nav_y0"]:.3f}))\n'
        f'{_nav_log_tail(h.output)}')
    # Real non-teleport base motion verified on /odom change and displacement:
    assert captured['odom_delta'] > MIN_NAV_DISPLACEMENT_M, (
        f'/odom displacement {captured["odom_delta"]:.3f} m below '
        f'{MIN_NAV_DISPLACEMENT_M} m (base did not really drive)')
    # Base stayed physically upright (catches tip-over on furniture/pads):
    assert captured['up_z'] > 0.98, (
        f'base not upright after nav (up_z={captured["up_z"]:.3f}, '
        f'dx={captured["dx"]:.3f} dy={captured["dy"]:.3f}; '
        f'before=({captured["bx0"]:.3f},{captured["by0"]:.3f}), '
        f'nav0=({captured["nav_x0"]:.3f},{captured["nav_y0"]:.3f}) '
        f'up_z0={captured["nav_up_z0"]:.3f}, '
        f'obs=({captured["obs_x"]:.3f},{captured["obs_y"]:.3f}), '
        f'tf=({captured["tf_x"]:.3f},{captured["tf_y"]:.3f}), '
        f'ret=({captured["nav_ret_x"]:.3f},{captured["nav_ret_y"]:.3f}) '
        f'post_move={captured["post_nav_move"]:.3f} '
        f'odom=({captured["odom_start"][0]:.3f},{captured["odom_start"][1]:.3f})'
        f'->({captured["odom_end"][0]:.3f},{captured["odom_end"][1]:.3f}) '
        f'delta={captured["odom_delta"]:.3f}, '
        f'nav_elapsed={captured["nav_elapsed"]:.2f}s '
        f'settle={captured["settle_elapsed"]:.2f}s; '
        f'cmd_vel={captured["cmd_after"]}; '
        f'wheel_cmd={captured["wheels_after"]}; '
        f'wheel_vel={captured["wheel_vel_final"]}; '
        f'body_final={captured["body_final"]})\n'
        f'{_nav_log_tail(h.output)}')
    # Base ended at the named location (catches overshoot/runaway):
    nav_target_err = math.hypot(
        captured['obs_x'] - NAV_LOCATION_POS[0],
        captured['obs_y'] - NAV_LOCATION_POS[1])
    assert nav_target_err <= MAX_NAV_TARGET_ERROR_M, (
        f'base ended {nav_target_err:.3f} m from {NAV_LOCATION_NAME} '
        f'{NAV_LOCATION_POS} (limit {MAX_NAV_TARGET_ERROR_M:.2f} m); '
        f'obs=({captured["obs_x"]:.3f},{captured["obs_y"]:.3f}), '
        f'nav0=({captured["nav_x0"]:.3f},{captured["nav_y0"]:.3f}), '
        f'ret=({captured["nav_ret_x"]:.3f},{captured["nav_ret_y"]:.3f}) '
        f'post_move={captured["post_nav_move"]:.3f} '
        f'nav_elapsed={captured["nav_elapsed"]:.2f}s '
        f'settle={captured["settle_elapsed"]:.2f}s; '
        f'cmd_vel={captured["cmd_after"]}; '
        f'cmd_vel_smoothed={captured["smoothed_after"]}; '
        f'cmd_vel_nav={captured["nav_after"]}; '
        f'wheel_cmd={captured["wheels_after"]}; '
        f'wheel_vel={captured["wheel_vel_final"]}; '
        f'body_final={captured["body_final"]}\n'
        f'{_nav_log_tail(h.output)}')
    captured['nav_target_err'] = nav_target_err
    # Independent live TF check captured back-to-back with get_observation from
    # the same warm buffer (stored in captured; no delayed re-query after
    # service calls / sleeps so both refer to the same settled base pose).
    assert abs(captured['tf_x'] - captured['obs_x']) < 0.05, (
        f'MCP obs x={captured["obs_x"]:.4f} vs TF x={captured["tf_x"]:.4f} '
        f'(dx={abs(captured["tf_x"] - captured["obs_x"]):.4f} m)')
    assert abs(captured['tf_y'] - captured['obs_y']) < 0.05, (
        f'MCP obs y={captured["obs_y"]:.4f} vs TF y={captured["tf_y"]:.4f} '
        f'(dy={abs(captured["tf_y"] - captured["obs_y"]):.4f} m)')


def _sim_object_xyz(h, object_id):
    from mujoco_ros2_control.srv import GetBodyState
    client = h.node.create_client(GetBodyState, '/mujoco_get_body_state')
    try:
        h.wait_until(client.service_is_ready, 'GetBodyState service', 30.0)
        req = GetBodyState.Request()
        req.body_name = object_id
        fut = client.call_async(req)
        h.wait_until(lambda: fut.done(), 'GetBodyState response', 15.0)
        resp = fut.result()
        if not getattr(resp, 'success', True):
            return None
        pose = resp.pose.position
        return (float(pose.x), float(pose.y), float(pose.z))
    finally:
        h.node.destroy_client(client)
