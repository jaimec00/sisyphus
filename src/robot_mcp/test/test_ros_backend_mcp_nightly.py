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

#: Proven CI hand-off target and kitchen navigation bounds (test_pr3_navigate).
TARGET_POSITION = (0.150, -0.25578, 0.66773)
TARGET_ORIENTATION = (0.702334, -0.082016, -0.082016, 0.702334)
PLACE_TOLERANCE_M = 0.030
MIN_KITCHEN_DX_M = 1.0
MAX_KITCHEN_ABS_DY_M = 0.35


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
        os.environ['ROS_DOMAIN_ID'] = self.domain_id
        self.ctx = Context()
        rclpy.init(context=self.ctx)
        self.node = Node('mcp_ros_accept_probe', context=self.ctx)
        self.executor = SingleThreadedExecutor(context=self.ctx)
        self.executor.add_node(self.node)
        self.node.create_subscription(
            JointState, '/joint_states',
            lambda msg: self.joints.update(dict(zip(msg.name, msg.position))),
            50)
        return self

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
        from rclpy.node import Node
        from rclpy.parameter import Parameter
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
        # Build RosBackendRuntime on the SAME default rclpy context after global
        # rclpy init on our domain env (rclpy.init already done below first).
        import rclpy
        if not rclpy.ok():
            rclpy.init()

        def _sim_node_factory():
            # rclpy.node.Node takes parameter_overrides (not launch's parameters);
            # use_sim_time=True so node clock and TF follow sim /clock.
            return Node(
                'robot_mcp_ros_backend',
                parameter_overrides=[Parameter('use_sim_time', value=True)])

        runtime = RosBackendRuntime(
            node_factory=_sim_node_factory, tf_timeout_s=5.0)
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
                rclpy.spin_once(runtime.node, timeout_sec=0.2)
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

            # 2) navigate_to via MCP -> NavigateToLocation -> Nav2 real base motion.
            nav_res = await client.call_tool('navigate_to', {'location': 'kitchen'})
            nav_body = payload(nav_res)
            assert nav_body['status'] == 'ok', f'{nav_body}\n{h.logs()[-6000:]}'

            after_res = await client.call_tool('get_observation', {})
            after_obs = payload(after_res)
            assert not after_res.is_error and 'robot' in after_obs, (
                f'final get_observation over MCP failed: {after_obs}\n'
                f'launch tail:\n{h.logs()[-4000:]}')
            ap = after_obs['robot']['pose']['position']
            dx = float(ap['x']) - bx0
            dy = float(ap['y']) - by0
            assert dx > MIN_KITCHEN_DX_M and abs(dy) < MAX_KITCHEN_ABS_DY_M, (
                f'base did not reach kitchen neighbourhood: dx={dx:.3f} dy={dy:.3f}')
            captured['obs_x'] = float(ap['x'])
            captured['obs_y'] = float(ap['y'])

    async def _bounded():
        with anyio.fail_after(CHORE_CLIENT_TIMEOUT_S):
            await _run()

    anyio.run(_bounded)

    doc_after = h.world_document()
    assert doc_after.start_location == 'kitchen', (
        f'world start_location {doc_after.start_location!r} not updated to kitchen')
    assert 'kitchen' in doc_after.locations
    # Independent TF check: MCP observation robot pose must agree with live TF.
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    buf = Buffer()
    listener = TransformListener(buf, h.node, spin_thread=False)
    try:
        h.spin_for(1.0)
        st = buf.lookup_transform('map', 'base_link', Time())
        assert abs(float(st.transform.translation.x) - captured['obs_x']) < 0.05
        assert abs(float(st.transform.translation.y) - captured['obs_y']) < 0.05
    finally:
        del listener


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
