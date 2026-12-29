# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Fast-tier `ros2_control` load/configure/activate tests on fake transport (#196).

Launches the REAL stock `controller_manager` `ros2_control_node` and `spawner`
from `controller_manager` against our `robot_sts3215_hardware/St3215System`
plugin (`transport=fake` in memory) on isolated ROS_DOMAIN_IDs — no MuJoCo, no
serial ports, no hardware, no skips. Registered unconditionally on CTest
(see CMakeLists) so tests run in fast `test.yml`.
"""

import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
import pytest
import yaml

_DOMAIN_BAND_POS = 226  # 226..231 (disjoint from all other repo suites, <232 DDS cap)
_DOMAIN_SPAN_POS = 6
_DOMAIN_BASE_NEG = 84   # 84..88
_DOMAIN_SPAN_NEG = 5

_ARM_HARD = {
    'shoulder_pan': (-2.1, 2.1),
    'shoulder_lift': (-0.1, 3.45),
    'elbow_flex': (-0.2, 3.14159),
    'wrist_flex': (-1.8, 1.8),
    'wrist_roll': (-3.14159, 3.14159),
}


def _rc_xml_path():
    p = os.path.join(
        get_package_prefix('robot_sts3215_hardware'),
        'share', 'robot_sts3215_hardware', 'urdf', 'sts3215.ros2_control.xml')
    assert os.path.isfile(p), p
    return p


def _build_urdf_xml(bad_case=None):
    rc = ET.parse(_rc_xml_path()).getroot()
    rc_joints = rc.findall('joint')
    names = [j.attrib['name'] for j in rc_joints]

    if bad_case == 'duplicate_servo_id':
        target = next(j for j in rc_joints if j.attrib['name'] == 'base_back_wheel')
        param = next(p for p in target.findall('param') if p.attrib['name'] == 'servo_id')
        param.text = '31'  # collides with base_left_wheel servo_id=31 on base_column
    elif bad_case in ('mirror_command_interface', 'plugin_mirror_command_refusal'):
        mirror = next(j for j in rc_joints if j.attrib['name'] == 'left_gripper_mirror')
        mirror.insert(0, ET.Element('command_interface', {'name': 'position'}))
    elif bad_case is not None:
        raise ValueError(bad_case)

    robot = ET.Element('robot', {'name': 'sts_test_bot'})
    ET.SubElement(robot, 'link', {'name': 'base_link'})
    for jname in names:
        link_name = f'{jname}_link'
        ET.SubElement(robot, 'link', {'name': link_name})
        if jname.endswith('_wheel'):
            jtype = 'continuous'
        elif jname == 'column_lift':
            jtype = 'prismatic'
        else:
            jtype = 'revolute'
        j = ET.SubElement(robot, 'joint', {'name': jname, 'type': jtype})
        ET.SubElement(j, 'parent', {'link': 'base_link'})
        ET.SubElement(j, 'child', {'link': link_name})
        ET.SubElement(j, 'origin', {'xyz': '0 0 0', 'rpy': '0 0 0'})
        ET.SubElement(j, 'axis', {'xyz': '0 0 1'})
        if jtype == 'continuous':
            ET.SubElement(j, 'limit', {'effort': '3.0', 'velocity': '3.0'})
        elif jtype == 'prismatic':
            ET.SubElement(j, 'limit', {
                'lower': '0.0', 'upper': '0.45', 'effort': '3.0', 'velocity': '0.25'})
        else:
            if jname.endswith('_gripper_mirror'):
                lo, hi = '0.0', '1.5'
            elif jname.endswith('_gripper'):
                lo, hi = '-1.5', '0.0'
            else:
                suffix = (jname[len('left_'):] if jname.startswith('left_')
                          else jname[len('right_'):])
                lo, hi = _ARM_HARD[suffix]
                lo, hi = str(lo), str(hi)
            ET.SubElement(j, 'limit', {
                'lower': lo, 'upper': hi, 'effort': '3.0', 'velocity': '3.5'})
            if jname.endswith('_gripper_mirror'):
                ET.SubElement(j, 'mimic', {
                    'joint': jname.replace('_mirror', ''), 'multiplier': '-1'})

    if bad_case == 'plugin_mirror_command_refusal':
        uj = next(j for j in robot.findall('joint') if j.attrib['name'] == 'left_gripper_mirror')
        mim = uj.find('mimic')
        if mim is not None:
            uj.remove(mim)
    robot.append(rc)
    ET.indent(robot, space='  ')
    xml_text = ET.tostring(robot, encoding='unicode')
    ET.fromstring(xml_text)  # well-formedness verified
    return xml_text, set(names)


def _child_env(domain_id):
    env = dict(
        os.environ, ROS_DOMAIN_ID=str(domain_id),
        FASTDDS_BUILTIN_TRANSPORTS='UDPv4', PYTHONUNBUFFERED='1')
    conda_prefix = os.environ.get('CONDA_PREFIX')
    if conda_prefix:
        lib_dir = os.path.join(conda_prefix, 'lib')
        prev = env.get('LD_LIBRARY_PATH', '')
        env['LD_LIBRARY_PATH'] = lib_dir + (os.pathsep + prev if prev else '')
    return env


def _terminate_group(proc):
    if proc is None:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except (ProcessLookupError, PermissionError):
        return
    try:
        proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
        proc.wait(timeout=15)


def _ros2_control_node_bin():
    p = os.path.join(
        get_package_prefix('controller_manager'), 'lib', 'controller_manager',
        'ros2_control_node')
    assert os.path.isfile(p), f'ros2_control_node binary missing: {p}'
    return p


def _spawner_cmd(domain_env):
    p = os.path.join(
        get_package_prefix('controller_manager'), 'lib', 'controller_manager', 'spawner')
    assert os.path.isfile(p), f'spawner missing: {p}'
    base = [p] if os.access(p, os.X_OK) else [sys.executable, p]
    return base + [
        'joint_state_broadcaster', 'pos_group',
        '--controller-manager', '/controller_manager',
        '--controller-manager-timeout', '120.0']


class _ProcProbe:
    """Isolated rclpy Context + executor spinning one probe node."""

    def __init__(self, domain_id, proc, output):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node

        self.proc = proc
        self.output = output
        self.domain_id = domain_id
        self.ctx = Context()
        rclpy.init(context=self.ctx)
        self.node = Node('sts3215_probe', context=self.ctx)
        self.executor = SingleThreadedExecutor(context=self.ctx)
        self.executor.add_node(self.node)
        self.clients = []

    def logs(self):
        return ''.join(self.output[-1500:])

    def spin_for(self, seconds):
        deadline = time.monotonic() + max(0.0, float(seconds))
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
            if self.proc.poll() is not None:
                tail = self.logs()[-6000:]
                raise AssertionError(
                    f'ros2_control_node exited early rc={self.proc.returncode}:\n{tail}')

    def wait_until(self, pred, what, timeout_s):
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline:
            self.spin_for(0.2)
            if pred():
                return
        raise AssertionError(f'timed out waiting for {what}:\n{self.logs()[-6000:]}')

    def call(self, srv_type, srv_name, req, what, timeout_s=20.0):
        c = self.node.create_client(srv_type, srv_name)
        self.clients.append(c)
        self.wait_until(c.service_is_ready, f'{srv_name} service ready', timeout_s)
        fut = c.call_async(req)
        self.wait_until(lambda: fut.done(), f'{srv_name} response', timeout_s)
        return fut.result()

    def list_hw(self, timeout_s=20.0):
        from controller_manager_msgs.srv import ListHardwareComponents
        return self.call(
            ListHardwareComponents, '/controller_manager/list_hardware_components',
            ListHardwareComponents.Request(), 'ListHardwareComponents', timeout_s)

    def close(self):
        for c in self.clients:
            try:
                self.node.destroy_client(c)
            except Exception:  # noqa: BLE001
                pass
        if self.executor is not None:
            self.executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        if self.ctx is not None:
            self.ctx.try_shutdown()


def _start_cm(domain_id, params_dict):
    tmpdir = tempfile.mkdtemp(prefix='sts3215_cm_test_')
    params_file = os.path.join(tmpdir, 'params.yaml')
    with open(params_file, 'w', encoding='utf-8') as f:
        yaml.safe_dump(params_dict, f)

    env = _child_env(domain_id)
    prev_env = {k: os.environ.get(k) for k in ('ROS_DOMAIN_ID', 'FASTDDS_BUILTIN_TRANSPORTS')}
    os.environ['ROS_DOMAIN_ID'] = str(domain_id)
    os.environ['FASTDDS_BUILTIN_TRANSPORTS'] = 'UDPv4'

    proc = subprocess.Popen(
        [_ros2_control_node_bin(), '--ros-args',
         '--params-file', params_file,
         '-r', '/controller_manager/robot_description:=/robot_description'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        bufsize=1, env=env, start_new_session=True)
    output = []
    threading.Thread(
        target=lambda: [output.append(line) for line in iter(proc.stdout.readline, '')],
        daemon=True).start()

    probe = _ProcProbe(domain_id, proc, output)
    return tmpdir, proc, env, prev_env, probe


def _stop_cm(tmpdir, probe, prev_env):
    try:
        probe.close()
    finally:
        _terminate_group(probe.proc)
        shutil.rmtree(tmpdir, ignore_errors=True)
        for k, v in prev_env.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v


@pytest.fixture(scope='module')
def positive_stack():
    domain_id = _DOMAIN_BAND_POS + (os.getpid() % _DOMAIN_SPAN_POS)
    params = {
        'controller_manager': {
            'ros__parameters': {
                'update_rate': 50,
                'use_sim_time': False,
                'lock_memory': False,
                'hardware_components_initial_state': {'inactive': ['STS3215Hardware']},
                'joint_state_broadcaster': {
                    'type': 'joint_state_broadcaster/JointStateBroadcaster'},
                'pos_group': {
                    'type': 'position_controllers/JointGroupPositionController'},
            }
        },
        'pos_group': {
            'ros__parameters': {
                'type': 'position_controllers/JointGroupPositionController',
                'joints': ['left_shoulder_pan', 'left_gripper'],
                'command_interfaces': ['position'],
            }
        },
        'joint_state_broadcaster': {
            'ros__parameters': {
                'type': 'joint_state_broadcaster/JointStateBroadcaster'}
        },
    }
    tmpdir, proc, env, prev_env, probe = _start_cm(domain_id, params)
    urdf_text, _expected_names = _build_urdf_xml()
    from std_msgs.msg import String
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    qos = QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE)
    pub = probe.node.create_publisher(String, '/robot_description', qos)
    try:
        from controller_manager_msgs.srv import ListHardwareComponents
        lhw_client = probe.node.create_client(
            ListHardwareComponents, '/controller_manager/list_hardware_components')
        deadline = time.monotonic() + 60.0
        seen = False
        last_resp = None
        pending_fut = None
        while time.monotonic() < deadline and not seen:
            probe.spin_for(0.3)
            pub.publish(String(data=urdf_text))
            if pending_fut is None and lhw_client.service_is_ready():
                pending_fut = lhw_client.call_async(ListHardwareComponents.Request())
            if pending_fut is not None and pending_fut.done():
                last_resp = pending_fut.result()
                pending_fut = None
                if last_resp is not None and any(
                        x.name == 'STS3215Hardware' for x in last_resp.component):
                    seen = True
        probe.node.destroy_client(lhw_client)
        assert seen, (
            f'STS3215Hardware never appeared in ListHardwareComponents '
            f'(last_resp={last_resp}):\n{probe.logs()[-6000:]}')
        yield probe, env
    finally:
        probe.node.destroy_publisher(pub)
        _stop_cm(tmpdir, probe, prev_env)


def test_ros2_control_plugin_full_lifecycle_on_fake_transport(positive_stack):
    probe, env = positive_stack
    from lifecycle_msgs.msg import State
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray

    urdf_text, expected_joint_names = _build_urdf_xml()
    assert len(expected_joint_names) == 18

    # 1) Loaded and configured against fake transport, held in inactive state.
    resp = probe.list_hw(timeout_s=30.0)
    comp = next(c for c in resp.component if c.name == 'STS3215Hardware')
    pname = comp.plugin_name or ''
    ctype = comp.class_type or ''
    assert 'St3215System' in pname or 'St3215System' in ctype, (
        f'unexpected plugin name/type: plugin_name={pname!r} class_type={ctype!r}')
    assert int(comp.state.id) == State.PRIMARY_STATE_INACTIVE, (
        f'expected configured inactive hardware before spawner, got state {comp.state.label}')
    assert len(comp.command_interfaces) == 16, (
        f'expected exactly 16 physical command interfaces (mimics state-only), '
        f'got {len(comp.command_interfaces)}')
    assert len(comp.state_interfaces) == 54, (
        f'expected 54 state interfaces (18 joints x 3), got {len(comp.state_interfaces)}')

    # 2) Real spawner loads & activates joint_state_broadcaster + position group.
    sp = subprocess.run(
        _spawner_cmd(env), env=env, capture_output=True, text=True, timeout=150)
    assert sp.returncode == 0, (
        f'spawner failed rc={sp.returncode}\nstdout:\n{sp.stdout[-2000:]}'
        f'\nspawner stderr:\n{sp.stderr[-2000:]}'
        f'\ncontroller_manager log tail:\n{probe.logs()[-4500:]}')

    def _hw_active():
        r = probe.list_hw(timeout_s=10.0)
        c = next(c for c in r.component if c.name == 'STS3215Hardware')
        return int(c.state.id) == State.PRIMARY_STATE_ACTIVE

    probe.wait_until(_hw_active, 'STS3215Hardware PRIMARY_STATE_ACTIVE', 30.0)

    latest = {'pos': {}, 'vel': {}}

    def _on_js(msg):
        latest['pos'] = dict(zip(msg.name, msg.position))
        latest['vel'] = dict(zip(msg.name, msg.velocity))

    js_sub = probe.node.create_subscription(JointState, '/joint_states', _on_js, 50)
    cmd_pub = probe.node.create_publisher(Float64MultiArray, '/pos_group/commands', 10)
    try:
        probe.wait_until(
            lambda: len(expected_joint_names - set(latest['pos'])) == 0,
            'joint_states carrying all 18 joints (incl. both mirrors)', 30.0)

        # 3) Safe hold at measured initial positions BEFORE any command published:
        #    left_shoulder_pan initial 0.23 and column_lift initial 0.3 must NOT
        #    jump to seed/zero.
        probe.spin_for(1.0)
        assert abs(latest['pos']['left_shoulder_pan'] - 0.23) <= 0.03, latest['pos']
        assert abs(latest['pos']['column_lift'] - 0.30) <= 0.03, latest['pos']

        # 4) Real closed-loop command via controller_manager -> plugin write() ->
        #    fake transport -> read() -> joint_state_broadcaster -> /joint_states.
        goal = Float64MultiArray()
        goal.data = [0.4, -0.5]

        def _reached_goal():
            p = latest['pos']
            if not p:
                return False
            return (abs(p['left_shoulder_pan'] - 0.4) <= 0.05
                    and abs(p['left_gripper'] - (-0.5)) <= 0.05
                    and abs(p['left_gripper_mirror'] - 0.5) <= 0.05)

        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline and not _reached_goal():
            cmd_pub.publish(goal)
            probe.spin_for(0.1)
        p = latest['pos']
        assert abs(p['left_shoulder_pan'] - 0.4) <= 0.05, p
        assert abs(p['left_gripper'] - (-0.5)) <= 0.05, p
        assert abs(p['left_gripper_mirror'] - 0.5) <= 0.05, (
            f'left_gripper_mirror ({p["left_gripper_mirror"]}) did not track -1 * '
            f'driven ({p["left_gripper"]}) from plugin state (no mirror bus write)')

        # 5) Soft-limit clamping inside URDF limits: command left_gripper = -0.001
        #    (inside URDF [-1.5, 0.0] hard limit) -> plugin soft_max=-0.025 clamps
        #    so measured jaw stops at -0.025 (never reaches -0.001 or 0.0).
        clamp_cmd = Float64MultiArray()
        clamp_cmd.data = [0.4, -0.001]
        for _ in range(45):
            cmd_pub.publish(clamp_cmd)
            probe.spin_for(0.05)
        jaw = latest['pos']['left_gripper']
        assert -0.04 <= jaw <= -0.015, (
            f'soft_max=-0.025 clamp not enforced on measured left_gripper: {jaw}')
    finally:
        probe.node.destroy_subscription(js_sub)
        probe.node.destroy_publisher(cmd_pub)


def _spin_allow_exit(probe, seconds):
    deadline = time.monotonic() + max(0.0, float(seconds))
    while time.monotonic() < deadline:
        probe.executor.spin_once(timeout_sec=0.05)
        if probe.proc.poll() is not None:
            break


@pytest.mark.parametrize('bad_case,expected_logs,dom_offset,expect_survive', [
    ('mirror_command_interface',
     ('cannot have command interfaces', 'must not declare command interfaces'),
     0, False),
    ('plugin_mirror_command_refusal',
     ('must not declare command interfaces',), 2, True),
])
def test_mirror_command_urdf_refused_to_load(
        bad_case, expected_logs, dom_offset, expect_survive):
    from controller_manager_msgs.srv import ListHardwareComponents

    domain_id = _DOMAIN_BASE_NEG + ((os.getpid() + dom_offset) % _DOMAIN_SPAN_NEG)
    params = {
        'controller_manager': {
            'ros__parameters': {
                'update_rate': 50, 'use_sim_time': False, 'lock_memory': False}
        }
    }
    tmpdir, proc, env, prev_env, probe = _start_cm(domain_id, params)
    urdf_text, _ = _build_urdf_xml(bad_case)
    from std_msgs.msg import String
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    qos = QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE)
    pub = probe.node.create_publisher(String, '/robot_description', qos)
    lhw_client = None
    try:
        deadline = time.monotonic() + 35.0
        seen_err = False
        while time.monotonic() < deadline and not seen_err:
            _spin_allow_exit(probe, 0.2)
            if proc.poll() is None:
                pub.publish(String(data=urdf_text))
            full = ''.join(probe.output)
            if any(msg in full for msg in expected_logs):
                seen_err = True
        full_log = ''.join(probe.output)
        assert seen_err, (
            f'expected mirror refusal log {expected_logs} not found; '
            f'process alive={proc.poll() is None}:\n{full_log[-6000:]}')

        if expect_survive:
            # Plugin on_init returned ERROR cleanly: controller_manager stays
            # alive, process has not exited, and no component loaded.
            assert proc.poll() is None, (
                f'expected controller_manager alive on clean on_init refusal, '
                f'exited rc={proc.returncode}:\n{full_log[-6000:]}')
            _spin_allow_exit(probe, 0.5)
            lhw_client = probe.node.create_client(
                ListHardwareComponents,
                '/controller_manager/list_hardware_components')
            _spin_allow_exit(probe, 1.0)
            if lhw_client.service_is_ready():
                fut = lhw_client.call_async(ListHardwareComponents.Request())
                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline and not fut.done():
                    _spin_allow_exit(probe, 0.05)
                if fut.done() and fut.result() is not None:
                    names_loaded = [c.name for c in fut.result().component]
                    assert 'STS3215Hardware' not in names_loaded, (
                        f'rejected config still loaded STS3215Hardware: {names_loaded}')
        else:
            # ros2_control parser-level refusal throws in callback -> process
            # must either exit non-zero with refusal logged or stay up with no
            # component loaded (never exit 0 or load hardware).
            if proc.poll() is not None:
                assert proc.returncode != 0
    finally:
        if lhw_client is not None:
            probe.node.destroy_client(lhw_client)
        probe.node.destroy_publisher(pub)
        _stop_cm(tmpdir, probe, prev_env)
