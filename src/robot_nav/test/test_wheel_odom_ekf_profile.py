# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Graph-free and isolated-node tests for ``localization:=wheel_odom_ekf`` (#195).

Pins single ``odom -> base_link`` TF ownership (EKF owns TF + ``/odom``; raw
``wheel_odom`` publishes ``/wheel_odom`` with ``publish_tf=False`` and no
``ground_truth_odom``), velocity-only EKF fusion config, and ``WheelOdomNode``
``publish_tf`` / ``wz`` velocity estimation behavior on an isolated context.
"""

import ast
import importlib.util
import os
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
import yaml


def _share_path(rel):
    p = os.path.join(get_package_share_directory('robot_nav'), rel)
    assert os.path.isfile(p), p
    return p


def _load_nav_desc():
    spec = importlib.util.spec_from_file_location(
        'nav_launch_ekf_ut', _share_path('launch/nav.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.generate_launch_description()


def _ctx_for(profile):
    from launch.launch_context import LaunchContext
    ctx = LaunchContext()
    ctx.launch_configurations['localization'] = profile
    return ctx


def test_ekf_node_declared_exclusive_with_remapped_odom_output():
    from launch_ros.actions import Node
    desc = _load_nav_desc()
    ekf_nodes = [
        a for a in desc.entities
        if isinstance(a, Node) and a.node_package == 'robot_localization'
        and a.node_executable == 'ekf_node'
    ]
    assert len(ekf_nodes) == 1
    ekf = ekf_nodes[0]
    assert ekf.condition is not None
    assert bool(ekf.condition.evaluate(_ctx_for('ground_truth'))) is False
    assert bool(ekf.condition.evaluate(_ctx_for('wheel_odom'))) is False
    assert bool(ekf.condition.evaluate(_ctx_for('wheel_odom_ekf'))) is True

    tree = ast.parse(Path(_share_path('launch/nav.launch.py')).read_text())
    found_names, found_remaps = [], []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'Node':
            kw = {k.arg: k.value for k in node.keywords if k.arg is not None}
            exe = kw.get('executable')
            if isinstance(exe, ast.Constant) and exe.value == 'ekf_node':
                nm = kw['name']
                found_names.append(nm.value if isinstance(nm, ast.Constant) else None)
                rm = kw.get('remappings')
                assert isinstance(rm, ast.List) and len(rm.elts) == 1
                pair = rm.elts[0]
                assert isinstance(pair, ast.Tuple) and len(pair.elts) == 2
                found_remaps.append((
                    pair.elts[0].value, pair.elts[1].value))
    assert found_names == ['ekf_filter_node']
    assert found_remaps == [('/odometry/filtered', '/odom')]


def test_wheel_odom_ekf_mode_wheel_node_params_via_source_ast():
    """nav.launch.py wires publish_tf False and /wheel_odom in wheel_odom_ekf."""
    text = Path(_share_path('launch/nav.launch.py')).read_text()
    tree = ast.parse(text)
    from launch.substitutions import PythonExpression
    from launch_ros.parameter_descriptions import ParameterValue
    ctx_ekf = _ctx_for('wheel_odom_ekf')
    ctx_w = _ctx_for('wheel_odom')

    seen = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'Node':
            kw = {k.arg: k.value for k in node.keywords if k.arg is not None}
            exe = kw.get('executable')
            if not (isinstance(exe, ast.Constant) and exe.value == 'wheel_odom'):
                continue
            params = kw['parameters']
            assert isinstance(params, ast.List) and len(params.elts) == 2
            d = params.elts[1]
            assert isinstance(d, ast.Dict)
            kv = {
                k.value: v for k, v in zip(d.keys, d.values)
                if isinstance(k, ast.Constant)
            }
            for key in ('publish_tf', 'odom_topic'):
                assert key in kv
                pv = kv[key]
                assert isinstance(pv, ast.Call)
                assert getattr(pv.func, 'id', None) == 'ParameterValue'
                expr_call = pv.args[0]
                assert getattr(expr_call.func, 'id', None) == 'PythonExpression'
                parts = []
                for e in expr_call.args[0].elts:
                    if isinstance(e, ast.Constant):
                        parts.append(e.value)
                    elif isinstance(e, ast.Name) and e.id == 'localization':
                        parts.append(_lc('localization'))
                    else:
                        assert getattr(e.func, 'id', None) == 'LaunchConfiguration'
                        parts.append(_lc(e.args[0].value))
                vtype_name = pv.keywords[0].arg if pv.keywords else None
                assert vtype_name == 'value_type'
                vtype = bool if key == 'publish_tf' else str
                obj = ParameterValue(PythonExpression(parts), value_type=vtype)
                seen.append((key, obj.evaluate(ctx_ekf), obj.evaluate(ctx_w)))
    out = {k: (v_ekf, v_w) for k, v_ekf, v_w in seen}
    assert out['publish_tf'] == (False, True), out
    assert out['odom_topic'] == ('/wheel_odom', '/odom'), out


def _lc(name):
    from launch.substitutions import LaunchConfiguration
    return LaunchConfiguration(name)


def test_nav_yaml_ekf_config_fuses_planar_velocity_only():
    data = yaml.safe_load(Path(_share_path('params/nav.yaml')).read_text())
    cfg = data['ekf_filter_node']['ros__parameters']
    assert cfg['world_frame'] == 'odom'
    assert cfg['publish_tf'] is True
    assert cfg['two_d_mode'] is True
    assert cfg['odom0'] == '/wheel_odom'
    assert cfg['frequency'] == 30.0
    c = cfg['odom0_config']
    assert len(c) == 15 and all(isinstance(v, bool) for v in c)
    assert [i for i, v in enumerate(c) if v] == [6, 7, 11]  # vx, vy, vyaw only


def test_package_declares_robot_localization_exec_depend():
    tree = ElementTree.parse(_share_path('package.xml'))
    deps = {
        el.text.strip() for el in tree.getroot()
        if el.tag in ('exec_depend', 'depend') and el.text
    }
    assert 'robot_localization' in deps


class _Recorder:
    def __init__(self):
        self.items = []

    def sendTransform(self, msg):
        self.items.append(msg)

    def publish(self, msg):
        self.items.append(msg)


def _joint_msg(stamp_s, positions, names):
    from sensor_msgs.msg import JointState
    msg = JointState()
    msg.header.stamp.sec = int(stamp_s)
    msg.header.stamp.nanosec = int(round((stamp_s - int(stamp_s)) * 1e9))
    msg.name = list(names)
    msg.position = list(positions)
    return msg


def test_wheel_odom_node_publish_tf_and_wz_on_isolated_context():
    import rclpy
    from rclpy.context import Context
    from rclpy.parameter import Parameter
    from robot_nav.odom_dead_reckoning import wheel_jacobian, WHEEL_JOINT_NAMES
    from robot_nav.wheel_odom_node import WheelOdomNode
    import numpy as np

    ctx = Context()
    rclpy.init(context=ctx)
    try:
        # A) publish_tf=False: TF suppressed, topic still flows, wz correct.
        node = WheelOdomNode(
            context=ctx,
            parameter_overrides=[
                Parameter('publish_tf', Parameter.Type.BOOL, False),
                Parameter('odom_topic', Parameter.Type.STRING, '/wheel_odom'),
            ])
        try:
            assert node.get_parameter('publish_tf').value is False
            assert node.get_parameter('odom_topic').value == '/wheel_odom'
            tf_rec, pub_rec = _Recorder(), _Recorder()
            node._tf, node._pub = tf_rec, pub_rec

            # Pure yaw-rate wheel velocities for wz = 1.0 rad/s via 3x3 IK matrix.
            w_v = wheel_jacobian() @ np.array([0.0, 0.0, 1.0])
            q0 = [0.0, 0.0, 0.0]
            q1 = (np.array(q0) + w_v * 0.1).tolist()
            node._on_joint_states(_joint_msg(100.0, q0, WHEEL_JOINT_NAMES))
            node._on_joint_states(_joint_msg(100.1, q1, WHEEL_JOINT_NAMES))

            assert tf_rec.items == []  # zero TF broadcasts with publish_tf=False
            assert len(pub_rec.items) == 2
            last = pub_rec.items[-1]
            assert abs(last.twist.twist.angular.z - 1.0) < 0.1, (
                last.twist.twist.angular.z)
            assert abs(last.twist.twist.linear.x) < 0.05
            assert abs(last.twist.twist.linear.y) < 0.05
            assert last.twist.covariance[0] > 0.0
            assert last.twist.covariance[35] > 0.0
        finally:
            node.destroy_node()

        # B) default publish_tf=True unchanged: TF + topic both published.
        node2 = WheelOdomNode(context=ctx)
        try:
            assert node2.get_parameter('publish_tf').value is True
            tf_rec2, pub_rec2 = _Recorder(), _Recorder()
            node2._tf, node2._pub = tf_rec2, pub_rec2
            node2._on_joint_states(_joint_msg(101.0, [0.0, 0.0, 0.0], WHEEL_JOINT_NAMES))
            node2._on_joint_states(_joint_msg(101.1, [0.2, 0.2, 0.2], WHEEL_JOINT_NAMES))
            # One TF per joint message when publish_tf=True (both callbacks).
            assert len(tf_rec2.items) == 2
            assert len(pub_rec2.items) == 2
        finally:
            node2.destroy_node()
    finally:
        ctx.try_shutdown()
