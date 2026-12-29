# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Graph-free tests for ``mujoco.launch.py`` ``localization`` pass-through (#195)."""

import ast
import importlib.util
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def _launch_path(pkg, name):
    return os.path.join(get_package_share_directory(pkg), 'launch', name)


def _parse_launch_ast(pkg, name):
    path = _launch_path(pkg, name)
    assert os.path.isfile(path), path
    return ast.parse(Path(path).read_text(encoding='utf-8'))


def _find_call(ast_tree, func_name, first_str_arg=None):
    found = []
    for node in ast.walk(ast_tree):
        if not isinstance(node, ast.Call):
            continue
        f = node.func
        name = getattr(f, 'id', None) or getattr(f, 'attr', None)
        if name != func_name:
            continue
        if first_str_arg is not None:
            if not node.args or not isinstance(node.args[0], ast.Constant):
                continue
            if node.args[0].value != first_str_arg:
                continue
        found.append(node)
    return found


def test_mujoco_launch_declares_localization_arg_and_choices():
    tree = _parse_launch_ast('robot_bringup', 'mujoco.launch.py')
    calls = _find_call(tree, 'DeclareLaunchArgument', 'localization')
    assert len(calls) == 1
    kw = {k.arg: k.value for k in calls[0].keywords if k.arg is not None}
    assert isinstance(kw.get('default_value'), ast.Constant)
    assert kw['default_value'].value == 'ground_truth'
    choices_node = kw.get('choices')
    assert isinstance(choices_node, (ast.List, ast.Tuple))
    choices = [e.value for e in choices_node.elts if isinstance(e, ast.Constant)]
    assert set(choices) == {'ground_truth', 'wheel_odom', 'wheel_odom_ekf'}


def test_mujoco_launch_forwards_localization_to_nav_include():
    tree = _parse_launch_ast('robot_bringup', 'mujoco.launch.py')
    includes = _find_call(tree, 'IncludeLaunchDescription')
    nav_includes = []
    for inc in includes:
        src_txt = ast.dump(inc)
        if 'nav.launch.py' in src_txt or (
                "'launch'" in src_txt and 'robot_nav' in src_txt):
            nav_includes.append(inc)
    assert len(nav_includes) == 1, len(nav_includes)

    kw = {k.arg: k.value for k in nav_includes[0].keywords if k.arg is not None}
    la = kw['launch_arguments']
    # Source writes {...}.items() -> unwrap the .items() call to its dict.
    if isinstance(la, ast.Call) and isinstance(la.func, ast.Attribute) and la.func.attr == 'items':
        la = la.func.value
    assert isinstance(la, ast.Dict)
    pairs = {
        k.value: v for k, v in zip(la.keys, la.values)
        if isinstance(k, ast.Constant) and isinstance(k.value, str)
    }
    assert {'world_state_path', 'use_sim_time', 'localization'} <= set(pairs)
    loc_val = pairs['localization']
    assert isinstance(loc_val, ast.Call)
    assert getattr(loc_val.func, 'id', None) == 'LaunchConfiguration'
    assert loc_val.args[0].value == 'localization'


def test_declared_mujoco_default_propagates_to_nav_node_conditions():
    tree = _parse_launch_ast('robot_bringup', 'mujoco.launch.py')
    calls = _find_call(tree, 'DeclareLaunchArgument', 'localization')
    kw = {k.arg: k.value for k in calls[0].keywords if k.arg is not None}
    default_loc = kw['default_value'].value

    from launch.launch_context import LaunchContext
    from launch_ros.actions import Node
    nav_path = _launch_path('robot_nav', 'nav.launch.py')
    spec = importlib.util.spec_from_file_location('mujoco_nav_loc_check', nav_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    desc = module.generate_launch_description()

    ctx = LaunchContext()
    ctx.launch_configurations['localization'] = default_loc
    states = {}
    for action in desc.entities:
        if (isinstance(action, Node) and action.node_executable
                in ('ground_truth_odom', 'wheel_odom')):
            states[action.node_executable] = bool(action.condition.evaluate(ctx))
    assert states == {'ground_truth_odom': True, 'wheel_odom': False}


def test_wheel_odom_profile_propagates_to_nav_node_conditions():
    from launch.launch_context import LaunchContext
    from launch_ros.actions import Node
    nav_path = _launch_path('robot_nav', 'nav.launch.py')
    spec = importlib.util.spec_from_file_location('mujoco_nav_wheel_check', nav_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    desc = module.generate_launch_description()

    ctx = LaunchContext()
    ctx.launch_configurations['localization'] = 'wheel_odom'
    states = {}
    for action in desc.entities:
        if (isinstance(action, Node) and action.node_executable
                in ('ground_truth_odom', 'wheel_odom')):
            states[action.node_executable] = bool(action.condition.evaluate(ctx))
    assert states == {'ground_truth_odom': False, 'wheel_odom': True}


def test_wheel_odom_ekf_profile_propagates_to_nav_node_conditions():
    from launch.launch_context import LaunchContext
    from launch_ros.actions import Node
    nav_path = _launch_path('robot_nav', 'nav.launch.py')
    spec = importlib.util.spec_from_file_location('mujoco_nav_ekf_check', nav_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    desc = module.generate_launch_description()

    ctx = LaunchContext()
    ctx.launch_configurations['localization'] = 'wheel_odom_ekf'
    states = {}
    ekf_on = None
    for action in desc.entities:
        if (isinstance(action, Node) and action.node_executable
                in ('ground_truth_odom', 'wheel_odom')):
            states[action.node_executable] = bool(action.condition.evaluate(ctx))
        if (isinstance(action, Node) and action.node_package == 'robot_localization'
                and action.node_executable == 'ekf_node'):
            ekf_on = bool(action.condition.evaluate(ctx))
    assert states == {'ground_truth_odom': False, 'wheel_odom': True}
    assert ekf_on is True
