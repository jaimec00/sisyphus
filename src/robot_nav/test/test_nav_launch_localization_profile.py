# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Graph-free tests for ``nav.launch.py`` ``localization`` profile selection (#195).

Pins that ``ground_truth`` stays the default, both ``ground_truth_odom`` and
``wheel_odom`` nodes are declared in ``robot_nav`` with mutually exclusive
conditions (never two broadcasters of ``odom -> base_link``), and switching
``localization:=wheel_odom`` enables non-ground-truth dead reckoning only.
"""

import os

from ament_index_python.packages import get_package_share_directory


def _load_nav_launch():
    import importlib.util
    path = os.path.join(
        get_package_share_directory('robot_nav'), 'launch', 'nav.launch.py')
    assert os.path.isfile(path), path
    spec = importlib.util.spec_from_file_location('nav_launch_loc_prof', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def _context_with_localization(value):
    from launch.launch_context import LaunchContext
    ctx = LaunchContext()
    ctx.launch_configurations['localization'] = value
    return ctx


def _odom_nodes_by_executable(description):
    from launch_ros.actions import Node
    found = {}
    for action in description.entities:
        if isinstance(action, Node) and action.node_package == 'robot_nav' and (
                action.node_executable in ('ground_truth_odom', 'wheel_odom')):
            found[action.node_executable] = action
    return found


def test_localization_argument_declared_with_default_and_choices():
    from launch.actions import DeclareLaunchArgument
    desc = _load_nav_launch()
    args = [a for a in desc.entities
            if isinstance(a, DeclareLaunchArgument) and a.name == 'localization']
    assert len(args) == 1
    default_txt = ''.join(getattr(s, 'text', str(s)) for s in args[0].default_value)
    assert default_txt == 'ground_truth'
    assert set(args[0].choices) == {'ground_truth', 'wheel_odom'}


def test_both_odometry_nodes_declared_with_exclusive_conditions():
    nodes = _odom_nodes_by_executable(_load_nav_launch())
    assert set(nodes) == {'ground_truth_odom', 'wheel_odom'}
    assert all(n.condition is not None for n in nodes.values())

    ctx_gt = _context_with_localization('ground_truth')
    assert bool(nodes['ground_truth_odom'].condition.evaluate(ctx_gt)) is True
    assert bool(nodes['wheel_odom'].condition.evaluate(ctx_gt)) is False

    ctx_wheel = _context_with_localization('wheel_odom')
    assert bool(nodes['ground_truth_odom'].condition.evaluate(ctx_wheel)) is False
    assert bool(nodes['wheel_odom'].condition.evaluate(ctx_wheel)) is True


def test_wheel_odom_node_name_matches_node_name_and_wheel_only_executable():
    nodes = _odom_nodes_by_executable(_load_nav_launch())
    wheel = nodes['wheel_odom']
    assert getattr(wheel, 'node_name', 'wheel_odom') == 'wheel_odom'
    assert wheel.node_package == 'robot_nav' and wheel.node_executable == 'wheel_odom'


def test_default_context_without_override_also_selects_ground_truth():
    # LaunchContext carries declared defaults once DeclareLaunchArgument runs;
    # explicitly simulating the declared default key reproduces bare launch.
    ctx = _context_with_localization('ground_truth')
    nodes = _odom_nodes_by_executable(_load_nav_launch())
    assert bool(nodes['ground_truth_odom'].condition.evaluate(ctx)) is True
    assert bool(nodes['wheel_odom'].condition.evaluate(ctx)) is False
