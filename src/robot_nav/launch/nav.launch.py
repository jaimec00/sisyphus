# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Launch the Nav2 localization + planning layer headless (PR1/PR2).

Six concerns come up here (PR3 extends PR2's five):

* ``semantic_nav`` -- the skill-level ``NavigateToLocation`` bridge that turns
  a named location into a Nav2 ``NavigateToPose`` goal and records the arrival
  (PR3/issue #135, RULING 1/D30/D36).

Localization (PR1 / issue #121, #195 profile arg ``localization``):
* ``ground_truth_odom`` -- publishes ``odom -> base_link`` TF + ``/odom``
  (RULING 3/D29); since PR2 the pose is live from the sim's ``GetBodyState``.
  Selected by ``localization:=ground_truth`` (default, unchanged).
* ``wheel_odom`` -- non-ground-truth wheel-encoder dead reckoning from
  ``/joint_states`` (omniwheel kinematics ``DeadReckoner``), selected by
  ``localization:=wheel_odom`` (#195). Integrates real wheel slip and never
  reads ground-truth body pose; ``ground_truth_odom`` is disabled in that
  profile so ``odom -> base_link`` has exactly one broadcaster.
* ``ekf_filter_node`` (``robot_localization`` ``ekf_node``) -- selected by
  ``localization:=wheel_odom_ekf``: ``wheel_odom`` runs with ``publish_tf``
  false on ``/wheel_odom`` and EKF fuses planar wheel velocities (``vx``,
  ``vy``, ``vyaw``) as the SOLE ``odom -> base_link`` TF owner and ``/odom``
  publisher (remapped from ``odometry/filtered``). IMU-ready seam for E3.
* ``map_node`` -- the lifecycle node that queries ``/world_query/get_world``,
  derives the grid, and publishes ``/map`` + the identity ``map -> odom``.
* a **real Nav2 lifecycle node**, ``nav2_map_server``, brought ACTIVE by
  ``nav2_lifecycle_manager`` -- the PR1 proof that the Nav2 lifecycle machinery
  configures and activates headless.

Planning/control (PR2 / issue #124, RULING 4):
* ``nav2_bringup``'s ``navigation.launch.py`` included with our ``nav2.yaml``:
  controller_server (MPPI, ``motion_model: Omni``), smoother_server,
  planner_server (NavFn), behavior_server, bt_navigator, waypoint_follower,
  velocity_smoother, and the navigation lifecycle manager -- the Nav2-way
  composition.  We deliberately do **not** include ``nav2_bringup``'s
  ``localization.launch.py`` / ``bringup_launch.py``: those assume map_server +
  AMCL, and our localization is ground-truth (PR1) with no scan (D36).
* ``omni_base_controller`` -- the ``/cmd_vel`` (Twist) -> 3 wheel velocities
  bridge into PR8b's ``base_velocity_controller`` (RULING 5).

``map_node`` is a lifecycle node but is *not* driven by the localization
manager: it carries its own transitions here (``configure`` then ``activate``)
via ``EmitEvent`` handlers, so its startup is explicit and observable.
``nav2_map_server`` is managed the Nav2 way, by a ``nav2_lifecycle_manager``.

``mujoco.launch.py`` includes this file, exactly as it already includes
``world.launch.py``, so the full sim bringup stands the whole Nav2 layer up
alongside the sim/control stack.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import LifecycleNode as RosLifecycleNode
from launch_ros.actions import Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition

#: Runtime directory for artifacts this launch writes (the repo's convention,
#: cf. ``mujoco.launch.py``'s derived MJCF and ``world.launch.py``'s live file).
_RUNTIME_DIR = os.path.join(os.path.expanduser('~'), '.ros')
#: The throwaway PGM the demonstration ``nav2_map_server`` loads.
_DEMO_MAP_BASE = os.path.join(_RUNTIME_DIR, 'sisyphus_nav2_demo_map')
#: The derived world document the PGM is rendered from.
DEFAULT_WORLD_STATE = os.path.join(_RUNTIME_DIR, 'sisyphus_world.json')
#: The ``nav2_map_server`` node name (a Nav2 node keeps its own name).
MAP_SERVER_NAME = 'map_server'


def _materialize_demo_pgm(world_state_path: str) -> str:
    """Render the world's derived grid to a PGM+YAML; return the YAML path.

    Run at launch-description build time so the files exist before the
    ``map_server`` node configures.  The world is read with the shipped
    ``robot_world`` seed as a fallback when the live file is not there yet (a
    bare ``ros2 launch robot_nav nav.launch.py`` should still bring the demo
    map up), and the grid comes from ``static_map`` -- the one derivation --
    so the PGM and the ``/map`` topic agree.
    """
    from robot_nav.pgm_export import export_grid
    from robot_nav.static_map import occupancy_grid_from_document
    from robot_world import default_seed_document, read_document

    document = None
    if os.path.isfile(world_state_path):
        try:
            document = read_document(world_state_path)
        except (ValueError, TypeError):
            document = None
    if document is None:
        document = default_seed_document()
    grid = occupancy_grid_from_document(document)
    os.makedirs(_RUNTIME_DIR, exist_ok=True)
    return export_grid(grid, _DEMO_MAP_BASE)


def _nav_params_path() -> str:
    """Return the installed ``params/nav.yaml`` path (PR1 localization params).

    The single home for the localization nodes' tunable parameters; the inline
    parameter dicts below carry only the launch-specific overrides the YAML
    cannot (``world_service``, ``use_sim_time``).
    """
    return os.path.join(
        get_package_share_directory('robot_nav'), 'params', 'nav.yaml')


def _nav2_params_path() -> str:
    """Return the installed ``params/nav2.yaml`` path (PR2 planning params).

    RULING 4: this is the ``params_file`` handed to nav2_bringup's
    ``navigation.launch.py`` (costmaps, NavFn, MPPI-Omni, velocity limits).
    """
    return os.path.join(
        get_package_share_directory('robot_nav'), 'params', 'nav2.yaml')


def _demo_map_server(context, *args, **kwargs):
    """Render the demo PGM from the resolved world state and return map_server.

    The demonstration ``nav2_map_server`` loads its grid from a PGM on disk,
    and that PGM must be a rendering of the *same* world the operational
    ``/map`` derives from, so the two agree.  The render therefore waits for
    the ``world_state_path`` launch configuration to resolve (the bringup and
    the acceptance test both point it at the live world file), which is why
    this is an OpaqueFunction rather than a node built at description time.
    """
    resolved = context.perform_substitution(
        LaunchConfiguration('world_state_path'))
    demo_yaml = _materialize_demo_pgm(resolved)
    return [RosLifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        name=MAP_SERVER_NAME,
        namespace='',
        output='screen',
        parameters=[{
            'yaml_filename': demo_yaml,
            'topic_name': 'nav2_map_server_derived_map',
            'frame_id': 'map',
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )]


def _emit_transition(node, transition_id):
    """Return an action that asks ``node`` to perform a lifecycle transition."""
    return EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(node),
        transition_id=transition_id,
    ))


def generate_launch_description():
    """Build the LaunchDescription for the Nav2 localization + planning layer."""
    use_sim_time = LaunchConfiguration('use_sim_time')
    world_service = LaunchConfiguration('world_service')
    nav_params = _nav_params_path()

    localization = LaunchConfiguration('localization')
    odom_node = Node(
        package='robot_nav',
        executable='ground_truth_odom',
        name='ground_truth_odom',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", localization, "' == 'ground_truth'"])),
        parameters=[nav_params, {'use_sim_time': use_sim_time}],
    )
    # wheel_odom runs in BOTH wheel_odom (owns odom->base_link TF, publishes
    # /odom directly) and wheel_odom_ekf (publish_tf=False, raw /wheel_odom feed
    # into EKF; EKF alone owns odom->base_link TF and remapped /odom output).
    # ground_truth_odom is disabled in both so odom->base_link always has
    # exactly one broadcaster on the live graph.
    wheel_odom_node = Node(
        package='robot_nav',
        executable='wheel_odom',
        name='wheel_odom',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", localization, "' == 'wheel_odom' or '",
            localization, "' == 'wheel_odom_ekf'"])),
        parameters=[nav_params, {
            'use_sim_time': use_sim_time,
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'joint_state_topic': '/joint_states',
            'odom_topic': ParameterValue(PythonExpression([
                "'/wheel_odom' if '", localization,
                "' == 'wheel_odom_ekf' else '/odom'"]), value_type=str),
            'publish_tf': ParameterValue(PythonExpression([
                "'", localization, "' == 'wheel_odom'"]), value_type=bool),
        }],
    )
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", localization, "' == 'wheel_odom_ekf'"])),
        parameters=[nav_params, {'use_sim_time': use_sim_time}],
        remappings=[('/odometry/filtered', '/odom')],
    )

    map_node = RosLifecycleNode(
        package='robot_nav',
        executable='map_node',
        name='map_node',
        namespace='',
        output='screen',
        parameters=[nav_params, {
            'world_service': world_service,
            'use_sim_time': use_sim_time,
        }],
    )

    # The /cmd_vel -> wheel-velocity bridge (RULING 5).  It publishes to the
    # PR8b base_velocity_controller; the controller is spawned by the sim
    # launch's spawners, so this node simply waits for the topic.
    omni_base_controller = Node(
        package='robot_nav',
        executable='omni_base_controller',
        name='omni_base_controller',
        output='screen',
        parameters=[nav_params, {'use_sim_time': use_sim_time}],
    )

    # The skill-level navigation bridge (PR3/issue #135, RULING 1/D30/D36): it
    # serves NavigateToLocation (a *semantic* goal: a location the world model
    # knows), resolves the name, drives Nav2's NavigateToPose, and records the
    # arrival through the world query service.  The brain never sees a pose --
    # this is the seam that keeps navigate_to(location) the same while the
    # classical track actually moves the base.
    semantic_nav = Node(
        package='robot_nav',
        executable='semantic_nav',
        name='semantic_nav',
        output='screen',
        parameters=[nav_params, {
            'world_service': world_service,
            'use_sim_time': use_sim_time,
        }],
    )

    # The real Nav2 lifecycle node: a stock ``nav2_map_server`` serving the
    # rendered map, brought up the Nav2 way by a lifecycle manager.  It is
    # built inside an OpaqueFunction so its ``yaml_filename`` is the PGM pair
    # rendered from the *resolved* ``world_state_path`` (see
    # ``_demo_map_server``), matching the operational ``/map``.
    nav2_map_server = OpaqueFunction(function=_demo_map_server)
    nav2_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': [MAP_SERVER_NAME],
            'use_sim_time': use_sim_time,
        }],
    )

    # The Nav2 planning/control stack (RULING 4): nav2_bringup's
    # navigation.launch.py with our params file.  It brings up
    # controller_server / smoother_server / planner_server / behavior_server /
    # bt_navigator / waypoint_follower / velocity_smoother and a
    # lifecycle_manager naming them (autostart), all driven the Nav2 way.
    # map_subscribe_transient_local=true so the costmaps latch our derived
    # /map.  Localization is NOT included here (it is the three nodes above).
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nav2_bringup'), 'launch',
            'navigation_launch.py'])),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': _nav2_params_path(),
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Run against /clock (the sim bringup sets true).'),
        DeclareLaunchArgument(
            'localization', default_value='ground_truth',
            choices=['ground_truth', 'wheel_odom', 'wheel_odom_ekf'],
            description=(
                'Odometry -> base_link source (#195): "ground_truth" (default, '
                'sim ground truth, D36), "wheel_odom" (non-ground-truth wheel '
                'encoder dead reckoning from /joint_states) or "wheel_odom_ekf" '
                '(robot_localization EKF on wheel_odom planar velocities).')),
        DeclareLaunchArgument(
            'world_service', default_value='/world_query/get_world',
            description='World query service the map is derived from.'),
        DeclareLaunchArgument(
            'world_state_path', default_value=DEFAULT_WORLD_STATE,
            description='Live world-state file the demo PGM is rendered from.'),
        odom_node,
        wheel_odom_node,
        ekf_node,
        map_node,
        omni_base_controller,
        semantic_nav,
        nav2_map_server,
        nav2_manager,
        navigation,
        # map_node is a lifecycle node; drive it configure -> activate as soon
        # as it is up, so a bare launch leaves localization ACTIVE.  The
        # configure is emitted on process start; the activate is emitted when
        # the node reports it has finished configuring (its state transition
        # to INACTIVE, the goal state of ``configure``).
        RegisterEventHandler(OnProcessStart(
            target_action=map_node,
            on_start=[
                _emit_transition(map_node, Transition.TRANSITION_CONFIGURE),
            ],
        )),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=map_node,
            goal_state='inactive',
            entities=[
                _emit_transition(map_node, Transition.TRANSITION_ACTIVATE),
            ],
        )),
    ])
