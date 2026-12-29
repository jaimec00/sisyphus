# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The cartesian_goal node's pure logic: failure mapping, envelope, transforms.

Ruling R3 makes the *envelope pre-check* -- not an error code -- the thing that
tells ``out_of_reach`` apart from a collision, and R5 makes the plan-failure
mapping the thing that tells a collision apart from a planner timeout. Both are
pure functions by construction, so they are tested here with no ROS graph and no
MoveIt: a bug in either is a wrong answer to the acceptance criteria, and this
is the cheapest place to catch it.

The TF transform helper is also pure (it takes a built ``TransformStamped``);
its test uses a 90-degree yaw so a sign error in either the rotation or the
orientation composition shows up as a wrong vector, not just a wrong magnitude.
"""
import math

import pytest


def _target(x, y, z):
    return (x, y, z)


def _shoulder(x, y, z):
    return (x, y, z)


# -- is_out_of_reach (R3) ----------------------------------------------------

def test_reach_is_inclusive_at_the_boundary():
    """A target exactly on the reach sphere is reachable, not out of reach.

    The Mock backend compares with ``<=`` (``mock_backend._reach_offset``), so a
    strict ``>`` here is the only way the two agree; a ``>=`` would make the
    MoveIt path refuse a goal the Mock would accept.
    """
    from robot_moveit.cartesian_goal import is_out_of_reach
    assert not is_out_of_reach(_target(0.0, 0.0, 0.85), _shoulder(0.0, 0.0, 0.0),
                               0.85)


def test_target_beyond_reach_is_out_of_reach():
    from robot_moveit.cartesian_goal import is_out_of_reach
    assert is_out_of_reach(_target(0.0, 0.0, 0.86), _shoulder(0.0, 0.0, 0.0),
                           0.85)
    # A diagonal target: the check is Euclidean, not per-axis.
    assert is_out_of_reach(_target(0.5, 0.5, 0.5), _shoulder(0.0, 0.0, 0.0),
                           0.85)


def test_reach_is_measured_from_the_shoulder_not_the_base():
    """The same target is reachable from one shoulder and not the other.

    This is the property that makes the R3 pre-check mean anything: with the
    shoulders 0.36 m apart (arm.xacro's ``shoulder_offset_y``), a target on the
    left shoulder's sphere is well outside the right's.
    """
    from robot_moveit.cartesian_goal import is_out_of_reach
    right_shoulder = _shoulder(0.0, -0.18, 0.0)
    # 0.80 m from the LEFT shoulder, i.e. inside its sphere; the same point is
    # 0.80 + 0.36 = 1.16 m from the right shoulder, well outside.
    target = _target(0.0, 0.18 + 0.80, 0.0)
    assert not is_out_of_reach(target, _shoulder(0.0, 0.18, 0.0), 0.85)
    assert is_out_of_reach(target, right_shoulder, 0.85)


# -- classify_plan_failure (R5) ----------------------------------------------

def test_start_and_goal_in_collision_map_to_collision():
    from moveit_msgs.msg import MoveItErrorCodes
    from robot_moveit.cartesian_goal import STATUS_COLLISION, classify_plan_failure
    for code in (MoveItErrorCodes.START_STATE_IN_COLLISION,
                 MoveItErrorCodes.GOAL_IN_COLLISION):
        status, reason = classify_plan_failure(code, [])
        assert status == STATUS_COLLISION, (code, status)
        assert 'collision' in reason


def test_planning_failed_with_contacts_is_a_collision():
    """A bare ``-1`` with a contact list is a collision during planning."""
    from moveit_msgs.msg import MoveItErrorCodes
    from robot_moveit.cartesian_goal import STATUS_COLLISION, classify_plan_failure
    status, reason = classify_plan_failure(
        MoveItErrorCodes.PLANNING_FAILED, [object(), object()])
    assert status == STATUS_COLLISION, status
    assert 'contacts=2' in reason


def test_planning_failed_without_contacts_is_a_failure_not_a_collision():
    """The ambiguity R3 exists for: a clean ``-1`` is *not* reported as collision.

    Claiming a collision here would be a lie the caller cannot detect; the
    honest answer is FAILURE, and the envelope pre-check has already ruled out
    "unreachable" by the time this runs.
    """
    from moveit_msgs.msg import MoveItErrorCodes
    from robot_moveit.cartesian_goal import STATUS_FAILURE, classify_plan_failure
    status, reason = classify_plan_failure(MoveItErrorCodes.PLANNING_FAILED, [])
    assert status == STATUS_FAILURE, status
    assert 'collision' not in reason


# -- apply_transform ---------------------------------------------------------

def _transform(translation, yaw):
    """Build a TransformStamped with a pure-yaw rotation about z."""
    from geometry_msgs.msg import TransformStamped
    transform = TransformStamped()
    transform.header.frame_id = 'base_link'
    transform.transform.translation.x = translation[0]
    transform.transform.translation.y = translation[1]
    transform.transform.translation.z = translation[2]
    transform.transform.rotation.z = math.sin(yaw / 2.0)
    transform.transform.rotation.w = math.cos(yaw / 2.0)
    return transform


def _pose_stamped(x, y, z):
    from geometry_msgs.msg import PoseStamped
    stamped = PoseStamped()
    stamped.header.frame_id = 'world'
    stamped.pose.position.x = x
    stamped.pose.position.y = y
    stamped.pose.position.z = z
    stamped.pose.orientation.w = 1.0
    return stamped


def test_apply_transform_rotates_position_by_the_yaw():
    """A 90-degree yaw maps +x onto +y -- the sign that is easy to invert."""
    from robot_moveit.cartesian_goal import apply_transform
    result = apply_transform(
        _pose_stamped(1.0, 0.0, 0.0), _transform((0.0, 0.0, 0.0), math.pi / 2))
    assert result.pose.position.x == pytest.approx(0.0, abs=1e-9)
    assert result.pose.position.y == pytest.approx(1.0, abs=1e-9)
    assert result.pose.position.z == pytest.approx(0.0, abs=1e-9)


def test_apply_transform_adds_translation_after_rotating():
    """The translation is applied to the *rotated* point, in the target frame."""
    from robot_moveit.cartesian_goal import apply_transform
    result = apply_transform(
        _pose_stamped(1.0, 0.0, 0.0),
        _transform((10.0, 20.0, 30.0), math.pi))
    assert result.pose.position.x == pytest.approx(9.0, abs=1e-9)
    assert result.pose.position.y == pytest.approx(20.0, abs=1e-9)
    assert result.pose.position.z == pytest.approx(30.0, abs=1e-9)


def test_apply_transform_composes_orientation():
    """A 90-degree transform turns an identity pose's frame by 90 degrees."""
    from robot_moveit.cartesian_goal import apply_transform
    result = apply_transform(
        _pose_stamped(0.0, 0.0, 0.0), _transform((0.0, 0.0, 0.0), math.pi / 2))
    assert result.pose.orientation.z == pytest.approx(
        math.sin(math.pi / 4), abs=1e-9)
    assert result.pose.orientation.w == pytest.approx(
        math.cos(math.pi / 4), abs=1e-9)
    assert result.header.frame_id == 'base_link'


# -- _target_is_identifiable -------------------------------------------------

def test_target_identification_uses_the_explicit_switch():
    """Identification is an explicit flag, not an empty-pose sentinel.

    A default-constructed Pose is a *valid* pose (unit quaternion), so it could
    never serve as "not given"; this asserts the flag is what decides, and that
    an object id alone is enough.
    """
    from robot_moveit_ros_interfaces.srv import CartesianGoal
    from robot_moveit.cartesian_goal import _target_is_identifiable

    request = CartesianGoal.Request()
    assert not _target_is_identifiable(request)

    request.object_id = 'mug_1'
    assert _target_is_identifiable(request)

    by_pose = CartesianGoal.Request()
    by_pose.use_target_pose = True
    assert _target_is_identifiable(by_pose)


# -- the issue #155 orientation constraints (R5) -----------------------------

def test_as_axis_normalises_and_treats_junk_as_disabled():
    """An unset/garbage parameter means "no constraint", never a bad goal.

    The parameter arrives from a launch file or a runtime ``set_parameters``
    call, so "empty" must be the disabled state and a malformed value must
    degrade to it -- an unparseable array turning a valid goal into a failure
    would be a much worse behaviour than ignoring the constraint.
    """
    from robot_moveit.cartesian_goal import _as_axis

    assert _as_axis([]) is None
    assert _as_axis(None) is None
    assert _as_axis([0.0, 0.0]) is None
    assert _as_axis([0.0, 0.0, 0.0]) is None
    assert _as_axis([0.0, 0.0, -2.0]) == (0.0, 0.0, -1.0)
    scaled = _as_axis([3.0, 0.0, 0.0])
    assert scaled == (1.0, 0.0, 0.0)


def test_as_seed_accepts_the_joint_vector_length_not_three():
    """A seed is one number per arm joint -- five, not the offset's three.

    Regression guard for a real bug (issue #155 resume-6): ``refine_seed`` was
    parsed with :func:`_as_offset`, which returns ``None`` for anything that is
    not exactly three numbers, so a five-joint seed was silently discarded and
    every goal fell back to the quantised FK grid. The seeded continuous path
    never ran at all -- the parameter looked set (the ``set_parameters`` call
    succeeded) and the search simply ignored it.
    """
    from robot_moveit.cartesian_goal import _as_offset, _as_seed

    seed = [0.1, 1.3, 2.2, -1.1, -0.2]
    assert _as_seed(seed) == tuple(seed)
    assert _as_seed([0.0]) == (0.0,)
    assert _as_seed(None) is None
    assert _as_seed([]) is None
    assert _as_seed(['nope']) is None
    # ... and the offset parser still means "a point on the tool": exactly 3.
    assert _as_offset(seed) is None
    assert _as_offset([0.15, 0.03, 0.0]) == (0.15, 0.03, 0.0)


def test_axes_match_is_signed_for_approach_and_absolute_for_grasp():
    """A gripper pointing *up* is not a top-down approach; the jaws are symmetric.

    The approach axis is the direction the jaws point, so its sign is
    meaningful; the jaw-separation axis is a line, so both signs are the same
    grasp. Getting this backwards would accept an upside-down grasp (or reject
    half the valid ones).
    """
    from robot_moveit.cartesian_goal import _axes_match

    identity = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
    down = (0.0, 0.0, -1.0)
    y_axis = (0.0, 1.0, 0.0)

    # local +x -> +x: not a top-down approach
    assert not _axes_match(identity, down, None, 0.9)
    # local +z -> +z aligns with the requested jaw axis
    assert _axes_match(identity, None, y_axis, 0.9) is False
    assert _axes_match(identity, None, (0.0, 0.0, 1.0), 0.9)
    # the jaw axis is a line: the opposite sign is accepted
    assert _axes_match(identity, None, (0.0, 0.0, -1.0), 0.9)
    # and no constraint at all is always satisfied
    assert _axes_match(identity, None, None, 0.9)

    flipped = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, -1.0]]
    assert not _axes_match(flipped, (0.0, 0.0, -1.0), None, 0.9)


def test_status_codes_match_the_documented_wire_contract():
    """Callers branch on these numbers; the .srv documents 0..3 in this order."""
    from robot_moveit.cartesian_goal import (
        STATUS_COLLISION,
        STATUS_FAILURE,
        STATUS_OUT_OF_REACH,
        STATUS_SUCCESS,
    )

    assert (STATUS_SUCCESS, STATUS_OUT_OF_REACH, STATUS_COLLISION,
            STATUS_FAILURE) == (0, 1, 2, 3)


def test_orientation_error_is_zero_for_the_same_rotation_and_bounded():
    """The tie-break's metric: 0 for the same orientation, pi at most.

    Compared up to sign (``q`` and ``-q`` are the same orientation) -- without
    that, the search would chase a phantom 360 deg difference.
    """
    from robot_moveit.cartesian_goal import _matrix_to_quaternion, _orientation_error

    identity = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
    quaternion = _matrix_to_quaternion(identity)
    assert quaternion == pytest.approx((0.0, 0.0, 0.0, 1.0))
    assert _orientation_error(identity, quaternion) == pytest.approx(0.0)
    assert _orientation_error(identity, (0.0, 0.0, 0.0, -1.0)) == pytest.approx(0.0)
    assert _orientation_error(
        identity, (1.0, 0.0, 0.0, 0.0)) == pytest.approx(math.pi)

    # a 90 deg yaw about z: the matrix -> quaternion round trip must agree with
    # the closed form, or the tie-break is measuring the wrong angle.
    yaw = math.pi / 2
    rotated = [[math.cos(yaw), -math.sin(yaw), 0],
               [math.sin(yaw), math.cos(yaw), 0],
               [0, 0, 1.0]]
    q = _matrix_to_quaternion(rotated)
    assert q == pytest.approx(
        (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)), abs=1e-9)
    assert _orientation_error(rotated, quaternion) == pytest.approx(yaw)


def _parent_map(edges):
    parents = {}
    for _name, parent, child in edges:
        assert child not in parents, f'frame {child} has two parents'
        parents[child] = parent
    return parents


def _reachable_from_root(edges, root):
    children = {}
    for _name, parent, child in edges:
        children.setdefault(parent, set()).add(child)
    seen = {root}
    frontier = [root]
    while frontier:
        current = frontier.pop()
        for child in children.get(current, ()):
            if child not in seen:
                seen.add(child)
                frontier.append(child)
    return seen


def _load_execution_launch():
    import importlib.util
    import os
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory('robot_moveit')
    path = os.path.join(share, 'launch', 'moveit_execution.launch.py')
    spec = importlib.util.spec_from_file_location(
        'moveit_execution_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_tf_plan_without_nav_connects_world_to_base_at_origin():
    edges = _load_execution_launch().static_tf_plan(False)

    assert edges == [
        ('world_to_map', 'world', 'map'),
        ('map_to_base_link', 'map', 'base_link'),
    ]
    assert _parent_map(edges) == {'map': 'world', 'base_link': 'map'}
    assert _reachable_from_root(edges, 'world') == {
        'world', 'map', 'base_link'}


def test_tf_plan_with_nav_leaves_base_edge_to_live_odom_chain():
    edges = _load_execution_launch().static_tf_plan(True)

    assert edges == [('world_to_map', 'world', 'map')]
    assert all(child != 'base_link' for _n, _p, child in edges)


def test_tf_plan_with_nav_combines_into_one_parented_live_tree():
    static_edges = _load_execution_launch().static_tf_plan(True)
    live_edges = [
        ('map_to_odom', 'map', 'odom'),
        ('odom_to_base_link', 'odom', 'base_link'),
    ]
    combined = static_edges + live_edges

    parents = _parent_map(combined)
    assert parents == {
        'map': 'world', 'odom': 'map', 'base_link': 'odom'}
    assert _reachable_from_root(combined, 'world') == {
        'world', 'map', 'odom', 'base_link'}


def test_tf_plan_bool_parsing_matches_launch_boolean_strings():
    module = _load_execution_launch()

    assert [module._nav_enabled(v) for v in ('true', 'True', '1', 'yes')] == \
        [True] * 4
    assert [module._nav_enabled(v) for v in ('false', 'False', '0', '')] == \
        [False] * 4


def test_accept_seeded_candidate_default_requires_goal_tolerance():
    """With prefer_local_seed_goal off, behavior is identical to pre-flag node."""
    from robot_moveit.cartesian_goal import accept_seeded_candidate
    assert accept_seeded_candidate(0.015, 0.02, False) is True
    assert accept_seeded_candidate(0.03, 0.02, False) is False
    assert accept_seeded_candidate(0.03, 0.02, False, max_local_residual_m=0.06) is False


def test_accept_seeded_candidate_prefer_local_bounded_stall_only():
    """Opt-in keeps smooth local steps only within tight goal residual."""
    from robot_moveit.cartesian_goal import accept_seeded_candidate
    assert accept_seeded_candidate(0.015, 0.02, True) is True
    assert accept_seeded_candidate(0.019, 0.02, True) is True
    # 3 cm and 6 cm short stalls must NOT be reported ok via local path:
    assert accept_seeded_candidate(0.03, 0.02, True) is False
    assert accept_seeded_candidate(0.055, 0.02, True) is False
    assert accept_seeded_candidate(0.09, 0.02, True) is False
    assert accept_seeded_candidate(float('nan'), 0.02, True) is False
    assert accept_seeded_candidate(float('inf'), 0.02, True) is False
    # Explicit caller override still honoured:
    assert accept_seeded_candidate(
        0.03, 0.02, True, max_local_residual_m=0.06) is True


def test_quaternion_to_axis_angle_and_local_defaults_are_pure_and_tight():
    """Pin shortest-hemisphere log map and tight 0.02 m local residual cap."""
    import math as _m
    from robot_moveit.cartesian_goal import (
        DEFAULT_GOAL_TOLERANCE_M,
        DEFAULT_LOCAL_ORIENTATION_WEIGHT_M_PER_RAD,
        DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M,
        DLS_LOCAL_BOUND_MARGIN_RAD,
        quaternion_to_axis_angle,
    )
    assert 0.0 < DLS_LOCAL_BOUND_MARGIN_RAD < 0.05
    assert DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M == DEFAULT_GOAL_TOLERANCE_M
    assert DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M == pytest.approx(0.02)
    assert DEFAULT_LOCAL_ORIENTATION_WEIGHT_M_PER_RAD > 0.0
    assert quaternion_to_axis_angle((0.0, 0.0, 0.0, 1.0)) == (0.0, 0.0, 0.0)
    q90 = (0.0, 0.0, _m.sin(_m.pi / 4), _m.cos(_m.pi / 4))
    got = quaternion_to_axis_angle(q90)
    assert got[0] == pytest.approx(0.0, abs=1e-12)
    assert got[1] == pytest.approx(0.0, abs=1e-12)
    assert got[2] == pytest.approx(_m.pi / 2, abs=1e-12)
    # Same rotation with negative-w quaternion -> identical shortest log vector.
    q_neg = tuple(-v for v in q90)
    got_neg = quaternion_to_axis_angle(q_neg)
    assert got_neg == pytest.approx(got, abs=1e-12)
    # Zero quaternion safe -> zero vector.
    assert quaternion_to_axis_angle((0.0, 0.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)


def test_select_local_branch_candidate_picks_smallest_excursion_not_grid_jump():
    """Smallest-dq valid local step wins over larger-dq tighter-residual step."""
    from robot_moveit.cartesian_goal import select_local_branch_candidate

    seed = [0.0, 1.0, 1.5, -0.5, 0.2]
    c1 = [0.05, 1.0, 1.5, -0.5, 0.2]      # dq 0.05, residual 0.018
    c2 = [0.0, 1.0, 1.5, -0.5, 0.35]     # dq 0.15, residual 0.010
    c3 = [0.0, 1.0, 1.5, -0.5, 1.5]      # dq 1.3 (> cap 0.8) -> ineligible
    picked = select_local_branch_candidate(
        [(c2, 0.010), (c3, 0.005), (c1, 0.018)],
        seed, 0.02, 0.02, 0.8)
    assert picked is not None
    q_pick, d_pick, dq_pick = picked
    assert q_pick == c1 and d_pick == 0.018
    assert abs(dq_pick - 0.05) < 1e-12


def test_select_local_branch_candidate_enforces_residual_and_excursion_caps():
    """No candidate within caps returns None (never falls back to far grid)."""
    from robot_moveit.cartesian_goal import select_local_branch_candidate

    seed = [0.1, 1.0, 1.5, -0.5, 0.2]
    # All residuals > 0.02 cap (0.021, 0.03) -> refused.
    assert select_local_branch_candidate(
        [([0.11, 1.0, 1.5, -0.5, 0.2], 0.021),
         ([0.1, 1.0, 1.5, -0.5, 0.2], 0.03)],
        seed, 0.02, 0.02, 0.8) is None
    # Residual ok but excursion 0.81 > 0.8 cap -> refused.
    assert select_local_branch_candidate(
        [([0.91, 1.0, 1.5, -0.5, 0.2], 0.01)], seed, 0.02, 0.02, 0.8) is None
    # Non-finite residuals refused.
    assert select_local_branch_candidate(
        [([0.1, 1.0, 1.5, -0.5, 0.2], float('nan')),
         ([0.1, 1.0, 1.5, -0.5, 0.2], float('inf'))],
        seed, 0.02, 0.02, 0.8) is None
    # None-cap sanity constants stay as pinned:
    from robot_moveit.cartesian_goal import (
        DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M, MAX_LOCAL_FALLBACK_DQ_RAD)
    assert DEFAULT_LOCAL_SEED_MAX_RESIDUAL_M == pytest.approx(0.02)
    assert MAX_LOCAL_FALLBACK_DQ_RAD == pytest.approx(0.8)


def test_orientation_hold_float_epsilon_tiny_not_loosening_cone():
    """Boundary tolerance absorbs float noise (<1e-9 rad) only."""
    import math
    from robot_moveit.cartesian_goal import (
        DLS_HOLD_EPS_RAD, _within_orientation_hold)

    assert 0.0 < DLS_HOLD_EPS_RAD < 1e-7

    def z_rot(rad):
        c, s = math.cos(rad), math.sin(rad)
        return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]

    hold = math.radians(5.0)
    ref_q = (0.0, 0.0, 0.0, 1.0)
    assert _within_orientation_hold(z_rot(hold), ref_q, hold, ref_q)
    assert not _within_orientation_hold(
        z_rot(hold + 1e-6), ref_q, hold, ref_q)


def test_multi_start_dls_iteration_budget_bounded():
    """Multi-start inner DLS iteration budget is bounded well below single-start."""
    from robot_moveit.cartesian_goal import (
        DLS_ITERATIONS, DLS_MULTI_START_ITERATIONS)
    assert 10 <= DLS_MULTI_START_ITERATIONS <= 60
    assert DLS_MULTI_START_ITERATIONS < DLS_ITERATIONS


def test_select_local_branch_candidate_min_dq_excludes_trivial_near_seed():
    """Optional min_dq_rad refuses unchanged/near-seed trivial plan candidates."""
    from robot_moveit.cartesian_goal import select_local_branch_candidate

    seed = [0.0, 1.0, 1.5, -0.5, 0.0]
    near_seed = ([0.002, 1.0, 1.5, -0.5, 0.0], 0.010)  # dq=0.002 < 0.012
    moved_cand = ([0.04, 1.02, 1.5, -0.5, 0.0], 0.012)  # dq=0.04 >= 0.012
    # Default min_dq_rad=0.0 keeps legacy smallest-excursion choice:
    picked_default = select_local_branch_candidate(
        [near_seed, moved_cand], seed, 0.02, 0.02, 0.8)
    assert picked_default is not None
    assert picked_default[2] == 0.002

    # With min_dq_rad=0.012 near-seed candidate refused, real-motion candidate picked:
    picked = select_local_branch_candidate(
        [near_seed, moved_cand], seed, 0.02, 0.02, 0.8, min_dq_rad=0.012)
    assert picked is not None and picked[2] == pytest.approx(0.04)

    # All candidates below min_dq_rad -> None (clean IK fail, no trivial plan):
    assert select_local_branch_candidate(
        [near_seed], seed, 0.02, 0.02, 0.8, min_dq_rad=0.012) is None
