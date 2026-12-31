# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for pure surface hand-off planner (``surface_handoff.py``, #192)."""

import math

import pytest

from robot_moveit.surface_handoff import (
    compute_handoff_pose,
    handoff_clearance_reason,
    handoff_reach_reason,
    plan_surface_handoff,
    quaternion_yaw_xyzw,
    support_footprint_from_object,
    SupportFootprint,
)


def _square_support(**kw):
    kw.setdefault('name', 'counter_top')
    kw.setdefault('center_x', 0.4)
    kw.setdefault('center_y', -0.25)
    kw.setdefault('top_z', 0.85)
    kw.setdefault('size_x', 0.60)
    kw.setdefault('size_y', 0.60)
    return SupportFootprint(**kw)


def test_box_and_cylinder_support_top_and_extent_math():
    # Counter label box (0.60, 0.60, 0.90): top at center_z + 0.45.
    fp = support_footprint_from_object('counter_obj', 'counter', (0.4, -0.3, 0.4))
    assert fp.top_z == pytest.approx(0.85)
    assert fp.size_x == pytest.approx(0.60) and fp.size_y == pytest.approx(0.60)
    assert (fp.center_x, fp.center_y) == (0.4, -0.3)

    # Mug cylinder (radius 0.04, height 0.10): top at center_z + 0.05, 8 cm wide.
    cup = support_footprint_from_object('mug_obj', 'mug', (0.2, 0.1, 0.85))
    assert cup.top_z == pytest.approx(0.90)
    assert cup.size_x == pytest.approx(0.08) and cup.size_y == pytest.approx(0.08)


def test_rest_height_identity_matches_lower_loop_support_top_formula():
    fp = _square_support()
    rest_h = 0.025  # remote REST_HALF_HEIGHT_M
    pose, err = compute_handoff_pose(fp, rest_half_height_m=rest_h)
    assert err == ''
    assert pose is not None
    (x, y, z), _q = pose
    # Lower loop computes support_top = target_z - REST_HALF_HEIGHT_M.
    assert z - rest_h == pytest.approx(fp.top_z, abs=1e-12)
    # Footprint centre is first candidate for unrotated default prefer_xy.
    assert x == pytest.approx(fp.center_x) and y == pytest.approx(fp.center_y)


def test_interior_margin_keeps_every_candidate_inset_from_all_edges():
    fp = _square_support(yaw_rad=math.radians(37.0))
    margin = 0.08
    seen = []

    def _check(pose_pair, top_z):
        x, y = pose_pair[0][:2]
        u, v = fp.world_to_local_xy(x, y)
        seen.append((u, v))
        return False, 'reject all to enumerate'

    pose, err = compute_handoff_pose(
        fp, rest_half_height_m=0.025, interior_margin_m=margin,
        grid_divisions=7, check_pose=_check)
    assert pose is None and '49 checked by reach/clearance' in err
    assert len(seen) == 7 * 7  # odd grid -> 49 unique interior candidates
    u_lim = fp.size_x / 2.0 - margin
    v_lim = fp.size_y / 2.0 - margin
    for u, v in seen:
        assert abs(u) <= u_lim + 1e-12 and abs(v) <= v_lim + 1e-12
    # Every candidate lies strictly away from pad edges by >= margin in local axes.
    for u, v in seen:
        assert (fp.size_x / 2.0 - abs(u)) >= margin - 1e-12
        assert (fp.size_y / 2.0 - abs(v)) >= margin - 1e-12


def test_too_small_interior_margin_returns_explicit_refusal_not_edge_pose():
    fp = _square_support(size_x=0.12, size_y=0.12)
    pose, err = compute_handoff_pose(
        fp, rest_half_height_m=0.025, interior_margin_m=0.08)
    assert pose is None and 'too small' in err and 'margin' in err


def test_check_pose_first_accepted_candidate_wins_and_order_is_deterministic():
    fp = _square_support()
    calls = []

    def _only_pref_east_accepted(pose_pair, top_z):
        calls.append(pose_pair[0])
        return (pose_pair[0][0] >= fp.center_x + 0.05), 'east or out_of_reach'

    p1, e1 = compute_handoff_pose(
        fp, rest_half_height_m=0.025, grid_divisions=5,
        check_pose=_only_pref_east_accepted)
    assert e1 == '' and p1 is not None
    assert p1[0][0] >= fp.center_x + 0.05
    assert len(calls) >= 2
    # Every checked candidate before the winner was rejected (< threshold).
    assert all(p[0] < fp.center_x + 0.05 for p in calls[:-1])
    assert calls[-1] == p1[0]

    # Re-running with identical inputs is byte-identical (deterministic order).
    calls.clear()
    p2, e2 = compute_handoff_pose(
        fp, rest_half_height_m=0.025, grid_divisions=5,
        check_pose=_only_pref_east_accepted)
    assert p2 == p1 and e2 == '' and len(calls) > 1


def test_prefer_xy_orders_candidates_nearest_preference_point_first():
    fp = _square_support()
    calls = []

    def _record_all(pose_pair, _tz):
        calls.append(pose_pair[0][:2])
        return False, 'try next'

    compute_handoff_pose(
        fp, rest_half_height_m=0.025, prefer_xy=(fp.center_x + 0.2, fp.center_y),
        interior_margin_m=0.08, grid_divisions=5, check_pose=_record_all)
    # Closest candidate to prefer_xy (east side) is not the footprint centre.
    first_x, first_y = calls[0]
    assert first_x > fp.center_x
    assert abs(first_y - fp.center_y) < 1e-9
    assert (first_x, first_y) in calls  # non-degenerate interior candidate


def test_avoid_positions_skips_overcrowded_spots_and_reports_skip_count():
    fp = _square_support()
    # Block centre with an existing object at exact centre, radius 0.06 m.
    pose, err = compute_handoff_pose(
        fp, rest_half_height_m=0.025, interior_margin_m=0.10,
        avoid_positions_xy=[(fp.center_x, fp.center_y)], avoid_radius_m=0.06)
    assert err == '' and pose is not None
    d = math.hypot(pose[0][0] - fp.center_x, pose[0][1] - fp.center_y)
    assert d >= 0.06

    # Block EVERYTHING (radius 10 m) -> clean refusal reporting avoid skip count.
    none_pose, err_all = compute_handoff_pose(
        fp, rest_half_height_m=0.025, avoid_positions_xy=[(fp.center_x, fp.center_y)],
        avoid_radius_m=10.0)
    assert none_pose is None and 'skipped near 1 existing objects' in err_all


def test_quaternion_normalized_and_all_zero_quaternion_rejected():
    fp = _square_support()
    pose, err = compute_handoff_pose(
        fp, rest_half_height_m=0.025, orientation_xyzw=(0.0, 0.0, 0.0, 2.0))
    assert err == '' and pose[1] == (0.0, 0.0, 0.0, 1.0)

    with pytest.raises(ValueError, match='non-zero'):
        compute_handoff_pose(
            fp, rest_half_height_m=0.025, orientation_xyzw=(0.0, 0.0, 0.0, 0.0))


def test_invalid_arguments_raise_valueerror():
    fp = _square_support()
    with pytest.raises(ValueError):
        compute_handoff_pose(fp, rest_half_height_m=0.0)
    with pytest.raises(ValueError):
        compute_handoff_pose(fp, rest_half_height_m=-0.02)
    with pytest.raises(ValueError):
        compute_handoff_pose(fp, rest_half_height_m=0.025, grid_divisions=4)
    with pytest.raises(ValueError):
        compute_handoff_pose(fp, rest_half_height_m=0.025, interior_margin_m=-1.0)
    with pytest.raises(ValueError):
        SupportFootprint('x', 0, 0, 0, -0.5, 0.4)


def test_unrotated_world_to_local_roundtrip_with_yaw():
    fp = SupportFootprint('rot', 0.3, -0.1, 0.9, 0.5, 0.4, yaw_rad=0.7)
    x, y = fp.local_to_world_xy(0.15, -0.12)
    u, v = fp.world_to_local_xy(x, y)
    assert u == pytest.approx(0.15, abs=1e-12)
    assert v == pytest.approx(-0.12, abs=1e-12)
    assert (x - fp.center_x) ** 2 + (y - fp.center_y) ** 2 == pytest.approx(
        0.15 ** 2 + (-0.12) ** 2)


def test_failure_reason_carries_last_reach_or_clearance_rejection_reason():
    fp = _square_support(size_x=0.2, size_y=0.2)
    pose, err = compute_handoff_pose(
        fp, rest_half_height_m=0.025, interior_margin_m=0.03,
        check_pose=lambda _p, _tz: (False, 'planning_scene_collision'))
    assert pose is None
    assert 'planning_scene_collision' in err
    assert '0.070x0.070 m' in err or 'usable half extents' in err


def _surface_document():
    """Minimal WorldDocument with a graspable remote and static table support."""
    from robot_world import WorldDocument
    quat = {'x': 0.702334216930289, 'y': -0.08201614309950131,
            'z': -0.08201614309950131, 'w': 0.702334216930289}
    ident = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
    return WorldDocument.from_dict({
        'world_schema_version': 1,
        'start_location': 'charger',
        'locations': {
            'charger': {'position': {'x': 0.0, 'y': 0.0, 'z': 0.0},
                        'orientation': ident}},
        'objects': [
            {'object_id': 'remote_1', 'label': 'remote', 'graspable': True,
             'held_by': None,
             'pose': {'position': {'x': 0.33, 'y': -0.25578, 'z': 0.65273},
                      'orientation': quat}},
            {'object_id': 'table_1', 'label': 'table', 'graspable': False,
             'held_by': None,
             'pose': {'position': {'x': 0.57, 'y': -0.25578, 'z': 0.42773},
                      'orientation': ident}},
            {'object_id': 'sofa_1', 'label': 'sofa', 'graspable': False,
             'held_by': None,
             'pose': {'position': {'x': -2.0, 'y': 1.6, 'z': 0.4},
                      'orientation': ident}},
        ],
    })


def test_quaternion_yaw_xyzw_matches_rotation_about_world_z():
    assert quaternion_yaw_xyzw((0.0, 0.0, 0.0, 1.0)) == pytest.approx(0.0)
    half = math.radians(30.0) / 2.0
    assert quaternion_yaw_xyzw(
        (0.0, 0.0, math.sin(half), math.cos(half))) == pytest.approx(
            math.radians(30.0))
    assert quaternion_yaw_xyzw(
        (0.702334216930289, -0.08201614309950131,
         -0.08201614309950131, 0.702334216930289)) == pytest.approx(
             -0.2325, abs=1e-6)


def test_plan_surface_handoff_picks_preferred_interior_pose_and_preserves_orientation():
    doc = _surface_document()
    pick = doc.find_object('remote_1')
    pose, err = plan_surface_handoff(
        doc, 'table_1', picked_object_id='remote_1',
        rest_half_height_m=0.025,
        prefer_xy=(0.23, -0.25578), interior_margin_m=0.08,
        grid_divisions=5)
    assert err == '' and pose is not None
    (x, y, z), quat = pose
    assert (x, y, z) == pytest.approx((0.25, -0.25578, 0.65273), abs=1e-9)
    assert quaternion_yaw_xyzw(quat) == pytest.approx(
        quaternion_yaw_xyzw((
            pick.pose.orientation.x, pick.pose.orientation.y,
            pick.pose.orientation.z, pick.pose.orientation.w)))
    # Candidate stays inset from the table edge and away from the pick object.
    assert x >= 0.17 + 0.08 - 1e-9
    assert math.dist((x, y), (0.33, -0.25578)) >= 0.06 - 1e-9


def test_plan_surface_handoff_filters_by_check_pose_and_refuses_bad_support():
    doc = _surface_document()
    calls = []

    def _reject_all(pose_pair, top_z):
        calls.append((pose_pair[0], top_z))
        return False, 'scene_clearance_failed'

    pose, err = plan_surface_handoff(
        doc, 'table_1', picked_object_id='remote_1',
        rest_half_height_m=0.025, prefer_xy=(0.23, -0.25578),
        check_pose=_reject_all)
    assert pose is None and 'scene_clearance_failed' in err
    assert calls and all(c[1] == pytest.approx(0.62773) for c in calls)

    bad, err = plan_surface_handoff(
        doc, 'remote_1', picked_object_id='remote_1',
        rest_half_height_m=0.025)
    assert bad is None and 'graspable' in err
    _none, err = plan_surface_handoff(
        doc, 'missing', picked_object_id='remote_1',
        rest_half_height_m=0.025)
    assert 'unknown support object' in err
    _none, err = plan_surface_handoff(
        doc, 'table_1', picked_object_id='missing',
        rest_half_height_m=0.025)
    assert 'unknown picked object' in err


def test_handoff_clearance_reason_blocks_object_and_base_overlaps():
    doc = _surface_document()
    (pose, _err) = plan_surface_handoff(
        doc, 'table_1', picked_object_id='remote_1',
        rest_half_height_m=0.025, prefer_xy=(0.23, -0.25578))
    assert pose is not None
    assert handoff_clearance_reason(
        doc, pose, picked_object_id='remote_1',
        support_object_id='table_1', base_xy=(0.0, 0.0)) is None
    # A base directly on the candidate footprint is refused.
    reason = handoff_clearance_reason(
        doc, pose, picked_object_id='remote_1',
        support_object_id='table_1', base_xy=(pose[0][0], pose[0][1]))
    assert reason and 'base keep-out' in reason
    # An overlapping non-support object is refused.
    from dataclasses import replace
    from robot_skills import Pose, Point, Quaternion
    import robot_world
    overlapping = replace(
        doc.find_object('sofa_1'),
        pose=Pose(position=Point(pose[0][0], pose[0][1], pose[0][2]),
                  orientation=Quaternion(0.0, 0.0, 0.0, 1.0)))
    doc2 = robot_world.WorldDocument(
        locations=doc.locations, start_location=doc.start_location,
        objects=(doc.find_object('remote_1'),
                 doc.find_object('table_1'), overlapping))
    reason = handoff_clearance_reason(
        doc2, pose, picked_object_id='remote_1',
        support_object_id='table_1', base_xy=(0.0, 0.0))
    assert reason and 'overlaps world object' in reason


def test_handoff_reach_reason_enforces_sphere_and_missing_shoulder():
    assert handoff_reach_reason((0.25, -0.25, 0.65),
                                (0.0, 0.0, 0.5), reach_radius_m=0.85) is None
    reason = handoff_reach_reason((0.95, 0.0, 0.65),
                                  (0.0, 0.0, 0.5), reach_radius_m=0.85)
    assert reason and 'exceeds reach radius' in reason
    assert 'unavailable' in handoff_reach_reason(
        (0.2, 0.0, 0.6), None, reach_radius_m=0.85)
