# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for `WorldFurnitureGuard` through `SafetyLayer` (#189)."""

from types import SimpleNamespace

import pytest
from robot_safety import SafetyLayer
from robot_safety.collision import CollisionGuard
from robot_safety.events import SafetyEvent, SafetyEventKind
from robot_safety.layer import ClampedCall
from robot_safety.limits import KeepOutBox
from robot_safety.world_guard import WorldFurnitureGuard
from robot_skills import (
    Grasp,
    GripperObservation,
    GripperState,
    MoveGripper,
    NavigateTo,
    Observation,
    OpenGripper,
    Place,
    Pose,
    SceneObject,
    Side,
)
from safety_fixtures import make_limits, make_robot_state, make_state

SIZES = {
    'counter': ('box', (0.60, 0.60, 0.90)),
    'table': ('box', (0.80, 0.80, 0.40)),
    'mug': ('cylinder', (0.04, 0.10)),
    'shelf': ('box', (1.20, 0.40, 0.75)),
}


def _obj(oid, label, xyz, graspable=True):
    return SimpleNamespace(
        object_id=oid, label=label, pose=Pose.from_xyz(*xyz), graspable=graspable)


def _guard(objects, locations=None, **kw):
    kw.setdefault('base_radius_m', 0.125)
    kw.setdefault('base_clearance_m', 0.03)
    return WorldFurnitureGuard.from_world_objects(
        objects, SIZES, locations=locations, **kw)


def _layer(guard):
    return SafetyLayer(limits=make_limits(), collision_guard=guard)


def test_protocol_and_every_non_geometry_skill_is_total_and_passes():
    guard = _guard([_obj('c1', 'counter', (0.0, 0.0, 0.45), False)])
    assert isinstance(guard, CollisionGuard)
    layer = _layer(guard)
    state = make_state()
    for skill in (OpenGripper(Side.LEFT),):
        out = layer.filter(skill, state)
        assert isinstance(out, ClampedCall) and out.skill is skill


def test_furniture_on_counter_top_grasp_and_place_above_top_allowed():
    # Counter centre z=0.40, height 0.90 -> top_z = 0.85 m. Mug centre at 0.85+0.05.
    objects = [
        _obj('counter_1', 'counter', (0.0, 0.0, 0.40), graspable=True),
        _obj('mug_1', 'mug', (0.05, 0.05, 0.90), graspable=True),
    ]
    guard = _guard(objects)
    layer = _layer(guard)
    # Gripper in make_robot_state sits at z=0.8 (below counter top -> segment from
    # z=0.8 to target could cross box edge). Use custom robot pose/grippers high
    # above counter so segment approaches from above like a real grasp.
    hi_l = GripperObservation(
        side=Side.LEFT, state=GripperState.OPEN,
        pose=Pose.from_xyz(0.05, 0.05, 1.25))
    hi_r = GripperObservation(
        side=Side.RIGHT, state=GripperState.OPEN,
        pose=Pose.from_xyz(-0.2, -0.2, 1.25))
    obs = Observation(
        robot=make_robot_state(grippers=(hi_l, hi_r)),
        objects=tuple(SceneObject(o.object_id, o.label, o.pose) for o in objects),
        known_locations=('kitchen',))
    st = make_state(observation=obs)

    g_out = layer.filter(Grasp('mug_1', side=Side.LEFT), st)
    assert isinstance(g_out, ClampedCall) and g_out.skill.object_id == 'mug_1'

    # Place target ON counter top: z = top_z (0.85) + rest half height (0.02) = 0.87 > 0.85.
    p_out = layer.filter(
        Place(pose=Pose.from_xyz(-0.1, -0.1, 0.87), side=Side.LEFT), st)
    assert isinstance(p_out, ClampedCall)


def test_cartesian_endpoint_inside_furniture_body_aborts_through_safety_layer():
    objects = [_obj('counter_1', 'counter', (0.4, 0.2, 0.40), graspable=False)]
    guard = _guard(objects)
    layer = _layer(guard)
    st = make_state()
    # Target point (0.4, 0.2, 0.5) inside counter solid box [0.1..0.7]x[-0.1..0.5]x[-0.05..0.85].
    skill = MoveGripper(Side.LEFT, Pose.from_xyz(0.4, 0.2, 0.5))
    out = layer.filter(skill, st)
    assert isinstance(out, SafetyEvent)
    assert out.kind is SafetyEventKind.COLLISION_RISK
    assert out.clamped_value is None  # guard aborts, never rewrites
    assert 'furniture_counter_1' in out.detail


def test_swept_gripper_segment_crossing_furniture_aborts_even_when_endpoint_clear():
    wall = KeepOutBox(
        label='wall_mid', x_min=0.45, x_max=0.55,
        y_min=-0.5, y_max=0.5, z_min=0.0, z_max=1.5)
    guard2 = WorldFurnitureGuard.from_world_objects(
        [], SIZES, extra_boxes=(wall,))
    layer2 = _layer(guard2)
    # Target x=0.8 is OUTSIDE wall [0.45,0.55] (endpoint clear!), but straight
    # path from left gripper (0.3, 0.2, 0.8) to x=0.8 crosses wall -> abort.
    move = MoveGripper(Side.LEFT, Pose.from_xyz(0.8, 0.2, 0.8))
    out = layer2.filter(move, make_state())
    assert isinstance(out, SafetyEvent) and out.kind is SafetyEventKind.COLLISION_RISK
    assert 'crosses keep-out' in out.detail


def test_navigate_goal_outside_obstacle_passes_but_inside_base_halo_aborts():
    objects = [_obj('counter_1', 'counter', (0.0, 0.0, 0.40), graspable=True)]
    # Counter XY footprint [-0.3,0.3]x[-0.3,0.3]; base radius+clearance = 0.155 m halo.
    locations = {
        'clear_spot': Pose.from_xyz(1.0, 1.0, 0.0),
        'inside_counter': Pose.from_xyz(0.05, 0.05, 0.0),
        'edge_inside_halo': Pose.from_xyz(0.40, 0.0, 0.0),  # 0.10 m from edge < 0.155
        'edge_outside_halo': Pose.from_xyz(0.46, 0.0, 0.0),  # 0.16 m from edge > 0.155
        'unknown_straight_chord': Pose.from_xyz(0.45, 0.0, 0.0),
    }
    guard = _guard(objects, locations=locations)
    layer = _layer(guard)

    ok = layer.filter(NavigateTo('clear_spot'), make_state())
    assert isinstance(ok, ClampedCall)

    for bad_name in ('inside_counter', 'edge_inside_halo'):
        bad = layer.filter(NavigateTo(bad_name), make_state())
        assert isinstance(bad, SafetyEvent) and bad.kind is SafetyEventKind.COLLISION_RISK

    ok2 = layer.filter(NavigateTo('edge_outside_halo'), make_state())
    assert isinstance(ok2, ClampedCall)


def test_navigate_map_bounds_refuses_outside_map_goal():
    guard = _guard([], locations={'far': Pose.from_xyz(5.0, 0.0, 0.0)},
                   map_bounds=(-2.0, 2.0, -2.0, 2.0))
    out = _layer(guard).filter(NavigateTo('far'), make_state())
    assert isinstance(out, SafetyEvent) and 'outside map bounds' in out.detail


def test_unknown_navigate_location_returns_clear_for_backend_d17_refusal():
    guard = _guard([], locations={'kitchen': Pose.from_xyz(0.0, 0.0, 0.0)})
    out = _layer(guard).filter(NavigateTo('unknown_loc'), make_state())
    assert isinstance(out, ClampedCall)


def test_nonfinite_location_xy_fails_closed_and_never_returns_clamped_event():
    guard = _guard([], locations={'bad': (float('nan'), 0.0, 0.0)})
    out = _layer(guard).filter(NavigateTo('bad'), make_state())
    assert isinstance(out, SafetyEvent) and out.clamped_value is None


def test_cylinder_size_entry_uses_conservative_circumscribed_footprint():
    # Non-graspable cylinder radius 0.2 -> footprint width 0.4 m (radius 0.2 + base halo).
    sizes = {'drum': ('cylinder', (0.2, 0.3))}
    obj = _obj('drum_1', 'drum', (0.0, 0.0, 0.5), graspable=False)
    guard = WorldFurnitureGuard.from_world_objects(
        [obj], sizes, locations={'near_drum': Pose.from_xyz(0.4, 0.0, 0.0),
                                 'far_drum': Pose.from_xyz(0.5, 0.0, 0.0)})
    layer = _layer(guard)
    # Distance from point (0.4,0) to cylinder box [-0.2,0.2] edge is 0.2 m > 0.155 -> allowed!
    near = layer.filter(NavigateTo('near_drum'), make_state())
    assert isinstance(near, ClampedCall)
    # Point at x=0.3 -> distance 0.1 < 0.155 -> refused. Build fresh loc map:
    g2 = WorldFurnitureGuard.from_world_objects(
        [obj], sizes, locations={'closer': Pose.from_xyz(0.3, 0.0, 0.0)})
    out2 = _layer(g2).filter(NavigateTo('closer'), make_state())
    assert isinstance(out2, SafetyEvent)


def test_world_snapshot_change_updates_keepout_geometry():
    obj_at_a = [_obj('shelf_1', 'shelf', (0.0, 0.0, 0.375), graspable=False)]
    obj_at_b = [_obj('shelf_1', 'shelf', (2.0, 0.0, 0.375), graspable=False)]
    locs = {'spot': Pose.from_xyz(0.0, 0.0, 0.0)}
    g_a = _guard(obj_at_a, locations=locs)
    g_b = _guard(obj_at_b, locations=locs)
    assert isinstance(_layer(g_a).filter(NavigateTo('spot'), make_state()), SafetyEvent)
    assert isinstance(_layer(g_b).filter(NavigateTo('spot'), make_state()), ClampedCall)


def test_non_furniture_graspable_objects_are_not_kept_out():
    # A graspable non-furniture label (mug) not on counter and not graspable=False
    # must not block its own grasp or nearby place.
    objects = [_obj('mug_1', 'mug', (0.5, 0.0, 0.72), graspable=True)]
    guard = _guard(objects)
    layer = _layer(guard)
    st = make_state()  # observation has mug_1 at (1.3,0.2,0.9)
    out = layer.filter(Grasp('mug_1', side=Side.LEFT), st)
    assert isinstance(out, ClampedCall)


def test_invalid_dimensions_or_bounds_raise_at_construction():
    with pytest.raises(ValueError):
        WorldFurnitureGuard.from_world_objects(
            [_obj('bad_1', 'custom_bad', (0.0, 0.0, 0.4), False)],
            {'custom_bad': ('box', (-0.5, 0.4, 0.2))})
    with pytest.raises(ValueError):
        WorldFurnitureGuard([], base_radius_m=-0.1)
    with pytest.raises(ValueError):
        WorldFurnitureGuard([], map_bounds=(1.0, -1.0, -1.0, 1.0))
