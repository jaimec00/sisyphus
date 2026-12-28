# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The collision-guard seam: a hook that actually holds something.

Real geometry is a later feature, but a hook whose only implementation returns
``None`` is a dead parameter rather than an extension point.  So two things are
tested here: that the injected protocol is honoured by the layer, and that the
shipped stub genuinely stops a command.
"""

import pytest
from robot_safety import (
    ClampedCall,
    CollisionGuard,
    KeepOutBox,
    KeepOutBoxGuard,
    NullCollisionGuard,
    SafetyConfigError,
    SafetyEvent,
    SafetyEventKind,
    SafetyLayer,
    SafetyLimits,
    target_pose,
)
from robot_skills import (
    CloseGripper,
    ExtendColumn,
    Grasp,
    MoveGripper,
    NavigateTo,
    Place,
    Point,
    Pose,
    Side,
)
from safety_fixtures import EXAMPLE_SKILLS, make_limits, make_observation, make_state

STOVE = KeepOutBox('stove_top', x_min=1.0, x_max=1.5, y_min=0.0, y_max=0.5, z_min=0.8)
BELOW_FLOOR = KeepOutBox('below_floor', z_max=-0.02)


def test_both_shipped_guards_satisfy_the_protocol():
    """Structural conformance, so an outside checker needs no inheritance."""
    assert isinstance(NullCollisionGuard(), CollisionGuard)
    assert isinstance(KeepOutBoxGuard(), CollisionGuard)
    assert not isinstance(object(), CollisionGuard)


def test_the_default_layer_checks_no_geometry():
    """The honest default: no robot model yet, so nothing claims to check one."""
    layer = SafetyLayer(limits=make_limits())

    assert isinstance(layer.collision_guard, NullCollisionGuard)
    assert layer.collision_guard.check(NavigateTo('kitchen'), make_state()) is None


@pytest.mark.parametrize(
    'point, inside',
    [
        pytest.param(Point(1.2, 0.2, 1.0), True, id='centre'),
        pytest.param(Point(1.0, 0.0, 0.8), True, id='on-the-lower-corner'),
        pytest.param(Point(1.2, 0.2, 40.0), True, id='unbounded-above'),
        pytest.param(Point(1.2, 0.2, 0.79), False, id='below-it'),
        pytest.param(Point(0.9, 0.2, 1.0), False, id='beside-it-in-x'),
        pytest.param(Point(1.2, 0.6, 1.0), False, id='beside-it-in-y'),
    ],
)
def test_a_keep_out_box_bounds_the_region_it_claims_to(point, inside):
    """An omitted bound is unbounded; a present bound is inclusive."""
    assert STOVE.contains(point) is inside


@pytest.mark.parametrize(
    'skill',
    [
        pytest.param(MoveGripper(Side.LEFT, Pose.from_xyz(1.2, 0.2, 1.0)), id='move_gripper'),
        pytest.param(Place(Pose.from_xyz(1.2, 0.2, 1.0)), id='place'),
    ],
)
def test_a_target_inside_a_keep_out_region_is_aborted(skill):
    """The stub stops a real command, and says which region and where."""
    layer = SafetyLayer(limits=make_limits(), collision_guard=KeepOutBoxGuard((STOVE,)))

    verdict = layer.filter(skill, make_state())

    assert isinstance(verdict, SafetyEvent)
    assert verdict.kind is SafetyEventKind.COLLISION_RISK
    assert 'stove_top' in verdict.detail
    assert not verdict.is_clamp, 'geometry is aborted, never rewritten'


def test_a_target_outside_every_region_passes_through_unchanged():
    """A guard that vetoes nothing must not disturb the pass-through identity."""
    layer = SafetyLayer(
        limits=make_limits(), collision_guard=KeepOutBoxGuard((STOVE, BELOW_FLOOR)))
    skill = Place(Pose.from_xyz(0.4, 2.0, 0.75))

    verdict = layer.filter(skill, make_state())

    assert isinstance(verdict, ClampedCall)
    assert verdict.skill is skill


@pytest.mark.parametrize(
    'skill',
    [
        pytest.param(NavigateTo('kitchen'), id='navigate_to'),
        pytest.param(Grasp('mug_1'), id='grasp'),
        pytest.param(ExtendColumn(0.5), id='extend_column'),
        pytest.param(CloseGripper(Side.LEFT), id='close_gripper'),
    ],
)
def test_skills_with_no_cartesian_target_are_not_geometry_this_stub_can_judge(skill):
    """Known limit, stated in code: only a commanded pose is checked.

    A ``Grasp`` moves through space too, but its target is an object id, and
    resolving that to a swept volume is the real-geometry feature, not this.
    """
    layer = SafetyLayer(
        limits=make_limits(), collision_guard=KeepOutBoxGuard((STOVE, BELOW_FLOOR)))

    assert target_pose(skill) is None
    assert isinstance(layer.filter(skill, make_state()), ClampedCall)


def test_the_shipped_keep_out_regions_stop_a_target_below_the_floor():
    """The default configuration is not decorative: it holds a real command."""
    limits = SafetyLimits.defaults()
    layer = SafetyLayer(limits=limits, collision_guard=KeepOutBoxGuard.from_limits(limits))

    verdict = layer.filter(Place(Pose.from_xyz(0.4, 2.0, -0.5)), make_state())

    assert isinstance(verdict, SafetyEvent)
    assert verdict.kind is SafetyEventKind.COLLISION_RISK
    assert isinstance(layer.filter(Place(Pose.from_xyz(0.4, 2.0, 0.75)), make_state()),
                      ClampedCall)


def test_an_injected_guard_is_consulted_for_every_skill():
    """The seam is real: whatever is injected decides, for anything it likes."""
    seen = []

    class RefuseEverything:
        """A guard that objects to every skill, to prove the hook is wired."""

        def check(self, skill, state):
            """Record the skill and veto it."""
            seen.append(skill)
            return SafetyEvent(kind=SafetyEventKind.COLLISION_RISK, detail='no')

    layer = SafetyLayer(limits=make_limits(), collision_guard=RefuseEverything())

    assert isinstance(layer.filter(NavigateTo('kitchen'), make_state()), SafetyEvent)
    assert isinstance(layer.filter(ExtendColumn(9.0), make_state()), SafetyEvent)
    assert len(seen) == 2


def test_a_guard_that_breaks_the_protocol_is_not_quietly_believed():
    """A truthy non-event must not be mistaken for either verdict."""
    class BadGuard:
        """A guard returning the wrong type, as a buggy integration would."""

        def check(self, skill, state):
            """Return prose where an event belongs."""
            return 'too close'

    layer = SafetyLayer(limits=make_limits(), collision_guard=BadGuard())

    with pytest.raises(TypeError, match='BadGuard.check'):
        layer.filter(NavigateTo('kitchen'), make_state())


def test_a_guard_that_returns_a_clamp_record_is_refused():
    """Guards abort; they never rewrite (R9's discipline, on the injected side).

    ``ClampedCall`` already refuses an abort event in its clamp record. Without
    the mirror check, a third-party guard could hand back an event carrying a
    ``clamped_value`` and ``filter`` would return it as an abort that claims to
    have rewritten something -- exactly the state the other side forbids.
    """
    class RewritingGuard:
        """A guard that tries to nudge a pose instead of refusing it."""

        def check(self, skill, state):
            """Return a clamp record where only an abort is allowed."""
            return SafetyEvent(
                kind=SafetyEventKind.COLLISION_RISK,
                detail='nudged out of the way',
                offending_value=-0.5,
                limit=0.0,
                clamped_value=0.0,
            )

    layer = SafetyLayer(limits=make_limits(), collision_guard=RewritingGuard())

    with pytest.raises(ValueError, match='never rewrites'):
        layer.filter(Place(Pose.from_xyz(0.4, 2.0, -0.5)), make_state())


def test_a_guard_cannot_be_built_on_something_that_is_not_a_region():
    """Bad geometry config fails at construction, not mid-motion."""
    with pytest.raises(TypeError):
        KeepOutBoxGuard(('stove_top',))


def test_building_a_box_guard_from_a_boxless_config_is_refused():
    """A configured guard that checks nothing is the dead parameter R7 forbids.

    Reached by configuration rather than by design: wiring in a geometry check
    and getting silence is worse than not wiring one in at all.  An
    intentionally empty guard stays expressible.
    """
    boxless = make_limits(keep_out_boxes=[])

    with pytest.raises(SafetyConfigError, match='no regions configured'):
        KeepOutBoxGuard.from_limits(boxless)

    assert KeepOutBoxGuard(()).boxes == ()
    assert KeepOutBoxGuard.from_limits(SafetyLimits.defaults()).boxes


def test_swept_segment_pure_slab_cases():
    from robot_safety import segment_intersects_box
    box = KeepOutBox('box', x_min=0.0, x_max=1.0, y_min=0.0, y_max=1.0,
                     z_min=0.0, z_max=1.0)
    assert not segment_intersects_box(Point(-1, -1, -1), Point(-0.5, -1, -1), box)
    assert segment_intersects_box(Point(-1, 0.5, 0.5), Point(2, 0.5, 0.5), box)
    assert segment_intersects_box(Point(0.5, 0.5, 0.5), Point(5, 5, 5), box)
    assert segment_intersects_box(Point(3, 3, 3), Point(0.5, 0.5, 0.5), box)


def test_swept_segment_point_segment_and_boundary_touch():
    from robot_safety import segment_intersects_box
    box = KeepOutBox('box', x_min=0.0, x_max=1.0, y_min=0.0, y_max=1.0,
                     z_min=0.0, z_max=1.0)
    assert segment_intersects_box(Point(0.5, 0.5, 0.5), Point(0.5, 0.5, 0.5), box)
    assert not segment_intersects_box(Point(2, 2, 2), Point(2, 2, 2), box)
    # Exact boundary touch counts (inclusive box bounds, conservative safety).
    assert segment_intersects_box(Point(1.0, 0.5, 0.5), Point(1.0, 0.5, 0.5), box)
    assert segment_intersects_box(Point(-1, 0.5, 0.5), Point(1.0, 0.5, 0.5), box)


def test_swept_segment_halfspace_and_margin():
    from robot_safety import segment_intersects_box
    floor = KeepOutBox('below_floor', z_max=-0.02)
    assert segment_intersects_box(Point(1000.0, -1000.0, 0.5),
                                  Point(-1000.0, 1000.0, -0.5), floor)
    assert not segment_intersects_box(Point(1000.0, 0.0, 0.5),
                                      Point(1000.0, 10.0, 0.5), floor)
    box = KeepOutBox('box', x_min=0.0, x_max=1.0, y_min=0.0, y_max=1.0,
                     z_min=0.0, z_max=1.0)
    padded_clear = segment_intersects_box(Point(1.15, 0.5, 0.5),
                                          Point(2.0, 0.5, 0.5), box, margin=0.2)
    assert padded_clear
    with pytest.raises(ValueError):
        segment_intersects_box(Point(0, 0, 0), Point(1, 1, 1), box, margin=-0.1)


def test_swept_guard_protocol_conformance_and_default_boxes():
    from robot_safety import SweptSegmentKeepOutGuard
    guard = SweptSegmentKeepOutGuard(boxes=(STOVE,))
    assert isinstance(guard, CollisionGuard)
    state = make_state()
    # All registered skills pass cleanly and return event-or-None (total).
    for skill in EXAMPLE_SKILLS.values():
        out = guard.check(skill, state)
        assert out is None or isinstance(out, SafetyEvent)
    # Invalid inputs rejected cleanly.
    with pytest.raises(TypeError):
        SweptSegmentKeepOutGuard(boxes=('not-a-box',))


def test_swept_guard_catches_endpoint_inside_box():
    from robot_safety import SweptSegmentKeepOutGuard
    guard = SweptSegmentKeepOutGuard(boxes=(STOVE,))
    # Left gripper starts outside stove_top bounds (fixture gripper at x=0.3).
    skill = MoveGripper(Side.LEFT, Pose.from_xyz(1.2, 0.2, 1.0))
    event = guard.check(skill, make_state())
    assert event is not None
    assert event.kind is SafetyEventKind.COLLISION_RISK
    assert 'stove_top' in event.detail


def test_swept_guard_catches_segment_tunnelling_that_point_guard_misses():
    from robot_safety import SweptSegmentKeepOutGuard
    # Left gripper starts at (0.3, 0.2, 0.8). Put box midway around (0.65, 0.2, 0.8)
    # and target at (1.0, 0.2, 0.8): both endpoints outside box, segment crosses.
    tunnel_box = KeepOutBox('wall_mid', x_min=0.5, x_max=0.7,
                            y_min=0.0, y_max=0.4, z_min=0.6, z_max=1.0)
    skill = MoveGripper(Side.LEFT, Pose.from_xyz(1.0, 0.2, 0.8))
    state = make_state()
    assert KeepOutBoxGuard((tunnel_box,)).check(skill, state) is None
    event = SweptSegmentKeepOutGuard(boxes=(tunnel_box,)).check(skill, state)
    assert event is not None and event.kind is SafetyEventKind.COLLISION_RISK
    assert 'wall_mid' in event.detail and 'crosses' in event.detail


def test_swept_guard_clear_path_returns_none():
    from robot_safety import SweptSegmentKeepOutGuard
    far_box = KeepOutBox('far', x_min=10.0, x_max=11.0)
    guard = SweptSegmentKeepOutGuard(boxes=(far_box,))
    skill = MoveGripper(Side.LEFT, Pose.from_xyz(0.5, 0.3, 0.9))
    assert guard.check(skill, make_state()) is None


def test_swept_guard_navigate_destination_and_path():
    from robot_safety import SweptSegmentKeepOutGuard
    # Robot base pose in fixture is at (1.0, 2.0, 0.0).
    loc_box = KeepOutBox('near_kitchen', x_min=1.8, x_max=2.2,
                         y_min=1.8, y_max=2.2, z_min=-0.5, z_max=0.5)
    dest_locations = {'kitchen': Pose.from_xyz(2.0, 2.0, 0.0),
                      'table': Pose.from_xyz(0.0, 0.0, 0.0)}
    guard = SweptSegmentKeepOutGuard(boxes=(loc_box,), locations=dest_locations)
    hit = guard.check(NavigateTo('kitchen'), make_state())
    assert hit is not None and 'kitchen' in hit.detail
    # Path from (1.0, 2.0, 0.0) to (0.0, 0.0, 0.0) stays x<=1, y<=2: use a wall
    # between them for path test.
    path_box = KeepOutBox('path_wall', x_min=0.4, x_max=0.6,
                          y_min=0.8, y_max=1.4, z_min=-0.1, z_max=0.1)
    guard_path = SweptSegmentKeepOutGuard(
        boxes=(path_box,), locations=dest_locations)
    assert guard_path.check(NavigateTo('table'), make_state()) is not None
    # Unknown location in locations map -> None (backend owns unknown refusal).
    assert guard_path.check(NavigateTo('attic'), make_state()) is None


def test_swept_guard_grasp_object_inside_box_checked():
    from robot_safety import SweptSegmentKeepOutGuard
    # Fixture object mug_1 sits at (1.3, 0.2, 0.9).
    mug_box = KeepOutBox('mug_zone', x_min=1.2, x_max=1.4,
                         y_min=0.1, y_max=0.3, z_min=0.8, z_max=1.0)
    grasp = Grasp('mug_1', side=Side.LEFT)
    state = make_state()
    assert KeepOutBoxGuard((mug_box,)).check(grasp, state) is None
    event = SweptSegmentKeepOutGuard(boxes=(mug_box,)).check(grasp, state)
    assert event is not None and 'mug_zone' in event.detail
    # Unknown object id -> None (backend returns UNKNOWN_OBJECT).
    assert SweptSegmentKeepOutGuard(boxes=(mug_box,)).check(
        Grasp('ghost', side=Side.LEFT), state) is None


def test_swept_guard_integrates_with_safety_layer_filter():
    from robot_safety import SweptSegmentKeepOutGuard
    tunnel_box = KeepOutBox('wall_mid', x_min=0.5, x_max=0.7,
                            y_min=0.0, y_max=0.4, z_min=0.6, z_max=1.0)
    layer = SafetyLayer(limits=make_limits(),
                        collision_guard=SweptSegmentKeepOutGuard(
                            boxes=(tunnel_box,)))
    verdict = layer.filter(MoveGripper(Side.LEFT, Pose.from_xyz(1.0, 0.2, 0.8)),
                           make_state())
    assert isinstance(verdict, SafetyEvent)
    assert verdict.failure_code.value == 'rejected'
