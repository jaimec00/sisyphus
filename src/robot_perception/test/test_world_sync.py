# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for pure world-store write planner (``PerceptionWorldSync``)."""

import dataclasses

import pytest

from robot_perception.depth_objects import TrackState
from robot_perception.world_sync import PerceptionWorldSync, WorldPoseUpdate


def _trk(tid, x, y, z=0.70, conf=0.8):
    return TrackState(tid, (x, y, z), (0.05, 0.05, 0.04), conf, 0)


def test_first_unmatched_track_plans_valid_add_object_fields():
    sync = PerceptionWorldSync()
    p = sync.plan([_trk(5, 0.4, -0.2)], {}, now_s=0.0)
    assert len(p.updates) == 1
    u = p.updates[0]
    assert u.is_new is True
    assert u.object_id == 'perceived_1'
    assert u.label and u.label.strip()
    assert u.position_xyz == (0.4, -0.2, 0.7)
    assert sum(v * v for v in u.orientation_xyzw) == pytest.approx(1.0)


def test_uncommitted_add_retries_as_add_until_committed_then_updates():
    sync = PerceptionWorldSync(deadband_m=0.001)
    p1 = sync.plan([_trk(1, 0.4, -0.2)], {}, now_s=0.0)
    oid = p1.updates[0].object_id
    # Simulate AddObject service failure (not reported in note_committed):
    sync.note_committed([])
    p2 = sync.plan([_trk(1, 0.4, -0.2)], {}, now_s=0.1)
    assert p2.updates[0].is_new is True and p2.updates[0].object_id == oid

    # Store later contains it (e.g. write succeeded late or world re-read):
    sync.note_committed([oid])
    p3 = sync.plan([_trk(1, 0.45, -0.2)], {oid: (0.4, -0.2, 0.7)}, now_s=0.2)
    assert p3.updates[0].is_new is False and p3.updates[0].object_id == oid


def test_near_existing_world_object_updates_it_instead_of_duplicating():
    sync = PerceptionWorldSync(associate_radius_m=0.06)
    p = sync.plan([_trk(1, 0.41, -0.2)], {'mug_1': (0.4, -0.2, 0.7)}, now_s=0.0)
    assert len(p.updates) == 1
    assert p.updates[0].object_id == 'mug_1' and p.updates[0].is_new is False
    assert p.updates[0].label == 'mug_1'  # non-blank label uses existing ID label


def test_binding_is_one_to_one_and_persistent():
    sync = PerceptionWorldSync(associate_radius_m=0.06)
    world = {'mug_1': (0.4, -0.2, 0.7)}
    p1 = sync.plan([_trk(2, 0.401, -0.2), _trk(1, 0.405, -0.2)], world, now_s=0.0)
    oids = sorted(u.object_id for u in p1.updates)
    assert 'mug_1' in oids and len(set(oids)) == 2  # only one can bind mug_1

    before_bind = dict(sync._bindings)
    # Next frame tracks swapped input order; each track keeps its own bound ID.
    p2 = sync.plan([_trk(1, 0.406, -0.2), _trk(2, 0.402, -0.2)], world, now_s=1.0)
    assert sync._bindings == before_bind
    assert len(p2.updates) == 2
    assert len({u.object_id for u in p2.updates}) == 2


def test_low_confidence_tracks_skipped_before_binding_or_minting():
    sync = PerceptionWorldSync(min_confidence=0.3)
    p = sync.plan([_trk(1, 0.4, -0.2, conf=0.1)], {}, now_s=0.0)
    assert p.updates == () and p.skipped_low_conf == 1
    assert sync._bindings == {}


def test_nonfinite_track_positions_skipped_never_written():
    sync = PerceptionWorldSync()
    bad = [
        _trk(1, float('nan'), 0.0), _trk(2, 0.0, float('inf')),
    ]
    p = sync.plan(bad, {}, now_s=0.0)
    assert p.updates == () and p.skipped_invalid == 2


def test_deadband_suppresses_noise_and_emits_real_moves():
    sync = PerceptionWorldSync(deadband_m=0.01, heartbeat_period_s=10.0)
    p1 = sync.plan([_trk(1, 0.4, 0.0)], {}, now_s=0.0)
    sync.note_committed([p1.updates[0].object_id])
    # Tiny 2 mm jitter -> suppressed by 10 mm deadband.
    p2 = sync.plan([_trk(1, 0.402, 0.0)], {}, now_s=0.5)
    assert p2.updates == () and p2.skipped_deadband == 1
    # Real 3 cm move -> emitted as UpdateObjectPose.
    p3 = sync.plan([_trk(1, 0.43, 0.0)], {}, now_s=0.6)
    assert len(p3.updates) == 1 and p3.updates[0].is_new is False


def test_heartbeat_refreshes_after_period_without_motion():
    sync = PerceptionWorldSync(heartbeat_period_s=1.0)
    p1 = sync.plan([_trk(1, 0.4, 0.0)], {}, now_s=0.0)
    sync.note_committed([p1.updates[0].object_id])
    assert sync.plan([_trk(1, 0.4, 0.0)], {}, now_s=0.4).updates == ()
    p2 = sync.plan([_trk(1, 0.4, 0.0)], {}, now_s=1.05)
    assert len(p2.updates) == 1 and p2.updates[0].is_new is False


def test_minted_ids_skip_existing_world_ids_and_each_other():
    sync = PerceptionWorldSync(associate_radius_m=0.02)
    p = sync.plan(
        [_trk(1, 0.0, 0.0), _trk(2, 0.2, 0.0), _trk(3, 0.4, 0.0)],
        {'perceived_1': (1.0, 1.0, 0.7), 'mug_1': (2.0, 2.0, 0.7)}, now_s=0.0)
    ids = [u.object_id for u in p.updates]
    assert len(ids) == len(set(ids)) == 3
    assert 'perceived_1' not in ids and 'mug_1' not in ids
    assert all(u.is_new for u in p.updates)


def test_stale_track_releases_world_binding_for_future_tracks():
    sync = PerceptionWorldSync(associate_radius_m=0.06)
    world = {'mug_1': (0.4, -0.2, 0.7)}
    p1 = sync.plan([_trk(1, 0.4, -0.2)], world, now_s=0.0)
    assert p1.updates[0].object_id == 'mug_1'
    # Track 1 disappears from tracker output -> binding released.
    sync.plan([], world, now_s=0.5)
    # A new track 2 near mug_1 can bind to mug_1 again.
    p3 = sync.plan([_trk(2, 0.41, -0.2)], world, now_s=0.6)
    assert p3.updates[0].object_id == 'mug_1' and p3.updates[0].is_new is False


def test_invalid_constructor_arguments_rejected():
    for kw in ({'min_confidence': -0.1}, {'min_confidence': 1.5},
               {'associate_radius_m': 0.0}, {'deadband_m': -0.01},
               {'heartbeat_period_s': 0.0}, {'label_prefix': '   '}):
        with pytest.raises(ValueError):
            PerceptionWorldSync(**kw)


def test_plan_never_contains_file_paths_or_remove_ops_and_finite_clock_checked():
    sync = PerceptionWorldSync()
    fields = {f.name for f in dataclasses.fields(WorldPoseUpdate)}
    assert fields == {
        'object_id', 'label', 'position_xyz', 'orientation_xyzw', 'graspable', 'is_new'}
    with pytest.raises(ValueError):
        sync.plan([], {}, now_s=float('nan'))
