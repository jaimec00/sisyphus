# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""End-to-end pure pipeline tests under camera pose noise (#194 acceptance core).

Exercises depth image -> backprojection with noisy camera pose -> support
clustering -> ``ObjectTracker`` (gated EMA + bounded step) -> ``PerceptionWorldSync``
-> fake ``AddObject`` / ``UpdateObjectPose`` world service handlers (atomic
dict store semantics: never file writes, never ``RemoveObject``).
"""

import math

import numpy as np

from robot_perception.depth_objects import (
    backproject_depth,
    detect_clusters_on_support,
    ObjectTracker,
    TrackState,
    transform_points,
)
from robot_perception.rgbd_core import pinhole_intrinsics
from robot_perception.world_sync import PerceptionWorldSync

SUPPORT_TOP_Z = 0.70
SUPPORT_DIST = 0.60


def _true_cam():
    intr = pinhole_intrinsics(160, 120, 60.0)
    rot = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    tra = np.array([0.0, 0.0, SUPPORT_TOP_Z + SUPPORT_DIST])
    return intr, rot, tra


def _euler_matrix(rx, ry, rz):
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    mx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
    my = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]])
    mz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    return mz @ my @ mx


def _render_depth(intr, boxes, seed=None, noise_sigma_m=0.0):
    depth = np.full((intr.height, intr.width), SUPPORT_DIST, dtype=np.float64)
    us = np.arange(intr.width, dtype=np.float64)
    vs = np.arange(intr.height, dtype=np.float64)
    uu, vv = np.meshgrid(us, vs)
    for cx, cy, wx, wy, height in boxes:
        z = SUPPORT_DIST - float(height)
        xw = (uu - intr.cx) / intr.fx * z
        yw = -((vv - intr.cy) / intr.fy * z)
        inside = (np.abs(xw - cx) <= wx / 2.0) & (np.abs(yw - cy) <= wy / 2.0)
        depth[inside] = float(z)
    if seed is not None and noise_sigma_m > 0.0:
        rng = np.random.default_rng(seed)
        depth = depth + rng.normal(0.0, noise_sigma_m, size=depth.shape)
    return depth.astype(np.float32)


def _detect_frame(intr, rot_true, tra_true, depth, seed,
                  rot_sigma_deg=0.2, trans_sigma_m=0.002):
    rng = np.random.default_rng(seed + 5000)
    rx, ry, rz = rng.normal(0.0, math.radians(rot_sigma_deg), size=3)
    dt = rng.normal(0.0, trans_sigma_m, size=3)
    rot_est = _euler_matrix(rx, ry, rz) @ rot_true
    tra_est = tra_true + dt
    pts_opt, _uv = backproject_depth(depth, intr)
    world = transform_points(pts_opt, rot_est, tra_est)
    # Height band 12 mm above nominal support top: 50-60 mm boxes sit 4x above
    # it, while a 0.2 deg-rms camera tilt uncertainty spreads support height
    # by <~2 mm over this FOV so no tilted support wedge enters clustering.
    return detect_clusters_on_support(
        world, support_top_z=SUPPORT_TOP_Z, min_height_m=0.012,
        min_points=25, cell_m=0.015)


class _FakeWorldStore:
    """Atomic AddObject/UpdateObjectPose service emulator (no RemoveObject)."""

    def __init__(self, initial=None, fail_adds_remaining=0):
        self.objects = dict(initial or {})
        self.fail_adds_remaining = fail_adds_remaining
        self.add_calls = []
        self.update_calls = []
        self.remove_calls = 0

    def apply_plan(self, plan):
        committed = []
        for u in plan.updates:
            assert u.label and u.label.strip()
            if u.is_new:
                self.add_calls.append(u.object_id)
                if self.fail_adds_remaining > 0:
                    self.fail_adds_remaining -= 1
                    continue
                if u.object_id in self.objects:
                    # AddObject refused for duplicate id; scene unchanged.
                    continue
                self.objects[u.object_id] = u.position_xyz
                committed.append(u.object_id)
            else:
                self.update_calls.append(u.object_id)
                if u.object_id not in self.objects:
                    continue  # UpdateObjectPose refuses unknown id
                self.objects[u.object_id] = u.position_xyz
                committed.append(u.object_id)
        return committed


def test_moved_objects_under_camera_noise_converge_within_3cm_no_duplicates():
    intr, rot, tra = _true_cam()
    # Seed objects at (0.05, 0.04) and (-0.10, -0.07); object 1 moves ~4.5 cm.
    moved_pos = (0.09, 0.06)
    static_pos = (-0.10, -0.07)
    boxes = [
        (moved_pos[0], moved_pos[1], 0.06, 0.05, 0.05),
        (static_pos[0], static_pos[1], 0.06, 0.05, 0.06),
    ]
    tracker = ObjectTracker(gate_distance_m=0.08, alpha=0.45, max_step_m=0.04)
    sync = PerceptionWorldSync(
        min_confidence=0.2, associate_radius_m=0.12, deadband_m=0.002,
        heartbeat_period_s=10.0)
    world = _FakeWorldStore({
        'mug_1': (0.05, 0.04, 0.75),
        'book_1': (static_pos[0], static_pos[1], 0.76),
    })

    track_ids_first = None
    track_ids_last = None
    for k in range(6):
        depth = _render_depth(intr, boxes, seed=100 + k, noise_sigma_m=0.001)
        dets = _detect_frame(intr, rot, tra, depth, seed=100 + k)
        assert len(dets) == 2
        tracks = tracker.update(dets)
        assert len(tracks) == 2
        tids = tuple(t.track_id for t in tracks)
        if track_ids_first is None:
            track_ids_first = tids
        track_ids_last = tids

        known = dict(world.objects)
        plan = sync.plan(tracks, known, now_s=0.2 * k)
        committed = world.apply_plan(plan)
        sync.note_committed(committed)

    # Both tracks kept stable IDs across all 6 noisy frames.
    assert track_ids_last == track_ids_first
    # Both bound to pre-existing world IDs -> zero new AddObject, zero duplicates.
    assert world.add_calls == []
    assert len(world.objects) == 2 and set(world.objects) == {'mug_1', 'book_1'}
    assert len(world.update_calls) > 0

    # Final stored positions within 3 cm XY of true (moved and static) centres.
    mx, my = world.objects['mug_1'][:2]
    bx, by = world.objects['book_1'][:2]
    assert math.hypot(mx - moved_pos[0], my - moved_pos[1]) <= 0.03
    assert math.hypot(bx - static_pos[0], by - static_pos[1]) <= 0.03


def test_new_unregistered_object_added_then_updated_via_services():
    intr, rot, tra = _true_cam()
    boxes = [(0.15, -0.05, 0.06, 0.05, 0.05)]
    tracker = ObjectTracker(gate_distance_m=0.06, alpha=0.5)
    sync = PerceptionWorldSync(associate_radius_m=0.06, deadband_m=0.001)
    world = _FakeWorldStore({})

    depth = _render_depth(intr, boxes)
    dets = _detect_frame(intr, rot, tra, depth, seed=7)
    assert len(dets) == 1
    p1 = sync.plan(tracker.update(dets), world.objects, now_s=0.0)
    assert len(p1.updates) == 1 and p1.updates[0].is_new is True
    oid = p1.updates[0].object_id
    world.apply_plan(p1)  # AddObject commits on fake store
    sync.note_committed([oid])
    assert list(world.objects) == [oid]

    # Next frame same object: is_new False -> UpdateObjectPose, not a 2nd Add.
    dets2 = _detect_frame(intr, rot, tra, _render_depth(intr, boxes, seed=8), seed=8)
    p2 = sync.plan(tracker.update(dets2), world.objects, now_s=1.0)
    assert len(p2.updates) == 1 and p2.updates[0].is_new is False
    world.apply_plan(p2)
    assert len(world.objects) == 1 and world.add_calls == [oid]
    ox, oy = world.objects[oid][:2]
    assert math.hypot(ox - 0.15, oy - (-0.05)) <= 0.03


def test_failed_add_retries_same_id_through_depth_pipeline():
    intr, rot, tra = _true_cam()
    boxes = [(0.12, 0.08, 0.06, 0.05, 0.05)]
    tracker = ObjectTracker(gate_distance_m=0.06, alpha=0.5)
    sync = PerceptionWorldSync(associate_radius_m=0.06, deadband_m=0.0)
    world = _FakeWorldStore({}, fail_adds_remaining=2)

    for frame in range(3):
        dets = _detect_frame(intr, rot, tra, _render_depth(intr, boxes), seed=30 + frame)
        plan = sync.plan(tracker.update(dets), world.objects, now_s=float(frame))
        assert len(plan.updates) == 1 and plan.updates[0].is_new is True
        committed = world.apply_plan(plan)
        sync.note_committed(committed)

    # First 2 AddObject attempts failed; 3rd succeeded under SAME object_id.
    assert len(world.add_calls) == 3 and len(set(world.add_calls)) == 1
    assert list(world.objects) == [world.add_calls[0]]


def test_occluded_track_held_without_minting_duplicate_world_id():
    intr, rot, tra = _true_cam()
    boxes_a = [(0.05, 0.04, 0.06, 0.05, 0.05)]
    tracker = ObjectTracker(gate_distance_m=0.06, alpha=0.5, max_misses=4)
    sync = PerceptionWorldSync(associate_radius_m=0.08, deadband_m=0.001,
                               heartbeat_period_s=10.0)
    world = _FakeWorldStore({'mug_1': (0.05, 0.04, 0.75)})

    dets = _detect_frame(intr, rot, tra, _render_depth(intr, boxes_a), seed=40)
    tracks = tracker.update(dets)
    p1 = sync.plan(tracks, world.objects, now_s=0.0)
    assert p1.updates[0].object_id == 'mug_1' and p1.updates[0].is_new is False

    # Object 1 occluded (empty detection list) for 2 frames -> track held by tracker.
    for k in (1, 2):
        held = tracker.update([])
        assert len(held) == 1 and held[0].misses == k
        pk = sync.plan(held, world.objects, now_s=float(k))
        oids = {u.object_id for u in pk.updates}
        assert oids <= {'mug_1'}  # never mints perceived_* duplicate for same track
        assert 'perceived_1' not in oids


def test_tiny_clutter_specks_filtered_before_world_sync():
    intr, rot, tra = _true_cam()
    # One real box plus a tiny 2x2 pixel speck (far below min_points=25).
    depth = _render_depth(intr, [(0.0, 0.0, 0.06, 0.05, 0.05)])
    # Paint a tiny high bump away from main box directly in optical depth:
    depth[5:7, 5:7] = float(SUPPORT_DIST - 0.05)
    pts_opt, _uv = backproject_depth(depth, intr)
    world = transform_points(pts_opt, rot, tra)
    dets = detect_clusters_on_support(
        world, support_top_z=SUPPORT_TOP_Z, min_points=25, cell_m=0.015)
    # Only the main compact cluster survives min_points=25.
    assert len(dets) == 1
    sync = PerceptionWorldSync()
    plan = sync.plan([ObjectTracker().update(dets)[0]], {}, now_s=0.0)
    assert len(plan.updates) == 1


def test_nonfinite_existing_world_entry_does_not_crash_or_steal_binding():
    sync = PerceptionWorldSync(associate_radius_m=0.08)
    trk = TrackState(1, (0.4, -0.2, 0.75), (0.05, 0.05, 0.04), 0.8, 0)
    p = sync.plan([trk], {'broken_world_pose': (float('nan'), 0.0, 0.0)}, now_s=0.0)
    assert len(p.updates) == 1
    assert p.updates[0].object_id != 'broken_world_pose'
    assert all(math.isfinite(v) for v in p.updates[0].position_xyz)
