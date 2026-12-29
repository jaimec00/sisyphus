# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure unit tests for depth-to-3D clustering and object tracking (#194 core).

Uses analytic top-down synthetic depth frames of boxes on a flat support plane
(no MuJoCo, no GL, no ROS graph): camera looks straight down along optical +Z,
with world-from-optical rotation ``diag(1, -1, -1)`` so optical point ``(x,y,z)``
lands at world ``(tx + x, ty - y, tz - z)``.
"""

import math

import numpy as np
import pytest

from robot_perception.depth_objects import (
    associate_positions,
    backproject_depth,
    detect_clusters_on_support,
    DetectedCluster,
    ObjectTracker,
    quat_xyzw_to_matrix,
    transform_points,
)
from robot_perception.rgbd_core import (
    pinhole_intrinsics,
    pixel_to_optical_point,
)

SUPPORT_TOP_Z = 0.70
SUPPORT_DIST = 0.60


def _cam_pose_and_intr(w=160, h=120, fovy=60.0):
    """Return (intrinsics, R_world_from_opt, t_world_from_opt) looking down."""
    intr = pinhole_intrinsics(w, h, fovy)
    rot = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
    tra = np.array([0.0, 0.0, SUPPORT_TOP_Z + SUPPORT_DIST])
    return intr, rot, tra


def _topdown_depth_with_boxes(intr, boxes):
    """Render ideal top-face depth (m) for boxes ``(cx, cy, wx, wy, height)``.

    World ``X = x_opt``, ``Y = -y_opt``, ``Z = support_top_z + height`` so a
    pixel ``(u, v)`` whose optical ray at depth ``z = support_dist - height``
    lands inside box XY footprint sees that top face; elsewhere support depth.
    """
    depth = np.full((intr.height, intr.width), SUPPORT_DIST, dtype=np.float32)
    us = np.arange(intr.width, dtype=np.float64)
    vs = np.arange(intr.height, dtype=np.float64)
    uu, vv = np.meshgrid(us, vs)
    for cx, cy, wx, wy, height in boxes:
        z = SUPPORT_DIST - float(height)
        xw = (uu - intr.cx) / intr.fx * z
        yw = -((vv - intr.cy) / intr.fy * z)
        inside = (np.abs(xw - cx) <= wx / 2.0) & (np.abs(yw - cy) <= wy / 2.0)
        depth[inside] = float(z)
    return depth


def _detect_on(intr, rot, tra, depth, **kw):
    pts_opt, _uv = backproject_depth(depth, intr)
    world = transform_points(pts_opt, rot, tra)
    return detect_clusters_on_support(
        world, support_top_z=SUPPORT_TOP_Z, **kw)


def test_backproject_matches_pixel_to_optical_point_and_filters_invalid():
    intr, _rot, _tra = _cam_pose_and_intr()
    depth = np.full((intr.height, intr.width), 0.8, dtype=np.float32)
    depth[10, 20] = 0.0
    depth[10, 21] = -0.5
    depth[10, 22] = float('nan')
    depth[10, 23] = float('inf')
    depth[10, 24] = 2.0
    pts, uv = backproject_depth(depth, intr, max_depth_m=1.5)
    assert pts.shape[0] + 5 == intr.height * intr.width
    for u, v in ((0, 0), (159, 119), (50, 40), (159, 0)):
        expected = pixel_to_optical_point(u, v, float(depth[v, u]), intr)
        hit = np.where((uv[:, 0] == u) & (uv[:, 1] == v))[0]
        assert len(hit) == 1
        assert np.allclose(pts[hit[0]], expected, atol=1e-12)
    for bad_uv in ((20, 10), (21, 10), (22, 10), (23, 10), (24, 10)):
        assert not np.any((uv[:, 0] == bad_uv[0]) & (uv[:, 1] == bad_uv[1]))
    roi_pts, roi_uv = backproject_depth(depth, intr, roi_uv=(10, 5, 15, 8))
    assert np.all(roi_uv[:, 0] >= 10) and np.all(roi_uv[:, 0] < 15)
    assert np.all(roi_uv[:, 1] >= 5) and np.all(roi_uv[:, 1] < 8)
    assert len(roi_pts) <= 5 * 3


def test_quaternion_rotation_matrix_and_rigid_transform_roundtrip():
    half = math.pi / 4.0
    r = quat_xyzw_to_matrix((0.0, 0.0, math.sin(half), math.cos(half)))
    p = np.array([[1.0, 0.0, 0.0]])
    out = transform_points(p, r, (0.5, -0.2, 1.0))
    assert np.allclose(out[0], (0.5, 0.8, 1.0), atol=1e-12)
    # Inverse of R p + t applied to the forward result returns p exactly.
    inv = (out - np.array([0.5, -0.2, 1.0])) @ r
    assert np.allclose(inv, p, atol=1e-12)
    with pytest.raises(ValueError):
        quat_xyzw_to_matrix((0.0, 0.0, 0.0, 0.0))


def test_support_plane_only_yields_zero_clusters():
    intr, rot, tra = _cam_pose_and_intr()
    depth = np.full((intr.height, intr.width), SUPPORT_DIST, dtype=np.float32)
    assert _detect_on(intr, rot, tra, depth) == []


def test_single_box_cluster_recovers_world_center_and_top_height():
    intr, rot, tra = _cam_pose_and_intr()
    depth = _topdown_depth_with_boxes(intr, [(0.03, -0.04, 0.10, 0.06, 0.05)])
    dets = _detect_on(intr, rot, tra, depth)
    assert len(dets) == 1
    d = dets[0]
    assert math.hypot(d.center_xyz[0] - 0.03, d.center_xyz[1] - (-0.04)) < 0.005
    assert abs(d.center_xyz[2] - (SUPPORT_TOP_Z + 0.05)) < 0.005
    assert d.extents_xyz[0] > d.extents_xyz[1]
    assert 0.0 < d.confidence <= 1.0


def test_two_separated_boxes_detected_deterministically():
    intr, rot, tra = _cam_pose_and_intr()
    boxes = [(0.15, 0.02, 0.06, 0.06, 0.08), (-0.15, 0.0, 0.08, 0.05, 0.05)]
    depth = _topdown_depth_with_boxes(intr, boxes)
    dets1 = _detect_on(intr, rot, tra, depth)
    dets2 = _detect_on(intr, rot, tra, depth)
    assert dets1 == dets2 and len(dets1) == 2
    xs = sorted(d.center_xyz[0] for d in dets1)
    assert abs(xs[0] - (-0.15)) < 0.005 and abs(xs[1] - 0.15) < 0.005


def test_far_apart_boxes_separate_and_touching_boxes_merge():
    intr, rot, tra = _cam_pose_and_intr()
    d_far = _topdown_depth_with_boxes(
        intr, [(-0.2, 0.0, 0.04, 0.04, 0.05), (0.2, 0.0, 0.04, 0.04, 0.05)])
    assert len(_detect_on(intr, rot, tra, d_far, cell_m=0.015)) == 2
    touching = _topdown_depth_with_boxes(
        intr, [(-0.01, 0.0, 0.04, 0.04, 0.05), (0.01, 0.0, 0.04, 0.04, 0.05)])
    assert len(_detect_on(intr, rot, tra, touching, cell_m=0.02)) == 1


def test_small_spurious_cluster_below_min_points_ignored():
    intr, rot, tra = _cam_pose_and_intr()
    depth = np.full((intr.height, intr.width), SUPPORT_DIST, dtype=np.float32)
    depth[50:52, 50:52] = SUPPORT_DIST - 0.05  # 4 pixels only
    assert _detect_on(intr, rot, tra, depth, min_points=20) == []


def test_nan_and_inf_depth_pixels_do_not_pollute_clusters():
    intr, rot, tra = _cam_pose_and_intr()
    depth = _topdown_depth_with_boxes(intr, [(0.0, 0.0, 0.08, 0.08, 0.06)])
    depth[0, 0] = float('nan')
    depth[0, 1] = float('inf')
    depth[5, 5] = float('-inf')
    dets = _detect_on(intr, rot, tra, depth)
    assert len(dets) == 1
    assert all(math.isfinite(v) for v in dets[0].center_xyz)


def test_oversized_clutter_cluster_filtered_by_max_extent():
    intr, rot, tra = _cam_pose_and_intr()
    # Wide 0.6 m slab near y=-0.12 and a separate compact box at y=0.18 (well
    # separated in pixels at 0.55 m depth and both inside camera FOV).
    depth = _topdown_depth_with_boxes(
        intr, [(0.0, -0.12, 0.6, 0.08, 0.05), (0.0, 0.18, 0.06, 0.06, 0.05)])
    dets = _detect_on(intr, rot, tra, depth, max_xy_extent_m=0.3)
    assert len(dets) == 1, f'expected only compact box to survive, got {dets}'
    assert dets[0].extents_xyz[0] < 0.3
    assert abs(dets[0].center_xyz[1] - 0.18) < 0.01


def test_associate_positions_respects_gate_and_one_to_one():
    prev = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]
    dets = [(1.05, 0.0, 0.0), (0.02, 0.0, 0.0)]
    matched, ui, uj = associate_positions(prev, dets, 0.2)
    assert matched == [(0, 1), (1, 0)] and ui == [] and uj == []
    m2, ui2, uj2 = associate_positions(prev, [(5.0, 0.0, 0.0)], 0.2)
    assert m2 == [] and ui2 == [0, 1] and uj2 == [0]


def _cluster(x, y, z=0.75):
    return DetectedCluster((x, y, z), (0.05, 0.05, 0.04), 100, 0.8)


def test_tracker_ema_reduces_noise_and_keeps_stable_track_id():
    tr = ObjectTracker(gate_distance_m=0.06, alpha=0.5)
    offsets = [0.012, -0.012] * 12
    tracked, raw_err = [], []
    for off in offsets:
        out = tr.update([_cluster(0.2 + off, -0.1)])
        assert len(out) == 1 and out[0].track_id == 1
        tracked.append(out[0].position_xyz[0])
        raw_err.append(abs((0.2 + off) - 0.2))
    mean_tracked_err = sum(abs(v - 0.2) for v in tracked) / len(tracked)
    mean_raw_err = sum(raw_err) / len(raw_err)
    assert mean_tracked_err < mean_raw_err * 0.7


def test_tracker_clamps_large_outlier_step_to_max_step_m():
    tr = ObjectTracker(gate_distance_m=0.5, alpha=0.5, max_step_m=0.03)
    tr.update([_cluster(0.0, 0.0)])
    out = tr.update([_cluster(0.3, 0.0)])  # big 30 cm outlier within wide gate
    dx = out[0].position_xyz[0]
    assert math.isclose(dx, 0.03, abs_tol=1e-9)


def test_tracker_misses_hold_then_drop_and_ids_never_reused():
    tr = ObjectTracker(gate_distance_m=0.1, max_misses=2)
    first = tr.update([_cluster(0.2, 0.1)])
    tid = first[0].track_id
    held1 = tr.update([])
    held2 = tr.update([])
    assert len(held1) == 1 and held1[0].misses == 1
    assert len(held2) == 1 and held2[0].misses == 2
    assert held2[0].position_xyz == first[0].position_xyz
    assert tr.update([]) == []
    fresh = tr.update([_cluster(0.2, 0.1)])
    assert fresh[0].track_id != tid


def test_tracker_two_approaching_objects_keep_their_own_ids():
    tr = ObjectTracker(gate_distance_m=0.05, alpha=0.8, max_step_m=0.1)
    t0 = tr.update([_cluster(0.0, 0.0), _cluster(0.2, 0.0)])
    by_x = sorted(t0, key=lambda t: t.position_xyz[0])
    id_left, id_right = by_x[0].track_id, by_x[1].track_id
    assert id_left != id_right
    for k in range(1, 8):
        lx = 0.0 + 0.012 * k
        rx = 0.2 - 0.012 * k
        out = tr.update([_cluster(rx, 0.0), _cluster(lx, 0.0)])
        assert len(out) == 2
        by_id = {t.track_id: t for t in out}
        assert abs(by_id[id_left].position_xyz[0] - lx) < 0.01
        assert abs(by_id[id_right].position_xyz[0] - rx) < 0.01
