# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure depth-to-3D object clustering and world-pose tracking core (issue #194).

No rclpy or ROS message imports: callers convert ``Image``/``CameraInfo`` to a
float32 depth array and ``Intrinsics`` and supply the camera-to-world pose from
TF at the image timestamp. Everything here is deterministic and unit-testable
in milliseconds without a simulator or GL context.

Coordinate convention: optical frame is REP-103 ``+X`` right, ``+Y`` down,
``+Z`` forward (same convention as ``rgbd_core.pixel_to_optical_point``).
World ``center_xyz`` is the median of a cluster's world points (for a
top-down view of a box's top face, ``center_xyz[2]`` is the top-surface height
above the support). ``extents_xyz`` is the robust 10th-to-90th percentile
interquantile span per axis (outlier-resistant).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from robot_perception.rgbd_core import Intrinsics

__all__ = [
    'DetectedCluster',
    'ObjectTracker',
    'TrackState',
    'associate_positions',
    'backproject_depth',
    'detect_clusters_on_support',
    'quat_xyzw_to_matrix',
    'transform_points',
]


@dataclass(frozen=True)
class DetectedCluster:
    """One segmented 3D cluster estimate above a support surface."""

    center_xyz: tuple[float, float, float]
    extents_xyz: tuple[float, float, float]
    point_count: int
    confidence: float


@dataclass(frozen=True)
class TrackState:
    """One tracked object estimate with stable ``track_id`` and miss counter."""

    track_id: int
    position_xyz: tuple[float, float, float]
    extents_xyz: tuple[float, float, float]
    confidence: float
    misses: int


def quat_xyzw_to_matrix(q_xyzw) -> np.ndarray:
    """Return 3x3 rotation matrix from ROS ``(x, y, z, w)`` quaternion."""
    vals = [float(v) for v in q_xyzw]
    if len(vals) != 4 or not all(math.isfinite(v) for v in vals):
        raise ValueError(f'invalid quaternion {q_xyzw!r}')
    x, y, z, w = vals
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise ValueError('quaternion norm is zero')
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def transform_points(points_xyz, rotation, translation) -> np.ndarray:
    """Apply rigid transform ``R @ p + t`` to ``(N, 3)`` points; return ``(N, 3)``."""
    pts = np.asarray(points_xyz, dtype=np.float64)
    rot = np.asarray(rotation, dtype=np.float64)
    tra = np.asarray(translation, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f'points must have shape (N, 3), got {pts.shape}')
    if rot.shape != (3, 3) or tra.shape != (3,):
        raise ValueError('rotation must be (3, 3) and translation (3,)')
    return (rot @ pts.T).T + tra


def backproject_depth(depth_m, intr: Intrinsics, *, min_depth_m: float = 0.05,
                      max_depth_m: float = 10.0, roi_uv=None):
    """Backproject valid depth pixels into optical-frame ``(M, 3)`` points.

    Returns ``(points_opt, uv_indices)`` where ``uv_indices`` is ``(M, 2)``
    integer ``(u, v)`` pixel coordinates for traceability. Pixels with
    non-finite depth or depth outside ``[min_depth_m, max_depth_m]`` are
    dropped, matching ``pixel_to_optical_point``'s positive-finite rule.
    """
    depth = np.asarray(depth_m, dtype=np.float64)
    if depth.ndim != 2:
        raise ValueError(f'depth must be 2D, got shape {depth.shape}')
    if not (0.0 < min_depth_m < max_depth_m):
        raise ValueError('require 0 < min_depth_m < max_depth_m')
    h, w = depth.shape
    if (h, w) != (intr.height, intr.width):
        raise ValueError(
            f'depth shape {(h, w)} disagrees with intrinsics {(intr.height, intr.width)}')
    if roi_uv is None:
        u0, v0, u1, v1 = 0, 0, w, h
    else:
        u0, v0, u1, v1 = (int(v) for v in roi_uv)
        u0, v0 = max(0, u0), max(0, v0)
        u1, v1 = min(w, u1), min(h, v1)
        if u1 <= u0 or v1 <= v0:
            raise ValueError(f'empty ROI after clipping: {roi_uv}')
    sub = depth[v0:v1, u0:u1]
    mask = np.isfinite(sub) & (sub >= min_depth_m) & (sub <= max_depth_m)
    vs, us = np.nonzero(mask)
    us = us.astype(np.int64) + u0
    vs = vs.astype(np.int64) + v0
    z = depth[vs, us]
    x = (us.astype(np.float64) - float(intr.cx)) / float(intr.fx) * z
    y = (vs.astype(np.float64) - float(intr.cy)) / float(intr.fy) * z
    pts = np.column_stack([x, y, z]).astype(np.float64)
    uv = np.column_stack([us, vs]).astype(np.int64)
    return pts, uv


def detect_clusters_on_support(
        world_points, *, support_top_z: float, min_height_m: float = 0.008,
        max_height_m: float = 0.30, cell_m: float = 0.02,
        min_points: int = 25, max_xy_extent_m: float = 0.35,
        max_clusters: int = 32) -> list[DetectedCluster]:
    """Segment object clusters on a known support plane from world points.

    Points with height above ``support_top_z`` inside ``(min_height_m,
    max_height_m)`` are binned into ``cell_m`` XY cells and grouped by
    8-connected grid BFS. Clusters smaller than ``min_points`` or wider than
    ``max_xy_extent_m`` in robust X/Y span are rejected. Returned detections
    are sorted deterministically by descending ``point_count`` then ``(x, y)``.
    """
    pts = np.asarray(world_points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f'world_points must be (N, 3), got {pts.shape}')
    if cell_m <= 0.0 or min_height_m >= max_height_m or min_points < 1:
        raise ValueError('bad clustering thresholds')
    if max_clusters < 1:
        return []
    finite = np.isfinite(pts).all(axis=1)
    dz = pts[:, 2] - float(support_top_z)
    keep = finite & (dz >= min_height_m) & (dz <= max_height_m)
    cand = pts[keep]
    if cand.shape[0] < min_points:
        return []

    cells: dict[tuple[int, int], list[int]] = {}
    gx = np.floor(cand[:, 0] / float(cell_m)).astype(np.int64)
    gy = np.floor(cand[:, 1] / float(cell_m)).astype(np.int64)
    for idx in range(cand.shape[0]):
        key = (int(gx[idx]), int(gy[idx]))
        cells.setdefault(key, []).append(idx)

    visited = set()
    components: list[list[int]] = []
    for start_key in sorted(cells):
        if start_key in visited:
            continue
        visited.add(start_key)
        queue = deque([start_key])
        comp_cells = []
        while queue:
            cx, cy = queue.popleft()
            comp_cells.append((cx, cy))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nb = (cx + dx, cy + dy)
                    if nb in cells and nb not in visited:
                        visited.add(nb)
                        queue.append(nb)
        comp_pts: list[int] = []
        for cell_key in sorted(comp_cells):
            comp_pts.extend(cells[cell_key])
        components.append(sorted(comp_pts))

    out: list[DetectedCluster] = []
    for indices in components:
        if len(indices) < min_points:
            continue
        p = cand[indices]
        lo = np.percentile(p, 10.0, axis=0)
        hi = np.percentile(p, 90.0, axis=0)
        ext = hi - lo
        if float(ext[0]) > max_xy_extent_m or float(ext[1]) > max_xy_extent_m:
            continue
        med = np.median(p, axis=0)
        conf = min(1.0, float(len(indices)) / float(max(1, 4 * min_points)))
        out.append(DetectedCluster(
            center_xyz=(float(med[0]), float(med[1]), float(med[2])),
            extents_xyz=(float(ext[0]), float(ext[1]), float(ext[2])),
            point_count=int(len(indices)),
            confidence=float(conf)))
    out.sort(key=lambda d: (-d.point_count, d.center_xyz[0], d.center_xyz[1]))
    return out[:max_clusters]


def associate_positions(prev_positions, det_positions, gate_distance_m: float):
    """Greedy one-to-one nearest association under ``gate_distance_m``.

    Pairs sorted by ``(distance, prev_index, det_index)`` (fully deterministic);
    each previous index and each detection index is matched at most once.
    Returns ``(matched_pairs, unmatched_prev_indices, unmatched_det_indices)``
    with ``matched_pairs`` sorted by ``prev_index``.
    """
    if gate_distance_m <= 0.0:
        raise ValueError('gate_distance_m must be positive')
    prev = [np.asarray(p, dtype=np.float64) for p in prev_positions]
    dets = [np.asarray(p, dtype=np.float64) for p in det_positions]
    candidates = []
    for i, p in enumerate(prev):
        for j, d in enumerate(dets):
            dist = float(np.linalg.norm(p - d))
            if math.isfinite(dist) and dist <= gate_distance_m:
                candidates.append((dist, i, j))
    candidates.sort()
    used_i, used_j = set(), set()
    matched = []
    for _dist, i, j in candidates:
        if i in used_i or j in used_j:
            continue
        used_i.add(i)
        used_j.add(j)
        matched.append((i, j))
    matched.sort()
    unmatched_i = [i for i in range(len(prev)) if i not in used_i]
    unmatched_j = [j for j in range(len(dets)) if j not in used_j]
    return matched, unmatched_i, unmatched_j


class ObjectTracker:
    """Nearest-gated, EMA-smoothed object tracker with bounded per-frame step.

    On a matched detection, innovation is ``delta = alpha * (p_det - p_prev)``
    and the norm of ``delta`` is clamped to ``max_step_m`` so neither measurement
    noise nor a single large pose outlier teleports a tracked object in one
    frame. Unmatched tracks hold their previous pose with ``misses + 1`` and are
    dropped after more than ``max_misses`` consecutive misses. Track IDs are
    strictly increasing and never reused by a tracker instance.
    """

    def __init__(self, *, gate_distance_m: float = 0.06, alpha: float = 0.5,
                 max_step_m: float = 0.04, max_misses: int = 3) -> None:
        """Validate and store association, smoothing and retention bounds."""
        if gate_distance_m <= 0.0 or max_step_m <= 0.0:
            raise ValueError('gate_distance_m and max_step_m must be positive')
        if not (0.0 < alpha <= 1.0):
            raise ValueError('alpha must lie in (0, 1]')
        if int(max_misses) < 0 or int(max_misses) != max_misses:
            raise ValueError('max_misses must be a non-negative integer')
        self.gate_distance_m = float(gate_distance_m)
        self.alpha = float(alpha)
        self.max_step_m = float(max_step_m)
        self.max_misses = int(max_misses)
        self._tracks: dict[int, TrackState] = {}
        self._next_id = 1

    def update(self, detections: list[DetectedCluster]) -> list[TrackState]:
        """Associate new detections and return active tracks sorted by ID."""
        dets = list(detections)
        tids = sorted(self._tracks)
        prev_pos = [self._tracks[t].position_xyz for t in tids]
        det_pos = [d.center_xyz for d in dets]
        matched, unmatched_t, unmatched_d = associate_positions(
            prev_pos, det_pos, self.gate_distance_m)

        updated: dict[int, TrackState] = {}
        matched_tids = set()
        for ti, dj in matched:
            tid = tids[ti]
            matched_tids.add(tid)
            prev_t = self._tracks[tid]
            det = dets[dj]
            p0 = np.asarray(prev_t.position_xyz, dtype=np.float64)
            p1 = np.asarray(det.center_xyz, dtype=np.float64)
            delta = self.alpha * (p1 - p0)
            dn = float(np.linalg.norm(delta))
            if dn > self.max_step_m:
                delta = delta * (self.max_step_m / dn)
            new_p = p0 + delta
            old_e = np.asarray(prev_t.extents_xyz, dtype=np.float64)
            new_e = np.asarray(det.extents_xyz, dtype=np.float64)
            ext = (1.0 - self.alpha) * old_e + self.alpha * new_e
            updated[tid] = TrackState(
                track_id=tid,
                position_xyz=(float(new_p[0]), float(new_p[1]), float(new_p[2])),
                extents_xyz=(float(ext[0]), float(ext[1]), float(ext[2])),
                confidence=float(det.confidence),
                misses=0)

        for idx in unmatched_t:
            tid = tids[idx]
            prev_t = self._tracks[tid]
            misses = prev_t.misses + 1
            if misses <= self.max_misses:
                updated[tid] = TrackState(
                    track_id=tid,
                    position_xyz=prev_t.position_xyz,
                    extents_xyz=prev_t.extents_xyz,
                    confidence=prev_t.confidence,
                    misses=misses)

        for dj in unmatched_d:
            det = dets[dj]
            tid = self._next_id
            self._next_id += 1
            updated[tid] = TrackState(
                track_id=tid,
                position_xyz=tuple(float(v) for v in det.center_xyz),
                extents_xyz=tuple(float(v) for v in det.extents_xyz),
                confidence=float(det.confidence),
                misses=0)

        self._tracks = updated
        return [updated[t] for t in sorted(updated)]
