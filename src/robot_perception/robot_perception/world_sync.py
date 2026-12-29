# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Pure world-store write planner bridging ``ObjectTracker`` to ``robot_world`` (#194).

Produces an explicit list of ``WorldPoseUpdate`` commands that a thin ROS node
executes exclusively via ``AddObject`` / ``UpdateObjectPose`` world services
(never file edits, never ``RemoveObject`` in v1 — transient missed depth frames
must never delete world objects). Pure Python: no rclpy or ROS message imports.

``is_new`` semantics (idempotent across retries):
- ``is_new=True`` maps to ``AddObject`` (used while ``object_id`` is neither in
  ``known_world_xyz`` nor confirmed committed via ``note_committed``).
- ``is_new=False`` maps to ``UpdateObjectPose`` (used only once the ID is known
  to exist in the store).
- An ``AddObject`` attempt that failed at the service (not passed to
  ``note_committed``) is retried as ``AddObject`` with the **same** ``object_id``
  on the next plan, never switched prematurely to ``UpdateObjectPose`` and
  never minted under a fresh ID.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from robot_perception.depth_objects import TrackState

__all__ = [
    'WorldPoseUpdate',
    'WorldSyncPlan',
    'PerceptionWorldSync',
]


@dataclass(frozen=True)
class WorldPoseUpdate:
    """One service-bound world write (``AddObject`` if ``is_new`` else ``UpdateObjectPose``)."""

    object_id: str
    label: str
    position_xyz: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]
    graspable: bool
    is_new: bool


@dataclass(frozen=True)
class WorldSyncPlan:
    """One rate-limited plan of world writes plus skip counters for telemetry."""

    updates: tuple[WorldPoseUpdate, ...]
    skipped_low_conf: int
    skipped_invalid: int
    skipped_deadband: int


def _finite_xyz(pos) -> bool:
    try:
        vals = tuple(float(v) for v in pos)
    except (TypeError, ValueError):
        return False
    return len(vals) == 3 and all(math.isfinite(v) for v in vals)


def _dist(a, b) -> float:
    return math.sqrt(sum((float(x) - float(y)) ** 2 for x, y in zip(a, b)))


class PerceptionWorldSync:
    """Associate tracked objects to world IDs and plan rate-limited service writes."""

    def __init__(self, *, min_confidence: float = 0.2,
                 associate_radius_m: float = 0.06,
                 deadband_m: float = 0.005,
                 heartbeat_period_s: float = 1.0,
                 label_prefix: str = 'perceived_object') -> None:
        """Validate thresholds and initialise empty binding/commit state."""
        if min_confidence < 0.0 or min_confidence > 1.0:
            raise ValueError('min_confidence must lie in [0, 1]')
        if associate_radius_m <= 0.0 or heartbeat_period_s <= 0.0:
            raise ValueError('associate_radius_m and heartbeat_period_s must be positive')
        if deadband_m < 0.0:
            raise ValueError('deadband_m must be >= 0')
        if not str(label_prefix).strip():
            raise ValueError('label_prefix must be non-blank')
        self.min_confidence = float(min_confidence)
        self.associate_radius_m = float(associate_radius_m)
        self.deadband_m = float(deadband_m)
        self.heartbeat_period_s = float(heartbeat_period_s)
        self.label_prefix = str(label_prefix)
        self._bindings: dict[int, str] = {}       # track_id -> object_id
        self._by_oid: dict[str, int] = {}         # object_id -> track_id
        self._committed: set[str] = set()        # IDs confirmed in world store
        self._last_emit: dict[str, tuple[tuple[float, float, float], float]] = {}
        self._next_num = 1

    def note_committed(self, object_ids) -> None:
        """Record ``object_id``s whose ``AddObject``/``UpdateObjectPose`` succeeded."""
        for oid in object_ids:
            self._committed.add(str(oid))

    def _release_stale_bindings(self, active_track_ids: set[int]) -> None:
        gone = [tid for tid in self._bindings if tid not in active_track_ids]
        for tid in gone:
            oid = self._bindings.pop(tid)
            self._by_oid.pop(oid, None)

    def _bind_existing(self, candidates_tracks, known_world_xyz) -> None:
        taken_oids = set(self._by_oid)
        unbound = [t for t in candidates_tracks if t.track_id not in self._bindings]
        pairs = []
        for t in unbound:
            for oid, pos in sorted(known_world_xyz.items()):
                if oid in taken_oids or not _finite_xyz(pos):
                    continue
                d = _dist(t.position_xyz, pos)
                if d <= self.associate_radius_m:
                    pairs.append((d, t.track_id, oid))
        pairs.sort()
        used_t, used_o = set(), set()
        for _d, tid, oid in pairs:
            if tid in used_t or oid in used_o or oid in self._by_oid:
                continue
            used_t.add(tid)
            used_o.add(oid)
            self._bindings[tid] = oid
            self._by_oid[oid] = tid

    def _mint_new_id(self, known_world_xyz) -> str:
        while True:
            cand = f'perceived_{self._next_num}'
            self._next_num += 1
            if (cand not in known_world_xyz and cand not in self._by_oid
                    and cand not in self._committed):
                return cand

    def plan(self, tracks: list[TrackState],
             known_world_xyz: dict[str, tuple[float, float, float]],
             now_s: float) -> WorldSyncPlan:
        """Build one deterministic write plan from current tracks and world positions.

        ``known_world_xyz`` maps existing ``robot_world`` object IDs to their
        current world ``(x, y, z)`` (typically from ``GetWorld``). ``now_s`` is
        a monotonic timestamp in seconds used for heartbeat rate limiting.
        """
        now = float(now_s)
        if not math.isfinite(now):
            raise ValueError(f'now_s must be finite, got {now_s!r}')
        tlist = sorted(tracks, key=lambda t: int(t.track_id))
        active_ids = {t.track_id for t in tlist}
        self._release_stale_bindings(active_ids)

        valid_tracks = []
        skipped_invalid = 0
        skipped_low_conf = 0
        for t in tlist:
            if not _finite_xyz(t.position_xyz):
                skipped_invalid += 1
                continue
            if float(t.confidence) < self.min_confidence:
                skipped_low_conf += 1
                continue
            valid_tracks.append(t)

        # Bind against known world objects (do not steal an already-bound ID).
        known_finite = {k: tuple(float(v) for v in p)
                        for k, p in known_world_xyz.items() if _finite_xyz(p)}
        self._bind_existing(valid_tracks, known_finite)

        updates: list[WorldPoseUpdate] = []
        skipped_deadband = 0

        for t in valid_tracks:
            pos = tuple(float(v) for v in t.position_xyz)
            oid = self._bindings.get(t.track_id)
            if oid is None:
                oid = self._mint_new_id(known_world_xyz)
                self._bindings[t.track_id] = oid
                self._by_oid[oid] = t.track_id

            known_present = (oid in known_finite) or (oid in self._committed)
            is_new = not known_present
            last = self._last_emit.get(oid)
            if not is_new and last is not None:
                last_pos, last_t = last
                moved = _dist(pos, last_pos)
                due_heartbeat = (now - last_t) >= self.heartbeat_period_s
                if moved < self.deadband_m and not due_heartbeat:
                    skipped_deadband += 1
                    continue

            self._last_emit[oid] = (pos, now)
            updates.append(WorldPoseUpdate(
                object_id=oid,
                label=f'{self.label_prefix}_{oid.split("_")[-1]}'
                if oid.startswith('perceived_') else str(oid),
                position_xyz=pos,
                orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
                graspable=True,
                is_new=is_new))

        return WorldSyncPlan(
            updates=tuple(updates),
            skipped_low_conf=skipped_low_conf,
            skipped_invalid=skipped_invalid,
            skipped_deadband=skipped_deadband)
