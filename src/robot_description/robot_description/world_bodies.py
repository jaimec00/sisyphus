# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Materialize the world objects as *physical* MuJoCo bodies (issue #150, PR A).

The sim bringup (``mujoco.launch.py``) previously materialized the robot plus a
floor and nothing else: world objects lived only in the MoveIt planning scene,
so a pick-and-place plan manoeuvred an empty room. This module turns a
:class:`robot_world.WorldDocument` -- the D35/D23 world-state seam, pose +
label per object -- into the ``<body>`` blocks that
:func:`robot_description.mjcf_model.write_mjcf_model` splices into the
worldbody, giving the sim objects with mass, inertia and *real* contacts.

Relationship to the in-process backend's world bodies
-----------------------------------------------------
``robot_backends.mujoco_backend._world_bodies_xml`` renders the same objects,
but **deliberately non-physically** (``contype="0" conaffinity="0"`` +
``gravcomp="1"``): there they are attach-on-close bookkeeping, not obstacles
(D34). This converter is the opposite concern -- a collidable scene -- and does
not reuse that path (issue #150 R1). The two coexist: the backend's ghost
bodies for its own bookkeeping, these real bodies in the ROS sim.

An object also has to rest on *something*. The seed's objects sit at counter
height (``mug_1`` at z=1.15), but the sim has only the drive floor at z=-0.05,
so a free-jointed object would simply fall. The converter therefore also emits
**finite** support surfaces ("tables") -- *finite*, not infinite planes, because
a plane at counter height would intersect the robot's column and arms (issue
#150 R5).

One surface per graspable object (issue #152 R1')
--------------------------------------------------
The shipped seed's objects rest on several different tops (the kitchen trio
``mug_1``/``plate_1``/``bowl_1`` at z ~1.10, the table pair ``book_1``/``cup_1``
at z ~0.87), so one surface cannot serve them all: the kitchen trio even
*straddles* the navigation corridor (``mug_1`` on the left arm's side, ``plate_1``
and ``bowl_1`` on the right's), so a single surface spanning them would cross
y=0 and re-block the charger->kitchen drive. :func:`derived_support_surfaces`
therefore returns **one pad per graspable object** -- centred under that object,
top at the object's actual lowest point after applying ``pose.orientation`` --
and :func:`collidable_world_bodies_xml` emits them as ``world_support_0``,
``world_support_1``, ... A caller that passes no ``support_surfaces`` still gets
the single historical surface at :data:`SUPPORT_TOP_Z` (backward compatible).
Each pad is kept clear of the navigation corridor and of the robot's own
footprint by the seed that places the objects (issue #152 R2).

Geometry single source of truth (R3)
------------------------------------
All object geometry mirrors ``robot_moveit.scene_geometry.GEOMETRY_BY_LABEL``
-- the *planning-scene* geometry -- so the sim and the planner agree on every
object's shape and size:

* ``BOX`` dimensions are full extents; MuJoCo ``geom size`` is **half**-extents.
* ``CYLINDER`` dimensions are ``(radius, height)``; MuJoCo is
  ``(radius, half-height)``.

The table lives in :data:`PHYSICAL_GEOMS_BY_LABEL` as shape + MuJoCo dimensions
+ an ESTIMATED mass + a friction, and every number is called out ESTIMATED in
the same spirit as ``scene_geometry`` (D29/R5): an eyeball of a household
object, not a datasheet. ``robot_description`` must **not** import
``robot_moveit`` (``robot_moveit`` -> ``robot_bringup`` -> ``robot_description``
would close a dependency cycle), so the table is mirrored here; deduping the
three copies (``scene_geometry``, ``robot_backends``, this one) is a follow-up.

Dependency discipline
---------------------
Like :mod:`robot_description.mjcf_model` and :mod:`robot_description.robot_model`,
this module imports **no ROS runtime** (no ``rclpy``, no ``ament_index``). It
imports :mod:`robot_world`, which is ROS-free (VERIFIED), so the
``robot_description`` -> ``robot_world`` ``exec_depend`` keeps the "no ROS import
at runtime" invariant (D30) intact.
"""

from __future__ import annotations

import math
from typing import Mapping

from robot_world import WorldDocument, WorldObject

__all__ = [
    'BOX',
    'CYLINDER',
    'collidable_world_bodies_xml',
    'DEFAULT_BOX_SIZE',
    'DEFAULT_FRICTION',
    'DEFAULT_MASS',
    'derived_support_surfaces',
    'PHYSICAL_GEOMS_BY_LABEL',
    'PhysicalGeom',
    'SUPPORT_BODY_NAME',
    'SUPPORT_CENTER',
    'SUPPORT_HALF_EXTENT',
    'SUPPORT_HALF_THICKNESS',
    'SUPPORT_TOP_Z',
    'physical_geom_for_label',
]

#: Shape kinds, matching ``robot_moveit.scene_geometry`` (plain strings, no
#: enum) so the two tables read alike.
BOX = 'box'
CYLINDER = 'cylinder'

#: The fallback for a label the table does not know: the same 5 cm cube
#: ``scene_geometry.DEFAULT_BOX_SIZE`` uses (R3), so an unknown label gets the
#: same footprint in the sim as in the planning scene.
DEFAULT_BOX_SIZE = (0.05, 0.05, 0.05)

#: Fallback mass, kg, for a label with no estimate (ESTIMATED -- a light
#: household object). Kept well above ``mjMINVAL`` so a free-jointed body
#: always compiles (a free body below ``mjMINVAL`` is rejected).
DEFAULT_MASS = 0.3

#: Fallback friction (sliding, torsional, rolling), matching MuJoCo's own
#: default. ESTIMATED: a general household surface. Objects get it explicitly
#: so the model text records the intent rather than relying on an implicit
#: default.
DEFAULT_FRICTION = (1.0, 0.005, 0.0001)

#: Top of the support surface, metres, in the world frame (R5). Chosen so the
#: shipped seed's ``mug_1`` (center z=1.15, mug half-height 0.05) rests exactly
#: on it: ``1.15 - 0.05 = 1.10``.
SUPPORT_TOP_Z = 1.10

#: Half the support surface's horizontal extent (so 2 m x 2 m of table, R5):
#: large enough that the shipped seed's graspable objects sit on it, small
#: enough to stay a finite box a plane's infinite extent cannot be.
SUPPORT_HALF_EXTENT = 1.0

#: Half the support surface's thickness, metres (so a 10 cm slab, R5): thin,
#: but thick enough that the surface never intersects the robot's column or
#: arms, which is exactly why a finite box is used instead of a plane.
SUPPORT_HALF_THICKNESS = 0.05

#: Horizontal centre of the support surface ``(x, y)``, metres (R5: centre is a
#: converter constant/param).
#:
#: **Why it is not the world origin.** The robot's column mast is a 0.06 m sq.
#: capsule centred on ``base_link`` (the world origin at home) spanning world
#: z = 0.115 .. 1.445 -- i.e. right through ``SUPPORT_TOP_Z = 1.10``. A surface
#: whose footprint covers the origin therefore *intersects the mast*, and a
#: finite box does **not** avoid that (finiteness only bounds the surface's
#: edge; a box centred on the origin still covers it). VERIFIED: a free object
#: placed on an origin-centred surface in the full model (robot + rollers +
#: implicit integrator) is ejected at ~120 m/s by the mast contact. So the
#: surface is offset clear of the mast, under the kitchen cluster
#: :data:`SUPPORT_TOP_Z` was chosen for (R5).  (The derived per-object pads of
#: issue #152 R1' place themselves under their objects instead, so this default
#: only serves the historical single-surface path.)
SUPPORT_CENTER = (2.15, 0.0)

#: Name of the support-surface body in the derived MJCF (tests find it by name).
#: A :func:`derived_support_surfaces` list emits one per entry, suffixed with
#: its index (``world_support_0``, ``world_support_1``, ...), so the historical
#: single-surface name stays exactly as it was for the default path.
SUPPORT_BODY_NAME = 'world_support'

#: Minimum half-extent of a *derived* support pad, metres (issue #152 R1'): a pad
#: narrower than this stops reading as a surface and starts reading as a
#: pedestal. The derived half-extent never drops below it.
DERIVED_MIN_HALF_EXTENT = 0.12

#: Margin added to an object's footprint half-extent when deriving its pad's
#: half-extent (issue #152 R1'), so the object sits comfortably *inside* its pad
#: rather than hanging over the edge (an object whose centre is on the edge is
#: not resting on the pad in any useful sense).
DERIVED_HALF_EXTENT_MARGIN = 0.03


class PhysicalGeom:
    """One label's physical geometry: shape + MuJoCo dims + mass + friction.

    ``kind`` is :data:`BOX` or :data:`CYLINDER`; ``dims`` is the tuple MuJoCo's
    ``geom size`` expects for that kind -- box **half**-extents ``(hx, hy, hz)``,
    cylinder ``(radius, half_height)``. ``mass`` is kg and ``friction`` is the
    ``(slide, spin, roll)`` triple MuJoCo's ``geom friction`` expects.
    ``estimated`` marks a guessed value (all of them are, per D29/R5).
    """

    __slots__ = ('kind', 'dims', 'mass', 'friction', 'estimated')

    def __init__(self, kind: str, dims: tuple, mass: float,
                 friction: tuple = DEFAULT_FRICTION, estimated: bool = True):
        self.kind = kind
        self.dims = tuple(dims)
        self.mass = float(mass)
        self.friction = tuple(friction)
        self.estimated = estimated


#: Label -> :class:`PhysicalGeom`, the *physics* mirror of
#: ``robot_moveit.scene_geometry.GEOMETRY_BY_LABEL`` (R3).
#:
#: Shape + dims MUST mirror ``scene_geometry`` exactly (full -> half extents /
#: height), so the sim and the planning scene agree; mass + friction are added
#: here (ESTIMATED, not mirrored -- the planning scene carries no mass). Mirror
#: ``scene_geometry``, **not** ``robot_backends`` (which already diverges, e.g.
#: mug radius 0.035 vs 0.04).
PHYSICAL_GEOMS_BY_LABEL: Mapping[str, PhysicalGeom] = {
    # ESTIMATED: a 40 mm-radius, 100 mm-tall ceramic mug, ~0.3 kg.
    'mug': PhysicalGeom(CYLINDER, (0.04, 0.05), 0.3),
    # ESTIMATED: a 35 mm-radius, 90 mm-tall cup, ~0.25 kg.
    'cup': PhysicalGeom(CYLINDER, (0.035, 0.045), 0.25),
    # ESTIMATED: a 120 mm-radius, 10 mm-thick plate, ~0.4 kg.
    'plate': PhysicalGeom(CYLINDER, (0.12, 0.005), 0.4),
    # ESTIMATED: an 80 mm-radius, 50 mm-tall bowl, ~0.3 kg.
    'bowl': PhysicalGeom(CYLINDER, (0.08, 0.025), 0.3),
    # ESTIMATED: a closed 200 x 140 x 30 mm book, ~0.4 kg.
    'book': PhysicalGeom(BOX, (0.10, 0.07, 0.015), 0.4),
    # ESTIMATED: a 180 x 50 x 20 mm handheld remote, ~0.15 kg.
    'remote': PhysicalGeom(BOX, (0.09, 0.025, 0.01), 0.15),
    # ESTIMATED: a counter section, 600 x 600 x 900 mm, ~30 kg.
    'counter': PhysicalGeom(BOX, (0.30, 0.30, 0.45), 30.0),
    # ESTIMATED: a sofa, 1800 x 800 x 400 mm, ~40 kg.
    'sofa': PhysicalGeom(BOX, (0.90, 0.40, 0.20), 40.0),
    # ESTIMATED: a small side/coffee table, 800 x 800 x 400 mm, ~12 kg.
    'table': PhysicalGeom(BOX, (0.40, 0.40, 0.20), 12.0),
    # ESTIMATED: a dining chair, 450 x 450 x 900 mm, ~7 kg.
    'chair': PhysicalGeom(BOX, (0.225, 0.225, 0.45), 7.0),
    # ESTIMATED: a 1200 x 400 x 750 mm shelf unit, ~20 kg.
    'shelf': PhysicalGeom(BOX, (0.60, 0.20, 0.375), 20.0),
    # ESTIMATED: a tall 350 x 350 x 1700 mm cabinet, ~45 kg.
    'cabinet': PhysicalGeom(BOX, (0.175, 0.175, 0.85), 45.0),
    # ESTIMATED: a 250 x 350 x 300 mm trash bin, ~2.5 kg.
    'bin': PhysicalGeom(BOX, (0.125, 0.175, 0.15), 2.5),
    # ESTIMATED: a 400 mm-diameter, 300 mm-tall storage drum, ~5 kg.
    'drum': PhysicalGeom(CYLINDER, (0.20, 0.15), 5.0),
}


def physical_geom_for_label(label: str) -> PhysicalGeom:
    """Return the physical geometry for a world-object label.

    Unknown (or empty) labels fall back to the same 5 cm box the planning scene
    uses (:data:`DEFAULT_BOX_SIZE`) with :data:`DEFAULT_MASS`, so a label beyond
    the table still materializes physically rather than crashing the sim build.
    """
    entry = PHYSICAL_GEOMS_BY_LABEL.get(label)
    if entry is not None:
        return entry
    return PhysicalGeom(BOX, tuple(d / 2.0 for d in DEFAULT_BOX_SIZE),
                        DEFAULT_MASS)


def _box_diaginertia(mass: float, dims: tuple) -> tuple:
    """Return the solid-box inertia ``(Ixx, Iyy, Izz)`` for full box dims.

    ``dims`` are MuJoCo half-extents; the solid-box principal moments about the
    center are ``m/12 * (dy^2 + dz^2)`` and cyclic, using the *full* extents.
    Derived here (not hard-coded) so a mass/dimension retune cannot leave a
    stale tensor behind (R4; mirrors the ``_roller_body_xml`` pattern in
    ``mjcf_model``).
    """
    hx, hy, hz = dims
    x, y, z = 2.0 * hx, 2.0 * hy, 2.0 * hz
    ixx = mass * (y * y + z * z) / 12.0
    iyy = mass * (x * x + z * z) / 12.0
    izz = mass * (x * x + y * y) / 12.0
    return (ixx, iyy, izz)


def _cylinder_diaginertia(mass: float, dims: tuple) -> tuple:
    """Return the solid-cylinder inertia ``(Ixx, Iyy, Izz)`` for ``(r, half_h)``.

    MuJoCo's cylinder is z-aligned, so ``Ixx == Iyy`` (transverse) and ``Izz``
    is the barrel axis; both are the standard solid-cylinder results. Derived
    from mass + dims (R4), never hard-coded.
    """
    radius, half_h = dims
    height = 2.0 * half_h
    i_trans = mass * (3.0 * radius ** 2 + height ** 2) / 12.0
    i_axis = mass * radius ** 2 / 2.0
    return (i_trans, i_trans, i_axis)


def _diaginertia(geom: PhysicalGeom) -> tuple:
    """Return the inertia triple for a physical geom (shape dispatch)."""
    if geom.kind == CYLINDER:
        return _cylinder_diaginertia(geom.mass, geom.dims)
    return _box_diaginertia(geom.mass, geom.dims)


def _fmt(values) -> str:
    """Render a sequence of floats as a space-separated MJCF attribute value."""
    return ' '.join(f'{v:.8g}' for v in values)


def _quat_attr(object_pose) -> str:
    """Return the MJCF ``quat`` attribute value ``w x y z`` for a pose.

    MuJoCo orders a quaternion ``(w, x, y, z)``; :class:`robot_skills.Quaternion`
    orders it ``(x, y, z, w)``, so the components are reordered -- a silent
    transpose here would aim every object wrongly. An identity quaternion is
    emitted for the common case so the model text stays readable.
    """
    q = object_pose.orientation
    if (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 1.0):
        return '1 0 0 0'
    return _fmt((q.w, q.x, q.y, q.z))


def _rotation_matrix(orientation) -> tuple:
    """Return the 3x3 rotation matrix for a quaternion ``(x, y, z, w)``.

    The quaternion is normalized first: :class:`~robot_skills.Quaternion`
    rejects the zero quaternion but does not require unit length, and a
    non-unit input would otherwise scale the object's axes.
    """
    norm = orientation.norm()
    x = orientation.x / norm
    y = orientation.y / norm
    z = orientation.z / norm
    w = orientation.w / norm
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


def _oriented_aabb_half_extents(geom: PhysicalGeom, orientation) -> tuple:
    """Return world-frame AABB half-extents ``(hx, hy, hz)`` after orientation.

    A BOX's world AABB is ``|R|`` times its body half-extents. A CYLINDER is
    z-aligned in the body frame; its support along a world axis ``e`` is
    ``radius * sqrt(1 - (axis·e)^2) + half_height * |axis·e|``, where ``axis``
    is the rotated body z-axis (the third column of ``R``). Identity
    orientation recovers the unrotated extents the historical derivation used.
    """
    rotation = _rotation_matrix(orientation)
    if geom.kind == BOX:
        hx, hy, hz = geom.dims
        return (
            (abs(rotation[0][0]) * hx + abs(rotation[0][1]) * hy
             + abs(rotation[0][2]) * hz),
            (abs(rotation[1][0]) * hx + abs(rotation[1][1]) * hy
             + abs(rotation[1][2]) * hz),
            (abs(rotation[2][0]) * hx + abs(rotation[2][1]) * hy
             + abs(rotation[2][2]) * hz),
        )
    radius, half_height = geom.dims
    axis_x, axis_y, axis_z = rotation[0][2], rotation[1][2], rotation[2][2]
    return (
        (radius * math.sqrt(max(0.0, 1.0 - axis_x * axis_x))
         + half_height * abs(axis_x)),
        (radius * math.sqrt(max(0.0, 1.0 - axis_y * axis_y))
         + half_height * abs(axis_y)),
        (radius * math.sqrt(max(0.0, 1.0 - axis_z * axis_z))
         + half_height * abs(axis_z)),
    )


def derived_support_surfaces(document: WorldDocument) -> list:
    """Return the support pads a document's graspable objects imply (R1').

    **One pad per graspable object** (no grouping): the pad's top is the
    object's actual lowest point -- ``pose.z`` minus the world-frame vertical
    AABB half-extent after applying ``pose.orientation`` -- and its centre is
    the object's own ``(x, y)``, so the object rests on *its own* pad. The
    half-extent is the object's oriented horizontal footprint (the larger of
    its world-frame x/y AABB half-extents) plus
    :data:`DERIVED_HALF_EXTENT_MARGIN`, never less than
    :data:`DERIVED_MIN_HALF_EXTENT`.

    Per-object pads (rather than one pad per resting height, issue #152 R1) are
    what let a cluster of objects that must *straddle* the navigation corridor
    rest correctly while every pad stays off it: two objects at one counter
    height on opposite sides of ``y = 0`` get two pads, neither crossing the
    corridor, where a single grouped surface necessarily would.

    Non-graspable objects contribute **no** pad: they are static obstacles, not
    resting places (a sofa is not a table, and the kitchen ``counter`` is not a
    shelf). The result is a list of ``(top_z, center_x, center_y, half_extent)``
    tuples in **ascending top_z** order (document order within a tie), ready for
    :func:`collidable_world_bodies_xml`'s ``support_surfaces`` keyword.
    """
    surfaces = []
    for obj in document.objects:
        if not obj.graspable:
            continue
        geom = physical_geom_for_label(obj.label)
        position = obj.pose.position
        half_x, half_y, half_z = _oriented_aabb_half_extents(
            geom, obj.pose.orientation)
        footprint_half = max(half_x, half_y)
        surfaces.append((
            position.z - half_z,
            position.x,
            position.y,
            max(DERIVED_MIN_HALF_EXTENT,
                footprint_half + DERIVED_HALF_EXTENT_MARGIN),
        ))
    surfaces.sort(key=lambda surface: surface[0])
    return surfaces


def _support_body_xml(support_top_z: float, support_center: tuple,
                      *, half_extent: float = SUPPORT_HALF_EXTENT,
                      name: str = SUPPORT_BODY_NAME) -> str:
    """Return the finite support-surface ``<body>`` block (R5).

    A *static* body (no joint, no inertial) whose single collidable box has its
    top face at ``support_top_z``: the box center sits half a thickness below
    that, so an object placed with its bottom at ``support_top_z`` rests on the
    top face. It is a finite box, not a plane, so it cannot extend to infinity
    and intersect the robot's column or arms -- and it is offset horizontally
    to ``support_center`` (the default :data:`SUPPORT_CENTER`) so its *footprint*
    is clear of the mast too.

    ``half_extent``/``name`` parameterize a :func:`derived_support_surfaces`
    entry (issue #152 R1) while the default call keeps the historical single
    surface exactly as it was (half-extent :data:`SUPPORT_HALF_EXTENT`, name
    :data:`SUPPORT_BODY_NAME`).
    """
    cx, cy = support_center
    center_z = support_top_z - SUPPORT_HALF_THICKNESS
    return '\n'.join([
        f'<body name="{name}" pos="{_fmt((cx, cy, center_z))}">',
        (f'  <geom name="{name}_geom" type="box" '
         f'size="{_fmt((half_extent, half_extent, SUPPORT_HALF_THICKNESS))}" '
         f'friction="{_fmt(DEFAULT_FRICTION)}"/>'),
        '</body>',
    ])


def _object_body_xml(obj: WorldObject) -> str:
    """Return one object's ``<body>`` block (R4).

    A **graspable** object is a free-jointed body -- ``<freejoint>`` + a
    shape-derived ``<inertial>`` + a collidable ``<geom>`` with *default*
    contype/conaffinity (so it participates in contact) and no ``gravcomp``, so
    it falls under gravity and rests on the support surface. A **non-graspable**
    object is a static body: no joint, no inertial, just the collidable geom.
    """
    geom = physical_geom_for_label(obj.label)
    pos = obj.pose.position
    lines = [
        f'<body name="{obj.object_id}" pos="{_fmt((pos.x, pos.y, pos.z))}" '
        f'quat="{_quat_attr(obj.pose)}">',
    ]
    if obj.graspable:
        lines.append(f'  <freejoint name="{obj.object_id}_free"/>')
        lines.append(
            f'  <inertial pos="0 0 0" mass="{geom.mass:g}" '
            f'diaginertia="{_fmt(_diaginertia(geom))}"/>')
    lines.append(
        f'  <geom name="{obj.object_id}_geom" type="{geom.kind}" '
        f'size="{_fmt(geom.dims)}" friction="{_fmt(geom.friction)}"/>')
    lines.append('</body>')
    return '\n'.join(lines)


def collidable_world_bodies_xml(
        document: WorldDocument, *, support_top_z: float = SUPPORT_TOP_Z,
        support_center: tuple = SUPPORT_CENTER,
        support_surfaces=None) -> str:
    """Return the ``<body>`` fragment for a world document's collidable scene.

    The fragment is passed to
    :func:`robot_description.mjcf_model.write_mjcf_model`'s ``world_bodies``
    keyword, which splices it into the worldbody *after* the floor, so the sim
    gets the drive floor **and** these support surface(s) + these objects.

    Order is deterministic: the support surface(s) first, then every object in
    ``document.objects`` order. ``support_top_z`` and ``support_center`` are
    keywords (R5) so a test can place the surface to match its own seeded
    object without touching a module constant -- and so a different scene can
    put the surface where its objects are. ``support_center`` must clear the
    robot's column mast (see :data:`SUPPORT_CENTER`); the default does.

    ``support_surfaces`` (issue #152 R1) selects how many surfaces are emitted:

    * ``None`` (the default) keeps the historical **single** surface at
      ``support_top_z``/``support_center`` (half-extent
      :data:`SUPPORT_HALF_EXTENT`), so a caller that does not ask for derived
      surfaces gets byte-for-byte the previous fragment.
    * a sequence of ``(top_z, center_x, center_y, half_extent)`` tuples (as
      :func:`derived_support_surfaces` returns) emits one **static** surface
      body per entry -- ``world_support_0``, ``world_support_1``, ... in order.
      The ``support_top_z``/``support_center`` keywords are then ignored: the
      caller has placed every surface itself.

    The fragment is *not* indented here -- ``mjcf_model._insert_world_bodies``
    re-indents it one level when it splices it in (the same contract
    ``FLOOR_BODIES`` relies on). An empty document still emits the support
    surface: the surface is part of "the physical world", and a scene with
    no objects still needs a place for one to be put.
    """
    if support_surfaces is None:
        blocks = [_support_body_xml(support_top_z, support_center)]
    else:
        blocks = [
            _support_body_xml(top_z, (cx, cy), half_extent=half_extent,
                              name=f'{SUPPORT_BODY_NAME}_{index}')
            for index, (top_z, cx, cy, half_extent) in enumerate(support_surfaces)
        ]
    blocks.extend(_object_body_xml(obj) for obj in document.objects)
    return '\n'.join(blocks)
