# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""PR7/PR8b — the MuJoCo MJCF derivation gate (issues #89 / #92).

The URDF stays the single source of truth; the MJCF is *derived* from it at
call time by ``robot_description.mjcf_model.load_mjcf_model`` and the
hand-authored overlay in ``mjcf/overlay.xml`` is the only MJCF text in the
repo. This file is the matching claim *at the source* (same home as
``test_robot_model.py``): the description package owns the loader, so it owns
the loader's gate here, independent of any consumer.

The assertions are the issues' acceptance criteria, made exact against the
probed model (see ``docs/features/i92-pr8b-mujoco-sim-bringup/status.md``
rulings R-PR8b-6/11/12):

1. MuJoCo loads the derived model (no exception) — the load itself is the
   strongest single claim, covering the expand footprint, mesh resolution and
   the overlay splice.
2. ``nq == nv == 18`` — the URDF's 18 non-fixed DOF (3 continuous wheels +
   1 prismatic column + 14 revolute arms/grippers) all survive derivation.
   ``nu == 18`` — dfki-ric/mujoco_ros2_control's franka-hand pattern (PR8b
   probe; R-PR8b-12): every gripper joint, including the 2 mirror jaws, gets
   its own position actuator, and dfki-ric derives the mirror command from the
   driven joint's command via the URDF <mimic> (multiplier -1). So all 18 DOF
   are actuated (3 <velocity> wheels + 15 <position>). ``neq == 0`` — no
   <equality> constraints; dfki-ric reads <mimic> natively (it would fight a
   MuJoCo equality constraint).
3. ``nbody == 19`` — this is the **fusestatic** number, NOT the URDF's 32
   links (R-PR7-5). The static trunk (``base_link``/``base_chassis_link``/
   ``column_rail_link`` and the massless frames) is folded into the world body
   by MuJoCo's default ``fusestatic``, which is exactly the D31 check: the
   fixed-jointed ``column_rail_link`` IS folded in. Asserting 19 pins the
   *derived* reality rather than inheriting the 32-link assumption.
4. One ``mj_step`` smoke without NaN — the tree is physically steppable
   (contacts engage) and nothing explodes.
5. The head camera sits at the REP-103 optical frame — a ``head_camera``
   camera + ``head_camera_site`` at pos ``(0,0,0.05)`` with euler
   ``(0, -pi/2, +pi/2)`` relative to the ``column_top`` body (R-PR7-6). That
   frame is where the URDF's ``head_camera_optical_frame`` lives once
   ``fusestatic`` folds the massless camera frames away.
6. PR8b (dfki-ric): the overlay names every commandable actuator (18: 3
   <velocity> wheels + 15 <position>) and drives the gripper mirrors from the
   driven command via the URDF <mimic> tag.
"""

import math

import mujoco
import numpy as np

from robot_description.mjcf_model import load_mjcf_model

#: URDF-derived DOF count: 3 continuous + 1 prismatic + 14 revolute = 18.
#: Every non-fixed joint survives derivation, so nq == nv == 18.
ACTUATED_DOF = 18

#: Commandable MJCF actuators after the dfki-ric swap (R-PR8b-12): 18 — 3
#: <velocity> wheels + 13 <position> (column, 10 arm, 2 driven grippers) + 2
#: <position> mirror jaws. dfki-ric gives every gripper joint its own actuator
#: (franka-hand pattern) and derives the mirror command from the driven
#: command via the URDF <mimic>, so nu == nq == nv == 18.
COMMANDABLE_ACTUATORS = 18

#: MuJoCo equality constraints. dfki-ric reads URDF <mimic> natively (R-PR8b-6
#: probe), so no <equality> block is spliced; neq stays 0 (a MuJoCo equality
#: would fight the plugin's own mirror-command handling).
GRIPPER_MIMIC_EQUALITIES = 0

#: ``nbody`` after MuJoCo's default ``fusestatic`` folds the static trunk
#: (base + column_rail_link + massless frames) into the world body. Distinct
#: from the URDF's 32 links by design — see module docstring / R-PR7-5.
FUSESTATIC_NBODY = 19

#: Head-camera optical-frame pose relative to the ``column_top`` body: the
#: URDF's ``head_camera_mount`` xyz (0,0,0.05) composed with the
#: ``head_camera_optical_joint`` rpy (0, -pi/2, +pi/2) (R-PR7-6).
CAM_REL_POS = (0.0, 0.0, 0.05)


def test_nq_nv_match_urdf_derived_dof_counts():
    """Joints agree with the URDF's 18 non-fixed DOF (all survive derivation)."""
    model = load_mjcf_model()
    assert model.nq == ACTUATED_DOF
    assert model.nv == ACTUATED_DOF


def test_nu_reflects_dfki_ric_all_dof_actuated():
    """Commandable actuators = 18 (every DOF, incl. both gripper mirrors)."""
    model = load_mjcf_model()
    assert model.nu == COMMANDABLE_ACTUATORS


def test_neq_no_equality_constraints():
    """dfki-ric reads URDF <mimic> natively; no <equality> is spliced."""
    model = load_mjcf_model()
    assert model.neq == GRIPPER_MIMIC_EQUALITIES


def test_nbody_reflects_fusestatic_not_urdf_link_count():
    """Fusestatic folds the static trunk into the world body (D31 check)."""
    model = load_mjcf_model()
    assert model.nbody == FUSESTATIC_NBODY


def test_all_commandable_actuators_are_named_and_target_the_joint():
    """Every commandable actuator is named == the joint it drives (ros2_control seam).

    dfki-ric's mujoco_ros2_control maps URDF ros2_control joints to MJCF
    actuators by name / target joint (R-PR8b-6; probe), so every one of the 18
    commandable actuators must carry the joint's name and target that joint —
    including the 2 gripper-mirror jaws (each its own <position> actuator).
    """
    model = load_mjcf_model()
    assert model.nu == COMMANDABLE_ACTUATORS
    for i in range(model.nu):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        assert name is not None, f'actuator {i} is unnamed'
        trnt = int(model.actuator_trntype[i])
        trid = int(model.actuator_trnid[i, 0])
        assert trnt == mujoco.mjtTrn.mjTRN_JOINT, f'actuator {i} not joint-type'
        jn = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, trid)
        assert jn == name, f'actuator {name!r} targets {jn!r}, not itself'


def test_one_mj_step_smoke_has_no_nan():
    """A single integration step stays finite (no exploding tree)."""
    model = load_mjcf_model()
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data)
    assert not np.isnan(data.qpos).any()
    assert not np.isnan(data.xpos).any()


def _camera_site_frame(model):
    """Return (object-name, world_pos, world_R) of the head camera site."""
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE,
                                b'head_camera_site')
    assert site_id >= 0, 'head_camera_site site missing from derived model'
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    pos = data.site_xpos[site_id].copy()
    rot = data.site_xmat[site_id].reshape(3, 3).copy()
    return site_id, pos, rot


def test_head_camera_site_at_rep103_optical_pose():
    """The camera site lives at the URDF's optical frame relative to column_top."""
    model = load_mjcf_model()
    _, pos, _ = _camera_site_frame(model)

    # Verify the site exists (name resolved) — implied by no exception.
    # Relative frame check: cross-check the world position tracks column_top's
    # world position + the mount offset. At the built-in zero state the base is
    # static at the origin; the column_top datum is at (0, 0, column_datum).
    # Read column_top's world position and confirm pos == col_top + CAM_REL_POS.
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    col_top_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, b'column_top')
    col_top_pos = data.xpos[col_top_id]
    expected = col_top_pos + np.array(CAM_REL_POS)
    np.testing.assert_allclose(pos, expected, atol=1e-4)


def test_head_camera_orientation_is_rep103_optical():
    """The camera site's world frame is the REP-103 optical frame.

    At the (static, zero) home state the ``column_top`` body's own world
    orientation is the identity (only fixed joints and a prismatic slide lie
    before it), so the sensor site's world orientation equals the overlay's
    declared ``euler="0 -pi/2 +pi/2"`` applied by MuJoCo. The resulting frame
    is the REP-103 optical frame: z forward (the head's +x, the depth axis),
    x right, y down. That is the frame road-map #4's RGB-D pipeline consumes,
    and is what the issue means by "camera present at the correct pose".
    """
    model = load_mjcf_model()
    _, _, rot = _camera_site_frame(model)
    # Probe-verified REP-103 optical frame at home (see status.md R-PR7-6):
    #   z forward/+world-x, x right/+world-y, y down/-world-z.
    expected = np.array([[0.0, 0.0, -1.0],
                         [1.0, 0.0, 0.0],
                         [0.0, -1.0, 0.0]])
    np.testing.assert_allclose(rot, expected, atol=1e-3)


def test_head_camera_declared():
    """The head-camera sensor site + framepos sensor survive; ncam stays 0.

    dfki-ric creates a MujocoDepthCamera per MJCF <camera>, and that node
    aborts on eglInitialize failure in the headless bringup env (no GPU/EGL),
    so the overlay deliberately omits the <camera> ELEMENT (R-PR8b overlay
    header, point 3). The <site> + framepos sensor (roadmap #4's RGB-D seam)
    must be present; ncam must be 0 so the sim spawns headless cleanly.
    """
    model = load_mjcf_model()
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE,
                                b'head_camera_site')
    assert site_id >= 0, 'head_camera_site site missing'
    # At least one sensor exists (the framepos on the camera site).
    assert model.nsensor >= 1
    # No camera element: ncam == 0 keeps the headless sim EGL-free (R-PR8b).
    assert model.ncam == 0


def test_jaw_joint_ranges_are_mirror_negations_in_the_derived_model():
    """The derived MJCF carries the negated mirror-jaw range, not the driven one.

    Issue #156 (R-M2). The URDF is the single source of truth, so the fix landed
    in ``gripper.xacro``; this asserts it *survives derivation* -- the MuJoCo URDF
    importer copies a joint's declared ``range`` verbatim (it drops ``<mimic>``
    entirely, so the mirror is a plain limited hinge here), and the dfki-ric
    plugin clamps the mirror command to that range. Before the fix the mirror
    carried the driven joint's ``[-1.5, 0]`` and an "open" command (mirror +1.5)
    was clamped back to 0, so the jaw never opened. The negation is the
    ``mimic offset == 0`` case only: a future ``<mimic offset="c">`` would
    move the mirror's reach to ``[c-upper, c-lower]`` and this contract must be
    revisited.
    """
    model = load_mjcf_model()
    for side in ('left', 'right'):
        driven = model.jnt_range[model.joint('%s_gripper' % side).id]
        mirror = model.jnt_range[model.joint('%s_gripper_mirror' % side).id]
        np.testing.assert_allclose(driven, (-1.5, 0.0), atol=1e-12)
        np.testing.assert_allclose(mirror, (0.0, 1.5), atol=1e-12)
        np.testing.assert_allclose(mirror, (-driven[1], -driven[0]), atol=1e-12)


def test_jaw_joints_carry_the_stabilising_joint_damping():
    """Every derived jaw joint carries the joint-level damping the fix added.

    Issue #156 (R-M1): the jaw DOF was an undamped, numerically unstable pure-P
    oscillator at dt = 0.002 s (effective jaw-DOF inertia ~1.2e-4 kg*m^2,
    ``<position kp=100>``), so it diverged from ``qpos0=0`` within ~25 steps and
    jammed on self-contact.
    The chosen joint-level term is ``dof_damping`` (URDF ``<dynamics damping>``)
    on all four jaw joints. Also asserts the actuator side of the contract: the
    jaw DOF stays a POSITION actuator with kp = 100 (dfki-ric classifies it as
    POSITION only while ``biasprm[2] == 0``, so no ``dampratio``/``kv`` may be
    used, and the jaws must stay stiff for real grasping).
    """
    model = load_mjcf_model()
    for side in ('left', 'right'):
        for name in ('%s_gripper' % side, '%s_gripper_mirror' % side):
            dof = model.joint(name).dofadr[0]
            assert model.dof_damping[dof] > 0.0, (
                '%s has no joint damping (%r); the jaw DOF is unstable at '
                'dt=0.002 s without it' % (name, model.dof_damping[dof]))
            actuator = model.actuator(name)
            assert actuator.gainprm[0] == -actuator.biasprm[1], (
                '%s is no longer a POSITION actuator (gainprm[0]=%r, biasprm[1]=%r)'
                % (name, actuator.gainprm[0], actuator.biasprm[1]))
            assert actuator.biasprm[2] == 0.0, (
                '%s has a velocity bias term (biasprm[2]=%r): dfki-ric would '
                'stop classifying it POSITION' % (name, actuator.biasprm[2]))
    # Left and right are the same mechanism (mirrored macro), so the term agrees.
    assert (model.dof_damping[model.joint('left_gripper').dofadr[0]]
            == model.dof_damping[model.joint('right_gripper').dofadr[0]])


def test_gripper_pad_faces_follow_the_grip_axis():
    """RULING M20/M27: each pad FACE is parallel to the axis the pads separate along.

    The jaws are hinged, so a pad whose box axes are the jaw body's axes turns
    *with* the hinge: at the 20 mm opening each face sat 5.69 deg off the
    separation axis, and the two plates formed a V that squeezed a part down it
    instead of pinching it (issue #155, measured slide 0.5-0.7 mm per mm of pad
    rise). ``mjcf_model`` therefore rotates each pad box about the hinge by
    ``_GRIPPER_PAD_FACE_ANGLE_DEG`` -- without touching its size, material or
    the jaw shell. M27 moves the boxes 2 mm outward for closed-jaw clearance,
    which moves the 20 mm opening to ~-0.082 rad; the face angle follows it.
    """
    model = load_mjcf_model()
    data = mujoco.MjData(model)
    opening = -0.082                    # physical 20 mm opening after M27
    for pan in ('right_gripper', 'right_gripper_mirror'):
        data.qpos[model.joint(pan).qposadr[0]] = (
            opening if pan == 'right_gripper' else -opening)
    mujoco.mj_kinematics(model, data)
    pads = {}
    for jaw in ('upper', 'lower'):
        body = model.body('right_gripper_%s_jaw_link' % jaw).id
        geom = [g for g in range(model.ngeom)
                if model.geom_bodyid[g] == body
                and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX][0]
        pads[jaw] = (data.geom_xpos[geom].copy(),
                     data.geom_xmat[geom].reshape(3, 3)[:, 2].copy(),
                     model.geom_quat[geom])
    axis = pads['upper'][0] - pads['lower'][0]
    axis /= np.linalg.norm(axis)
    for jaw in ('upper', 'lower'):
        normal = pads[jaw][1]
        off = math.degrees(math.acos(min(1.0, abs(float(normal @ axis)))))
        assert off < 1.0, (
            '%s pad face is %.2f deg off the grip axis; the M20 correction did '
            'not apply' % (jaw, off))
    # The correction is the hinge angle at that opening, mirrored per jaw.
    half = math.radians(4.7) / 2.0
    np.testing.assert_allclose(pads['upper'][2], (math.cos(half), 0.0,
                                                  math.sin(half), 0.0),
                               atol=1e-6)
    np.testing.assert_allclose(pads['lower'][2], (math.cos(half), 0.0,
                                                  -math.sin(half), 0.0),
                               atol=1e-6)


def test_gripper_pads_never_self_contact_through_the_jaw_range():
    """M20/M27: the tilted pad boxes must clear each other at every jaw angle.

    Rotating each pad box 5.7 deg about its own centre (M20) grows its
    projected half-thickness along the separation axis from 5.0 mm to
    6.47 mm. With the pad centres the pad thickness apart at q=0 (10 mm),
    the two tilted boxes interpenetrated by 2.9 mm there, producing two
    pad/pad contacts, a chattering closed-jaw rest and a failed bringup jaw
    tracking test. M27 moves each box 2 mm outward along the separation axis.

    Sweeps the full jaw range in 0.01 rad steps and asserts the pad/pad
    signed distance stays >= 0 (with a real margin at the closed stop) and
    that the closed stop produces no pad/pad contact. This is the check that
    would have caught the M20 overlap.
    """
    model = load_mjcf_model()
    data = mujoco.MjData(model)
    pads = {}
    for jaw in ('upper', 'lower'):
        body = model.body('right_gripper_%s_jaw_link' % jaw).id
        pads[jaw] = [g for g in range(model.ngeom)
                     if model.geom_bodyid[g] == body
                     and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX][0]
    driven = model.joint('right_gripper')
    mirror = model.joint('right_gripper_mirror')
    minimum = None
    for step in range(151):
        jaw_angle = -0.01 * step
        data.qpos[:] = 0.0
        data.qpos[driven.qposadr[0]] = jaw_angle
        data.qpos[mirror.qposadr[0]] = -jaw_angle
        mujoco.mj_kinematics(model, data)
        distance = mujoco.mj_geomDistance(
            model, data, pads['upper'], pads['lower'], 0.05, None)
        minimum = distance if minimum is None else min(minimum, distance)
        assert distance >= 0.0, (
            'pad/pad signed distance %.6f m at jaw %.2f rad: the pads '
            'interpenetrate (M20 rotation without M27 clearance offset)'
            % (distance, jaw_angle))
    assert minimum >= 5e-4, (
        'closed-jaw pad clearance only %.6f m; expected the M27 outward '
        'offset to leave >= 0.5 mm at q=0' % minimum)
    # The closed stop must not generate a pad/pad contact at all.
    data.qpos[:] = 0.0
    mujoco.mj_kinematics(model, data)
    mujoco.mj_collision(model, data)
    pad_contacts = [contact for contact in data.contact
                    if {int(contact.geom1), int(contact.geom2)}
                    == {pads['upper'], pads['lower']}]
    assert not pad_contacts, (
        'closed jaw still produces %d pad/pad contact(s)'
        % len(pad_contacts))


def test_gripper_pad_boxes_carry_explicit_rubber_contact():
    """The four fingertip pad boxes carry an explicit pad contact material.

    Issue #155, RULINGS M17 (friction, condim) and M19 (pad height; the M18
    per-pad ``solref`` is reverted). The pads are the only geoms that can
    touch a grasped part (the jaw shell meshes sit behind them: ``|z| >=
    0.01 m`` off the grip plane, ``x <= 0.0114 m``), and the grasp must hold
    by friction. The URDF has no such fields, so
    ``mjcf_model._set_gripper_pad_friction`` stamps the pad box geoms -- and
    only those: the jaw shell mesh beside each box must keep the overlay
    default, which is the proof the ``<default>`` (inherited by wheels, floor
    and objects) was not edited.

    The pad geometry assertion is M19's: the pad boxes are 30 x 20 x 10 mm
    (``gripper.xacro`` ``fingertip_x``), so the extent along the finger --
    the near-vertical lift axis at the grasp -- exceeds the 20 mm contact
    face of the part. The 20 mm width and the 10 mm closed-gap thickness
    (which sets the grip aperture) are unchanged, and with the M18 revert the
    pads carry the overlay's ``solref = (0.01, 1.0)`` like the jaw shell.
    """
    model = load_mjcf_model()
    for side in ('left', 'right'):
        for jaw in ('upper', 'lower'):
            body_id = model.body(
                '%s_gripper_%s_jaw_link' % (side, jaw)).id
            geoms = [g for g in range(model.ngeom)
                     if model.geom_bodyid[g] == body_id]
            pads = [g for g in geoms
                    if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
            shells = [g for g in geoms
                      if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
            assert len(pads) == 1 and len(shells) == 1, (
                '%s/%s: expected one pad box and one jaw shell, got %r'
                % (side, jaw, geoms))
            pad = pads[0]
            np.testing.assert_allclose(
                model.geom_friction[pad], (1.1, 0.05, 0.002), atol=1e-12)
            # The rotational components only exist for a condim >= 4 contact.
            assert model.geom_condim[pad] == 6
            # M19: 30 mm along the finger (the lift axis), 20 mm wide,
            # 10 mm thick (the closed-gap / aperture axis, unchanged).
            np.testing.assert_allclose(
                model.geom_size[pad], (0.015, 0.01, 0.005), atol=1e-12)
            # M19 revert: the pad keeps the overlay's contact softness (10 ms
            # time constant); the M18 2 ms override is gone.
            np.testing.assert_allclose(
                model.geom_solref[pad], (0.01, 1.0), atol=1e-12)
            # The jaw shell keeps the overlay default (0.4 / 0.02 / 10 ms).
            np.testing.assert_allclose(
                model.geom_friction[shells[0]], (1.0, 0.4, 0.02), atol=1e-12)
            np.testing.assert_allclose(
                model.geom_solref[shells[0]], (0.01, 1.0), atol=1e-12)


def test_arm_joints_carry_joint_damping_in_derived_mjcf():
    """Derived MJCF puts arm <dynamics damping> into dof_damping (#162).

    Also asserts the actuator contract stays untouched: arm joints remain
    POSITION actuators with biasprm[2] == 0 (no velocity bias / dampratio).
    """
    import pytest

    model = load_mjcf_model()
    expected = {
        'shoulder_pan': 2.5,
        'shoulder_lift': 2.5,
        'elbow_flex': 1.5,
        'wrist_flex': 0.8,
        'wrist_roll': 0.5,
    }
    for suffix, want in expected.items():
        for side in ('left', 'right'):
            name = f'{side}_{suffix}'
            dof = model.joint(name).dofadr[0]
            assert model.dof_damping[dof] == pytest.approx(want, abs=1e-9)
            actuator = model.actuator(name)
            assert actuator.biasprm[2] == 0.0, (
                f'{name} has velocity bias term (dampratio not allowed)')
