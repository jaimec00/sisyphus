# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Issue #80: the extended-column, arm-forward pose stays upright in MuJoCo.

The in-process scene model is free-jointed and, as shipped, has no floor, so
this regression splices the same static floor plane the ROS sim uses.  The
representative pose is full column travel (0.45 m) with both arms at joint
zero, which puts the wrists forward of the base.  A 2 s hold on that pose
must keep the base tilt under :data:`MAX_TILT_DEG`.
"""

import math

import mujoco
import numpy as np

from robot_description.mjcf_model import FLOOR_BODIES, load_mjcf_model_with_scene

#: Full model column travel, metres (``column.xacro`` ``max_column_height``).
COLUMN_HEIGHT_M = 0.45
#: Hold duration for the upright check, seconds.
HOLD_SECONDS = 2.0
#: Stated tip-angle limit, degrees.  Measured hold tilt on this pose is
#: well under 1 deg; a tip-over runs past 40 deg.  5 deg sits above contact
#: chatter and below a fall.
MAX_TILT_DEG = 5.0
#: Minimum CoM signed margin inside the 3-wheel support triangle, m.
#: 10 mm fails well before CoM reaches a support-polygon edge.
MIN_SUPPORT_MARGIN_M = 0.010

_ARM_JOINTS = (
    'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll')
_WHEEL_JOINTS = (
    'base_left_wheel', 'base_back_wheel', 'base_right_wheel')


def _joint_qposadr(model, name):
    """Return the qpos address of the joint named ``name``."""
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    assert joint_id >= 0, name
    return int(model.jnt_qposadr[joint_id])


def _actuator_id(model, name):
    """Return the actuator id named ``name``, or -1 if the model has none."""
    return int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name))


def _set_joint(model, data, name, value):
    """Write ``value`` into the joint qpos and its position actuator, if any."""
    data.qpos[_joint_qposadr(model, name)] = value
    actuator_id = _actuator_id(model, name)
    if actuator_id >= 0:
        data.ctrl[actuator_id] = value


def _base_tilt_deg(data, body_id):
    """Return the angle between ``base_link`` +z and world +z, in degrees."""
    rotation = data.xmat[body_id].reshape(3, 3)
    cosine = float(np.clip(rotation[2, 2], -1.0, 1.0))
    return math.degrees(math.acos(cosine))


def _home_extended_forward(model, data):
    """Place the free base at the origin, column up, arms at joint zero."""
    mujoco.mj_resetData(model, data)
    free_adr = _joint_qposadr(model, 'base_free')
    data.qpos[free_adr:free_adr + 7] = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    _set_joint(model, data, 'column_lift', COLUMN_HEIGHT_M)
    for side in ('left', 'right'):
        for suffix in _ARM_JOINTS:
            _set_joint(model, data, f'{side}_{suffix}', 0.0)
        gripper = f'{side}_gripper'
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, gripper)
        open_qpos = float(model.jnt_range[joint_id, 0])
        _set_joint(model, data, gripper, open_qpos)
        _set_joint(model, data, f'{gripper}_mirror', -open_qpos)
    for wheel in _WHEEL_JOINTS:
        actuator_id = _actuator_id(model, wheel)
        if actuator_id >= 0:
            data.ctrl[actuator_id] = 0.0
    mujoco.mj_forward(model, data)


def test_extended_column_arm_forward_pose_stays_upright():
    """Full column and forward arms must not tip past the stated angle.

    Loads the in-process free-jointed model with a floor, holds the
    representative pose for :data:`HOLD_SECONDS`, and asserts the base tilt
    stays under :data:`MAX_TILT_DEG`.
    """
    model = load_mjcf_model_with_scene(FLOOR_BODIES)
    data = mujoco.MjData(model)
    _home_extended_forward(model, data)

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    assert body_id >= 0
    steps = int(round(HOLD_SECONDS / float(model.opt.timestep)))
    max_tilt = 0.0
    for _ in range(steps):
        mujoco.mj_step(model, data)
        tilt = _base_tilt_deg(data, body_id)
        assert math.isfinite(tilt), 'base tilt became non-finite during the hold'
        max_tilt = max(max_tilt, tilt)

    assert max_tilt < MAX_TILT_DEG, (
        'extended-column arm-forward pose tilted %.3f deg, limit %.1f deg'
        % (max_tilt, MAX_TILT_DEG))


def _triangle_signed_margin_m(px, py, vertices):
    """Signed distance (m) from point to closest triangle edge (+ inside).

    ``vertices`` is three ``(x, y)`` vertices in CCW or CW order. Pure.
    """
    ax, ay = vertices[0]
    bx, by = vertices[1]
    cx, cy = vertices[2]
    signed_area2 = ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
    orient = 1.0 if signed_area2 >= 0.0 else -1.0
    margins = []
    for x1, y1, x2, y2 in (
            (ax, ay, bx, by), (bx, by, cx, cy), (cx, cy, ax, ay)):
        length = math.hypot(x2 - x1, y2 - y1)
        cross = (x2 - x1) * (py - y1) - (y2 - y1) * (px - x1)
        margins.append(orient * cross / length)
    return min(margins)


def _joint_body_id(model, joint_name):
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    assert jid >= 0, joint_name
    return int(model.jnt_bodyid[jid])


def _support_vertices(model, data):
    """Wheel-centre triangle ``(x, y)`` vertices in world coordinates."""
    pts = []
    for wheel in _WHEEL_JOINTS:
        bid = _joint_body_id(model, wheel)
        pts.append((float(data.xpos[bid][0]), float(data.xpos[bid][1])))
    return pts


def _whole_body_com_xy(model, data):
    masses = np.asarray(model.body_mass[1:], dtype=float)
    positions = np.asarray(data.xipos[1:], dtype=float)
    total = float(masses.sum())
    com = (positions * masses[:, None]).sum(axis=0) / total
    return float(com[0]), float(com[1]), total


def _body_x_in_base(model, data, body_id):
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    base_pos = data.xpos[base_id]
    return float(data.xpos[body_id][0] - base_pos[0])


def _arm_values_for_mode(model, mode):
    """Return ``(left_shoulder, right_shoulder, left_elbow, right_elbow)``."""
    if mode == 'both_zero':
        return (0.0, 0.0, 0.0, 0.0)
    # Fraction of joint range chosen to sit well inside limits and away from 0.
    vals = []
    for suffix, frac in (('shoulder_lift', 0.35), ('elbow_flex', 0.35)):
        pair = []
        for side in ('left', 'right'):
            jid = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_JOINT, f'{side}_{suffix}')
            low = float(model.jnt_range[jid][0])
            high = float(model.jnt_range[jid][1])
            pair.append(low + frac * (high - low))
        vals.append((pair[0], pair[1]))
    (ls, rs), (le, re_) = vals
    if mode == 'both_reach':
        return (ls, rs, le, re_)
    if mode == 'left_reach':
        return (ls, 0.0, le, 0.0)
    raise ValueError(f'unknown mode {mode!r}')


def _joint_name_for_dof(model, dof_idx):
    """Return URDF/MJCF joint name driving ``dof_idx`` (or 'unknown')."""
    jnt_id = int(model.dof_jntid[int(dof_idx)])
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jnt_id)
    return str(name) if name is not None else f'joint_id={jnt_id}'


def _geom_name(model, geom_id):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(geom_id))
    if name is not None:
        return str(name)
    body_id = int(model.geom_bodyid[int(geom_id)])
    bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
    return f'geom{int(geom_id)}({bname})'


_TRACE_KEYS = (
    'column', 'mode', 'payload', 'accel', 'settle_tilt', 'max_tilt',
    'final_tilt', 'min_margin_m', 'col_min', 'col_max', 'col_end',
    'blowup', 'warnings',
)


def _configure_servo_holds_for_envelope(model):
    """Configure test-private PD holds so target poses are actually held.

    ``overlay.xml`` ships placeholder ``<position kp=100>`` actuators with no
    damping (``dampratio`` omitted for dfki-ric's classifier). On tiny gripper
    jaw inertias an undamped ``kp=100`` spring is above the explicit-Euler
    stability bound and diverges in ~0.1 s, and on the column ``kp=100`` droops
    ~0.5 m under gravity. Real ball-screw lifts and servo loops do not droop
    like that. On this **private in-memory test model only** (production MJCF
    untouched) we switch to ``implicitfast`` integration and add viscous
    damping on position actuators plus a stiff, damped column hold, so each
    sweep cell holds its intended column/reach/payload pose.
    """
    model.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
    col_act = _actuator_id(model, 'column_lift')
    for aid in range(int(model.nu)):
        name = str(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, aid))
        if 'wheel' in name or aid == col_act:
            continue
        kp = float(model.actuator_gainprm[aid][0])
        model.actuator_biasprm[aid][1] = -kp
        kv = 0.5 if 'gripper' in name else 20.0
        model.actuator_biasprm[aid][2] = -kv
    model.actuator_gainprm[col_act][0] = 20000.0
    model.actuator_biasprm[col_act][0] = 0.0
    model.actuator_biasprm[col_act][1] = -20000.0
    model.actuator_biasprm[col_act][2] = -1000.0


def _run_stability_cell(column_m, mode, payload_kg, accel_mps2=0.0, *,
                        accel_dir=(1.0, 0.0), yaw_accel_rps2=0.0):
    """Simulate one envelope cell; return measured tilt & margin summary dict."""
    model = load_mjcf_model_with_scene(FLOOR_BODIES)
    model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_AUTORESET)
    _configure_servo_holds_for_envelope(model)
    data = mujoco.MjData(model)
    _home_extended_forward(model, data)
    _set_joint(model, data, 'column_lift', float(column_m))

    ls, rs, le, re_ = _arm_values_for_mode(model, mode)
    _set_joint(model, data, 'left_shoulder_lift', ls)
    _set_joint(model, data, 'right_shoulder_lift', rs)
    _set_joint(model, data, 'left_elbow_flex', le)
    _set_joint(model, data, 'right_elbow_flex', re_)

    payload_bid = (
        _joint_body_id(model, 'left_wrist_roll') if payload_kg > 0.0 else -1)

    data.qvel[:] = 0.0
    data.qacc_warmstart[:] = 0.0
    mujoco.mj_forward(model, data)
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    col_adr = _joint_qposadr(model, 'column_lift')
    col_act = _actuator_id(model, 'column_lift')
    dt = float(model.opt.timestep)

    max_tilt = 0.0
    min_margin = 1e9
    col_min = [float(data.qpos[col_adr])]
    col_max = [float(data.qpos[col_adr])]
    blowup = []
    step_counter = [0]

    def _apply_payload_force():
        if payload_bid >= 0:
            data.xfrc_applied[payload_bid, 2] = -float(payload_kg) * 9.81

    def _step_checked():
        step_counter[0] += 1
        _apply_payload_force()
        mujoco.mj_step(model, data)
        cnow = float(data.qpos[col_adr])
        if math.isfinite(cnow):
            col_min[0] = min(col_min[0], cnow)
            col_max[0] = max(col_max[0], cnow)
        if not blowup:
            qacc_abs = np.abs(np.asarray(data.qacc, dtype=float))
            wval = float(np.max(qacc_abs)) if qacc_abs.size else 0.0
            if (not math.isfinite(wval) or wval > 1e6
                    or not math.isfinite(cnow)
                    or not bool(np.all(np.isfinite(data.qvel)))):
                blowup.append((
                    step_counter[0], round(float(data.time), 5),
                    round(wval, 2) if math.isfinite(wval) else -1.0,
                    round(cnow, 5) if math.isfinite(cnow) else -1.0))

    def _sample():
        nonlocal max_tilt, min_margin
        if blowup:
            return
        tilt = _base_tilt_deg(data, base_id)
        px, py, _ = _whole_body_com_xy(model, data)
        if payload_bid >= 0 and payload_kg > 0.0:
            masses_sum = float(np.sum(model.body_mass[1:]))
            wx = float(data.xipos[payload_bid][0])
            wy = float(data.xipos[payload_bid][1])
            px = (px * masses_sum + wx * payload_kg) / (masses_sum + payload_kg)
            py = (py * masses_sum + wy * payload_kg) / (masses_sum + payload_kg)
        margin = _triangle_signed_margin_m(px, py, _support_vertices(model, data))
        if math.isfinite(tilt):
            max_tilt = max(max_tilt, tilt)
        if math.isfinite(margin):
            min_margin = min(min_margin, margin)

    for _ in range(int(round(0.4 / dt))):
        _step_checked()
        _sample()
    settle_tilt = _base_tilt_deg(data, base_id)

    if (accel_mps2 > 0.0 or yaw_accel_rps2 > 0.0) and not blowup:
        _, _, total_mass = _whole_body_com_xy(model, data)
        eff_mass = total_mass + max(0.0, float(payload_kg))
        force_max = eff_mass * float(accel_mps2)
        dx, dy = float(accel_dir[0]), float(accel_dir[1])
        dnorm = math.hypot(dx, dy)
        if accel_mps2 > 0.0 and dnorm <= 0.0:
            raise ValueError('accel_dir must be nonzero when accel_mps2 > 0')
        ux = dx / dnorm if dnorm > 0.0 else 1.0
        uy = dy / dnorm if dnorm > 0.0 else 0.0
        # Representative effective yaw inertia I_eff = 0.08 * M (kg*m^2 per kg).
        torque_max = eff_mass * 0.08 * float(yaw_accel_rps2)
        for seg_idx, seg_dur in enumerate((0.2, 0.2, 0.2)):
            n_steps = int(round(seg_dur / dt))
            for step_i in range(n_steps):
                frac = (step_i + 1) / float(n_steps)
                if seg_idx == 0:
                    scale = frac
                elif seg_idx == 1:
                    scale = 1.0
                else:
                    scale = 1.0 - frac
                data.xfrc_applied[base_id, 0] = force_max * ux * scale
                data.xfrc_applied[base_id, 1] = force_max * uy * scale
                data.xfrc_applied[base_id, 5] = torque_max * scale
                _step_checked()
                _sample()
                if blowup:
                    break
            if blowup:
                break
        data.xfrc_applied[base_id, :] = 0.0

    if not blowup:
        for _ in range(int(round(1.0 / dt))):
            _step_checked()
            _sample()

    warnings = [
        (int(i), int(data.warning[i].number), int(data.warning[i].lastinfo))
        for i in range(len(data.warning)) if int(data.warning[i].number) > 0]
    return {
        'column': column_m, 'mode': mode, 'payload': payload_kg,
        'accel': accel_mps2, 'settle_tilt': settle_tilt,
        'max_tilt': max_tilt, 'final_tilt': _base_tilt_deg(data, base_id),
        'col_end': float(data.qpos[col_adr]), 'min_margin_m': min_margin,
        'col_min': col_min[0], 'col_max': col_max[0],
        'ctrl_end': float(data.ctrl[col_act]),
        'blowup': blowup, 'warnings': warnings,
    }


def _format_envelope_table(rows):
    lines = ['column mode      payload accel settle_t max_tilt final_t col_end margin']
    for r in rows:
        lines.append(
            f"{r['column']:6.2f} {r['mode']:9s} {r['payload']:7.2f} "
            f"{r['accel']:5.2f} {r['settle_tilt']:8.3f} {r['max_tilt']:8.3f} "
            f"{r['final_tilt']:7.3f} {r['col_end']:7.4f} {r['min_margin_m']:7.4f}")
    return '\n'.join(lines)


def test_triangle_signed_margin_centroid_positive():
    tri = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)]
    assert math.isclose(
        _triangle_signed_margin_m(0.25, 0.25, tri), 0.25, abs_tol=1e-9)


def test_triangle_signed_margin_on_edge_is_zero():
    tri = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)]
    assert math.isclose(
        abs(_triangle_signed_margin_m(0.5, 0.0, tri)), 0.0, abs_tol=1e-9)


def test_triangle_signed_margin_outside_negative_cw_same_as_ccw():
    ccw = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)]
    cw = list(reversed(ccw))
    assert math.isclose(
        _triangle_signed_margin_m(-0.1, 0.5, ccw), -0.1, abs_tol=1e-9)
    assert math.isclose(
        _triangle_signed_margin_m(-0.1, 0.5, cw), -0.1, abs_tol=1e-9)


def test_stability_envelope_static_columns_reaches_and_payloads():
    """Static sweep: 36 cells (incl. 0.15 kg) of column, reach and payload upright."""
    rows = []
    for column in (0.0, 0.225, 0.45):
        for mode in ('both_zero', 'both_reach', 'left_reach'):
            for payload in (0.0, 0.15, 0.25, 0.5):
                rows.append(_run_stability_cell(column, mode, payload, 0.0))
    print('\n[stability-envelope] static matrix (CoM margin to 3-wheel polygon):\n'
          + _format_envelope_table(rows), flush=True)
    bad = [r for r in rows
           if r['blowup'] or r['warnings']
           or r['max_tilt'] >= MAX_TILT_DEG
           or r['min_margin_m'] < MIN_SUPPORT_MARGIN_M
           or abs(r['col_end'] - r['column']) > 0.02]
    traces = [{k: r[k] for k in _TRACE_KEYS} for r in bad]
    assert not bad, (
        'cells outside upright / support-polygon envelope (full table):\n'
        + _format_envelope_table(rows)
        + '\nFailing row traces: ' + repr(traces))


def test_stability_envelope_forward_base_accel_stays_upright():
    """Dynamic sweep: 0.2-0.4s forward acceleration pulse to 1.0 m/s^2."""
    rows = []
    for column in (0.15, 0.45):
        for mode in ('both_zero', 'both_reach', 'left_reach'):
            for payload in (0.0, 0.25):
                rows.append(
                    _run_stability_cell(column, mode, payload, 1.0))
    print('\n[stability-envelope] accel matrix (a=1.0 m/s^2 pulse):\n'
          + _format_envelope_table(rows), flush=True)
    bad = [r for r in rows
           if r['blowup'] or r['warnings']
           or r['max_tilt'] >= MAX_TILT_DEG
           or r['min_margin_m'] < MIN_SUPPORT_MARGIN_M
           or abs(r['col_end'] - r['column']) > 0.02]
    traces = [{k: r[k] for k in _TRACE_KEYS} for r in bad]
    assert not bad, (
        'cells tipped or left support polygon during accel (full table):\n'
        + _format_envelope_table(rows)
        + '\nFailing row traces: ' + repr(traces[:6]))


def test_stability_envelope_yaw_lateral_braking_and_corners_upright():
    """Remaining #186 corners: column 0.0 static, yaw, lateral, braking, 0.5 kg dyn."""
    rows = []
    for mode in ('both_zero', 'both_reach', 'left_reach'):
        for payload in (0.0, 0.5):
            rows.append(_run_stability_cell(0.0, mode, payload, 0.0))
    for column in (0.15, 0.45):
        for mode in ('both_zero', 'both_reach'):
            for payload in (0.0, 0.25):
                rows.append(_run_stability_cell(
                    column, mode, payload, 0.0, yaw_accel_rps2=2.0))
    for column in (0.0, 0.225, 0.45):
        for mode in ('both_reach', 'left_reach'):
            for payload in (0.0, 0.25):
                rows.append(_run_stability_cell(
                    column, mode, payload, 1.0, accel_dir=(0.0, 1.0)))
    for column in (0.15, 0.45):
        rows.append(_run_stability_cell(
            column, 'both_reach', 0.25, 1.0, accel_dir=(-1.0, 0.0)))
    for column in (0.225, 0.45):
        for mode in ('both_zero', 'both_reach'):
            rows.append(_run_stability_cell(
                column, mode, 0.5, 1.0, accel_dir=(1.0, 0.0)))
    print('\n[stability-envelope] yaw/lateral/braking/0-col corners:\n'
          + _format_envelope_table(rows), flush=True)
    bad = [r for r in rows
           if r['blowup'] or r['warnings']
           or r['max_tilt'] >= MAX_TILT_DEG
           or r['min_margin_m'] < MIN_SUPPORT_MARGIN_M
           or abs(r['col_end'] - r['column']) > 0.02]
    traces = [{k: r[k] for k in _TRACE_KEYS} for r in bad]
    assert not bad, (
        'yaw/lateral/braking/0.5kg-dynamic cells outside envelope:\n'
        + _format_envelope_table(rows)
        + '\nFailing row traces: ' + repr(traces[:8]))
