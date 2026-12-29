# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Fast-tier ctypes tests of C++ multi-turn/endstop/homing core (#196).

Exercises the exact compiled C++ ``libsts3215_safety_ctypes.so`` used alongside
``St3215System`` — zero hardware, zero serial ports, zero rclpy context and zero
skips — and cross-checks C++ against the Python reference models in
``robot_hardware_sts3215.mapping`` tick-by-tick.
"""

import ctypes
import math
import os

from ament_index_python.packages import get_package_prefix
import pytest
from robot_hardware_sts3215.mapping import (
    ColumnHomingMachine,
    HOMING_BACKOFF,
    HOMING_FAULT,
    HOMING_HOMED,
    HOMING_IDLE,
    HOMING_SEEK_FAST,
    HOMING_SEEK_SLOW,
    MultiTurnTracker,
    unwrap_single_turn_delta,
)

_P = ctypes.POINTER

_STATE_STR_TO_INT = {
    HOMING_IDLE: 0,
    HOMING_SEEK_FAST: 1,
    HOMING_BACKOFF: 2,
    HOMING_SEEK_SLOW: 3,
    HOMING_HOMED: 4,
    HOMING_FAULT: 5,
}

_STD_HOMING = (-1.0, 0.05, 0.01, 0.01, 15.0, 45.0, 1.0)


def _load_lib():
    path = os.path.join(
        get_package_prefix('robot_sts3215_hardware'), 'lib',
        'libsts3215_safety_ctypes.so')
    assert os.path.isfile(path), path
    lib = ctypes.CDLL(path)

    lib.sts_unwrap_delta.argtypes = [
        ctypes.c_int, ctypes.c_int, ctypes.c_int,
        _P(ctypes.c_int), _P(ctypes.c_int)]
    lib.sts_unwrap_delta.restype = ctypes.c_int

    lib.sts_mt_tracker_create.argtypes = [ctypes.c_int, ctypes.c_double]
    lib.sts_mt_tracker_create.restype = ctypes.c_void_p
    lib.sts_mt_tracker_free.argtypes = [ctypes.c_void_p]
    lib.sts_mt_tracker_free.restype = None
    lib.sts_mt_tracker_update.argtypes = [
        ctypes.c_void_p, ctypes.c_int, _P(ctypes.c_longlong)]
    lib.sts_mt_tracker_update.restype = ctypes.c_int
    lib.sts_mt_tracker_reanchor.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.sts_mt_tracker_reanchor.restype = ctypes.c_int

    lib.sts_endstop_clamp_pos.argtypes = [
        ctypes.c_double, ctypes.c_double, ctypes.c_int, ctypes.c_int,
        ctypes.c_double, ctypes.c_double, _P(ctypes.c_double)]
    lib.sts_endstop_clamp_pos.restype = ctypes.c_int
    lib.sts_endstop_clamp_vel.argtypes = [
        ctypes.c_double, ctypes.c_int, ctypes.c_int, _P(ctypes.c_double)]
    lib.sts_endstop_clamp_vel.restype = ctypes.c_int

    lib.sts_homing_create.argtypes = [ctypes.c_double] * 7
    lib.sts_homing_create.restype = ctypes.c_void_p
    lib.sts_homing_free.argtypes = [ctypes.c_void_p]
    lib.sts_homing_free.restype = None
    lib.sts_homing_start.argtypes = [
        ctypes.c_void_p, ctypes.c_double, ctypes.c_double,
        ctypes.c_int, _P(ctypes.c_double)]
    lib.sts_homing_start.restype = ctypes.c_int
    lib.sts_homing_update.argtypes = [
        ctypes.c_void_p, ctypes.c_double, ctypes.c_double,
        ctypes.c_int, _P(ctypes.c_double)]
    lib.sts_homing_update.restype = ctypes.c_int
    lib.sts_homing_state.argtypes = [ctypes.c_void_p]
    lib.sts_homing_state.restype = ctypes.c_int
    lib.sts_homing_is_homed.argtypes = [ctypes.c_void_p]
    lib.sts_homing_is_homed.restype = ctypes.c_int
    lib.sts_homing_homed_m.argtypes = [ctypes.c_void_p, _P(ctypes.c_double)]
    lib.sts_homing_homed_m.restype = ctypes.c_int
    lib.sts_homing_fault_reason.argtypes = [
        ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
    lib.sts_homing_fault_reason.restype = ctypes.c_int
    return lib


@pytest.fixture(scope='module')
def lib():
    """Load compiled C++ safety library once per module."""
    return _load_lib()


def _make_homing(lib, params):
    h = lib.sts_homing_create(*params)
    assert h, f'expected valid homing handle for params {params}'
    return h


def _unwrap_cpp(lib, prev_raw, curr_raw, res):
    d = ctypes.c_int(-99999)
    w = ctypes.c_int(-99999)
    rc = lib.sts_unwrap_delta(prev_raw, curr_raw, res,
                              ctypes.byref(d), ctypes.byref(w))
    return rc, d.value, w.value


def _hom_homed_m(lib, h):
    buf = ctypes.c_double(-123.0)
    ok = lib.sts_homing_homed_m(h, ctypes.byref(buf))
    return ok, buf.value


def _hom_fault_reason(lib, h):
    buf = ctypes.create_string_buffer(256)
    n = lib.sts_homing_fault_reason(h, buf, len(buf))
    assert n >= 0
    return buf.value.decode()


def _py_homing(max_travel_m=1.0):
    return ColumnHomingMachine(
        switch_dir=-1.0, fast_speed_mps=0.05, slow_speed_mps=0.01,
        backoff_m=0.01, phase_timeout_s=15.0, total_timeout_s=45.0,
        max_seek_travel_m=max_travel_m)


def _check_parity_tick(lib, h, py, vel_cpp, py_vel):
    assert lib.sts_homing_state(h) == _STATE_STR_TO_INT[py.state]
    assert vel_cpp == pytest.approx(py_vel, abs=1e-12)
    assert bool(lib.sts_homing_is_homed(h)) is py.is_homed
    ok, hm = _hom_homed_m(lib, h)
    if py.is_homed:
        assert ok == 1
        assert hm == pytest.approx(py.homed_position_m, abs=1e-12)
    else:
        assert ok == 0


def test_unwrap_delta_matches_python_reference(lib):
    pairs = [
        (4090, 5), (5, 4090), (0, 4095), (4095, 0), (0, 2048), (0, 2049),
        (100, 100), (-5, 3), (5000, -2), (0, -2048), (-4096, 4097),
        (123, 123 + 4096),
    ]
    for res in (4096, 2048, 100, 4097):
        for a, b in pairs:
            exp_d, exp_w = unwrap_single_turn_delta(a, b, res)
            rc, d, w = _unwrap_cpp(lib, a, b, res)
            assert rc == 1
            assert d == exp_d, (a, b, res, d, exp_d)
            assert bool(w) is bool(exp_w), (a, b, res, w, exp_w)
    for bad_res in (0, -4):
        rc, _d, _w = _unwrap_cpp(lib, 1, 2, bad_res)
        assert rc == -1


def test_mt_tracker_90_revolutions_round_trip_and_python_parity(lib):
    # 0.45 m column travel on nominal 5 mm screw pitch = 90 revolutions =
    # 368,640 motor steps — far beyond single-turn 4096-step range.
    h = lib.sts_mt_tracker_create(4096, 1.0)
    py = MultiTurnTracker(resolution=4096, direction=1.0)
    assert h
    try:
        total = ctypes.c_longlong(-1)
        raw = 2048
        # Prime anchor first (first update anchors prev_raw without integrating,
        # matching Python MultiTurnTracker).
        assert lib.sts_mt_tracker_update(h, raw, ctypes.byref(total)) == 1
        assert py.update(raw) == 0 and total.value == 0
        deltas = [800] * 460 + [640]
        assert sum(deltas) == 368640
        for d in deltas:
            raw = (raw + d) % 4096
            assert lib.sts_mt_tracker_update(
                h, raw, ctypes.byref(total)) == 1
            assert total.value == py.update(raw)
        assert total.value == 368640
        metres = total.value * 0.005 / 4096.0
        assert metres == pytest.approx(0.45, abs=1e-12)
        for d in reversed(deltas):
            raw = (raw - d) % 4096
            assert lib.sts_mt_tracker_update(
                h, raw, ctypes.byref(total)) == 1
            assert total.value == py.update(raw)
        assert total.value == 0
    finally:
        lib.sts_mt_tracker_free(h)


def test_mt_tracker_reanchor_and_direction_sign_and_invalid(lib):
    h = lib.sts_mt_tracker_create(4096, -1.0)
    assert h
    try:
        total = ctypes.c_longlong(0)
        assert lib.sts_mt_tracker_update(h, 3000, ctypes.byref(total)) == 1
        assert total.value == 0
        assert lib.sts_mt_tracker_update(h, 2900, ctypes.byref(total)) == 1
        assert total.value == 100
        assert lib.sts_mt_tracker_reanchor(h, 50) == 1
        assert lib.sts_mt_tracker_update(h, 30, ctypes.byref(total)) == 1
        assert total.value == 120
    finally:
        lib.sts_mt_tracker_free(h)
    assert not lib.sts_mt_tracker_create(0, 1.0)
    assert not lib.sts_mt_tracker_create(4096, 0.0)


def test_endstop_position_clamp_soft_limits_and_lower_switch(lib):
    out = ctypes.c_double(0.0)
    assert lib.sts_endstop_clamp_pos(
        0.10, 0.20, 0, 0, 0.005, 0.445, ctypes.byref(out)) == 1
    assert out.value == pytest.approx(0.10)
    assert lib.sts_endstop_clamp_pos(
        0.50, 0.20, 0, 0, 0.005, 0.445, ctypes.byref(out)) == 1
    assert out.value == pytest.approx(0.445)
    assert lib.sts_endstop_clamp_pos(
        0.02, 0.03, 1, 0, 0.005, 0.445, ctypes.byref(out)) == 1
    assert out.value == pytest.approx(0.03)
    assert lib.sts_endstop_clamp_pos(
        0.00, 0.03, 1, 0, 0.005, 0.445, ctypes.byref(out)) == 1
    assert out.value == pytest.approx(0.03)
    assert lib.sts_endstop_clamp_pos(
        0.08, 0.03, 1, 0, 0.005, 0.445, ctypes.byref(out)) == 1
    assert out.value == pytest.approx(0.08)


def test_endstop_position_clamp_upper_and_both_wiring_fault(lib):
    out = ctypes.c_double(0.0)
    assert lib.sts_endstop_clamp_pos(
        0.44, 0.40, 0, 1, 0.005, 0.445, ctypes.byref(out)) == 1
    assert out.value == pytest.approx(0.40)
    assert lib.sts_endstop_clamp_pos(
        0.30, 0.40, 0, 1, 0.005, 0.445, ctypes.byref(out)) == 1
    assert out.value == pytest.approx(0.30)
    for req in (0.05, 0.40):
        assert lib.sts_endstop_clamp_pos(
            req, 0.25, 1, 1, 0.005, 0.445, ctypes.byref(out)) == 1
        assert out.value == pytest.approx(0.25)


def test_endstop_velocity_clamp_and_nonfinite_refusals(lib):
    out = ctypes.c_double(-9.0)
    assert lib.sts_endstop_clamp_vel(-0.02, 1, 0, ctypes.byref(out)) == 1
    assert out.value == 0.0
    assert lib.sts_endstop_clamp_vel(0.02, 1, 0, ctypes.byref(out)) == 1
    assert out.value == pytest.approx(0.02)
    assert lib.sts_endstop_clamp_vel(0.02, 0, 1, ctypes.byref(out)) == 1
    assert out.value == 0.0
    assert lib.sts_endstop_clamp_vel(-0.02, 1, 1, ctypes.byref(out)) == 1
    assert out.value == 0.0
    out.value = 777.0
    assert lib.sts_endstop_clamp_vel(
        math.nan, 0, 0, ctypes.byref(out)) == 0
    assert lib.sts_endstop_clamp_pos(
        0.1, 0.2, 0, 0, 0.5, 0.5, ctypes.byref(out)) == 0
    assert lib.sts_endstop_clamp_pos(
        math.inf, 0.2, 0, 0, 0.005, 0.445, ctypes.byref(out)) == 0
    assert out.value == 777.0


def test_homing_happy_path_tick_by_tick_python_parity(lib):
    h = _make_homing(lib, _STD_HOMING)
    py = _py_homing()
    try:
        vel_c = ctypes.c_double(0.0)
        switch_x = 0.0
        pos = 0.30
        dt = 0.05
        t = 100.0
        assert lib.sts_homing_start(h, t, pos, 0, ctypes.byref(vel_c)) == 1
        py_vel = py.start(t, pos, False)
        _check_parity_tick(lib, h, py, vel_c.value, py_vel)
        assert lib.sts_homing_state(h) == 1

        max_vel = 0.0
        steps = 0
        for _step in range(2000):
            t += dt
            pos += py_vel * dt
            if pos < switch_x:
                pos = switch_x
            pressed = (pos <= switch_x + 1e-12)
            assert lib.sts_homing_update(
                h, t, pos, int(pressed), ctypes.byref(vel_c)) == 1
            py_vel = py.update(t, pos, pressed)
            _check_parity_tick(lib, h, py, vel_c.value, py_vel)
            max_vel = max(max_vel, abs(vel_c.value))
            steps += 1
            if py.state == HOMING_HOMED:
                break
        assert py.state == HOMING_HOMED, f'did not home: {py.state}'
        assert lib.sts_homing_state(h) == 4
        assert vel_c.value == 0.0
        ok, hm = _hom_homed_m(lib, h)
        assert ok == 1 and abs(hm - switch_x) < 1e-9
        assert 0 < steps < 2000
        assert max_vel <= 0.05 + 1e-12
        for _extra in range(5):
            t += dt
            assert lib.sts_homing_update(
                h, t, pos, 0, ctypes.byref(vel_c)) == 1
            assert vel_c.value == 0.0 and lib.sts_homing_state(h) == 4
    finally:
        lib.sts_homing_free(h)


def test_homing_start_with_switch_already_pressed_backs_off(lib):
    h = _make_homing(lib, _STD_HOMING)
    py = _py_homing()
    try:
        vel_c = ctypes.c_double(0.0)
        assert lib.sts_homing_start(h, 0.0, 0.0, 1, ctypes.byref(vel_c)) == 1
        py_vel = py.start(0.0, 0.0, True)
        _check_parity_tick(lib, h, py, vel_c.value, py_vel)
        assert lib.sts_homing_state(h) == 2
        assert vel_c.value == pytest.approx(0.01)
    finally:
        lib.sts_homing_free(h)


def test_homing_stuck_switch_after_full_backoff_faults_zero_velocity(lib):
    h = _make_homing(lib, _STD_HOMING)
    py = _py_homing()
    try:
        vel_c = ctypes.c_double(0.0)
        lib.sts_homing_start(h, 0.0, 0.0, 1, ctypes.byref(vel_c))
        py_vel = py.start(0.0, 0.0, True)
        t = 0.0
        for i in range(1, 30):
            t += 0.1
            pos = 0.02 * (i / 10.0)
            assert lib.sts_homing_update(
                h, t, pos, 1, ctypes.byref(vel_c)) == 1
            py_vel = py.update(t, pos, True)
            if py.state == HOMING_FAULT:
                _check_parity_tick(lib, h, py, vel_c.value, py_vel)
                break
        assert py.state == HOMING_FAULT
        assert lib.sts_homing_state(h) == 5
        assert vel_c.value == 0.0
        assert 'still pressed' in _hom_fault_reason(lib, h)
        ok, _hm = _hom_homed_m(lib, h)
        assert ok == 0
    finally:
        lib.sts_homing_free(h)


def test_homing_missing_switch_seek_travel_exceeded_faults(lib):
    params = (-1.0, 0.05, 0.01, 0.01, 15.0, 45.0, 0.05)
    h = _make_homing(lib, params)
    py = _py_homing(max_travel_m=0.05)
    try:
        vel_c = ctypes.c_double(0.0)
        t, pos = 0.0, 0.5
        lib.sts_homing_start(h, t, pos, 0, ctypes.byref(vel_c))
        py_vel = py.start(t, pos, False)
        for _ in range(100):
            t += 0.1
            pos -= 0.005
            lib.sts_homing_update(h, t, pos, 0, ctypes.byref(vel_c))
            py_vel = py.update(t, pos, False)
            if py.state == HOMING_FAULT:
                _check_parity_tick(lib, h, py, vel_c.value, py_vel)
                break
        assert py.state == HOMING_FAULT
        assert lib.sts_homing_state(h) == 5 and vel_c.value == 0.0
        assert 'seek travel' in _hom_fault_reason(lib, h)
    finally:
        lib.sts_homing_free(h)


def test_homing_timeouts_backwards_clock_and_nonfinite_faults(lib):
    cases = [
        ((-1.0, 0.05, 0.01, 0.01, 1.0, 45.0, 10.0), 1.2, 0.49, 'phase'),
        ((-1.0, 0.05, 0.01, 0.01, 100.0, 1.5, 10.0), 1.6, 0.48, 'total'),
        ((-1.0, 0.05, 0.01, 0.01, 15.0, 45.0, 10.0), -0.1, 0.49, 'backwards'),
        ((-1.0, 0.05, 0.01, 0.01, 15.0, 45.0, 10.0), math.nan, 0.49,
         'non-finite'),
        ((-1.0, 0.05, 0.01, 0.01, 15.0, 45.0, 10.0), 0.1, math.inf,
         'non-finite'),
    ]
    for params, t_upd, pos_upd, needle in cases:
        h = _make_homing(lib, params)
        try:
            vel_c = ctypes.c_double(0.0)
            lib.sts_homing_start(h, 0.0, 0.5, 0, ctypes.byref(vel_c))
            lib.sts_homing_update(h, t_upd, pos_upd, 0, ctypes.byref(vel_c))
            assert lib.sts_homing_state(h) == 5
            assert vel_c.value == 0.0
            assert needle in _hom_fault_reason(lib, h)
        finally:
            lib.sts_homing_free(h)


def test_homing_invalid_params_and_null_pointers_refused(lib):
    bad_param_sets = [
        (0.0, 0.05, 0.01, 0.01, 15.0, 45.0, 1.0),
        (2.0, 0.05, 0.01, 0.01, 15.0, 45.0, 1.0),
        (-1.0, 0.01, 0.01, 0.01, 15.0, 45.0, 1.0),
        (-1.0, 0.05, 0.0, 0.01, 15.0, 45.0, 1.0),
        (-1.0, 0.05, 0.01, -0.01, 15.0, 45.0, 1.0),
        (-1.0, 0.05, 0.01, 0.01, 0.0, 45.0, 1.0),
        (-1.0, 0.05, 0.01, 0.01, 15.0, math.nan, 1.0),
    ]
    for params in bad_param_sets:
        assert not lib.sts_homing_create(*params), params
    vel = ctypes.c_double(-1.0)
    assert lib.sts_homing_update(None, 0.0, 0.0, 0, ctypes.byref(vel)) == 0
    assert lib.sts_homing_start(None, 0.0, 0.0, 0, ctypes.byref(vel)) == 0
    assert lib.sts_homing_state(None) == -1
    assert lib.sts_homing_is_homed(None) == 0
    assert lib.sts_homing_homed_m(None, ctypes.byref(vel)) == 0


def test_homing_explicit_restart_from_fault(lib):
    h = _make_homing(lib, _STD_HOMING)
    try:
        vel_c = ctypes.c_double(0.0)
        lib.sts_homing_start(h, 0.0, 0.5, 0, ctypes.byref(vel_c))
        lib.sts_homing_update(h, -1.0, 0.5, 0, ctypes.byref(vel_c))
        assert lib.sts_homing_state(h) == 5
        lib.sts_homing_start(h, 10.0, 0.2, 0, ctypes.byref(vel_c))
        assert lib.sts_homing_state(h) == 1
        assert vel_c.value == pytest.approx(-0.05)
        assert _hom_fault_reason(lib, h) == ''
        ok, _ = _hom_homed_m(lib, h)
        assert ok == 0
    finally:
        lib.sts_homing_free(h)
