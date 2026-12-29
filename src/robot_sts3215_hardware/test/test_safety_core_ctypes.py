# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Fast-tier ctypes tests of the C++ STS3215 safety core and packet codec (#196).

Loads the compiled ``libsts3215_safety_ctypes.so`` built by ``colcon build``
(header-only pure C++ logic shared directly with the SystemInterface plugin),
so tests exercise production C++ state machines/clamps/packets with zero
hardware, zero rclpy context and zero skips.
"""

import ctypes
import math
import os

from ament_index_python.packages import get_package_prefix
import pytest

_P = ctypes.POINTER


def _load_lib():
    path = os.path.join(
        get_package_prefix('robot_sts3215_hardware'), 'lib',
        'libsts3215_safety_ctypes.so')
    assert os.path.isfile(path), f'compiled safety library missing: {path}'
    lib = ctypes.CDLL(path)

    lib.sts_clamp_value.argtypes = [ctypes.c_double] * 3
    lib.sts_clamp_value.restype = ctypes.c_double
    lib.sts_mimic_state.argtypes = [ctypes.c_double] * 3
    lib.sts_mimic_state.restype = ctypes.c_double
    lib.sts_compute_safe_commands.argtypes = [
        _P(ctypes.c_double), _P(ctypes.c_double), _P(ctypes.c_double),
        _P(ctypes.c_double), _P(ctypes.c_double), _P(ctypes.c_int),
        ctypes.c_int, ctypes.c_int, _P(ctypes.c_double)]
    lib.sts_compute_safe_commands.restype = ctypes.c_int
    lib.sts_encode_sign_mag_raw.argtypes = [ctypes.c_int]
    lib.sts_encode_sign_mag_raw.restype = ctypes.c_int
    lib.sts_decode_sign_mag.argtypes = [ctypes.c_int]
    lib.sts_decode_sign_mag.restype = ctypes.c_int
    lib.sts_pkt_sync_write_pos.argtypes = [
        _P(ctypes.c_int), _P(ctypes.c_double), _P(ctypes.c_double),
        ctypes.c_int, _P(ctypes.c_ubyte), ctypes.c_int]
    lib.sts_pkt_sync_write_pos.restype = ctypes.c_int
    lib.sts_pkt_sync_write_vel.argtypes = [
        _P(ctypes.c_int), _P(ctypes.c_double), ctypes.c_int,
        _P(ctypes.c_ubyte), ctypes.c_int]
    lib.sts_pkt_sync_write_vel.restype = ctypes.c_int
    lib.sts_pkt_sync_read.argtypes = [
        _P(ctypes.c_int), ctypes.c_int, ctypes.c_int, ctypes.c_int,
        _P(ctypes.c_ubyte), ctypes.c_int]
    lib.sts_pkt_sync_read.restype = ctypes.c_int
    lib.sts_wd_create.argtypes = [ctypes.c_double, ctypes.c_int]
    lib.sts_wd_create.restype = ctypes.c_void_p
    lib.sts_wd_free.argtypes = [ctypes.c_void_p]
    lib.sts_wd_free.restype = None
    lib.sts_wd_step.argtypes = [
        ctypes.c_void_p, ctypes.c_double, ctypes.c_double,
        ctypes.c_longlong, ctypes.c_int, _P(ctypes.c_int)]
    lib.sts_wd_step.restype = ctypes.c_int
    lib.sts_wd_reset_hold.argtypes = [
        ctypes.c_void_p, ctypes.c_longlong, _P(ctypes.c_int)]
    lib.sts_wd_reset_hold.restype = ctypes.c_int
    return lib


LIB = _load_lib()


def _arr_d(vals):
    return (ctypes.c_double * len(vals))(*vals)


def _arr_i(vals):
    return (ctypes.c_int * len(vals))(*vals)


def _safe_run(req, meas, lo, hi, mv, kind, tripped):
    n = len(kind)
    out = (ctypes.c_double * n)(*([999.0] * n))
    written = LIB.sts_compute_safe_commands(
        _arr_d(req), _arr_d(meas), _arr_d(lo), _arr_d(hi), _arr_d(mv),
        _arr_i(kind), n, tripped, out)
    return written, list(out[:max(0, written)]), list(out)


def _wd_step(ptr, now_s, last_s, seq, errs):
    st = ctypes.c_int(-1)
    bits = LIB.sts_wd_step(ptr, now_s, last_s, seq, errs, ctypes.byref(st))
    return bits, st.value


def test_clamp_value_bounds():
    assert math.isclose(LIB.sts_clamp_value(0.5, 0.005, 0.445), 0.445)
    assert math.isclose(LIB.sts_clamp_value(-0.1, 0.005, 0.445), 0.005)
    assert math.isclose(LIB.sts_clamp_value(0.2, 0.005, 0.445), 0.2)


def test_mimic_state_multiplier_and_offset():
    assert math.isclose(LIB.sts_mimic_state(-0.5, -1.0, 0.0), 0.5)
    assert math.isclose(LIB.sts_mimic_state(0.3, -2.0, 0.1), -0.5)


def test_sign_mag_encode_decode_and_overflow_guard():
    assert LIB.sts_encode_sign_mag_raw(-1) == 0x8001
    assert LIB.sts_encode_sign_mag_raw(0) == 0
    assert LIB.sts_encode_sign_mag_raw(2374) == 2374
    assert LIB.sts_encode_sign_mag_raw(-2374) == (2374 | 0x8000)
    assert LIB.sts_encode_sign_mag_raw(32767) == 32767
    assert LIB.sts_encode_sign_mag_raw(-32767) == 65535
    # Overflow magnitudes >= 32768 must be refused (-1), never truncated.
    assert LIB.sts_encode_sign_mag_raw(32768) == -1
    assert LIB.sts_encode_sign_mag_raw(-32768) == -1
    assert LIB.sts_decode_sign_mag(0x8001) == -1
    assert LIB.sts_decode_sign_mag(0x0000) == 0
    assert LIB.sts_decode_sign_mag(0x0946) == 2374
    assert LIB.sts_decode_sign_mag(0x8946) == -2374


def test_normal_safe_commands_clamps_position_and_velocity():
    written, out, _raw = _safe_run(
        req=[0.5, 5.0, -0.2], meas=[0.1, 0.2, 0.3],
        lo=[0.005, -10.0, -0.5], hi=[0.445, 10.0, 0.5],
        mv=[1.0, 3.0, 1.0], kind=[0, 1, 0], tripped=0)
    assert written == 3
    assert out == pytest.approx([0.445, 3.0, -0.2], abs=1e-12)


def test_mimic_entries_never_written_to_bus_outputs():
    written, out, raw = _safe_run(
        req=[0.3, 9.9, 1.0, 8.8], meas=[0.3, 0.0, 0.0, 0.0],
        lo=[0.005, -10, -10, -10], hi=[0.445, 10, 10, 10],
        mv=[3.0, 3.0, 2.5, 3.0], kind=[0, 2, 1, 2], tripped=0)
    assert written == 2  # only 2 physical outputs emitted for 4 inputs with 2 mimics
    assert out == pytest.approx([0.3, 1.0], abs=1e-12)  # velocity 1.0 within max 2.5
    assert raw[2] == 999.0 and raw[3] == 999.0  # untouched sentinel slots


def test_trip_commands_zero_wheels_and_measured_hold_position():
    written, out, _ = _safe_run(
        req=[0.44, 2.0, 0.12], meas=[0.3, 1.5, -0.1],
        lo=[0.005, -10.0, 0.005], hi=[0.445, 10.0, 0.445],
        mv=[3.0, 3.0, 3.0], kind=[0, 1, 3], tripped=1)
    assert written == 3
    # Position holds measured 0.3 (not requested 0.44, not seed 0.0);
    # velocity gets 0.0 (never last Twist 2.0); STEP clamps measured -0.1 to soft_min.
    assert out == pytest.approx([0.3, 0.0, 0.005], abs=1e-12)


def test_watchdog_invalid_params_refused():
    for bad in ((0.0, 3), (-1.0, 3), (0.2, 0)):
        ptr = LIB.sts_wd_create(bad[0], bad[1])
        assert not ptr


def test_watchdog_init_blocks_motion_until_first_fresh_command():
    ptr = LIB.sts_wd_create(0.2, 3)
    assert ptr
    try:
        bits, st = _wd_step(ptr, 0.0, 0.0, 0, 0)
        assert bits == 0 and st == 0  # init: allowed=False, tripped=False
        bits, st = _wd_step(ptr, 0.5, 0.0, 0, 0)
        assert bits == 0 and st == 0  # stale command still never enters Run
        bits, st = _wd_step(ptr, 0.51, 0.51, 1, 0)
        assert (bits & 1) == 1 and (bits & 2) == 0 and st == 1  # Run
    finally:
        LIB.sts_wd_free(ptr)


def test_watchdog_timeout_trips_and_is_latched_against_late_commands():
    ptr = LIB.sts_wd_create(0.2, 3)
    assert ptr
    try:
        bits, st = _wd_step(ptr, 1.0, 1.0, 1, 0)
        assert st == 1 and (bits & 1) == 1
        bits, st = _wd_step(ptr, 1.05, 1.05, 2, 0)
        assert st == 1 and (bits & 1) == 1
        # 0.26 s since last command > 0.2 s deadline -> latched trip (bits==2, state 3).
        bits, st = _wd_step(ptr, 1.31, 1.05, 3, 0)
        assert bits == 2 and st == 3
        for t, seq in ((1.4, 4), (1.5, 5), (2.0, 6)):
            bits, st = _wd_step(ptr, t, t, seq, 0)
            assert bits == 2 and st == 3, 'late command must not clear latched trip'
    finally:
        LIB.sts_wd_free(ptr)


def test_watchdog_comm_error_streak_trips_before_timer_deadline():
    ptr = LIB.sts_wd_create(0.2, 3)
    assert ptr
    try:
        _wd_step(ptr, 1.0, 1.0, 1, 0)
        bits, st = _wd_step(ptr, 1.02, 1.02, 2, 2)
        assert (bits & 1) == 1 and st == 1  # 2 < max 3 streak still Run
        bits, st = _wd_step(ptr, 1.03, 1.03, 3, 3)
        assert bits == 2 and st == 3  # comm streak 3 trips despite fresh timer
    finally:
        LIB.sts_wd_free(ptr)


def test_watchdog_safe_reset_to_hold_and_fresh_seq_required():
    ptr = LIB.sts_wd_create(0.2, 3)
    assert ptr
    try:
        _wd_step(ptr, 1.0, 1.0, 1, 0)
        _wd_step(ptr, 1.4, 1.0, 2, 0)  # timeout -> tripped
        st = ctypes.c_int(-1)
        bits = LIB.sts_wd_reset_hold(ptr, 10, ctypes.byref(st))
        assert bits == 0 and st.value == 2  # reset clears trip ONLY into Hold (2)
        # Pre-existing command seq <= seq at reset never resumes motion:
        bits, stv = _wd_step(ptr, 5.0, 5.0, 10, 0)
        assert bits == 0 and stv == 2
        # Fresh command after reset (seq 11 > 10, within timeout) resumes Run:
        bits, stv = _wd_step(ptr, 5.05, 5.05, 11, 0)
        assert (bits & 1) == 1 and (bits & 2) == 0 and stv == 1
    finally:
        LIB.sts_wd_free(ptr)


def test_cpp_sync_write_position_matches_python_golden_vector():
    ids = _arr_i([11, 12])
    ang = _arr_d([0.5, -0.5])
    dirs = _arr_d([1.0, 1.0])
    buf = (ctypes.c_ubyte * 64)()
    n = LIB.sts_pkt_sync_write_pos(ids, ang, dirs, 2, buf, 64)
    # Golden literal generated from verified Python protocol.build_sync_write
    # (steps 2374 and 1722 -> LE 46 09 and BA 06).
    expected = [255, 255, 254, 10, 131, 42, 2, 11, 70, 9, 12, 186, 6, 34]
    assert n == len(expected)
    assert list(buf[:n]) == expected
    # Multi-turn overflow position must fail closed (-1), never wrap bits.
    buf2 = (ctypes.c_ubyte * 64)()
    n2 = LIB.sts_pkt_sync_write_pos(
        ids, _arr_d([100.0, 0.5]), dirs, 2, buf2, 64)
    assert n2 == -1


def test_cpp_sync_write_velocity_matches_python_golden_vector():
    buf = (ctypes.c_ubyte * 64)()
    n = LIB.sts_pkt_sync_write_vel(_arr_i([31, 32]), _arr_d([0.5, -1.25]), 2, buf, 64)
    # steps 326 (0x0146 -> 70,1) and -815 (sign-mag 0x832F -> 47,131).
    expected = [255, 255, 254, 10, 131, 46, 2, 31, 70, 1, 32, 47, 131, 12]
    assert n == len(expected)
    assert list(buf[:n]) == expected
    buf2 = (ctypes.c_ubyte * 64)()
    assert LIB.sts_pkt_sync_write_vel(
        _arr_i([31]), _arr_d([200.0]), 1, buf2, 64) == -1


def test_cpp_sync_read_matches_python_golden_vector_and_rejects_bad_ids():
    buf = (ctypes.c_ubyte * 64)()
    n = LIB.sts_pkt_sync_read(_arr_i([11, 16, 31, 34]), 4, 56, 4, buf, 64)
    expected = [255, 255, 254, 8, 130, 56, 4, 11, 16, 31, 34, 223]
    assert n == len(expected)
    assert list(buf[:n]) == expected
    # Broadcast 254 is not a valid unicast target for sync_read id list.
    assert LIB.sts_pkt_sync_read(_arr_i([254]), 1, 56, 4, buf, 64) == -1
