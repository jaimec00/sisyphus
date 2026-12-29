# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""CI dry-run tests for manual bench HIL smoke script (#196).

The script itself lives in ``scripts/`` and is never collected by pytest as a
test file. Here we verify the *installed* executable script:

* ``--self-test`` passes via direct exec and ``python3`` subprocess;
* missing operator/E-stop, PSU limit or re-ID/jog interlocks exit with code 2
  **before** importing pyserial or touching a serial device (no hardware, no
  skips);
* protocol codec matches ``robot_hardware_sts3215.protocol`` byte-for-byte;
* fake serial servo bus proves re-ID disables torque first and never issues
  factory reset, duplicate-responder re-ID refuses before any write, and jog
  refuses non-position mode and respects bounded step/hold semantics.
"""

import importlib.util
import os
import random
import subprocess
import sys
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix
import pytest
from robot_hardware_sts3215 import protocol as ref_proto

_SCRIPT_NAME = 'hil_sts3215_smoke.py'

_ADDR_ID = 5
_ADDR_TORQUE = 40
_ADDR_MODE = 33
_ADDR_GOAL_POS = 42


def _installed_script():
    path = os.path.join(
        get_package_prefix('robot_sts3215_hardware'), 'lib',
        'robot_sts3215_hardware', _SCRIPT_NAME)
    assert os.path.isfile(path), f'installed HIL script missing: {path}'
    return path


def _load_module():
    path = _installed_script()
    spec = importlib.util.spec_from_file_location('hil_smoke_ci', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope='module')
def hil():
    """Load installed HIL script module once per test module."""
    return _load_module()


def test_hil_script_installed_executable_and_self_test_runs_clean():
    path = _installed_script()
    assert os.access(path, os.X_OK), 'HIL script must be installed executable'
    for cmd in ([path, '--self-test'], ['python3', path, '--self-test']):
        proc = subprocess.run(
            cmd, capture_output=True, text=True, timeout=30)
        assert proc.returncode == 0, (cmd, proc.stdout, proc.stderr)
        assert 'HIL SELF-TEST OK' in proc.stdout


@pytest.mark.parametrize('extra_args', [
    ['--port', '/dev/ttyUSB-nonexistent',
     '--psu-current-limit-a', '5.0', '--action', 'scan'],
    ['--port', '/dev/ttyUSB-nonexistent', '--i-am-present-with-estop',
     '--psu-current-limit-a', '0.0', '--action', 'scan'],
    ['--port', '/dev/ttyUSB-nonexistent', '--i-am-present-with-estop',
     '--psu-current-limit-a', '5.0', '--action', 'reid', '--new-id', '21'],
    ['--port', '/dev/ttyUSB-nonexistent', '--i-am-present-with-estop',
     '--psu-current-limit-a', '5.0', '--action', 'reid', '--new-id', '254',
     '--confirm-single-servo-connected'],
    ['--port', '/dev/ttyUSB-nonexistent', '--i-am-present-with-estop',
     '--psu-current-limit-a', '5.0', '--action', 'jog', '--servo-id', '31'],
    ['--port', '/dev/ttyUSB-nonexistent', '--i-am-present-with-estop',
     '--psu-current-limit-a', '5.0', '--action', 'jog', '--servo-id', '21',
     '--delta-deg', '25.0'],
    ['--i-am-present-with-estop', '--psu-current-limit-a', '5.0',
     '--action', 'scan'],
])
def test_hil_interlock_refusals_exit_2_without_touching_serial(extra_args):
    path = _installed_script()
    proc = subprocess.run(
        [sys.executable, path] + extra_args,
        capture_output=True, text=True, timeout=20)
    assert proc.returncode == 2, (proc.returncode, proc.stdout, proc.stderr)
    assert 'SAFETY INTERLOCK REFUSAL' in proc.stderr
    assert 'Traceback' not in proc.stderr


def test_hil_codec_matches_reference_protocol_module(hil):
    rng = random.Random(196)
    for sid in (0, 1, 11, 34, 253):
        assert hil.build_ping(sid) == ref_proto.build_ping(sid)
        for addr in (3, 5, 33, 40, 42, 56):
            assert hil.build_read(sid, addr, 2) == ref_proto.build_read(
                sid, addr, 2)
            data = hil.encode_value(2048, 2, sign_bit=15)
            assert hil.build_write(sid, addr, data) == ref_proto.build_write(
                sid, addr, data)
    for size, sign_bit, lo, hi in (
            (2, None, 0, 65535),
            (2, 10, -1023, 1023),
            (2, 11, -2047, 2047),
            (2, 15, -32767, 32767)):
        vals = [lo, hi, (lo + hi) // 2] + [rng.randint(lo, hi) for _ in range(80)]
        for val in vals:
            b = hil.encode_value(val, size, sign_bit=sign_bit)
            assert b == ref_proto.encode_value(val, size, sign_bit=sign_bit)
            assert hil.decode_value(b, sign_bit=sign_bit) == val
        for bad_val in (lo - 1, hi + 1):
            with pytest.raises(ValueError):
                hil.encode_value(bad_val, size, sign_bit=sign_bit)
            with pytest.raises(ValueError):
                ref_proto.encode_value(bad_val, size, sign_bit=sign_bit)

    pkt = ref_proto.build_ping(11)
    assert hil.checksum(pkt[2:-1]) == ref_proto.checksum(pkt[2:-1])
    bad = bytearray(hil.build_ping(12))
    bad[-1] ^= 0xFF
    with pytest.raises(hil.PacketFormatError):
        hil.parse_status_packet(bytes(bad))


def test_hil_bounded_step_and_jog_planner_edges(hil):
    assert hil.build_jog_steps(100, 0, 10) == []
    assert hil.build_jog_steps(100, 25, 10) == [110, 120, 125]
    assert hil.build_jog_steps(100, -25, 10) == [90, 80, 75]
    seq = hil.build_jog_steps(0, 113, 11)
    assert seq[-1] == 113
    assert all(0 < b - a <= 11 for a, b in zip([0] + seq[:-1], seq))
    assert hil.bounded_position_step(0.0, 1.0, 0.2) == pytest.approx(0.2)
    assert hil.bounded_position_step(0.0, -1.0, 0.2) == pytest.approx(-0.2)
    assert hil.bounded_position_step(0.0, 0.05, 0.2) == pytest.approx(0.05)
    with pytest.raises(ValueError):
        hil.bounded_position_step(0.0, 1.0, 0.0)
    with pytest.raises(ValueError):
        hil.bounded_position_step(0.0, float('nan'), 0.1)
    with pytest.raises(ValueError):
        hil.build_jog_steps(0, 10, 0)


def test_hil_find_single_responder_guards_duplicates_and_empty(hil):
    assert hil.find_single_responder(lambda s: s == 12, range(10, 20)) == 12
    for alive in (set(), {3, 4}):
        with pytest.raises(hil.SafetyInterlockError):
            hil.find_single_responder(lambda s, a=alive: s in a, range(0, 20))


def _make_status_frame(sid, params=b'', err=0):
    body = bytes([sid, len(params) + 2, err]) + bytes(params)
    return b'\xff\xff' + body + bytes([(~sum(body)) & 0xFF])


def _pos_bytes(pos):
    raw = abs(pos) | (0x8000 if pos < 0 else 0)
    return bytes([raw & 0xFF, (raw >> 8) & 0xFF])


def _decode_pos(val):
    raw = val[0] | (val[1] << 8)
    return -(raw & 0x7FFF) if (raw & 0x8000) else raw


class _FakeServoBus:
    """In-memory pyserial-like servo bus for dry-run HIL action tests."""

    def __init__(self, servos):
        """Create bus from ``{sid: {'pos': steps, 'mode': 0|1}}``."""
        self.servos = {
            sid: {'pos': v.get('pos', 2048), 'mode': v.get('mode', 0),
                  'torque': 0, 'model': 3215, 'volt': 120, 'temp': 29}
            for sid, v in servos.items()}
        self.rx = bytearray()
        self.writes = []
        self.raw_packets = []

    def write(self, data):
        """Handle one instruction packet and queue any status reply."""
        b = bytes(data)
        self.raw_packets.append(b)
        sid = b[2]
        inst = b[4]
        params = b[5:-1]
        assert inst != 0x06, 'factory reset emitted!'
        if inst == 0x01:  # PING
            if sid in self.servos:
                self.rx.extend(_make_status_frame(sid))
            return len(b)
        if inst == 0x02:  # READ
            addr, length = params[0], params[1]
            if sid not in self.servos:
                return len(b)
            sv = self.servos[sid]
            if addr == 3:
                m = sv['model']
                p = bytes([m & 0xFF, (m >> 8) & 0xFF])
            elif addr == _ADDR_MODE:
                p = bytes([sv['mode']])
            elif addr == 56:
                p = _pos_bytes(sv['pos'])
            elif addr == 62:
                p = bytes([sv['volt']])
            elif addr == 63:
                p = bytes([sv['temp']])
            else:
                p = bytes(length)
            self.rx.extend(_make_status_frame(sid, p[:length]))
            return len(b)
        if inst == 0x03:  # WRITE
            addr = params[0]
            val = bytes(params[1:])
            self.writes.append((sid, addr, val))
            if sid in self.servos:
                sv = self.servos[sid]
                if addr == _ADDR_TORQUE:
                    sv['torque'] = val[0]
                elif addr == _ADDR_MODE:
                    sv['mode'] = val[0]
                elif addr == _ADDR_GOAL_POS:
                    sv['pos'] = _decode_pos(val)
                elif addr == _ADDR_ID:
                    new_id = val[0]
                    sv_new = dict(sv)
                    del self.servos[sid]
                    self.servos[new_id] = sv_new
            self.rx.extend(_make_status_frame(sid))
            return len(b)
        raise AssertionError(f'unexpected instruction {inst}')

    def flush(self):
        """No-op flush for fake transport."""

    def reset_input_buffer(self):
        """Clear queued rx bytes."""
        self.rx.clear()

    def read(self, n):
        """Read up to n queued bytes."""
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def close(self):
        """No-op close."""


def test_hil_reid_torque_off_first_and_never_factory_reset(hil):
    bus = _FakeServoBus({5: {'pos': 2048, 'mode': 0}})
    args = SimpleNamespace(new_id=21)
    rc = hil._action_reid(bus, args)
    assert rc == 0
    assert 21 in bus.servos and 5 not in bus.servos
    addrs = [(sid, addr) for sid, addr, _val in bus.writes]
    assert (5, _ADDR_TORQUE) in addrs
    assert (5, _ADDR_ID) in addrs
    assert addrs.index((5, _ADDR_TORQUE)) < addrs.index((5, _ADDR_ID))
    assert all(pkt[4] != 0x06 for pkt in bus.raw_packets)

    # Re-ID with two responders on bus must refuse before ANY write.
    bus2 = _FakeServoBus({5: {'pos': 1}, 7: {'pos': 2}})
    with pytest.raises(hil.SafetyInterlockError):
        hil._action_reid(bus2, SimpleNamespace(new_id=33))
    assert bus2.writes == []


def test_hil_jog_bounded_steps_and_refuses_non_position_mode(hil):
    bus = _FakeServoBus({21: {'pos': 2048, 'mode': 0}})
    args = SimpleNamespace(
        servo_id=21, delta_deg=3.0, step_deg=1.0, torque_off_on_exit=False)
    rc = hil._action_jog(bus, args)
    assert rc == 0
    goal_writes = [val for _sid, addr, val in bus.writes if addr == _ADDR_GOAL_POS]
    assert len(goal_writes) >= 3
    targets = [_decode_pos(v) for v in goal_writes]
    assert max(targets) - 2048 <= 3.0 * (4096 / 360.0) + 2
    assert abs(targets[-1] - 2048) <= 2
    assert bus.servos[21]['torque'] == 1

    # Velocity-mode servo (mode=1) refused before ANY position write.
    bus_vel = _FakeServoBus({22: {'pos': 100, 'mode': 1}})
    with pytest.raises(RuntimeError, match='position mode 0'):
        hil._action_jog(bus_vel, SimpleNamespace(
            servo_id=22, delta_deg=3.0, step_deg=1.0, torque_off_on_exit=False))
    assert all(addr != _ADDR_GOAL_POS for _sid, addr, _val in bus_vel.writes)


def test_hil_read_status_response_skips_garbage_and_matches_sid(hil):
    status14 = _make_status_frame(14, _pos_bytes(0x1234))
    status13 = _make_status_frame(13, _pos_bytes(5))

    class _Stream:
        def __init__(self, data):
            self.data = bytearray(data)

        def read(self, _n):
            out = bytes(self.data[:3])
            del self.data[:3]
            return out

    stream = _Stream(b'\x99\x99' + status13 + status14)
    got = hil.read_status_response(stream, 14, timeout_s=0.2)
    assert got is not None
    assert got[0] == 14 and hil.decode_value(got[2], sign_bit=15) == 0x1234
