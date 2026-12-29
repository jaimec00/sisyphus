# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Non-skipped CI proof that `pyserial` is installed in the pixi environment (#196).

Imports ``serial`` at module top level: if ``pyserial`` were missing from the
pixi environment this module fails collection loudly rather than skipping
(check_test_integrity anti-skip rules). Hardware itself is never touched: a
monkeypatched ``serial.Serial`` class stands in for the OS port.
"""

import importlib.metadata

import pytest
from robot_hardware_sts3215.driver import Sts3215Bus
from robot_hardware_sts3215.protocol import checksum, INST_PING
from robot_hardware_sts3215.serial_transport import PySerialTransport
import serial


class _FakeSerialPort:
    """Minimal pyserial-compatible fake opened via serial.Serial."""

    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.rx = bytearray()
        self.written = []
        self.closed = False

    def write(self, data):
        payload = bytes(data)
        self.written.append(payload)
        # Simulated servo PING reply when addressed to id 34.
        if payload[2] == 34 and payload[4] == INST_PING:
            body = bytes([34, 2, 0])
            self.rx.extend(b'\xff\xff' + body + bytes([checksum(body)]))
        return len(payload)

    def read(self, n):
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def close(self):
        self.closed = True


def test_pyserial_module_importable_with_version_at_least_3_5():
    assert callable(serial.Serial)
    version = importlib.metadata.version('pyserial')
    parts = version.split('.')
    assert int(parts[0]) == 3 and int(parts[1]) >= 5, version


def test_default_factory_invokes_pyserial_serial_with_nonblocking_kwargs(monkeypatch):
    opened = []

    def make_fake(**kwargs):
        obj = _FakeSerialPort(**kwargs)
        opened.append(obj)
        return obj

    monkeypatch.setattr(serial, 'Serial', make_fake)
    tr = PySerialTransport('/dev/ttyVIRTUAL0')  # default factory path (lazy import serial)
    assert len(opened) == 1
    obj = opened[0]
    assert obj.kwargs['port'] == '/dev/ttyVIRTUAL0'
    assert obj.kwargs['baudrate'] == 1_000_000
    assert obj.kwargs['timeout'] == 0  # non-blocking read per driver contract
    assert obj.kwargs['write_timeout'] == pytest.approx(0.2)

    assert tr.write(b'abc') == 3 and obj.written == [b'abc']
    assert tr.read(8) == b''
    assert tr._owns_serial is True
    tr.close()
    assert obj.closed is True


def test_default_factory_transport_ping_roundtrip_via_bus(monkeypatch):
    monkeypatch.setattr(
        serial, 'Serial', lambda **kw: _FakeSerialPort(**kw))
    tr = PySerialTransport('/dev/ttyVIRTUAL1')
    clock = {'t': 0.0}

    def mono():
        return clock['t']

    def sleep(dt):
        clock['t'] += max(0.0, float(dt))

    bus = Sts3215Bus(tr, timeout_s=0.02, monotonic=mono, sleep=sleep)
    assert bus.ping(34) is True
    tr.close()
