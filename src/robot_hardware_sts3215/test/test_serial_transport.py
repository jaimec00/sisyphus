# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for pyserial transport adapter and multi-bus hub (no hardware)."""

import pytest

from robot_hardware_sts3215.driver import (
    Sts3215BusError,
    Sts3215TransportError,
)
from robot_hardware_sts3215.protocol import checksum, INST_PING, INST_SYNC_READ
from robot_hardware_sts3215.serial_transport import (
    DEFAULT_BAUDRATE,
    open_multibus_serial_hub,
    PySerialTransport,
)


class _Clock:
    def __init__(self):
        self.t = 0.0

    def mono(self):
        return self.t

    def sleep(self, dt):
        self.t += max(0.0, float(dt))


class _FakeSerial:
    """pyserial-shaped fake with optional servo simulator and fragmentation."""

    def __init__(self, max_chunk=64, simulate_ids=()):
        self.max_chunk = max_chunk
        self.simulate_ids = set(simulate_ids)
        self.rx = bytearray()
        self.written = []
        self.closed = 0
        self.reset_count = 0
        self.write_error = None
        self.read_error = None
        self.short_write = None

    def write(self, data):
        if self.write_error is not None:
            raise self.write_error
        payload = bytes(data)
        self.written.append(payload)
        if self.short_write is not None:
            return self.short_write
        if payload[2] != 254 and payload[2] in self.simulate_ids:
            sid, inst = payload[2], payload[4]
            if inst == INST_PING:
                body = bytes([sid, 2, 0])
            elif inst == INST_SYNC_READ:
                addr, size = payload[5], payload[6]
                params = bytes((addr + i + sid) & 0xFF for i in range(size))
                body = bytes([sid, size + 2, 0]) + params
            else:
                body = bytes([sid, 2, 0])
            self.rx.extend(b'\xff\xff' + body + bytes([checksum(body)]))
        return len(payload)

    def read(self, n):
        if self.read_error is not None:
            raise self.read_error
        take = min(n, self.max_chunk, len(self.rx))
        out = bytes(self.rx[:take])
        del self.rx[:take]
        return out

    def close(self):
        self.closed += 1

    def reset_input_buffer(self):
        self.reset_count += 1
        self.rx.clear()


def _factory_recording(created, simulate_ids=(), max_chunk=64):
    calls = []

    def factory(port, baudrate, timeout, write_timeout):
        calls.append((port, baudrate, timeout, write_timeout))
        s = _FakeSerial(max_chunk=max_chunk, simulate_ids=simulate_ids)
        created.append(s)
        return s

    return factory, calls


def test_default_nonblocking_open_args_and_ping_roundtrip_over_wire():
    created = []
    factory, calls = _factory_recording(created, simulate_ids=(11,), max_chunk=2)
    clock = _Clock()
    tr = PySerialTransport('/dev/ttyUSB0', serial_factory=factory)
    # Verify port opened with timeout=0 (non-blocking per driver contract).
    assert calls == [('/dev/ttyUSB0', DEFAULT_BAUDRATE, 0, pytest.approx(0.2))]
    assert clock.t == 0.0

    from robot_hardware_sts3215.driver import Sts3215Bus
    bus = Sts3215Bus(tr, timeout_s=0.05, monotonic=clock.mono, sleep=clock.sleep)
    # Fragmented 2-byte chunks reassemble via StatusStreamParser through our adapter.
    assert bus.ping(11) is True
    assert clock.t < 0.05  # answered before timeout deadline
    tr.close()


def test_nonblocking_read_returns_empty_b_when_rx_buffer_empty():
    s = _FakeSerial()
    tr = PySerialTransport('/dev/ttyUSB0', serial_obj=s)
    assert tr.read(64) == b''
    assert tr.read(0) == b'' and tr.read(-3) == b''
    assert tr.write(b'') == 0 and s.written == []


def test_partial_write_and_os_write_error_mapped_to_typed_transport_error():
    s = _FakeSerial()
    s.short_write = 3
    tr = PySerialTransport('/dev/ttyUSB0', serial_obj=s)
    with pytest.raises(Sts3215TransportError, match='partial serial write'):
        tr.write(b'12345678')
    assert issubclass(Sts3215TransportError, Sts3215BusError)

    s2 = _FakeSerial()
    s2.write_error = OSError('USB device disconnected')
    tr2 = PySerialTransport('/dev/ttyUSB0', serial_obj=s2)
    with pytest.raises(Sts3215TransportError, match='USB device disconnected'):
        tr2.write(b'\xff\xff\x01')


def test_read_error_and_reset_error_mapped_to_typed_transport_error():
    s = _FakeSerial()
    s.read_error = OSError('read failed')
    tr = PySerialTransport('/dev/ttyUSB0', serial_obj=s)
    with pytest.raises(Sts3215TransportError, match='serial read failed'):
        tr.read(10)

    class _BadReset(_FakeSerial):
        def reset_input_buffer(self):
            raise OSError('flush ioctl failed')

    tr2 = PySerialTransport('/dev/ttyUSB1', serial_obj=_BadReset())
    with pytest.raises(Sts3215TransportError, match='input buffer reset failed'):
        tr2.reset_input_buffer()


def test_open_failure_raises_typed_error_with_port_and_baud():
    def bad_factory(*args):
        raise OSError('No such file or directory: /dev/ttyUSB99')

    with pytest.raises(Sts3215TransportError, match='/dev/ttyUSB99') as exc_info:
        PySerialTransport('/dev/ttyUSB99', serial_factory=bad_factory)
    assert '1000000' in str(exc_info.value)


def test_close_idempotent_and_operations_after_close_refused():
    s = _FakeSerial()
    tr = PySerialTransport('/dev/ttyUSB0', serial_obj=s)
    assert tr._owns_serial is False  # adopted object
    # Adopted serial objects are left open, but transport marks itself closed.
    tr.close()
    tr.close()
    assert s.closed == 0
    with pytest.raises(Sts3215TransportError, match='closed'):
        tr.write(b'x')
    with pytest.raises(Sts3215TransportError, match='closed'):
        tr.read(1)


def test_context_manager_closes_owned_serial_exactly_once():
    created = []
    factory, _calls = _factory_recording(created)
    with PySerialTransport('/dev/ttyACM0', serial_factory=factory) as tr:
        assert tr._owns_serial is True and created[0].closed == 0
    assert created[0].closed == 1
    tr.close()
    assert created[0].closed == 1


def test_constructor_validation_rejects_bad_port_baud_and_timeout():
    s = _FakeSerial()
    with pytest.raises(ValueError):
        PySerialTransport('   ', serial_obj=s)
    with pytest.raises(ValueError):
        PySerialTransport('/dev/x', baudrate=0, serial_obj=s)
    with pytest.raises(ValueError):
        PySerialTransport('/dev/x', write_timeout_s=0.0, serial_obj=s)


def test_hub_opens_three_buses_sorted_and_builds_working_bus_drivers():
    created = []
    factory, calls = _factory_recording(created, simulate_ids=(11, 21, 34))
    ports = {'base_column': '/dev/ttyACM2', 'left_arm': '/dev/ttyACM0',
             'right_arm': '/dev/ttyACM1'}
    hub = open_multibus_serial_hub(ports, serial_factory=factory)
    assert sorted(hub.buses) == ['base_column', 'left_arm', 'right_arm']
    # Opened in deterministic sorted bus-name order.
    assert [c[0] for c in calls] == ['/dev/ttyACM2', '/dev/ttyACM0', '/dev/ttyACM1']
    assert hub.buses['left_arm'].ping(11) is True
    assert hub.buses['base_column'].ping(34) is True
    hub.close()
    hub.close()
    assert all(s.closed == 1 for s in created)


def test_hub_refuses_duplicate_serial_paths_before_opening_any_port():
    created = []
    factory, calls = _factory_recording(created)
    with pytest.raises(ValueError, match='duplicate serial port'):
        open_multibus_serial_hub(
            {'left_arm': '/dev/ttyUSB0', 'right_arm': '/dev/ttyUSB0'},
            serial_factory=factory)
    assert calls == [] and created == []


def test_hub_partial_open_failure_closes_already_opened_ports():
    created = []
    real_factory, _c = _factory_recording(created)

    def fail_on_second(port, baudrate, timeout, write_timeout):
        if port == '/dev/ttyACM1':
            raise OSError('permission denied')
        return real_factory(port, baudrate, timeout, write_timeout)

    # Sorted order: base_column (/dev/ttyACM0) opens OK, left_arm (/dev/ttyACM1) fails.
    with pytest.raises(Sts3215TransportError, match='permission denied'):
        open_multibus_serial_hub(
            {'base_column': '/dev/ttyACM0', 'left_arm': '/dev/ttyACM1',
             'right_arm': '/dev/ttyACM2'},
            serial_factory=fail_on_second)
    # First port opened and then closed; third port never opened -> zero FD leak.
    assert [s.closed for s in created] == [1]


def test_hub_empty_or_blank_ports_refused():
    with pytest.raises(ValueError):
        open_multibus_serial_hub({})
    with pytest.raises(ValueError):
        open_multibus_serial_hub({'left_arm': '   '})
