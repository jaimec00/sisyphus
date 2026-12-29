# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for the STS3215 bus driver against a fake serial servo simulator.

``_FakeSerialBus`` emulates servo EEPROM/RAM registers and packet responses
on a byte transport: fragmented UART reads, line noise, wrong-ID replies,
corrupted status checksums, status alarm bytes, missing ACKs and silent
(offline) servos. Virtual clock + injected sleep mean zero real sleeps and
deterministic timeouts in fast CI.
"""

import time

import pytest

from robot_hardware_sts3215.driver import (
    Sts3215Bus,
    Sts3215BusError,
    Sts3215TimeoutError,
    Sts3215TransportError,
)
from robot_hardware_sts3215.mapping import default_robot_mapping, plan_bus_writes
from robot_hardware_sts3215.protocol import (
    checksum,
    decode_value,
    encode_value,
    INST_PING,
    INST_READ,
    INST_SYNC_READ,
    INST_SYNC_WRITE,
    INST_WRITE,
    parse_status_packet,
)


class _VirtualClock:
    """Virtual monotonic clock advanced by the bus driver's sleep calls."""

    def __init__(self):
        self.t = 100.0

    def now(self):
        """Return current virtual time in seconds."""
        return self.t

    def sleep(self, seconds):
        """Advance virtual time by ``seconds``."""
        self.t += max(0.0, float(seconds))


class _FakeServo:
    """One simulated STS3215 servo's register file and write audit log."""

    def __init__(self, servo_id):
        self.servo_id = servo_id
        self.mem = {}
        self.writes = []
        self.write_bytes_at(56, encode_value(0, 2, sign_bit=15))
        self.mem[40] = 0

    def write_bytes_at(self, address, data):
        """Store ``data`` bytes starting at ``address`` in register memory."""
        for i, b in enumerate(data):
            self.mem[address + i] = b

    def read_bytes_at(self, address, size):
        """Read ``size`` bytes from ``address`` (zero-filled if untouched)."""
        return bytes(self.mem.get(address + i, 0) for i in range(size))

    def set_position(self, steps):
        """Set ``present_position`` (register 56) to signed steps."""
        self.write_bytes_at(56, encode_value(steps, 2, sign_bit=15))


class _FakeSerialBus:
    """Byte transport simulating half-duplex replies from ``_FakeServo`` units."""

    def __init__(self, servo_ids):
        self.servos = {sid: _FakeServo(sid) for sid in servo_ids}
        self.rx = bytearray()
        self.written_packets = []
        self.offline_ids = set()
        self.corrupt_crc_ids = set()
        self.alarm_byte_for = {}
        self.max_chunk = 1000
        self.noise_prefix = b''
        self.ack_disabled = False
        self.inject_wrong_id = None

    def _status_frame(self, sid, error_byte, params):
        body = bytes([sid, len(params) + 2, error_byte]) + bytes(params)
        frame = bytearray(b'\xff\xff' + body + bytes([checksum(body)]))
        if sid in self.corrupt_crc_ids:
            frame[-1] ^= 0xFF
        return bytes(frame)

    def _handle_one_servo(self, sid, inst, params):
        servo = self.servos[sid]
        err = self.alarm_byte_for.get(sid, 0)
        if inst == INST_PING:
            self.rx.extend(self.noise_prefix)
            self.noise_prefix = b''
            self.rx.extend(self._status_frame(sid, err, b'\xf1\x03'))
        elif inst == INST_READ:
            addr, size = params[0], params[1]
            data = servo.read_bytes_at(addr, size)
            self.rx.extend(self._status_frame(sid, err, data))
        elif inst == INST_WRITE:
            addr = params[0]
            payload = bytes(params[1:])
            servo.write_bytes_at(addr, payload)
            servo.writes.append((addr, payload))
            # Simple immediate model of position register readback.
            if addr == 42 and len(payload) == 2:
                servo.write_bytes_at(56, payload)
            if not self.ack_disabled:
                self.rx.extend(self._status_frame(sid, err, b''))

    def write(self, data):
        """Accept one complete instruction packet from the driver."""
        pkt = bytes(data)
        self.written_packets.append(pkt)
        assert pkt[:2] == b'\xff\xff', f'bad header from driver: {pkt!r}'
        length = pkt[3]
        assert len(pkt) == length + 4, f'bad length byte: {pkt!r}'
        assert checksum(pkt[2:-1]) == pkt[-1], f'bad driver checksum: {pkt!r}'
        sid, inst, params = pkt[2], pkt[4], pkt[5:-1]

        if sid != 254:
            if sid not in self.servos or sid in self.offline_ids:
                return len(pkt)
            if self.inject_wrong_id is not None:
                wrong = self.inject_wrong_id
                self.rx.extend(self._status_frame(wrong, 0, b'\x99'))
            self._handle_one_servo(sid, inst, params)
            return len(pkt)

        if inst == INST_SYNC_READ:
            addr, size = params[0], params[1]
            for target in params[2:]:
                if target in self.servos and target not in self.offline_ids:
                    data = self.servos[target].read_bytes_at(addr, size)
                    self.rx.extend(self._status_frame(
                        target, self.alarm_byte_for.get(target, 0), data))
            return len(pkt)

        if inst == INST_SYNC_WRITE:
            addr, size = params[0], params[1]
            idx = 2
            while idx < len(params):
                target = params[idx]
                val = bytes(params[idx + 1:idx + 1 + size])
                if target in self.servos and target not in self.offline_ids:
                    servo = self.servos[target]
                    servo.write_bytes_at(addr, val)
                    servo.writes.append((addr, val))
                idx += 1 + size
            return len(pkt)

        raise AssertionError(f'unexpected instruction on fake bus: {inst}')

    def read(self, n):
        """Return up to ``min(n, max_chunk)`` bytes from pending UART RX."""
        k = min(int(n), self.max_chunk)
        out = bytes(self.rx[:k])
        del self.rx[:k]
        return out


def _make_bus(servo_ids=(11, 21), **kwargs):
    clock = _VirtualClock()
    fake = _FakeSerialBus(servo_ids)
    for k, v in kwargs.items():
        setattr(fake, k, v)
    bus = Sts3215Bus(fake, timeout_s=0.05, monotonic=clock.now, sleep=clock.sleep)
    return bus, fake, clock


def test_ping_online_offline_and_absent_ids():
    bus, _fake, clock = _make_bus((11, 21), offline_ids={21})
    t0 = clock.now()
    assert bus.ping(11) is True
    assert bus.ping(21) is False  # offline servo never answers
    assert clock.now() - t0 >= 0.05 - 1e-6
    assert bus.ping(99) is False  # ID not populated on bus


def test_read_position_sign_magnitude_and_minus_zero():
    bus, fake, _clock = _make_bus((11,))
    fake.servos[11].set_position(-1234)
    assert bus.read_position_steps(11) == -1234
    assert bus.read_value(11, 'present_position') == -1234
    fake.servos[11].write_bytes_at(56, b'\x00\x80')  # -0 sign-magnitude wire value
    assert bus.read_position_steps(11) == 0


def test_status_alarm_bytes_return_data_and_report_alarms():
    events = []
    clock = _VirtualClock()
    fake = _FakeSerialBus([11])
    fake.servos[11].set_position(777)
    fake.alarm_byte_for[11] = 0x24  # overheating (0x04) + overload (0x20) bits
    bus = Sts3215Bus(
        fake, timeout_s=0.05, monotonic=clock.now, sleep=clock.sleep,
        on_alarm=lambda sid, eb, errs: events.append((sid, eb, errs)))

    val = bus.read_position_steps(11)
    assert val == 777  # data still returned despite alarm byte
    assert set(bus.last_alarms[11]) == {'overheating', 'overload'}
    assert len(events) == 1 and events[0][0] == 11 and events[0][1] == 0x24
    assert bus.comm_failures == 0


def test_timeout_raises_bus_error_and_counts_failures_without_real_sleep():
    bus, _fake, clock = _make_bus((11,), offline_ids={11})
    t_wall0 = time.monotonic()
    with pytest.raises(Sts3215TimeoutError):
        bus.read_register(11, 56, 2)
    with pytest.raises(Sts3215BusError):
        bus.read_position_steps(11)
    assert bus.comm_failures == 2
    assert clock.now() >= 100.0 + 0.1 - 1e-9
    assert time.monotonic() - t_wall0 < 0.5


def test_fragmented_uart_noise_and_wrong_id_reply_are_handled():
    bus, fake, _clock = _make_bus((11,), max_chunk=2, noise_prefix=b'\x99\x88\xff',
                                  inject_wrong_id=77)
    fake.servos[11].set_position(-432)
    assert bus.read_position_steps(11) == -432


def test_corrupt_status_checksum_never_returned_as_data():
    bus, _fake, _clock = _make_bus((11,), corrupt_crc_ids={11})
    with pytest.raises(Sts3215TimeoutError):
        bus.read_position_steps(11)


def test_write_ack_and_no_ack_and_readonly_guard():
    bus, fake, _clock = _make_bus((11,))
    bus.write_value(11, 'torque_enable', 1)
    assert fake.servos[11].read_bytes_at(40, 1) == b'\x01'
    assert fake.servos[11].writes[-1][0] == 40

    before_count = len(fake.written_packets)
    with pytest.raises(ValueError):
        bus.write_value(11, 'present_position', 10)
    with pytest.raises(ValueError):
        bus.write_value(11, 'present_current', 5)
    assert len(fake.written_packets) == before_count

    fake.ack_disabled = True
    bus.write_register(11, 62, b'\x0c', expect_ack=False)
    assert fake.servos[11].read_bytes_at(62, 1) == b'\x0c'
    with pytest.raises(Sts3215TimeoutError):
        bus.write_register(11, 62, b'\x0c', expect_ack=True)


def test_sync_write_sorts_ids_emits_once_and_writes_no_acks():
    bus, fake, _clock = _make_bus((31, 32, 33))
    before_rx_reads = len(fake.written_packets)
    bus.sync_write_values('goal_speed', {33: -100, 31: 50, 32: 0})
    assert len(fake.written_packets) == before_rx_reads + 1
    pkt = fake.written_packets[-1]
    assert pkt[2] == 254 and pkt[4] == INST_SYNC_WRITE
    ids_in_order = [pkt[7], pkt[10], pkt[13]]
    assert ids_in_order == [31, 32, 33]
    assert fake.servos[31].read_bytes_at(46, 2) == encode_value(50, 2, sign_bit=15)
    assert fake.servos[33].read_bytes_at(46, 2) == encode_value(-100, 2, sign_bit=15)
    assert len(fake.rx) == 0  # sync write elicits zero status replies

    bus.sync_write_values('goal_speed', {32: 0, 33: -100, 31: 50})
    assert fake.written_packets[-1] == pkt

    with pytest.raises(ValueError):
        bus.sync_write_values('goal_speed', {})
    with pytest.raises(ValueError):
        bus.sync_write_values('present_speed', {31: 1})


def test_sync_read_isolates_offline_servos_or_raises_require_all():
    bus, fake, _clock = _make_bus((31, 32, 33), offline_ids={32})
    fake.servos[31].set_position(101)
    fake.servos[33].set_position(-202)
    before = len(fake.written_packets)
    vals = bus.sync_read_values([31, 32, 33], 'present_position', require_all=False)
    assert vals == {31: 101, 33: -202}
    assert len(fake.written_packets) == before + 1  # one packet for all 3 IDs
    assert fake.written_packets[-1][4] == INST_SYNC_READ

    with pytest.raises(Sts3215TimeoutError):
        bus.sync_read_values([31, 32], 'present_position', require_all=True)


def test_end_to_end_18_joint_plan_writes_only_16_servos_across_three_buses():
    specs = default_robot_mapping()
    cmds = {
        'base_left_wheel': 1.2, 'base_back_wheel': -0.8, 'base_right_wheel': 0.4,
        'column_lift': 0.45,
        'left_gripper': -0.2, 'left_gripper_mirror': 1.3,
        'right_gripper': -0.3, 'right_gripper_mirror': 1.2,
    }
    for s in specs:
        if s.joint_name not in cmds and not s.is_mimic:
            cmds[s.joint_name] = 0.25 if s.joint_kind == 'revolute' else 0.0
        if s.is_mimic and s.joint_name not in cmds:
            cmds[s.joint_name] = 0.9
    measured = {'column_lift': 0.43}
    batches = plan_bus_writes(cmds, specs, measured_positions=measured)

    by_bus = {}
    for b in batches:
        by_bus.setdefault(b.bus, []).append(b)

    touched_servos = {}
    for bus_name, bus_batches in sorted(by_bus.items()):
        expected_ids = sorted(s.servo_id for s in specs
                              if s.bus == bus_name and not s.is_mimic)
        _b, fake, _c = _make_bus(expected_ids)
        n_sent = _b.send_write_batches(bus_batches)
        assert n_sent == len(bus_batches)
        wrote_ids = sorted(
            sid for sid, servo in fake.servos.items() if servo.writes)
        assert wrote_ids == expected_ids
        touched_servos[bus_name] = wrote_ids

        if bus_name == 'base_column':
            # Wheels got goal_speed (46) and column got goal_position (42).
            assert fake.servos[31].writes[0][0] == 46
            assert fake.servos[34].writes[0][0] == 42
            col_delta = decode_value(fake.servos[34].writes[0][1], sign_bit=15)
            assert col_delta > 0  # target 0.45 above measured 0.43 -> +steps

    all_pairs = [(bus_name, sid) for bus_name, ids in touched_servos.items()
                 for sid in ids]
    assert len(all_pairs) == len(set(all_pairs)) == 16


def test_misc_driver_validation_and_empty_batches():
    bus, fake, _clock = _make_bus((11,))
    assert bus.send_write_batches([]) == 0
    assert fake.written_packets == []
    with pytest.raises(KeyError):
        bus.read_value(11, 'nonexistent_register_xyz')
    with pytest.raises(ValueError):
        Sts3215Bus(object())
    with pytest.raises(ValueError):
        Sts3215Bus(_FakeSerialBus([]), timeout_s=0.0)

    ok_status = bytes([0xFF, 0xFF, 0x0B, 0x02, 0x00,
                       checksum(bytes([0x0B, 0x02, 0x00]))])
    bad = ok_status[:-1] + bytes([ok_status[-1] ^ 0xFF])
    with pytest.raises(Sts3215TransportError):
        bus.parse_one_status(bad, 11)
    with pytest.raises(Sts3215TransportError):
        bus.parse_one_status(bytes([0xFF, 0xFF, 0x12, 0x02, 0x00,
                                    checksum(bytes([0x12, 0x02, 0x00]))]), 11)
    pkt = parse_status_packet(bytes([0xFF, 0xFF, 0x0B, 0x03, 0x00, 0x05,
                                     checksum(bytes([0x0B, 0x03, 0x00, 0x05]))]))
    assert decode_value(pkt.params) == 5
