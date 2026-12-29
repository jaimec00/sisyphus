# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Feetech STS3215 serial packet codec (Dynamixel protocol v1 + Feetech extensions).

Constants, register addresses/sizes/sign bits, and golden byte vectors match
the Feetech STS3215 control table (verified against LeRobot ``rustypot``'s
``sts3215.rs`` and ``v1.rs`` definitions):
- header ``0xFF 0xFF``, length byte ``len(params) + 2`` (instruction byte plus
  params plus checksum, minus the instruction byte itself: ``params + 2``);
- checksum is ``~sum(id, length, inst, *params) & 0xFF``;
- status packet is ``FF FF id length error params... checksum`` with total
  length ``length + 4`` and parameters of ``length - 2`` bytes;
- positions/speeds/offsets are sign-magnitude (bit 15 for position and speed,
  bit 10 for load, bit 11 for homing offset); ``0x8000`` is plain zero;
- ``0x0A`` is Feetech's turn-count reset (never ``0x06`` factory reset, which
  would wipe EEPROM calibration/ID).
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import math

__all__ = [
    'BROADCAST_ID',
    'HEADER',
    'INST_FACTORY_RESET',
    'INST_PING',
    'INST_READ',
    'INST_REBOOT',
    'INST_RESET_TURN_COUNT',
    'INST_SYNC_READ',
    'INST_SYNC_WRITE',
    'INST_WRITE',
    'MAX_ID',
    'OperatingMode',
    'PacketChecksumError',
    'PacketFormatError',
    'PacketIdError',
    'REGISTER_TABLE',
    'RegisterInfo',
    'RESOLUTION_STEPS',
    'STEPS_PER_REV_SPEED_DENOM',
    'StatusPacket',
    'StatusStreamParser',
    'Sts3215ProtocolError',
    'build_packet',
    'build_ping',
    'build_read',
    'build_reset_turn_count',
    'build_sync_read',
    'build_sync_write',
    'build_write',
    'checksum',
    'decode_value',
    'encode_value',
    'get_register',
    'parse_status_packet',
    'rad_s_to_velocity_steps',
    'velocity_steps_to_rad_s',
]

HEADER = b'\xff\xff'
BROADCAST_ID = 254
MAX_ID = 253
RESOLUTION_STEPS = 4096
STEPS_PER_REV_SPEED_DENOM = 4095

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_FACTORY_RESET = 0x06
INST_REBOOT = 0x08
INST_RESET_TURN_COUNT = 0x0A
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

#: Status error byte bit -> alarm name, indexed by bit number 0..6.
_STATUS_BIT_NAMES = (
    'input_voltage',
    'angle_limit',
    'overheating',
    'range',
    'checksum',
    'overload',
    'instruction',
)


class OperatingMode(IntEnum):
    """STS3215 Mode register (address 33) values."""

    POSITION = 0
    VELOCITY = 1
    PWM = 2
    STEP = 3


class Sts3215ProtocolError(ValueError):
    """Base error for malformed STS3215 packets or field values."""


class PacketChecksumError(Sts3215ProtocolError):
    """Raised when a status packet checksum does not match."""


class PacketFormatError(Sts3215ProtocolError):
    """Raised when a status packet header or length is malformed."""


class PacketIdError(Sts3215ProtocolError):
    """Raised when a status packet has an unexpected or broadcast ID."""


@dataclass(frozen=True)
class RegisterInfo:
    """One STS3215 control-table entry."""

    address: int
    size: int
    access: str
    sign_bit: int | None = None


_REGISTERS = {
    'model_number': RegisterInfo(3, 2, 'r'),
    'id': RegisterInfo(5, 1, 'rw'),
    'baud_rate': RegisterInfo(6, 1, 'rw'),
    'return_delay_time': RegisterInfo(7, 1, 'rw'),
    'response_status_level': RegisterInfo(8, 1, 'rw'),
    'min_position_limit': RegisterInfo(9, 2, 'rw'),
    'max_position_limit': RegisterInfo(11, 2, 'rw'),
    'max_temperature_limit': RegisterInfo(13, 1, 'rw'),
    'phase': RegisterInfo(18, 1, 'rw'),
    'homing_offset': RegisterInfo(31, 2, 'rw', sign_bit=11),
    'operating_mode': RegisterInfo(33, 1, 'rw'),
    'torque_enable': RegisterInfo(40, 1, 'rw'),
    'acceleration': RegisterInfo(41, 1, 'rw'),
    'goal_position': RegisterInfo(42, 2, 'rw', sign_bit=15),
    'goal_time': RegisterInfo(44, 2, 'rw'),
    'goal_speed': RegisterInfo(46, 2, 'rw', sign_bit=15),
    'torque_limit': RegisterInfo(48, 2, 'rw'),
    'lock': RegisterInfo(55, 1, 'rw'),
    'present_position': RegisterInfo(56, 2, 'r', sign_bit=15),
    'present_speed': RegisterInfo(58, 2, 'r', sign_bit=15),
    'present_load': RegisterInfo(60, 2, 'r', sign_bit=10),
    'present_voltage': RegisterInfo(62, 1, 'r'),
    'present_temperature': RegisterInfo(63, 1, 'r'),
    'moving': RegisterInfo(66, 1, 'r'),
    'present_current': RegisterInfo(69, 2, 'r'),
}

REGISTER_TABLE = dict(_REGISTERS)

_ALIASES = {
    'baudrate': 'baud_rate',
    'min_angle_limit': 'min_position_limit',
    'max_angle_limit': 'max_position_limit',
    'mode': 'operating_mode',
    'offset': 'homing_offset',
    'model': 'model_number',
    'goal_velocity': 'goal_speed',
    'present_velocity': 'present_speed',
}


def get_register(name: str) -> RegisterInfo:
    """Return ``RegisterInfo`` for a register name or alias (case-insensitive)."""
    key = str(name).strip().lower()
    key = _ALIASES.get(key, key)
    if key not in _REGISTERS:
        raise KeyError(f'unknown STS3215 register {name!r}')
    return _REGISTERS[key]


def checksum(data: bytes) -> int:
    """Return ``~sum(data) & 0xFF`` (protocol v1 checksum byte)."""
    return (~sum(data)) & 0xFF


def encode_value(value: int, size: int, sign_bit: int | None = None) -> bytes:
    """Encode an integer as ``size`` little-endian bytes (unsigned or sign-mag).

    For ``sign_bit`` encoding, magnitude must satisfy ``abs(value) < 2**sign_bit``
    and ``sign_bit < 8 * size``. Raises ``ValueError`` on any overflow or bad
    size rather than silently truncating a multi-turn or velocity command.
    """
    if size < 1 or size > 4:
        raise ValueError(f'size must be in 1..4, got {size}')
    if sign_bit is not None and not (1 <= sign_bit < 8 * size):
        raise ValueError(f'sign_bit {sign_bit} does not fit in {size} bytes')
    v = int(value)
    if v != value:
        raise ValueError(f'value must be an integer, got {value!r}')
    if sign_bit is None:
        limit = 1 << (8 * size)
        if not (0 <= v < limit):
            raise ValueError(f'unsigned value {v} out of range for {size} bytes')
        raw = v
    else:
        if abs(v) >= (1 << sign_bit):
            raise ValueError(
                f'sign-magnitude value {v} exceeds magnitude limit '
                f'{1 << sign_bit} (sign_bit={sign_bit})')
        raw = abs(v) | ((1 << sign_bit) if v < 0 else 0)
    return raw.to_bytes(size, byteorder='little', signed=False)


def decode_value(data: bytes, sign_bit: int | None = None) -> int:
    """Decode little-endian bytes (unsigned or sign-magnitude; ``-0`` -> ``0``)."""
    raw = int.from_bytes(bytes(data), byteorder='little', signed=False)
    if sign_bit is None:
        return raw
    magnitude = raw & ((1 << sign_bit) - 1)
    if (raw >> sign_bit) & 1:
        return -magnitude
    return magnitude


def rad_s_to_velocity_steps(rad_per_s: float) -> int:
    """Convert angular velocity (rad/s of servo output shaft) to speed steps/s."""
    steps = round(STEPS_PER_REV_SPEED_DENOM * float(rad_per_s) / (2.0 * math.pi))
    return int(steps)


def velocity_steps_to_rad_s(steps: float) -> float:
    """Convert signed steps/s to rad/s using STS3215 ``4095`` speed denominator."""
    return (2.0 * math.pi * float(steps)) / float(STEPS_PER_REV_SPEED_DENOM)


def build_packet(servo_id: int, instruction: int, params: bytes = b'') -> bytes:
    """Build one instruction packet ``FF FF id length inst params... checksum``."""
    sid = int(servo_id)
    if sid < 0 or sid > BROADCAST_ID or sid != servo_id:
        raise ValueError(f'servo_id must be integer in 0..{BROADCAST_ID}, got {servo_id!r}')
    inst = int(instruction)
    if inst < 0 or inst > 255 or inst != instruction:
        raise ValueError(f'instruction must be byte, got {instruction!r}')
    p = bytes(params)
    length = len(p) + 2
    if length > 253:
        raise ValueError(f'packet params too long ({len(p)} bytes)')
    body = bytes([sid, length, inst]) + p
    return HEADER + body + bytes([checksum(body)])


def build_ping(servo_id: int) -> bytes:
    """Build a PING packet for one servo ID (non-broadcast target)."""
    if not (0 <= int(servo_id) <= MAX_ID):
        raise ValueError(f'ping target must be a unicast servo ID, got {servo_id}')
    return build_packet(servo_id, INST_PING)


def build_reset_turn_count(servo_id: int) -> bytes:
    """Build Feetech ``0x0A`` turn-count reset (preserves EEPROM ID/limits)."""
    if not (0 <= int(servo_id) <= MAX_ID):
        raise ValueError(f'reset target must be a unicast servo ID, got {servo_id}')
    return build_packet(servo_id, INST_RESET_TURN_COUNT)


def build_read(servo_id: int, address: int, length: int) -> bytes:
    """Build a READ DATA packet for ``length`` bytes at ``address``."""
    if not (0 <= int(servo_id) <= MAX_ID):
        raise ValueError(f'read target must be a unicast servo ID, got {servo_id}')
    if not (0 <= int(address) <= 255 and 1 <= int(length) <= 250):
        raise ValueError(f'bad read address/length: {address}, {length}')
    return build_packet(servo_id, INST_READ, bytes([address, length]))


def build_write(servo_id: int, address: int, data: bytes) -> bytes:
    """Build a WRITE DATA packet writing ``data`` starting at ``address``."""
    if not (0 <= int(servo_id) <= BROADCAST_ID):
        raise ValueError(f'bad write servo_id {servo_id}')
    payload = bytes(data)
    if not payload or not (0 <= int(address) <= 255):
        raise ValueError('write requires non-empty data and byte address')
    return build_packet(servo_id, INST_WRITE, bytes([address]) + payload)


def _validated_unicast_ids(ids) -> list[int]:
    out = [int(s) for s in ids]
    if not out:
        raise ValueError('at least one servo ID is required')
    for sid in out:
        if not (0 <= sid <= MAX_ID):
            raise ValueError(f'bad unicast servo ID {sid} (broadcast not allowed)')
    if len(set(out)) != len(out):
        raise ValueError(f'duplicate servo IDs in {out!r}')
    return out


def build_sync_write(address: int, data_size: int, items) -> bytes:
    """Build one SYNC WRITE packet ``(servo_id, little_endian_bytes)`` items.

    Layout: ``addr, size, id1, data1..., id2, data2...`` under broadcast ID 254
    with instruction ``0x83`` and length byte ``len(params) + 2``.
    """
    pairs = [(int(sid), bytes(val)) for sid, val in items]
    _validated_unicast_ids([sid for sid, _ in pairs])
    if not (0 <= int(address) <= 255 and 1 <= int(data_size) <= 64):
        raise ValueError(f'bad sync write address/size: {address}, {data_size}')
    _validated_unicast_ids([sid for sid, _ in pairs])
    for sid, val in pairs:
        if len(val) != data_size:
            raise ValueError(
                f'sync write value for ID {sid} has {len(val)} bytes, '
                f'expected {data_size}')
    payload = bytearray([address, data_size])
    for sid, val in pairs:
        payload.append(sid)
        payload.extend(val)
    return build_packet(BROADCAST_ID, INST_SYNC_WRITE, bytes(payload))


def build_sync_read(servo_ids, address: int, length: int) -> bytes:
    """Build one SYNC READ packet for ``servo_ids`` at ``address`` (size ``length``)."""
    ids = _validated_unicast_ids(servo_ids)
    if not (0 <= int(address) <= 255 and 1 <= int(length) <= 250):
        raise ValueError(f'bad sync read address/length: {address}, {length}')
    params = bytes([address, length]) + bytes(ids)
    return build_packet(BROADCAST_ID, INST_SYNC_READ, params)


@dataclass(frozen=True)
class StatusPacket:
    """A parsed, checksum-verified status packet."""

    servo_id: int
    error_byte: int
    params: bytes

    @property
    def errors(self) -> tuple[str, ...]:
        """Return active status alarm names in ascending bit order (bits 0..6)."""
        return tuple(
            name for bit, name in enumerate(_STATUS_BIT_NAMES)
            if self.error_byte & (1 << bit))


def parse_status_packet(data: bytes, expected_id: int | None = None) -> StatusPacket:
    """Validate and parse one exact-length status packet (no trailing bytes)."""
    b = bytes(data)
    if len(b) < 6:
        raise PacketFormatError(f'status packet too short: {len(b)} bytes')
    if b[:2] != HEADER:
        raise PacketFormatError(f'bad status header: {b[:2].hex()}')
    length = b[3]
    if length < 2 or len(b) != length + 4:
        raise PacketFormatError(
            f'status length byte {length} disagrees with frame size {len(b)}')
    if checksum(b[2:-1]) != b[-1]:
        raise PacketChecksumError('status packet checksum mismatch')
    sid = b[2]
    if sid > MAX_ID:
        raise PacketIdError(f'status packet has non-unicast sender ID {sid}')
    if expected_id is not None and sid != expected_id:
        raise PacketIdError(f'expected sender ID {expected_id}, got {sid}')
    return StatusPacket(sid, b[4], b[5:-1])


class StatusStreamParser:
    """Incremental status stream reassembler resilient to splits and noise."""

    def __init__(self) -> None:
        """Start with an empty receive buffer."""
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[StatusPacket]:
        """Feed newly arrived bytes and return all complete valid packets.

        Resynchronises past leading garbage, three-or-more ``0xFF`` headers,
        corrupt length bytes, and bad-checksum frames by dropping one byte at
        a time on failure and scanning for the next ``FF FF`` header. Keeps a
        trailing lone ``0xFF`` so headers split across ``feed`` calls parse.
        """
        self._buf.extend(bytes(data))
        out: list[StatusPacket] = []
        while True:
            idx = self._buf.find(HEADER)
            if idx < 0:
                keep = 1 if self._buf[-1:] == b'\xff' else 0
                del self._buf[:len(self._buf) - keep]
                break
            if idx > 0:
                del self._buf[:idx]
            if self._buf[:3] == b'\xff\xff\xff':
                # UART idle-high line is 0xFF: runs of 3+ 0xFF before a real
                # header would otherwise make byte[3] (the servo ID) look like
                # a packet length and stall until future packets get eaten.
                del self._buf[0]
                continue
            if len(self._buf) < 4:
                break
            length = self._buf[3]
            if length < 2 or length > 253:
                del self._buf[0]
                continue
            total = length + 4
            if len(self._buf) < total:
                break
            candidate = bytes(self._buf[:total])
            try:
                packet = parse_status_packet(candidate)
            except Sts3215ProtocolError:
                del self._buf[0]
                continue
            del self._buf[:total]
            out.append(packet)
        return out
