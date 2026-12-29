# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Synchronous STS3215 serial bus driver over a pluggable byte transport.

Transport contract (duck-typed, matches pyserial's non-blocking read shape):
- ``write(data: bytes) -> object`` writes raw bytes;
- ``read(n: int) -> bytes`` returns up to ``n`` bytes available now (may
  return fewer bytes or ``b''``; never raises on empty timeout).

Because ``monotonic`` and ``sleep`` are injected, all timeout and retry logic
is unit-testable with a fake transport and virtual clock in microseconds of
test wall time -- zero hardware and zero ``time.sleep`` delays in CI.

STS3215 status semantics (verified against ``rustypot`` ``status_alarms_only``):
the status error byte reports **alarms while carrying out the instruction**
(overload, heating, voltage, etc.); it does not refuse reads. So valid
payloads are returned and alarms are surfaced via ``last_alarms`` and the
optional ``on_alarm`` callback. Bad packet checksums, wrong sender IDs,
short/long payloads and timeouts are transport faults and raise.
"""

from __future__ import annotations

import time

from robot_hardware_sts3215.mapping import BusWriteBatch
from robot_hardware_sts3215.protocol import (
    build_ping,
    build_read,
    build_sync_read,
    build_sync_write,
    build_write,
    decode_value,
    encode_value,
    get_register,
    parse_status_packet,
    StatusStreamParser,
    Sts3215ProtocolError,
)

__all__ = [
    'Sts3215Bus',
    'Sts3215BusError',
    'Sts3215TimeoutError',
    'Sts3215TransportError',
]


class Sts3215BusError(RuntimeError):
    """Base class for STS3215 bus transport/timeout failures."""


class Sts3215TimeoutError(Sts3215BusError):
    """Raised when an expected servo fails to answer within ``timeout_s``."""


class Sts3215TransportError(Sts3215BusError):
    """Raised on malformed status replies or serial transport write failures."""


class Sts3215Bus:
    """Synchronous half-duplex STS3215 bus master over a byte transport."""

    def __init__(self, transport, *, timeout_s: float = 0.05,
                 monotonic=time.monotonic, sleep=time.sleep,
                 on_alarm=None) -> None:
        """Bind transport, timeout budget, clock/sleep hooks and alarm callback."""
        if not callable(getattr(transport, 'write', None)):
            raise ValueError('transport must provide write(bytes)')
        if not callable(getattr(transport, 'read', None)):
            raise ValueError('transport must provide read(n) -> bytes')
        if timeout_s <= 0.0:
            raise ValueError('timeout_s must be positive')
        self._transport = transport
        self.timeout_s = float(timeout_s)
        self._monotonic = monotonic
        self._sleep = sleep
        self._on_alarm = on_alarm
        self.last_alarms: dict[int, tuple[str, ...]] = {}
        self.comm_failures = 0

    def _record_packet_alarms(self, packet) -> None:
        alarms = packet.errors
        self.last_alarms[packet.servo_id] = alarms
        if alarms and self._on_alarm is not None:
            self._on_alarm(packet.servo_id, packet.error_byte, alarms)

    def _transact(self, packet: bytes, expected_ids, timeout_s: float | None = None):
        """Write one packet and collect status replies from ``expected_ids``.

        Returns ``{servo_id: StatusPacket}`` for servos that answered before
        the shared deadline. Stream parser handles partial UART reads,
        leading noise bytes, wrong-ID valid packets and corrupted frames.
        """
        expected = {int(s) for s in expected_ids}
        budget = self.timeout_s if timeout_s is None else float(timeout_s)
        start = float(self._monotonic())
        deadline = start + budget
        parser = StatusStreamParser()
        found = {}
        self._transport.write(packet)
        iterations = 0
        while True:
            now = float(self._monotonic())
            if now >= deadline:
                break
            iterations += 1
            if iterations > 100000:
                raise Sts3215TransportError('bus poll guard exceeded')
            chunk = self._transport.read(64)
            if chunk:
                for pkt in parser.feed(chunk):
                    if pkt.servo_id in expected and pkt.servo_id not in found:
                        found[pkt.servo_id] = pkt
                        self._record_packet_alarms(pkt)
                        if len(found) == len(expected):
                            return found
            else:
                remaining = max(0.0, deadline - float(self._monotonic()))
                if remaining <= 0.0:
                    break
                self._sleep(min(0.002, remaining))
        return found

    def ping(self, servo_id: int) -> bool:
        """Return True if servo ``servo_id`` answers PING within timeout."""
        sid = int(servo_id)
        found = self._transact(build_ping(sid), (sid,))
        return sid in found

    def read_register(self, servo_id: int, address: int, size: int) -> bytes:
        """Read ``size`` register bytes at ``address`` from one servo."""
        sid = int(servo_id)
        found = self._transact(build_read(sid, address, size), (sid,))
        if sid not in found:
            self.comm_failures += 1
            raise Sts3215TimeoutError(
                f'servo {sid} read timeout at register {address} ({size}B)')
        self.comm_failures = 0
        params = found[sid].params
        if len(params) != size:
            raise Sts3215TransportError(
                f'servo {sid} returned {len(params)} bytes, expected {size}')
        return params

    def read_value(self, servo_id: int, register_name: str) -> int:
        """Read a named register and decode unsigned / sign-magnitude value."""
        reg = get_register(register_name)
        if 'r' not in reg.access:
            raise ValueError(f'register {register_name!r} is not readable')
        raw = self.read_register(servo_id, reg.address, reg.size)
        return decode_value(raw, reg.sign_bit)

    def read_position_steps(self, servo_id: int) -> int:
        """Read signed ``present_position`` steps (register 56, sign bit 15)."""
        return self.read_value(servo_id, 'present_position')

    def write_register(self, servo_id: int, address: int, data: bytes, *,
                       expect_ack: bool = True) -> None:
        """Write bytes at ``address``; optionally wait for status ACK packet.

        ``expect_ack=False`` suits unicast writes with response status level 0
        (servo acknowledges nothing). Synchronous timeout is only raised when
        ``expect_ack=True``.
        """
        pkt = build_write(servo_id, address, data)
        if not expect_ack:
            self._transport.write(pkt)
            return
        sid = int(servo_id)
        found = self._transact(pkt, (sid,))
        if sid not in found:
            self.comm_failures += 1
            raise Sts3215TimeoutError(f'servo {sid} write ACK timeout')
        self.comm_failures = 0

    def write_value(self, servo_id: int, register_name: str, value: int, *,
                    expect_ack: bool = True) -> None:
        """Encode and write a named register (refuses read-only registers)."""
        reg = get_register(register_name)
        if 'w' not in reg.access:
            raise ValueError(f'register {register_name!r} is read-only')
        data = encode_value(int(value), reg.size, reg.sign_bit)
        self.write_register(servo_id, reg.address, data, expect_ack=expect_ack)

    def sync_read_values(self, servo_ids, register_name: str, *,
                         require_all: bool = False) -> dict[int, int]:
        """Sync-read a named register across many IDs in one round-trip.

        With ``require_all=False`` (default, bus error isolation) returns
        values for servos that answered; missing servos are simply absent
        from the result dict so callers isolate per-servo faults. With
        ``require_all=True`` raises ``Sts3215TimeoutError`` listing missing
        IDs. Status alarm bytes on answering servos do not drop values.
        """
        reg = get_register(register_name)
        if 'r' not in reg.access:
            raise ValueError(f'register {register_name!r} is not readable')
        ids = [int(s) for s in servo_ids]
        found = self._transact(build_sync_read(ids, reg.address, reg.size), ids)
        missing = [s for s in ids if s not in found]
        if require_all and missing:
            self.comm_failures += 1
            raise Sts3215TimeoutError(f'sync read missing servo IDs {missing}')
        out = {}
        for sid, pkt in found.items():
            if len(pkt.params) != reg.size:
                raise Sts3215TransportError(
                    f'sync read servo {sid} returned {len(pkt.params)} bytes')
            out[sid] = decode_value(pkt.params, reg.sign_bit)
        return out

    def sync_write_values(self, register_name: str,
                          values_by_id: dict[int, int]) -> None:
        """SYNC WRITE integer values by register name (no ACK waited).

        IDs are sorted ascending before packet construction so identical
        value dicts in different insertion orders emit identical bytes.
        """
        reg = get_register(register_name)
        if 'w' not in reg.access:
            raise ValueError(f'register {register_name!r} is read-only')
        if not values_by_id:
            raise ValueError('sync write requires a non-empty values dict')
        items = [
            (int(sid), encode_value(int(values_by_id[sid]), reg.size, reg.sign_bit))
            for sid in sorted(values_by_id)]
        self._transport.write(build_sync_write(reg.address, reg.size, items))

    def send_write_batches(self, batches: list[BusWriteBatch]) -> int:
        """Write pre-planned ``BusWriteBatch`` groups; return packet count."""
        for batch in batches:
            self._transport.write(batch.to_packet())
        return len(batches)

    @staticmethod
    def parse_one_status(raw_frame: bytes, expected_id: int) -> object:
        """Parse one standalone status frame, mapping wire faults to bus errors.

        Exposed for low-level diagnostics/tests using raw frames directly.
        """
        try:
            return parse_status_packet(raw_frame, expected_id=expected_id)
        except Sts3215ProtocolError as exc:
            raise Sts3215TransportError(str(exc)) from exc
