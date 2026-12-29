# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""``pyserial`` non-blocking transport adapter and multi-bus port hub (#196).

Bridges real ``serial.Serial`` objects (or injected ``serial_factory`` / fake
serial objects in unit tests — zero ``serial`` import required for tests) to
``driver.Sts3215Bus``'s byte-transport contract:

- ``write(data: bytes)``: writes all bytes or raises ``Sts3215TransportError``
  on partial write or serial/OS error (never silently drops half a frame).
- ``read(n: int)``: non-blocking read of up to ``n`` bytes returning ``b''``
  on empty RX buffer (matches ``driver.py``'s non-blocking shape — serial port
  opened with ``timeout=0`` so ``Sts3215Bus``'s own monotonic deadline governs
  transaction timing).

Port paths for multi-bus topology come from configuration (see
``hardware-bom.md`` bus plan: buses ``left_arm``, ``right_arm``, ``base_column``
on three USB-TTL adapters). Duplicate device paths across bus names are refused
so two logical bus chains never contend on one physical UART.
"""

from __future__ import annotations

from robot_hardware_sts3215.driver import Sts3215Bus, Sts3215TransportError

__all__ = [
    'DEFAULT_BAUDRATE',
    'BusSerialHub',
    'PySerialTransport',
    'open_multibus_serial_hub',
]

#: STS3215 factory default baud rate (1 Mbps).
DEFAULT_BAUDRATE = 1_000_000

#: Write timeout (seconds) so a jammed TX line cannot block indefinitely.
_DEFAULT_WRITE_TIMEOUT_S = 0.2


def _default_serial_factory(port, baudrate, timeout, write_timeout):
    import serial  # lazy: only needed when opening a real hardware port
    return serial.Serial(
        port=port, baudrate=baudrate, timeout=timeout, write_timeout=write_timeout)


class PySerialTransport:
    """Non-blocking byte transport over a pyserial-compatible serial object."""

    def __init__(self, port: str, *, baudrate: int = DEFAULT_BAUDRATE,
                 serial_factory=None, serial_obj=None,
                 write_timeout_s: float = _DEFAULT_WRITE_TIMEOUT_S) -> None:
        """Open (or adopt) a non-blocking serial port with typed error mapping."""
        if not str(port).strip():
            raise ValueError('serial port path must be non-blank')
        if int(baudrate) <= 0 or int(baudrate) != baudrate:
            raise ValueError(f'baudrate must be a positive integer, got {baudrate!r}')
        if float(write_timeout_s) <= 0.0:
            raise ValueError('write_timeout_s must be positive')
        self.port = str(port)
        self.baudrate = int(baudrate)
        self._closed = False
        self._owns_serial = serial_obj is None

        if serial_obj is not None:
            self._serial = serial_obj
        else:
            factory = (serial_factory if serial_factory is not None
                       else _default_serial_factory)
            try:
                self._serial = factory(
                    self.port, self.baudrate, 0, float(write_timeout_s))
            except Exception as exc:  # noqa: BLE001 - serial.SerialException / OSError
                raise Sts3215TransportError(
                    f'failed to open serial port {self.port} at {self.baudrate} '
                    f'baud: {exc}') from exc

    def write(self, data: bytes) -> int:
        """Write all bytes of ``data``; raise ``Sts3215TransportError`` otherwise."""
        payload = bytes(data)
        if self._closed:
            raise Sts3215TransportError(f'transport on {self.port} is closed')
        if not payload:
            return 0
        try:
            written = self._serial.write(payload)
        except Exception as exc:  # noqa: BLE001
            raise Sts3215TransportError(
                f'serial write failed on {self.port}: {exc}') from exc
        if written is not None and int(written) != len(payload):
            raise Sts3215TransportError(
                f'partial serial write on {self.port}: {written} of '
                f'{len(payload)} bytes')
        return len(payload)

    def read(self, n: int) -> bytes:
        """Return up to ``n`` bytes available now (``b''`` when none; non-blocking)."""
        count = int(n)
        if count <= 0:
            return b''
        if self._closed:
            raise Sts3215TransportError(f'transport on {self.port} is closed')
        try:
            chunk = self._serial.read(count)
        except Exception as exc:  # noqa: BLE001
            raise Sts3215TransportError(
                f'serial read failed on {self.port}: {exc}') from exc
        return bytes(chunk) if chunk else b''

    def reset_input_buffer(self) -> None:
        """Flush stale RX bytes (after timeout recovery or bus scan setup)."""
        if self._closed:
            raise Sts3215TransportError(f'transport on {self.port} is closed')
        fn = getattr(self._serial, 'reset_input_buffer', None)
        if callable(fn):
            try:
                fn()
            except Exception as exc:  # noqa: BLE001
                raise Sts3215TransportError(
                    f'input buffer reset failed on {self.port}: {exc}') from exc

    def close(self) -> None:
        """Close owned serial port once (adopted serial objects left open)."""
        if self._closed:
            return
        self._closed = True
        if self._owns_serial:
            close_fn = getattr(self._serial, 'close', None)
            if callable(close_fn):
                try:
                    close_fn()
                except Exception:  # noqa: BLE001 - close is best-effort
                    pass

    def __enter__(self) -> PySerialTransport:
        """Return self for context-manager use."""
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        """Close on context-manager exit."""
        self.close()


class BusSerialHub:
    """Own a named set of ``PySerialTransport`` objects and their ``Sts3215Bus``."""

    def __init__(self, transports: dict[str, PySerialTransport],
                 buses: dict[str, Sts3215Bus]) -> None:
        """Store matching transport/bus dicts keyed by bus name."""
        self._transports = dict(transports)
        self.buses = dict(buses)
        self._closed = False

    def close(self) -> None:
        """Close every transport once (idempotent)."""
        if self._closed:
            return
        self._closed = True
        for tr in self._transports.values():
            tr.close()


def open_multibus_serial_hub(
        bus_ports: dict[str, str], *, baudrate: int = DEFAULT_BAUDRATE,
        serial_factory=None, bus_kwargs: dict | None = None) -> BusSerialHub:
    """Open one non-blocking transport per bus name and build ``Sts3215Bus`` map.

    Refuses duplicate serial device paths across different bus names. If any
    port fails to open, closes all ports already opened in this call before
    re-raising ``Sts3215TransportError`` so failed bring-up leaks no serial FDs.
    """
    if not bus_ports:
        raise ValueError('bus_ports must be a non-empty mapping')
    cleaned = {str(k): str(v) for k, v in bus_ports.items()}
    if any(not k.strip() or not v.strip() for k, v in cleaned.items()):
        raise ValueError('bus names and port paths must be non-blank')
    paths = list(cleaned.values())
    if len(set(paths)) != len(paths):
        raise ValueError(
            f'duplicate serial port paths across bus names: {sorted(paths)}')

    transports: dict[str, PySerialTransport] = {}
    buses: dict[str, Sts3215Bus] = {}
    bk = dict(bus_kwargs) if bus_kwargs else {}
    try:
        for bname in sorted(cleaned):
            tr = PySerialTransport(
                cleaned[bname], baudrate=baudrate, serial_factory=serial_factory)
            transports[bname] = tr
            buses[bname] = Sts3215Bus(tr, **bk)
    except Exception:
        for tr in transports.values():
            tr.close()
        raise
    return BusSerialHub(transports, buses)
