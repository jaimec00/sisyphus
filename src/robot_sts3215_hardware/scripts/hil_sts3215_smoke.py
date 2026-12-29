#!/usr/bin/env python3
# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Manual bench hardware-in-the-loop smoke tool for STS3215 servos (#196).

NOT collected by ``colcon test`` (lives in ``scripts/``, never listed in
``ament_add_pytest_test``). Safe portions are pure Python stdlib so CI can run
``--self-test`` and interlock-refusal unit tests with zero serial hardware and
zero skips.

Real bench actions (``scan``, ``reid``, ``jog``) refuse to touch pyserial or the
serial port unless ALL bench safety interlocks are satisfied:

* operator physically present with hardware E-stop reachable
  (``--i-am-present-with-estop``);
* current-limited bench PSU limit explicitly declared in ``0.5..30 A``
  (``--psu-current-limit-a``);
* non-empty serial ``--port`` (use ``/dev/serial/by-id/...`` on multi-bus rigs);
* for ``reid``: ``--confirm-single-servo-connected`` (only ONE servo on the
  chain while assigning its ID) plus ``--new-id`` in ``1..253``; script also
  verifies on the wire that exactly one servo responds before writing ID;
* for ``jog``: non-wheel ``--servo-id`` (wheel IDs 31..33 refused), hard cap
  ``|delta_deg| <= 10 deg``, small ``--step-deg`` steps, and servo operating mode
  read back from register 33 MUST be position mode ``0`` before any position
  command is sent.

Never issues factory reset (``0x06``) — it wipes EEPROM ID and calibration.
"""

import argparse
import math
import sys
import time

HEADER = b'\xff\xff'
BROADCAST_ID = 254
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_WRITE = 0x83
INST_FACTORY_RESET = 0x06  # documented forbidden constant; never built

ADDR_OPERATING_MODE = 33
ADDR_TORQUE_ENABLE = 40
ADDR_GOAL_POSITION = 42
ADDR_PRESENT_POSITION = 56
ADDR_PRESENT_VOLTAGE = 62
ADDR_PRESENT_TEMPERATURE = 63
ADDR_MODEL_NUMBER = 3
ADDR_ID = 5

RESOLUTION_STEPS = 4096
WHEEL_SERVO_IDS = (31, 32, 33)
MAX_JOG_DELTA_DEG = 10.0
MAX_JOG_STEP_DEG = 5.0

STATUS_BIT_NAMES = (
    'input_voltage',
    'angle_limit',
    'overheating',
    'range',
    'checksum',
    'overload',
    'instruction',
)


class SafetyInterlockError(RuntimeError):
    """Raised when a bench safety interlock condition is not satisfied."""


class PacketFormatError(ValueError):
    """Raised when a status packet frame is malformed or checksum fails."""


def checksum(data):
    """Return protocol v1 checksum ``~sum(data) & 0xFF``."""
    return (~sum(data)) & 0xFF


def encode_value(value, size, sign_bit=None):
    """Encode unsigned or sign-magnitude integer little-endian bytes."""
    if size < 1 or size > 4:
        raise ValueError('size must be in 1..4')
    if sign_bit is not None and not (1 <= sign_bit < 8 * size):
        raise ValueError('invalid sign_bit for size')
    v = int(value)
    if sign_bit is not None:
        lim = 1 << sign_bit
        if abs(v) >= lim:
            raise ValueError(f'sign-mag value {v} out of range for bit {sign_bit}')
        raw = abs(v) | ((1 << sign_bit) if v < 0 else 0)
    else:
        if not (0 <= v < (1 << (8 * size))):
            raise ValueError(f'unsigned value {v} out of range for {size} bytes')
        raw = v
    return bytes((raw >> (8 * i)) & 0xFF for i in range(size))


def decode_value(data, sign_bit=None):
    """Decode little-endian unsigned or sign-magnitude integer bytes."""
    raw = sum(int(b) << (8 * i) for i, b in enumerate(data))
    if sign_bit is None:
        return raw
    sign_mask = 1 << sign_bit
    mag_mask = sign_mask - 1
    return -(raw & mag_mask) if (raw & sign_mask) else (raw & mag_mask)


def build_packet(sid, inst, params=b''):
    """Build a complete protocol v1 instruction packet."""
    sid = int(sid)
    inst = int(inst)
    params = bytes(params)
    if not (0 <= sid <= BROADCAST_ID):
        raise ValueError(f'invalid servo id {sid}')
    if inst == INST_FACTORY_RESET:
        raise SafetyInterlockError('factory reset (0x06) is forbidden on bench')
    if not (0 <= inst <= 255) or len(params) + 2 > 253:
        raise ValueError('instruction or params too long')
    body = bytes([sid, len(params) + 2, inst]) + params
    return HEADER + body + bytes([checksum(body)])


def build_ping(sid):
    """Build PING packet for servo ``sid``."""
    return build_packet(sid, INST_PING)


def build_read(sid, addr, length):
    """Build READ packet for register ``addr`` of ``length`` bytes."""
    params = encode_value(addr, 1) + encode_value(length, 1)
    return build_packet(sid, INST_READ, params)


def build_write(sid, addr, data):
    """Build WRITE packet writing ``data`` bytes at ``addr``."""
    return build_packet(sid, INST_WRITE, encode_value(addr, 1) + bytes(data))


def build_sync_write_pos(items):
    """Build SYNC WRITE of 2-byte goal positions ``[(servo_id, steps), ...]``."""
    params = bytes([ADDR_GOAL_POSITION, 2])
    for sid, steps in items:
        params += bytes([int(sid)]) + encode_value(steps, 2, sign_bit=15)
    return build_packet(BROADCAST_ID, INST_SYNC_WRITE, params)


def parse_status_packet(frame):
    """Parse one status frame ``FF FF id len err params... chk``.

    Returns ``(servo_id, error_byte, params_bytes)`` or raises
    ``PacketFormatError``.
    """
    b = bytes(frame)
    if len(b) < 6 or b[:2] != HEADER:
        raise PacketFormatError('bad header or too short status frame')
    length = b[3]
    expected = length + 4
    if length < 2 or len(b) != expected:
        raise PacketFormatError(
            f'status length mismatch: byte says {length}, total {len(b)}')
    if checksum(b[2:-1]) != b[-1]:
        raise PacketFormatError('status checksum mismatch')
    sid = b[2]
    if sid == BROADCAST_ID:
        raise PacketFormatError('status from broadcast ID 254 is invalid')
    return sid, b[4], b[5:-1]


def read_status_response(serial_port, expected_sid, timeout_s=0.1):
    """Read one matching status frame from pyserial port (or None on timeout)."""
    deadline = time.monotonic() + float(timeout_s)
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = serial_port.read(64)
        if chunk:
            buf.extend(chunk)
        else:
            time.sleep(0.0005)
        while len(buf) >= 4:
            idx = buf.find(HEADER)
            if idx < 0:
                buf.clear()
                break
            if idx:
                del buf[:idx]
            if len(buf) < 4:
                break
            total = buf[3] + 4
            if total < 6 or total > 256:
                del buf[:2]
                continue
            if len(buf) < total:
                break
            frame = bytes(buf[:total])
            del buf[:total]
            try:
                sid, err, params = parse_status_packet(frame)
            except PacketFormatError:
                continue
            if expected_sid is None or sid == int(expected_sid):
                return sid, err, params
    return None


def describe_status_error(error_byte):
    """Return comma-separated alarm names for an STS3215 status error byte."""
    names = [name for bit, name in enumerate(STATUS_BIT_NAMES)
             if int(error_byte) & (1 << bit)]
    return ','.join(names) if names else 'none'


def validate_bench_interlocks(port, present_estop, psu_limit_a):
    """Validate common bench interlocks or raise ``SafetyInterlockError``."""
    if not port or not isinstance(port, str):
        raise SafetyInterlockError('--port is required on bench (non-empty)')
    if present_estop is not True:
        raise SafetyInterlockError(
            'operator presence with physical E-stop not confirmed '
            '(--i-am-present-with-estop)')
    if (psu_limit_a is None or not math.isfinite(float(psu_limit_a))
            or not (0.5 <= float(psu_limit_a) <= 30.0)):
        raise SafetyInterlockError(
            '--psu-current-limit-a must be a finite bench current limit '
            'in [0.5, 30.0] A')


def bounded_position_step(measured, target, max_step):
    """Return one bounded step from measured toward target (never overshoots)."""
    for v in (measured, target, max_step):
        if not math.isfinite(float(v)):
            raise ValueError('non-finite value in bounded_position_step')
    if float(max_step) <= 0.0:
        raise ValueError('max_step must be positive')
    lo = float(measured) - float(max_step)
    hi = float(measured) + float(max_step)
    return min(hi, max(lo, float(target)))


def build_jog_steps(current_steps, delta_steps, max_step_steps):
    """Build monotonic step-by-step target list from measured to bounded goal."""
    if max_step_steps <= 0:
        raise ValueError('max_step_steps must be positive')
    cur = int(current_steps)
    remaining = int(delta_steps)
    out = []
    while remaining != 0:
        step = min(abs(remaining), int(max_step_steps))
        delta = step if remaining > 0 else -step
        cur += delta
        remaining -= delta
        out.append(cur)
    return out


def find_single_responder(ping_fn, candidate_ids):
    """Return the sole responding servo ID; raise on 0 or >=2 responders.

    Protects against issuing an ID change on a chain with duplicate factory
    IDs (which would program two servos to the same new ID simultaneously).
    """
    found = []
    for sid in candidate_ids:
        if ping_fn(int(sid)):
            found.append(int(sid))
    if len(found) != 1:
        raise SafetyInterlockError(
            f're-ID requires exactly 1 responding servo on isolated bus; '
            f'found {found}')
    return found[0]


def _find_status_frame_from_bytes(blob):
    """Self-test helper: extract one valid status packet from ``blob``."""
    for i in range(len(blob) - 5):
        length = blob[i + 3]
        total = length + 4
        if blob[i:i + 2] == HEADER and length >= 2 and i + total <= len(blob):
            frame = blob[i:i + total]
            try:
                parse_status_packet(frame)
                return frame
            except PacketFormatError:
                continue
    return None


def run_self_test():
    """Run pure codec, interlock and planner checks without serial hardware."""
    assert INST_FACTORY_RESET != INST_PING
    try:
        build_packet(1, INST_FACTORY_RESET)
        raise AssertionError('factory reset must never be buildable')
    except SafetyInterlockError:
        pass

    # Golden protocol-v1 packets (checked independently against formula).
    ping1 = build_ping(1)
    assert ping1 == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB]), list(ping1)
    w = build_write(1, ADDR_TORQUE_ENABLE, b'\x01')
    assert w == bytes([0xFF, 0xFF, 0x01, 0x04, 0x03, 0x28, 0x01,
                       checksum(bytes([0x01, 0x04, 0x03, 0x28, 0x01]))])

    # Status round-trip through byte framing + garbage noise prefix.
    params_bytes = encode_value(-1234, 2, sign_bit=15) + bytes([120])
    body = bytes([11, len(params_bytes) + 2, 0]) + params_bytes
    status_frame = HEADER + body + bytes([checksum(body)])
    noisy = b'\x00\xff' + status_frame
    parsed = parse_status_packet(_find_status_frame_from_bytes(noisy))
    assert parsed[0] == 11 and parsed[1] == 0
    assert decode_value(parsed[2][:2], sign_bit=15) == -1234
    assert describe_status_error(0b00000101) == 'input_voltage,overheating'

    # Interlocks must reject missing operator/E-stop and missing PSU limit.
    for ok_call in (
            lambda: validate_bench_interlocks('', True, 5.0),
            lambda: validate_bench_interlocks('/dev/ttyUSB0', False, 5.0),
            lambda: validate_bench_interlocks('/dev/ttyUSB0', True, 0.0),
            lambda: validate_bench_interlocks(
                '/dev/ttyUSB0', True, float('nan'))):
        try:
            ok_call()
            raise AssertionError('interlock should have refused')
        except SafetyInterlockError:
            pass
    validate_bench_interlocks('/dev/serial/by-id/usb-test', True, 5.0)

    # Bounded jog steps: monotonic, per-step bounded, exact endpoint.
    steps = build_jog_steps(2048, -114, 15)
    assert steps[-1] == 2048 - 114
    assert all(abs(a - b) <= 15 for a, b in zip([2048] + steps[:-1], steps))
    assert bounded_position_step(1.0, 2.0, 0.1) == 1.1

    # Single responder guard: 1 passes, 0 and 2 refuse.
    alive = {7}
    assert find_single_responder(lambda s: s in alive, range(1, 20)) == 7
    for bad in ({}, {7, 8}):
        try:
            find_single_responder(lambda s, b=bad: s in b, range(1, 20))
            raise AssertionError('reid responder guard should refuse')
        except SafetyInterlockError:
            pass
    return True


def parse_args(argv=None):
    """Parse CLI arguments."""
    parser = argparse.ArgumentParser(
        description='Manual STS3215 bench HIL smoke tool (interlock-gated).')
    parser.add_argument('--self-test', action='store_true',
                        help='run pure self-test only; no serial access')
    parser.add_argument('--action', choices=('scan', 'reid', 'jog'),
                        default='scan')
    parser.add_argument('--port', default='',
                        help='serial device (prefer /dev/serial/by-id/...)')
    parser.add_argument('--baud', type=int, default=1000000)
    parser.add_argument('--i-am-present-with-estop', action='store_true')
    parser.add_argument('--psu-current-limit-a', type=float, default=0.0)
    parser.add_argument('--confirm-single-servo-connected', action='store_true')
    parser.add_argument('--ids', type=int, nargs='*', default=None)
    parser.add_argument('--scan-min', type=int, default=1)
    parser.add_argument('--scan-max', type=int, default=20)
    parser.add_argument('--new-id', type=int, default=None)
    parser.add_argument('--servo-id', type=int, default=None)
    parser.add_argument('--delta-deg', type=float, default=3.0)
    parser.add_argument('--step-deg', type=float, default=1.0)
    parser.add_argument('--torque-off-on-exit', action='store_true')
    return parser.parse_args(argv)


def _validate_action_args(args):
    """Validate action-specific interlocks before opening any serial port."""
    validate_bench_interlocks(
        args.port, args.i_am_present_with_estop, args.psu_current_limit_a)
    if not (100000 <= int(args.baud) <= 4000000):
        raise SafetyInterlockError('--baud outside sane 100k..4M range')
    if args.action == 'reid':
        if not args.confirm_single_servo_connected:
            raise SafetyInterlockError(
                'reid requires --confirm-single-servo-connected')
        if args.new_id is None or not (1 <= args.new_id <= 253):
            raise SafetyInterlockError('reid requires --new-id in 1..253')
    elif args.action == 'jog':
        if args.servo_id is None or not (0 <= args.servo_id <= 253):
            raise SafetyInterlockError('jog requires --servo-id in 0..253')
        if args.servo_id in WHEEL_SERVO_IDS:
            raise SafetyInterlockError(
                f'servo ID {args.servo_id} is a velocity-mode wheel ID; '
                'refusing position jog on wheels')
        if (not math.isfinite(args.delta_deg)
                or abs(args.delta_deg) > MAX_JOG_DELTA_DEG):
            raise SafetyInterlockError(
                f'jog |delta_deg| exceeds {MAX_JOG_DELTA_DEG} deg hard cap')
        if (not math.isfinite(args.step_deg) or args.step_deg <= 0.0
                or args.step_deg > MAX_JOG_STEP_DEG):
            raise SafetyInterlockError(
                f'jog step_deg must be in (0, {MAX_JOG_STEP_DEG}] deg')


def _import_serial():
    """Import pyserial lazily (never needed for self-test or refusals)."""
    try:
        import serial
        return serial
    except ImportError as exc:
        print(f'pyserial unavailable: {exc}', file=sys.stderr)
        return None


def _ping_once(port, sid):
    """Send PING and return True iff a valid status reply arrives."""
    port.reset_input_buffer()
    port.write(build_ping(sid))
    port.flush()
    resp = read_status_response(port, sid, timeout_s=0.08)
    return resp is not None


def _read_reg(port, sid, addr, length, sign_bit=None):
    """Read register and return decoded raw int (raises on timeout)."""
    port.reset_input_buffer()
    port.write(build_read(sid, addr, length))
    port.flush()
    resp = read_status_response(port, sid, timeout_s=0.1)
    if resp is None:
        raise RuntimeError(f'servo {sid} read timeout at addr {addr}')
    _rsid, err, params = resp
    if err:
        raise RuntimeError(
            f'servo {sid} status alarm {describe_status_error(err)}')
    if len(params) < length:
        raise RuntimeError(f'servo {sid} short read at addr {addr}')
    return decode_value(params[:length], sign_bit=sign_bit)


def _write_reg(port, sid, addr, data):
    """Write register bytes and raise on servo alarm status if returned."""
    port.reset_input_buffer()
    port.write(build_write(sid, addr, data))
    port.flush()
    resp = read_status_response(port, sid, timeout_s=0.05)
    if resp is not None and resp[1]:
        raise RuntimeError(
            f'servo {sid} alarm after write: {describe_status_error(resp[1])}')


def _action_scan(port, args):
    """Read-only scan: IDs, model, mode, position, voltage, temperature, alarms."""
    candidates = args.ids if args.ids else range(args.scan_min, args.scan_max + 1)
    found = 0
    for sid in candidates:
        if not _ping_once(port, sid):
            continue
        found += 1
        model = _read_reg(port, sid, ADDR_MODEL_NUMBER, 2)
        mode = _read_reg(port, sid, ADDR_OPERATING_MODE, 1)
        pos = _read_reg(
            port, sid, ADDR_PRESENT_POSITION, 2, sign_bit=15)
        volt = _read_reg(port, sid, ADDR_PRESENT_VOLTAGE, 1) * 0.1
        temp = _read_reg(port, sid, ADDR_PRESENT_TEMPERATURE, 1)
        print(f'ID {sid:3d}: model={model} mode={mode} pos_steps={pos} '
              f'volt={volt:.1f}V temp={temp}C')
    print(f'scan complete: {found} servo(s) responded')
    return 0


def _action_reid(port, args):
    """Re-ID a single servo on an isolated bus after wire-verifying count==1."""
    # Scan broad ID range first so an unexpected ID is still detected.
    candidate_ids = sorted(set(range(0, 40)) | {args.new_id})
    old_id = find_single_responder(
        lambda s: _ping_once(port, s), candidate_ids)
    if old_id == args.new_id:
        print(f'servo already has ID {old_id}; nothing to do')
        return 0
    # Drop torque before changing EEPROM ID (never factory reset).
    _write_reg(port, old_id, ADDR_TORQUE_ENABLE, b'\x00')
    time.sleep(0.05)
    _write_reg(port, old_id, ADDR_ID, bytes([int(args.new_id)]))
    time.sleep(0.1)
    if not _ping_once(port, int(args.new_id)):
        raise RuntimeError(f're-ID ping failed on new ID {args.new_id}')
    if _ping_once(port, old_id):
        raise RuntimeError(f'old ID {old_id} still responds after re-ID!')
    print(f're-ID confirmed: {old_id} -> {args.new_id}')
    return 0


def _action_jog(port, args):
    """Tiny bounded position jog on one verified mode-0 servo, then hold."""
    sid = int(args.servo_id)
    mode = _read_reg(port, sid, ADDR_OPERATING_MODE, 1)
    if mode != 0:
        raise RuntimeError(
            f'servo {sid} operating mode is {mode}, not position mode 0; '
            'refusing position jog')
    pos0 = _read_reg(port, sid, ADDR_PRESENT_POSITION, 2, sign_bit=15)
    steps_per_deg = RESOLUTION_STEPS / 360.0
    total_steps = int(round(args.delta_deg * steps_per_deg))
    max_step_steps = max(1, int(round(args.step_deg * steps_per_deg)))
    sequence = build_jog_steps(pos0, total_steps, max_step_steps)
    print(f'jog servo {sid}: measured start {pos0} steps, {len(sequence)} '
          f'steps of <= {max_step_steps} steps')

    _write_reg(port, sid, ADDR_TORQUE_ENABLE, b'\x01')
    try:
        for target in sequence:
            _write_reg(port, sid, ADDR_GOAL_POSITION,
                       encode_value(target, 2, sign_bit=15))
            time.sleep(0.08)
            meas = _read_reg(port, sid, ADDR_PRESENT_POSITION, 2, sign_bit=15)
            if abs(meas - target) > 350:
                raise RuntimeError(
                    f'tracking error {meas - target} steps > 350 on servo '
                    f'{sid}; stopping jog immediately')
        # Return smoothly to original measured position so servo stays where
        # it started (bounded steps back, still tiny).
        pos_now = _read_reg(port, sid, ADDR_PRESENT_POSITION, 2, sign_bit=15)
        for target in build_jog_steps(pos_now, pos0 - pos_now, max_step_steps):
            _write_reg(port, sid, ADDR_GOAL_POSITION,
                       encode_value(target, 2, sign_bit=15))
            time.sleep(0.08)
        print('jog completed and returned to start measured position')
        return 0
    finally:
        try:
            if args.torque_off_on_exit:
                _write_reg(port, sid, ADDR_TORQUE_ENABLE, b'\x00')
            else:
                hold = _read_reg(
                    port, sid, ADDR_PRESENT_POSITION, 2, sign_bit=15)
                _write_reg(port, sid, ADDR_GOAL_POSITION,
                           encode_value(hold, 2, sign_bit=15))
        except Exception as exc:  # noqa: BLE001 - best-effort safe stop log
            print(f'WARNING: exit safe-hold write failed: {exc}', file=sys.stderr)


def main(argv=None):
    """Entry point: ``0`` success, ``2`` interlock refusal, ``1`` bench fault."""
    args = parse_args(argv)
    if args.self_test:
        run_self_test()
        print('HIL SELF-TEST OK')
        return 0
    try:
        _validate_action_args(args)
    except SafetyInterlockError as exc:
        print(f'SAFETY INTERLOCK REFUSAL: {exc}', file=sys.stderr)
        return 2

    serial_mod = _import_serial()
    if serial_mod is None:
        return 3
    port = serial_mod.Serial(
        port=args.port, baudrate=args.baud, timeout=0.0, write_timeout=0.2)
    try:
        if args.action == 'scan':
            return _action_scan(port, args)
        if args.action == 'reid':
            return _action_reid(port, args)
        return _action_jog(port, args)
    except SafetyInterlockError as exc:
        print(f'SAFETY INTERLOCK REFUSAL: {exc}', file=sys.stderr)
        return 2
    except Exception as exc:  # noqa: BLE001 - operator-facing CLI summary
        print(f'BENCH ACTION FAILED: {exc}', file=sys.stderr)
        return 1
    finally:
        port.close()


if __name__ == '__main__':
    sys.exit(main())
