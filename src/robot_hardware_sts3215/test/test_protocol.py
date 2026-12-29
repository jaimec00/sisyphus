# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for STS3215 protocol codec against known reference vectors.

Golden byte arrays come from ``rustypot``'s ``dynamixel_protocol/v1.rs`` unit
tests and its ``sts3215.rs`` control-table/conversion tests (independent
implementation reference, cited in ``protocol.py`` docstrings).
"""

import math

import pytest

from robot_hardware_sts3215.protocol import (
    build_packet,
    build_ping,
    build_read,
    build_reset_turn_count,
    build_sync_read,
    build_sync_write,
    build_write,
    checksum,
    decode_value,
    encode_value,
    get_register,
    INST_FACTORY_RESET,
    INST_REBOOT,
    INST_RESET_TURN_COUNT,
    OperatingMode,
    PacketChecksumError,
    PacketFormatError,
    PacketIdError,
    parse_status_packet,
    rad_s_to_velocity_steps,
    RESOLUTION_STEPS,
    StatusStreamParser,
    velocity_steps_to_rad_s,
)


def test_golden_ping_packets_match_reference_bytes():
    assert list(build_ping(1)) == [0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB]
    assert list(build_ping(2)) == [0xFF, 0xFF, 0x02, 0x02, 0x01, 0xFA]
    # v1.rs golden row [0xFF, 0xFF, 0x02, 0x02, 0x08, 0xF3] is REBOOT (0x08) on ID 2.
    assert list(build_packet(2, INST_REBOOT)) == [0xFF, 0xFF, 0x02, 0x02, 0x08, 0xF3]


def test_golden_reset_turn_count_uses_0x0a_not_factory_reset():
    assert INST_RESET_TURN_COUNT == 0x0A
    assert INST_FACTORY_RESET == 0x06
    assert INST_RESET_TURN_COUNT != INST_FACTORY_RESET
    assert list(build_reset_turn_count(1)) == [0xFF, 0xFF, 0x01, 0x02, 0x0A, 0xF2]
    assert list(build_reset_turn_count(2)) == [0xFF, 0xFF, 0x02, 0x02, 0x0A, 0xF1]


def test_golden_read_and_write_packets_match_reference_bytes():
    assert list(build_read(1, 0x2B, 1)) == [
        0xFF, 0xFF, 0x01, 0x04, 0x02, 0x2B, 0x01, 0xCC]
    assert list(build_write(0xFE, 0x03, b'\x01')) == [
        0xFF, 0xFF, 0xFE, 0x04, 0x03, 0x03, 0x01, 0xF6]
    assert list(build_write(10, 24, b'\x01')) == [255, 255, 10, 4, 3, 24, 1, 213]


def test_golden_sync_read_packet_matches_reference_bytes():
    got = build_sync_read([0x0B, 0x0C], 0x1E, 2)
    assert list(got) == [
        0xFF, 0xFF, 0xFE, 0x6, 0x82, 0x1E, 0x2, 0xB, 0xC, 0x42]


def test_golden_sync_write_packet_matches_reference_bytes():
    got = build_sync_write(0x1E, 2, [(0x0B, b'\x00\x00'), (0x0C, b'\x0A\x14')])
    assert list(got) == [
        0xFF, 0xFF, 0xFE, 0xA, 0x83, 0x1E, 0x2,
        0xB, 0x0, 0x0, 0xC, 0xA, 0x14, 0x1F]


def test_sync_write_preserves_item_order_and_rejects_bad_items():
    pkt_a = build_sync_write(10, 1, [(5, b'\x01'), (3, b'\x02')])
    assert pkt_a[7] == 5 and pkt_a[9] == 3
    with pytest.raises(ValueError):
        build_sync_write(10, 1, [(5, b'\x01'), (5, b'\x02')])
    with pytest.raises(ValueError):
        build_sync_write(10, 1, [(254, b'\x01')])
    with pytest.raises(ValueError):
        build_sync_write(10, 2, [(5, b'\x01')])
    with pytest.raises(ValueError):
        build_sync_read([], 10, 2)


def test_packet_builders_reject_overflow_and_bad_arguments():
    with pytest.raises(ValueError):
        build_ping(254)
    with pytest.raises(ValueError):
        build_write(1, 40, b'')
    with pytest.raises(ValueError):
        encode_value(300, 1)
    with pytest.raises(ValueError):
        encode_value(32768, 2, sign_bit=15)
    with pytest.raises(ValueError):
        encode_value(-32768, 2, sign_bit=15)
    with pytest.raises(ValueError):
        encode_value(3.5, 2)
    with pytest.raises(ValueError):
        build_packet(1, 1, bytes(252))


def test_sign_magnitude_roundtrip_and_minus_zero_decodes_as_zero():
    for value in (-2047, -1234, -1, 0, 1, 1234, 2047):
        raw = encode_value(value, 2, sign_bit=11)
        assert decode_value(raw, sign_bit=11) == value
    assert decode_value(b'\x00\x80', sign_bit=15) == 0
    assert decode_value(b'\x01\x80', sign_bit=15) == -1
    assert encode_value(0, 2, sign_bit=15) == b'\x00\x00'
    assert decode_value(encode_value(-500, 2, sign_bit=10), sign_bit=10) == -500


def test_velocity_rad_s_conversions_and_minus_zero_reference_vector():
    assert velocity_steps_to_rad_s(0.0) == 0.0
    zero_raw = b'\x00\x80'
    rad_s = velocity_steps_to_rad_s(decode_value(zero_raw, sign_bit=15))
    assert rad_s == 0.0 and math.copysign(1.0, rad_s) == 1.0
    neg_one = velocity_steps_to_rad_s(decode_value(b'\x01\x80', sign_bit=15))
    assert math.isclose(neg_one, -2.0 * math.pi / 4095.0, abs_tol=1e-15)
    for steps in (-2000, -17, 0, 42, 1500):
        back = rad_s_to_velocity_steps(velocity_steps_to_rad_s(steps))
        assert back == steps


def test_register_table_addresses_sizes_and_aliases():
    assert RESOLUTION_STEPS == 4096
    assert get_register('present_position').address == 56
    assert get_register('present_position').sign_bit == 15
    assert get_register('goal_position').address == 42
    assert get_register('goal_speed').address == 46
    assert get_register('present_load').sign_bit == 10
    assert get_register('homing_offset').sign_bit == 11
    assert get_register('operating_mode').address == 33
    assert get_register('torque_enable').address == 40
    assert get_register('present_voltage').address == 62
    assert get_register('present_temperature').address == 63
    assert get_register('present_current').address == 69
    assert get_register('Goal_Position') == get_register('goal_position')
    assert get_register('Mode') == get_register('operating_mode')
    assert get_register('present_velocity') == get_register('present_speed')
    with pytest.raises(KeyError):
        get_register('does_not_exist')
    assert [int(m) for m in OperatingMode] == [0, 1, 2, 3]


def test_parse_status_golden_packets_and_alarm_bits():
    p0 = parse_status_packet(bytes([0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC]))
    assert p0.servo_id == 1 and p0.error_byte == 0 and p0.params == b''
    assert p0.errors == ()

    p1 = parse_status_packet(bytes([0xFF, 0xFF, 0x01, 0x03, 0x00, 0x20, 0xDB]))
    assert p1.params == b'\x20' and p1.errors == ()

    p2 = parse_status_packet(bytes([0xFF, 0xFF, 0x01, 0x02, 0x24, 0xD8]))
    assert p2.error_byte == 0x24
    assert p2.errors == ('overheating', 'overload')


def test_parse_status_rejects_bad_crc_id_and_lengths():
    good = bytes([0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC])
    bad_crc = bytearray(good)
    bad_crc[-1] ^= 0xFF
    with pytest.raises(PacketChecksumError):
        parse_status_packet(bytes(bad_crc))
    with pytest.raises(PacketIdError):
        parse_status_packet(good, expected_id=2)
    with pytest.raises(PacketIdError):
        parse_status_packet(bytes([0xFF, 0xFF, 0xFE, 0x02, 0x00,
                                   checksum(bytes([0xFE, 0x02, 0x00]))]))
    with pytest.raises(PacketFormatError):
        parse_status_packet(bytes([0xFF, 0xFF, 0x01, 0x04, 0x00, 0xFB]))
    with pytest.raises(PacketFormatError):
        parse_status_packet(b'\xff\xff\x01\x02')
    with pytest.raises(PacketFormatError):
        parse_status_packet(b'\x00\x00\x01\x02\x00\xfc')


def test_stream_parser_reassembles_single_byte_chunks_and_split_header():
    raw1 = bytes([0xFF, 0xFF, 0x01, 0x03, 0x00, 0x20, 0xDB])
    raw2_body = bytes([0x05, 0x04, 0x00, 0x34, 0x12])
    raw2 = b'\xff\xff' + raw2_body + bytes([checksum(raw2_body)])
    sp = StatusStreamParser()
    got = []
    for b in (raw1 + raw2):
        got.extend(sp.feed(bytes([b])))
    assert [p.servo_id for p in got] == [1, 5]
    assert got[0].params == b'\x20' and got[1].params == b'\x34\x12'

    sp2 = StatusStreamParser()
    assert sp2.feed(raw1[:-1]) == []
    assert [p.servo_id for p in sp2.feed(raw1[-1:])] == [1]
    # Split FF header across feeds
    sp3 = StatusStreamParser()
    assert sp3.feed(raw1[:1]) == []
    assert [p.servo_id for p in sp3.feed(raw1[1:])] == [1]


def test_stream_parser_recovers_from_noise_bad_crc_and_triple_ff():
    raw1 = bytes([0xFF, 0xFF, 0x02, 0x03, 0x00, 0x2A, 0xB0])
    raw2 = bytes([0xFF, 0xFF, 0x09, 0x03, 0x00, 0x7F, 0x72])
    # Recompute valid checksums for our chosen payloads
    raw1 = raw1[:-1] + bytes([checksum(raw1[2:-1])])
    raw2 = raw2[:-1] + bytes([checksum(raw2[2:-1])])
    corrupt = bytearray(raw2)
    corrupt[-1] ^= 0x01
    stream = b'\x13\x37\xff\xff\x00' + bytes(corrupt) + raw1 + b'\xff' + raw2
    sp = StatusStreamParser()
    got = []
    for i in range(0, len(stream), 3):
        got.extend(sp.feed(stream[i:i + 3]))
    assert [p.servo_id for p in got] == [2, 9]
    assert got[0].params == b'\x2a' and got[1].params == b'\x7f'
