# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for ``semantic_nav`` pre-flight localization cross-check (#195)."""

import math
from types import SimpleNamespace

import pytest
from robot_nav.semantic_nav import SemanticNavNode
from robot_safety.localization_guard import LocalizationDivergenceGuard
from robot_skills import Pose


def _odom_msg(x, y, yaw=0.0):
    return SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=x, y=y, z=0.0),
        orientation=SimpleNamespace(
            x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)))))


def _tf_buf(x, y, yaw=0.0, raises=False):
    def lookup_transform(target, source, stamp):
        assert target == 'map' and source == 'base_link'
        if raises:
            raise RuntimeError('lookup timeout')
        return SimpleNamespace(transform=SimpleNamespace(
            translation=SimpleNamespace(x=x, y=y, z=0.0),
            rotation=SimpleNamespace(
                x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))))

    return SimpleNamespace(lookup_transform=lookup_transform)


def _clock():
    t = {'now': 10.0}

    def get_clock():
        return SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=int(t['now'] * 1e9)))

    get_clock.advance = lambda dt: t.__setitem__('now', t['now'] + dt)
    return get_clock


def test_reference_odom_callback_caches_xy_and_yaw():
    node = SimpleNamespace(_reference_odom_pose=None)
    SemanticNavNode._on_reference_odom(node, _odom_msg(1.5, -2.0, math.pi / 2))
    x, y, yaw = node._reference_odom_pose
    assert x == pytest.approx(1.5) and y == pytest.approx(-2.0)
    assert yaw == pytest.approx(math.pi / 2)


def test_preflight_without_guard_allows_and_needs_no_odom_or_tf():
    node = SimpleNamespace()
    assert SemanticNavNode._preflight_localization(node) == (True, '')


def test_preflight_without_reference_odom_fails_closed():
    node = SimpleNamespace(
        _localization_guard=LocalizationDivergenceGuard(),
        _reference_odom_pose=None, _tf_buffer=_tf_buf(0, 0))
    ok, reason = SemanticNavNode._preflight_localization(node)
    assert ok is False and 'no reference wheel-odom' in reason


def test_preflight_tf_exception_fails_closed():
    node = SimpleNamespace(
        _localization_guard=LocalizationDivergenceGuard(),
        _reference_odom_pose=(0.0, 0.0, 0.0),
        _tf_buffer=_tf_buf(0, 0, raises=True),
        _primary_frame='map', _base_frame='base_link')
    ok, reason = SemanticNavNode._preflight_localization(node)
    assert ok is False and 'TF map->base_link' in reason and 'lookup timeout' in reason


def test_preflight_agree_allow_divergence_refuse_and_latch_until_reset():
    guard = LocalizationDivergenceGuard(min_dwell_s=0.0, min_samples=2)
    clk = _clock()
    node = SimpleNamespace(
        _localization_guard=guard, _reference_odom_pose=(0.0, 0.0, 0.0),
        _tf_buffer=_tf_buf(0.01, 0.0, 0.01), _primary_frame='map',
        _base_frame='base_link', get_clock=clk)

    ok1, r1 = SemanticNavNode._preflight_localization(node)
    assert ok1 is True and r1 == ''

    node._tf_buffer = _tf_buf(0.5, 0.0, 0.0)
    ok2, r2 = SemanticNavNode._preflight_localization(node)
    assert ok2 is False and 'xy diverged' in r2
    clk.advance(0.05)
    ok3, r3 = SemanticNavNode._preflight_localization(node)
    assert ok3 is False and 'latched divergence' in r3 and guard.tripped is True

    # Clean sample after latch still refuses until explicit reset_after_inspection.
    node._tf_buffer = _tf_buf(0.0, 0.0, 0.0)
    clk.advance(0.05)
    ok4, r4 = SemanticNavNode._preflight_localization(node)
    assert ok4 is False and 'explicit reset' in r4
    guard.reset_after_inspection()
    ok5, _ = SemanticNavNode._preflight_localization(node)
    assert ok5 is True


def test_preflight_nonfinite_reference_or_primary_fails_closed():
    clk = _clock()
    node = SimpleNamespace(
        _localization_guard=LocalizationDivergenceGuard(),
        _reference_odom_pose=(float('nan'), 0.0, 0.0),
        _tf_buffer=_tf_buf(0.0, 0.0), _primary_frame='map',
        _base_frame='base_link', get_clock=clk)
    ok, reason = SemanticNavNode._preflight_localization(node)
    assert ok is False and 'non-finite' in reason

    # Non-finite TF yaw from NaN quaternion also fails closed via guard.
    node._reference_odom_pose = (0.0, 0.0, 0.0)
    bad_tf = SimpleNamespace(lookup_transform=lambda a, b, s: SimpleNamespace(
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            rotation=SimpleNamespace(x=0.0, y=0.0, z=float('nan'), w=1.0))))
    node._tf_buffer = bad_tf
    ok2, reason2 = SemanticNavNode._preflight_localization(node)
    assert ok2 is False and 'non-finite' in reason2


def _inner_node(loc_guard, ref_pose, tf_buf):
    drove = []
    recorded = []
    handle_calls = []
    handle = SimpleNamespace(
        request=SimpleNamespace(location='kitchen'),
        abort=lambda: handle_calls.append('abort'),
        succeed=lambda: handle_calls.append('succeed'))
    result = SimpleNamespace(success=None, error='')
    node = SimpleNamespace(
        _localization_guard=loc_guard,
        _reference_odom_pose=ref_pose,
        _tf_buffer=tf_buf,
        _primary_frame='map', _base_frame='base_link',
        get_clock=_clock(),
        get_parameter=lambda name: SimpleNamespace(
            get_parameter_value=lambda: SimpleNamespace(double_value=1.0)),
        _read_world=lambda timeout: SimpleNamespace(
            locations={'kitchen': Pose()}),
        _drive_to=lambda pose, timeout: drove.append(pose) or (True, 4),
        _record_arrival=lambda location, timeout: recorded.append(location) or '',
    )
    return node, handle, result, drove, recorded, handle_calls


def test_execute_inner_blocks_drive_and_world_write_on_divergence():
    node, handle, result, drove, recorded, hc = _inner_node(
        LocalizationDivergenceGuard(), (0.0, 0.0, 0.0), _tf_buf(0.6, 0.0, 0.0))
    out = SemanticNavNode._execute_inner(node, handle, result)
    assert out.success is False
    assert 'localization cross-check refused motion' in out.error
    assert hc == ['abort'] and drove == [] and recorded == []


def test_execute_inner_drives_and_records_when_crosscheck_passes_or_off():
    node, handle, result, drove, recorded, hc = _inner_node(
        LocalizationDivergenceGuard(), (0.0, 0.0, 0.0), _tf_buf(0.01, 0.0, 0.0))
    out = SemanticNavNode._execute_inner(node, handle, result)
    assert out.success is True and out.error == ''
    assert len(drove) == 1 and recorded == ['kitchen'] and hc == ['succeed']

    # Guard None (feature disabled default): identical legacy path.
    node2, h2, r2, drove2, rec2, hc2 = _inner_node(
        None, None, _tf_buf(99.0, 99.0, 1.0))
    out2 = SemanticNavNode._execute_inner(node2, h2, r2)
    assert out2.success is True and len(drove2) == 1 and rec2 == ['kitchen']
