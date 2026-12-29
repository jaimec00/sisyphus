# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for pre-flight localization divergence guard (#195 safety)."""

import math

import pytest

from robot_safety.localization_guard import LocalizationDivergenceGuard


def test_matching_independent_sources_allow_motion():
    g = LocalizationDivergenceGuard()
    d = g.check_pair(
        primary_xy_yaw=(1.0, 2.0, 0.3), reference_xy_yaw=(1.02, 2.01, 0.34),
        stamp_s=0.0, primary_source='wheel_odom', reference_source='amcl')
    assert d.allowed is True and d.diverged is False
    assert math.isclose(d.xy_error_m, math.hypot(0.02, 0.01), abs_tol=1e-9)
    assert math.isclose(d.yaw_error_rad, 0.04, abs_tol=1e-9)


def test_self_comparison_refused_as_tautological():
    g = LocalizationDivergenceGuard()
    for src2 in ('odom', 'Odom '):
        d = g.check_pair(
            primary_xy_yaw=(0.0, 0.0, 0.0), reference_xy_yaw=(0.0, 0.0, 0.0),
            stamp_s=0.0, primary_source='odom', reference_source=src2)
        assert d.allowed is False and d.diverged is True
        assert 'independent' in d.reason


def test_transient_xy_divergence_refuses_now_recovers_clean_later():
    g = LocalizationDivergenceGuard(max_xy_divergence_m=0.15,
                                    min_dwell_s=0.5, min_samples=3)
    bad = g.check_pair(
        primary_xy_yaw=(0.0, 0.0, 0.0), reference_xy_yaw=(0.25, 0.0, 0.0),
        stamp_s=0.0, primary_source='odom', reference_source='amcl')
    assert bad.allowed is False and bad.diverged is True
    assert g.tripped is False  # single transient spike not yet latched
    clean = g.check_pair(
        primary_xy_yaw=(0.0, 0.0, 0.0), reference_xy_yaw=(0.01, 0.0, 0.0),
        stamp_s=0.05, primary_source='odom', reference_source='amcl')
    assert clean.allowed is True


def test_sustained_divergence_latches_and_blocks_clean_until_reset():
    g = LocalizationDivergenceGuard(max_xy_divergence_m=0.15,
                                    min_dwell_s=0.3, min_samples=3)
    for t in (0.0, 0.2, 0.35):
        d = g.check_pair(
            primary_xy_yaw=(0.0, 0.0, 0.0), reference_xy_yaw=(0.3, 0.0, 0.0),
            stamp_s=t, primary_source='odom', reference_source='amcl')
        assert d.allowed is False
    assert g.tripped is True

    clean = g.check_pair(
        primary_xy_yaw=(0.0, 0.0, 0.0), reference_xy_yaw=(0.0, 0.0, 0.0),
        stamp_s=1.0, primary_source='odom', reference_source='amcl')
    assert clean.allowed is False and 'reset' in clean.reason

    g.reset_after_inspection()
    after = g.check_pair(
        primary_xy_yaw=(0.0, 0.0, 0.0), reference_xy_yaw=(0.0, 0.0, 0.0),
        stamp_s=1.1, primary_source='odom', reference_source='amcl')
    assert after.allowed is True and g.tripped is False


def test_yaw_wrap_around_does_not_false_alarm():
    g = LocalizationDivergenceGuard(max_yaw_divergence_rad=math.radians(20.0))
    d = g.check_pair(
        primary_xy_yaw=(0.0, 0.0, 3.12), reference_xy_yaw=(0.0, 0.0, -3.12),
        stamp_s=0.0, primary_source='odom', reference_source='amcl')
    assert d.allowed is True
    assert math.isclose(d.yaw_error_rad, 2.0 * math.pi - 6.24, abs_tol=1e-9)


def test_yaw_divergence_above_threshold_refuses():
    g = LocalizationDivergenceGuard()
    d = g.check_pair(
        primary_xy_yaw=(0.0, 0.0, 0.0), reference_xy_yaw=(0.0, 0.0, 0.8),
        stamp_s=0.0, primary_source='odom', reference_source='amcl')
    assert d.allowed is False and math.isclose(d.yaw_error_rad, 0.8, abs_tol=1e-9)


def test_nonfinite_pose_or_stamp_fails_closed():
    g = LocalizationDivergenceGuard()
    for p0 in ((float('nan'), 0.0, 0.0), (0.0, float('inf'), 0.0)):
        d = g.check_pair(primary_xy_yaw=p0, reference_xy_yaw=(0.0, 0.0, 0.0),
                         stamp_s=0.0, primary_source='odom', reference_source='amcl')
        assert d.allowed is False
    with_stamp = g.check_pair(primary_xy_yaw=(0.0, 0.0, 0.0),
                              reference_xy_yaw=(0.0, 0.0, 0.0),
                              stamp_s=float('nan'), primary_source='odom',
                              reference_source='amcl')
    assert with_stamp.allowed is False


def test_latch_requires_both_min_samples_and_dwell():
    g = LocalizationDivergenceGuard(min_dwell_s=0.1, min_samples=5)
    # Only 3 samples despite long dwell -> not latched yet (still refused now).
    for t in (0.0, 0.5, 1.0):
        g.check_pair(primary_xy_yaw=(0.0, 0.0, 0.0),
                     reference_xy_yaw=(0.5, 0.0, 0.0),
                     stamp_s=t, primary_source='odom', reference_source='amcl')
    assert g.tripped is False
    # Clean check resets breach streak.
    g.check_pair(primary_xy_yaw=(0.0, 0.0, 0.0), reference_xy_yaw=(0.0, 0.0, 0.0),
                 stamp_s=1.2, primary_source='odom', reference_source='amcl')
    for i, t in enumerate((2.0, 2.01, 2.02, 2.03, 2.2)):
        g.check_pair(primary_xy_yaw=(0.0, 0.0, 0.0),
                     reference_xy_yaw=(0.5, 0.0, 0.0),
                     stamp_s=t, primary_source='odom', reference_source='amcl')
        if i < 4:
            assert g.tripped is False
    assert g.tripped is True


def test_invalid_configuration_rejected():
    with pytest.raises(ValueError):
        LocalizationDivergenceGuard(max_xy_divergence_m=0.0)
    with pytest.raises(ValueError):
        LocalizationDivergenceGuard(min_samples=0)
    with pytest.raises(ValueError):
        LocalizationDivergenceGuard(max_odom_speed_mps=-1.0)


def test_odom_step_normal_motion_allowed():
    g = LocalizationDivergenceGuard()
    d = g.check_odom_step(prev_xy_yaw=(0.0, 0.0, 0.0), cur_xy_yaw=(0.05, 0.0, 0.1),
                          dt_s=0.1)
    assert d.allowed is True


def test_odom_step_encoder_teleport_speed_refused():
    g = LocalizationDivergenceGuard(max_odom_speed_mps=1.5)
    d = g.check_odom_step(prev_xy_yaw=(0.0, 0.0, 0.0), cur_xy_yaw=(0.4, 0.0, 0.0),
                          dt_s=0.02)
    assert d.allowed is False and 'speed' in d.reason


def test_odom_step_yaw_rate_and_nonpositive_dt_refused():
    g = LocalizationDivergenceGuard()
    dyaw = g.check_odom_step(prev_xy_yaw=(0.0, 0.0, 0.0), cur_xy_yaw=(0.0, 0.0, 0.8),
                             dt_s=0.1)
    assert dyaw.allowed is False and 'yaw rate' in dyaw.reason
    for bad_dt in (0.0, -0.05, float('nan')):
        assert g.check_odom_step(prev_xy_yaw=(0.0, 0.0, 0.0),
                                 cur_xy_yaw=(0.0, 0.0, 0.0), dt_s=bad_dt).allowed is False
