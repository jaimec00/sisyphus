// Copyright (c) 2026 Jaime C.
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef ROBOT_STS3215_HARDWARE__COLUMN_SAFETY_HPP_
#define ROBOT_STS3215_HARDWARE__COLUMN_SAFETY_HPP_

#include <cmath>
#include <cstdint>
#include <string>

#include "robot_sts3215_hardware/sts_protocol.hpp"
#include "robot_sts3215_hardware/sts3215_safety.hpp"

namespace robot_sts3215_hardware
{

/// Homing states (stable integer codes exported over C ABI for tests).
enum HomingState
{
  kHomingIdle = 0,
  kHomingSeekFast = 1,
  kHomingBackoff = 2,
  kHomingSeekSlow = 3,
  kHomingHomed = 4,
  kHomingFault = 5
};

inline int positive_mod(int value, int resolution)
{
  const int r = value % resolution;
  return r < 0 ? r + resolution : r;
}

/// Shortest circular delta across one encoder wrap point (0..resolution-1).
///
/// Exact C++ parity with Python `unwrap_single_turn_delta` in
/// `robot_hardware_sts3215.mapping`: half-revolution ambiguity maps to
/// negative direction, and `wrapped` is true iff the final signed delta
/// differs from the raw `b - a` difference. Returns false on invalid inputs.
inline bool unwrap_single_turn_delta(
  int prev_raw, int curr_raw, int resolution,
  int & delta_out, bool & wrapped_out)
{
  if (resolution <= 0)
  {
    return false;
  }
  const int a = positive_mod(prev_raw, resolution);
  const int b = positive_mod(curr_raw, resolution);
  const int diff = b - a;
  int delta = positive_mod(diff, resolution);
  if (delta >= resolution / 2 && delta != 0)
  {
    delta -= resolution;
  }
  delta_out = delta;
  wrapped_out = (delta != diff);
  return true;
}

/// Accumulate unwrapped motor steps from single-turn position readings.
///
/// Exact C++ counterpart of Python `MultiTurnTracker`: survives `0x0A` turn
/// count resets / power-cycle whole-turn jumps via `reanchor()` without
/// integrating a discontinuity into `position_steps`.
class MultiTurnTracker
{
public:
  MultiTurnTracker(int resolution, double direction)
  : resolution_(resolution), direction_(direction),
    initialized_(false), prev_raw_(0), total_steps_(0)
  {}

  bool valid() const
  {
    return resolution_ > 0 && std::isfinite(direction_) && direction_ != 0.0;
  }

  std::int64_t position_steps() const
  {
    return total_steps_;
  }

  bool update(int raw_position, std::int64_t & total_out)
  {
    if (!valid())
    {
      return false;
    }
    const int raw = positive_mod(raw_position, resolution_);
    if (!initialized_)
    {
      prev_raw_ = raw;
      initialized_ = true;
      total_out = total_steps_;
      return true;
    }
    int delta = 0;
    bool wrapped = false;
    if (!unwrap_single_turn_delta(prev_raw_, raw, resolution_, delta, wrapped))
    {
      return false;
    }
    total_steps_ += static_cast<std::int64_t>(
      std::llround(direction_ * static_cast<double>(delta)));
    prev_raw_ = raw;
    total_out = total_steps_;
    return true;
  }

  bool reanchor(int raw_position)
  {
    if (!valid())
    {
      return false;
    }
    prev_raw_ = positive_mod(raw_position, resolution_);
    initialized_ = true;
    return true;
  }

private:
  int resolution_;
  double direction_;
  bool initialized_;
  int prev_raw_;
  std::int64_t total_steps_;
};

/// Clamp a position command so limit-switch inputs block motion INTO an endstop.
///
/// Joint travel convention: increasing position moves AWAY from the lower
/// endstop switch and TOWARD the upper endstop switch. Commands first clamp to
/// [soft_lo, soft_hi]; then:
/// - `lower_sw` active: `out <= measured` (retreat upward still allowed);
/// - `upper_sw` active: `out >= measured` (retreat downward still allowed);
/// - both switches active (wiring fault): hold measured position.
/// Non-finite inputs or `soft_lo >= soft_hi` return false and leave `out` alone.
inline bool endstop_clamp_position_m(
  double requested_m, double measured_m,
  bool lower_sw, bool upper_sw,
  double soft_lo, double soft_hi, double & out_m)
{
  if (!std::isfinite(requested_m) || !std::isfinite(measured_m) ||
    !std::isfinite(soft_lo) || !std::isfinite(soft_hi) ||
    !(soft_lo < soft_hi))
  {
    return false;
  }
  double v = clamp_value(requested_m, soft_lo, soft_hi);
  const double m = clamp_value(measured_m, soft_lo, soft_hi);
  if (lower_sw && upper_sw)
  {
    v = m;
  }
  else if (lower_sw && v > m)
  {
    v = m;
  }
  else if (upper_sw && v < m)
  {
    v = m;
  }
  out_m = v;
  return true;
}

/// Clamp a velocity command (m/s) so limit switches block motion INTO an endstop.
inline bool endstop_clamp_velocity_mps(
  double requested_mps, bool lower_sw, bool upper_sw, double & out_mps)
{
  if (!std::isfinite(requested_mps))
  {
    return false;
  }
  double v = requested_mps;
  if ((lower_sw && upper_sw) || (lower_sw && v < 0.0) ||
    (upper_sw && v > 0.0))
  {
    v = 0.0;
  }
  out_mps = v;
  return true;
}

/// Pure homing state machine for a limit-switch-referenced ball-screw lift.
///
/// Exact C++ counterpart of Python `ColumnHomingMachine`
/// (`robot_hardware_sts3215.mapping`): velocity outputs are in column m/s in
/// joint travel direction; homing approaches the physical switch at fast
/// speed, backs off until the switch releases, re-approaches at slow speed to
/// capture a repeatable switch-edge position, and faults to 0.0 m/s on any
/// timeout, backwards clock, non-finite input, stuck switch or excessive seek
/// travel. Invalid constructor parameters never run motion: `start()` trips
/// fault immediately (fail-closed).
class ColumnHomingMachine
{
public:
  ColumnHomingMachine(
    double switch_dir, double fast_speed_mps, double slow_speed_mps,
    double backoff_m, double phase_timeout_s, double total_timeout_s,
    double max_seek_travel_m)
  : switch_dir_(switch_dir), fast_speed_mps_(fast_speed_mps),
    slow_speed_mps_(slow_speed_mps), backoff_m_(backoff_m),
    phase_timeout_s_(phase_timeout_s), total_timeout_s_(total_timeout_s),
    max_seek_travel_m_(max_seek_travel_m), state_(kHomingIdle),
    has_homed_(false), homed_m_(0.0), start_t_(0.0), phase_t_(0.0),
    start_m_(0.0), phase_m_(0.0)
  {
    valid_ = validate_params();
  }

  bool valid() const
  {
    return valid_;
  }

  int state() const
  {
    return state_;
  }

  bool is_homed() const
  {
    return state_ == kHomingHomed;
  }

  bool homed_position_m(double & out_m) const
  {
    if (state_ != kHomingHomed || !has_homed_)
    {
      return false;
    }
    out_m = homed_m_;
    return true;
  }

  std::string fault_reason() const
  {
    return fault_reason_;
  }

  bool start(
    double now_s, double measured_m, bool switch_pressed, double & vel_out)
  {
    fault_reason_.clear();
    has_homed_ = false;
    homed_m_ = 0.0;
    if (!valid_)
    {
      vel_out = trip_fault("invalid homing parameters");
      return true;
    }
    if (!std::isfinite(now_s) || !std::isfinite(measured_m))
    {
      vel_out = trip_fault("non-finite start time or position");
      return true;
    }
    start_t_ = now_s;
    enter(switch_pressed ? kHomingBackoff : kHomingSeekFast, now_s, measured_m);
    start_m_ = measured_m;
    vel_out = switch_pressed ?
      (-switch_dir_ * slow_speed_mps_) : (switch_dir_ * fast_speed_mps_);
    return true;
  }

  bool update(
    double now_s, double measured_m, bool switch_pressed, double & vel_out)
  {
    if (state_ == kHomingIdle || state_ == kHomingHomed || state_ == kHomingFault)
    {
      vel_out = 0.0;
      return true;
    }
    if (!valid_)
    {
      vel_out = trip_fault("invalid homing parameters");
      return true;
    }
    if (!std::isfinite(now_s) || !std::isfinite(measured_m))
    {
      vel_out = trip_fault("non-finite time or position");
      return true;
    }
    if (now_s < phase_t_)
    {
      vel_out = trip_fault("clock moved backwards during homing");
      return true;
    }
    if (now_s - start_t_ > total_timeout_s_)
    {
      vel_out = trip_fault("total homing timeout exceeded");
      return true;
    }
    if (now_s - phase_t_ > phase_timeout_s_)
    {
      vel_out = trip_fault("phase timeout in state " + std::to_string(state_));
      return true;
    }

    if (state_ == kHomingSeekFast)
    {
      if (switch_pressed)
      {
        enter(kHomingBackoff, now_s, measured_m);
        vel_out = -switch_dir_ * slow_speed_mps_;
        return true;
      }
      if (std::fabs(measured_m - start_m_) > max_seek_travel_m_)
      {
        vel_out = trip_fault("seek travel exceeded without switch");
        return true;
      }
      vel_out = switch_dir_ * fast_speed_mps_;
      return true;
    }

    if (state_ == kHomingBackoff)
    {
      const double away = (measured_m - phase_m_) * (-switch_dir_);
      if (switch_pressed && away >= backoff_m_)
      {
        vel_out = trip_fault("limit switch still pressed after full backoff travel");
        return true;
      }
      if (!switch_pressed && away >= 0.3 * backoff_m_)
      {
        enter(kHomingSeekSlow, now_s, measured_m);
        vel_out = switch_dir_ * slow_speed_mps_;
        return true;
      }
      vel_out = -switch_dir_ * slow_speed_mps_;
      return true;
    }

    if (state_ == kHomingSeekSlow)
    {
      if (switch_pressed)
      {
        enter(kHomingHomed, now_s, measured_m);
        homed_m_ = measured_m;
        has_homed_ = true;
        vel_out = 0.0;
        return true;
      }
      vel_out = switch_dir_ * slow_speed_mps_;
      return true;
    }

    vel_out = trip_fault("unknown homing state " + std::to_string(state_));
    return true;
  }

private:
  bool validate_params() const
  {
    if (switch_dir_ != -1.0 && switch_dir_ != 1.0)
    {
      return false;
    }
    const double vals[6] = {
      fast_speed_mps_, slow_speed_mps_, backoff_m_,
      phase_timeout_s_, total_timeout_s_, max_seek_travel_m_};
    for (int i = 0; i < 6; ++i)
    {
      if (!std::isfinite(vals[i]) || vals[i] <= 0.0)
      {
        return false;
      }
    }
    return slow_speed_mps_ < fast_speed_mps_;
  }

  void enter(int new_state, double now_s, double measured_m)
  {
    state_ = new_state;
    phase_t_ = now_s;
    phase_m_ = measured_m;
  }

  double trip_fault(const std::string & reason)
  {
    state_ = kHomingFault;
    fault_reason_ = reason;
    has_homed_ = false;
    return 0.0;
  }

  double switch_dir_;
  double fast_speed_mps_;
  double slow_speed_mps_;
  double backoff_m_;
  double phase_timeout_s_;
  double total_timeout_s_;
  double max_seek_travel_m_;
  bool valid_;
  int state_;
  std::string fault_reason_;
  bool has_homed_;
  double homed_m_;
  double start_t_;
  double phase_t_;
  double start_m_;
  double phase_m_;
};

}  // namespace robot_sts3215_hardware

#endif  // ROBOT_STS3215_HARDWARE__COLUMN_SAFETY_HPP_
