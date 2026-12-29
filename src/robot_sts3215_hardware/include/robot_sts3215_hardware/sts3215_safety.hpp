// Copyright (c) 2026 Jaime C.
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef ROBOT_STS3215_HARDWARE__STS3215_SAFETY_HPP_
#define ROBOT_STS3215_HARDWARE__STS3215_SAFETY_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace robot_sts3215_hardware
{

/// Bus command kinds. Mimics are never emitted to a physical servo bus.
enum JointCmdKind
{
  kCmdPosition = 0,  ///< revolute/prismatic position command (rad or m)
  kCmdVelocity = 1,  ///< wheel velocity command (rad/s)
  kCmdMimic = 2,     ///< state-only mimic mirror (never written to bus)
  kCmdStep = 3       ///< column STEP target position (m); chunked per write
};

enum class WatchdogState : int
{
  kInit = 0,
  kRun = 1,
  kHold = 2,
  kTripped = 3
};

struct WatchdogDecision
{
  bool allowed;
  bool tripped;
  WatchdogState state;
};

inline double clamp_value(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}

inline double mimic_state(double driven_state, double multiplier, double offset)
{
  return multiplier * driven_state + offset;
}

/// Compute bus-safe physical commands in SI joint units.
///
/// kind == kCmdMimic entries are skipped and never written to out (returns
/// count of physical entries written). Normal operation clamps position/STEP
/// commands to [soft_lo, soft_hi] and velocity commands to [-max_vel, max_vel].
/// On trip (tripped != 0), velocity joints get 0.0 (never left driving on last
/// Twist) and position/STEP joints hold MEASURED position clamped to soft limits
/// (never jump to seed or zero).
inline int compute_safe_commands(
  const double * requested, const double * measured,
  const double * soft_lo, const double * soft_hi, const double * max_vel,
  const int * kind, int n, int tripped, double * out)
{
  int written = 0;
  for (int i = 0; i < n; ++i)
  {
    if (kind[i] == kCmdMimic)
    {
      continue;
    }
    if (tripped)
    {
      if (kind[i] == kCmdVelocity)
      {
        out[written++] = 0.0;
      }
      else
      {
        out[written++] = clamp_value(measured[i], soft_lo[i], soft_hi[i]);
      }
    }
    else if (kind[i] == kCmdVelocity)
    {
      out[written++] = clamp_value(requested[i], -max_vel[i], max_vel[i]);
    }
    else
    {
      out[written++] = clamp_value(requested[i], soft_lo[i], soft_hi[i]);
    }
  }
  return written;
}

/// Latched command-deadline and serial-failure-streak watchdog (steady clock).
///
/// Mirrors robot_hardware_sts3215.safety.CommandWatchdog semantics:
/// - starts in kInit: no motion allowed before a first fresh command;
/// - timeout_s without a fresh loop command OR comm_error_streak >= max trips;
/// - trip is latched: late or repeated commands NEVER clear a trip;
/// - reset_to_hold() (explicit lifecycle transition only) moves to kHold and
///   requires a command sequence strictly greater than seq at reset to run.
class CommandWatchdog
{
public:
  CommandWatchdog(double timeout_s, int max_comm_errors)
  : timeout_s_(timeout_s), max_comm_errors_(max_comm_errors),
    state_(WatchdogState::kInit), tripped_(false), reset_seq_(0), first_seen_s_(-1.0)
  {}

  bool valid() const
  {
    return std::isfinite(timeout_s_) && timeout_s_ > 0.0 && max_comm_errors_ >= 1;
  }

  WatchdogDecision update(
    double now_s, double last_cmd_s, std::int64_t cmd_seq, int comm_error_streak)
  {
    if (!valid())
    {
      tripped_ = true;
      state_ = WatchdogState::kTripped;
      return {false, true, state_};
    }
    if (first_seen_s_ < 0.0)
    {
      first_seen_s_ = now_s;
    }

    if (comm_error_streak >= max_comm_errors_)
    {
      tripped_ = true;
      state_ = WatchdogState::kTripped;
    }
    if (state_ == WatchdogState::kTripped || tripped_)
    {
      tripped_ = true;
      state_ = WatchdogState::kTripped;
      return {false, true, state_};
    }

    const bool fresh_after_reset =
      (cmd_seq > reset_seq_) && (now_s - last_cmd_s <= timeout_s_) &&
      (last_cmd_s <= now_s + timeout_s_);

    if (state_ == WatchdogState::kInit)
    {
      if (fresh_after_reset)
      {
        state_ = WatchdogState::kRun;
        return {true, false, state_};
      }
      return {false, false, state_};
    }

    if (state_ == WatchdogState::kHold)
    {
      if (fresh_after_reset)
      {
        state_ = WatchdogState::kRun;
        return {true, false, state_};
      }
      return {false, false, state_};
    }

    // state_ == kRun: stale command/loop gap trips latched.
    if (!fresh_after_reset)
    {
      tripped_ = true;
      state_ = WatchdogState::kTripped;
      return {false, true, state_};
    }
    return {true, false, state_};
  }

  WatchdogDecision reset_to_hold(std::int64_t cmd_seq_at_reset)
  {
    tripped_ = false;
    state_ = WatchdogState::kHold;
    reset_seq_ = cmd_seq_at_reset;
    return {false, false, state_};
  }

  WatchdogState state() const { return state_; }

private:
  double timeout_s_;
  int max_comm_errors_;
  WatchdogState state_;
  bool tripped_;
  std::int64_t reset_seq_;
  double first_seen_s_;
};

}  // namespace robot_sts3215_hardware

#endif  // ROBOT_STS3215_HARDWARE__STS3215_SAFETY_HPP_
