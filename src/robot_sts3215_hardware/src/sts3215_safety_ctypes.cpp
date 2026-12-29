// Copyright (c) 2026 Jaime C.
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "robot_sts3215_hardware/sts3215_safety.hpp"
#include "robot_sts3215_hardware/sts_protocol.hpp"
#include "robot_sts3215_hardware/column_safety.hpp"

#include <cstdint>
#include <cstring>
#include <new>
#include <string>
#include <vector>

namespace
{
int pack_decision(
  const robot_sts3215_hardware::WatchdogDecision & d, int * out_state)
{
  if (out_state != nullptr)
  {
    *out_state = static_cast<int>(d.state);
  }
  return (d.allowed ? 1 : 0) | (d.tripped ? 2 : 0);
}

int copy_bytes(const std::vector<std::uint8_t> & pkt, unsigned char * out, int cap)
{
  if (pkt.empty() || out == nullptr || cap < static_cast<int>(pkt.size()))
  {
    return -1;
  }
  for (std::size_t i = 0; i < pkt.size(); ++i)
  {
    out[i] = static_cast<unsigned char>(pkt[i]);
  }
  return static_cast<int>(pkt.size());
}
}  // namespace

extern "C"
{

double sts_clamp_value(double v, double lo, double hi)
{
  return robot_sts3215_hardware::clamp_value(v, lo, hi);
}

double sts_mimic_state(double driven, double mult, double off)
{
  return robot_sts3215_hardware::mimic_state(driven, mult, off);
}

int sts_compute_safe_commands(
  const double * requested, const double * measured,
  const double * soft_lo, const double * soft_hi, const double * max_vel,
  const int * kind, int n, int tripped, double * out)
{
  if (requested == nullptr || measured == nullptr || soft_lo == nullptr ||
    soft_hi == nullptr || max_vel == nullptr || kind == nullptr || out == nullptr || n < 0)
  {
    return -1;
  }
  return robot_sts3215_hardware::compute_safe_commands(
    requested, measured, soft_lo, soft_hi, max_vel, kind, n, tripped, out);
}

int sts_encode_sign_mag_raw(int value)
{
  std::vector<std::uint8_t> b;
  if (!robot_sts3215_hardware::encode_sign_mag_2(value, b))
  {
    return -1;
  }
  return static_cast<int>(b[0]) | (static_cast<int>(b[1]) << 8);
}

int sts_decode_sign_mag(int raw16)
{
  return robot_sts3215_hardware::decode_sign_mag(raw16);
}

int sts_pkt_sync_write_pos(
  const int * ids, const double * angles, const double * dirs, int n,
  unsigned char * out, int cap)
{
  if (n <= 0 || ids == nullptr || angles == nullptr || dirs == nullptr)
  {
    return -1;
  }
  std::vector<std::pair<int, std::vector<std::uint8_t>>> items;
  for (int i = 0; i < n; ++i)
  {
    std::vector<std::uint8_t> val;
    long steps = robot_sts3215_hardware::revolute_angle_to_steps(
      angles[i], dirs[i], 2048.0);
    if (steps > 32767 || steps < -32767 ||
      !robot_sts3215_hardware::encode_sign_mag_2(static_cast<int>(steps), val))
    {
      return -1;
    }
    items.push_back({ids[i], val});
  }
  return copy_bytes(
    robot_sts3215_hardware::build_sync_write_packet(
      robot_sts3215_hardware::kAddrGoalPosition, 2, items), out, cap);
}

int sts_pkt_sync_write_vel(
  const int * ids, const double * rads, int n, unsigned char * out, int cap)
{
  if (n <= 0 || ids == nullptr || rads == nullptr)
  {
    return -1;
  }
  std::vector<std::pair<int, std::vector<std::uint8_t>>> items;
  for (int i = 0; i < n; ++i)
  {
    std::vector<std::uint8_t> val;
    long steps = robot_sts3215_hardware::rad_s_to_velocity_steps(rads[i]);
    if (steps > 32767 || steps < -32767 ||
      !robot_sts3215_hardware::encode_sign_mag_2(static_cast<int>(steps), val))
    {
      return -1;
    }
    items.push_back({ids[i], val});
  }
  return copy_bytes(
    robot_sts3215_hardware::build_sync_write_packet(
      robot_sts3215_hardware::kAddrGoalSpeed, 2, items), out, cap);
}

int sts_pkt_sync_read(
  const int * ids, int n, int addr, int len, unsigned char * out, int cap)
{
  if (n <= 0 || ids == nullptr)
  {
    return -1;
  }
  return copy_bytes(
    robot_sts3215_hardware::build_sync_read_packet(
      std::vector<int>(ids, ids + n), addr, len), out, cap);
}

void * sts_wd_create(double timeout_s, int max_comm_errors)
{
  auto * wd = new (std::nothrow) robot_sts3215_hardware::CommandWatchdog(
    timeout_s, max_comm_errors);
  if (wd != nullptr && !wd->valid())
  {
    delete wd;
    return nullptr;
  }
  return wd;
}

void sts_wd_free(void * ptr)
{
  delete static_cast<robot_sts3215_hardware::CommandWatchdog *>(ptr);
}

int sts_wd_step(
  void * ptr, double now_s, double last_cmd_s, long long cmd_seq,
  int comm_errors, int * out_state)
{
  if (ptr == nullptr)
  {
    if (out_state != nullptr) {*out_state = 3;}
    return 2;
  }
  auto * wd = static_cast<robot_sts3215_hardware::CommandWatchdog *>(ptr);
  return pack_decision(
    wd->update(now_s, last_cmd_s, static_cast<std::int64_t>(cmd_seq), comm_errors),
    out_state);
}

int sts_wd_reset_hold(void * ptr, long long cmd_seq_at_reset, int * out_state)
{
  if (ptr == nullptr)
  {
    if (out_state != nullptr) {*out_state = 3;}
    return 2;
  }
  auto * wd = static_cast<robot_sts3215_hardware::CommandWatchdog *>(ptr);
  return pack_decision(
    wd->reset_to_hold(static_cast<std::int64_t>(cmd_seq_at_reset)), out_state);
}

int sts_unwrap_delta(
  int prev_raw, int curr_raw, int resolution, int * delta_out, int * wrapped_out)
{
  if (delta_out == nullptr || wrapped_out == nullptr)
  {
    return -1;
  }
  int delta = 0;
  bool wrapped = false;
  if (!robot_sts3215_hardware::unwrap_single_turn_delta(
      prev_raw, curr_raw, resolution, delta, wrapped))
  {
    return -1;
  }
  *delta_out = delta;
  *wrapped_out = wrapped ? 1 : 0;
  return 1;
}

void * sts_mt_tracker_create(int resolution, double direction)
{
  auto * t = new (std::nothrow) robot_sts3215_hardware::MultiTurnTracker(
    resolution, direction);
  if (t != nullptr && !t->valid())
  {
    delete t;
    return nullptr;
  }
  return t;
}

void sts_mt_tracker_free(void * ptr)
{
  delete static_cast<robot_sts3215_hardware::MultiTurnTracker *>(ptr);
}

int sts_mt_tracker_update(void * ptr, int raw_pos, long long * total_out)
{
  if (ptr == nullptr || total_out == nullptr)
  {
    return 0;
  }
  std::int64_t total = 0;
  if (!static_cast<robot_sts3215_hardware::MultiTurnTracker *>(ptr)->update(
      raw_pos, total))
  {
    return 0;
  }
  *total_out = static_cast<long long>(total);
  return 1;
}

int sts_mt_tracker_reanchor(void * ptr, int raw_pos)
{
  if (ptr == nullptr)
  {
    return 0;
  }
  return static_cast<robot_sts3215_hardware::MultiTurnTracker *>(ptr)->reanchor(
    raw_pos) ? 1 : 0;
}

int sts_endstop_clamp_pos(
  double req, double meas, int lower_sw, int upper_sw,
  double soft_lo, double soft_hi, double * out)
{
  if (out == nullptr)
  {
    return 0;
  }
  return robot_sts3215_hardware::endstop_clamp_position_m(
    req, meas, lower_sw != 0, upper_sw != 0, soft_lo, soft_hi, *out) ? 1 : 0;
}

int sts_endstop_clamp_vel(
  double req, int lower_sw, int upper_sw, double * out)
{
  if (out == nullptr)
  {
    return 0;
  }
  return robot_sts3215_hardware::endstop_clamp_velocity_mps(
    req, lower_sw != 0, upper_sw != 0, *out) ? 1 : 0;
}

void * sts_homing_create(
  double switch_dir, double fast_mps, double slow_mps, double backoff_m,
  double phase_timeout_s, double total_timeout_s, double max_travel_m)
{
  auto * h = new (std::nothrow) robot_sts3215_hardware::ColumnHomingMachine(
    switch_dir, fast_mps, slow_mps, backoff_m, phase_timeout_s,
    total_timeout_s, max_travel_m);
  if (h != nullptr && !h->valid())
  {
    delete h;
    return nullptr;
  }
  return h;
}

void sts_homing_free(void * ptr)
{
  delete static_cast<robot_sts3215_hardware::ColumnHomingMachine *>(ptr);
}

int sts_homing_start(
  void * ptr, double now_s, double meas_m, int sw_pressed, double * vel_out)
{
  if (ptr == nullptr || vel_out == nullptr)
  {
    return 0;
  }
  double v = 0.0;
  static_cast<robot_sts3215_hardware::ColumnHomingMachine *>(ptr)->start(
    now_s, meas_m, sw_pressed != 0, v);
  *vel_out = v;
  return 1;
}

int sts_homing_update(
  void * ptr, double now_s, double meas_m, int sw_pressed, double * vel_out)
{
  if (ptr == nullptr || vel_out == nullptr)
  {
    return 0;
  }
  double v = 0.0;
  static_cast<robot_sts3215_hardware::ColumnHomingMachine *>(ptr)->update(
    now_s, meas_m, sw_pressed != 0, v);
  *vel_out = v;
  return 1;
}

int sts_homing_state(void * ptr)
{
  if (ptr == nullptr)
  {
    return -1;
  }
  return static_cast<robot_sts3215_hardware::ColumnHomingMachine *>(ptr)->state();
}

int sts_homing_is_homed(void * ptr)
{
  if (ptr == nullptr)
  {
    return 0;
  }
  return static_cast<robot_sts3215_hardware::ColumnHomingMachine *>(ptr)->is_homed()
         ? 1 : 0;
}

int sts_homing_homed_m(void * ptr, double * out_m)
{
  if (ptr == nullptr || out_m == nullptr)
  {
    return 0;
  }
  double m = 0.0;
  if (!static_cast<robot_sts3215_hardware::ColumnHomingMachine *>(ptr)->homed_position_m(
      m))
  {
    return 0;
  }
  *out_m = m;
  return 1;
}

int sts_homing_fault_reason(void * ptr, char * buf, int cap)
{
  if (ptr == nullptr || buf == nullptr || cap <= 0)
  {
    return -1;
  }
  const std::string reason =
    static_cast<robot_sts3215_hardware::ColumnHomingMachine *>(ptr)->fault_reason();
  const std::size_t n = reason.size() < static_cast<std::size_t>(cap - 1) ?
    reason.size() : static_cast<std::size_t>(cap - 1);
  std::memcpy(buf, reason.data(), n);
  buf[n] = '\0';
  return static_cast<int>(n);
}

}  // extern "C"
