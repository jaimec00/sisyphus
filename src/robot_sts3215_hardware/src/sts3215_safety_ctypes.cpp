// Copyright (c) 2026 Jaime C.
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "robot_sts3215_hardware/sts3215_safety.hpp"
#include "robot_sts3215_hardware/sts_protocol.hpp"

#include <cstdint>
#include <new>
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

}  // extern "C"
