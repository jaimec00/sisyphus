// Copyright (c) 2026 Jaime C.
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef ROBOT_STS3215_HARDWARE__STS_PROTOCOL_HPP_
#define ROBOT_STS3215_HARDWARE__STS_PROTOCOL_HPP_

#include <cmath>
#include <cstdint>
#include <vector>

namespace robot_sts3215_hardware
{

// Constants and layout mirror robot_hardware_sts3215.protocol (unit-tested in
// #213 against Feetech control table and sign-magnitude vectors).
constexpr double kPi = 3.14159265358979323846;
constexpr int kResolutionSteps = 4096;
constexpr int kSpeedDenom = 4095;
constexpr std::uint8_t kHeaderByte = 0xFF;
constexpr int kBroadcastId = 254;
constexpr int kMaxServoId = 253;
constexpr int kInstWrite = 0x03;
constexpr int kInstSyncRead = 0x82;
constexpr int kInstSyncWrite = 0x83;
constexpr int kAddrGoalPosition = 42;
constexpr int kAddrGoalSpeed = 46;
constexpr int kAddrPresentPosition = 56;
constexpr int kAddrOperatingMode = 33;

inline std::uint8_t checksum_of(const std::vector<std::uint8_t> & body_from_id)
{
  int sum = 0;
  for (std::uint8_t b : body_from_id)
  {
    sum += static_cast<int>(b);
  }
  return static_cast<std::uint8_t>((~sum) & 0xFF);
}

/// Little-endian sign-magnitude 2-byte encoding (bit 15 sign).
/// Returns false on magnitude >= 32768 (matching protocol.encode_value raise).
inline bool encode_sign_mag_2(int value, std::vector<std::uint8_t> & out)
{
  if (value >= 32768 || value <= -32768)
  {
    return false;
  }
  int raw = std::abs(value) | (value < 0 ? 0x8000 : 0);
  out.push_back(static_cast<std::uint8_t>(raw & 0xFF));
  out.push_back(static_cast<std::uint8_t>((raw >> 8) & 0xFF));
  return true;
}

inline int decode_sign_mag(int raw)
{
  return (raw & 0x8000) ? -(raw & 0x7FFF) : (raw & 0x7FFF);
}

inline long rad_s_to_velocity_steps(double rad_per_s)
{
  return std::lround(static_cast<double>(kSpeedDenom) * rad_per_s / (2.0 * kPi));
}

inline double velocity_steps_to_rad_s(double steps)
{
  return (2.0 * kPi * steps) / static_cast<double>(kSpeedDenom);
}

inline long revolute_angle_to_steps(double angle_rad, double direction, double zero_steps)
{
  return static_cast<long>(zero_steps) +
         std::lround(direction * angle_rad * (static_cast<double>(kResolutionSteps) / (2.0 * kPi)));
}

inline double steps_to_revolute_angle(double steps, double direction, double zero_steps)
{
  return ((steps - zero_steps) / static_cast<double>(kResolutionSteps)) *
         (2.0 * kPi) / direction;
}

inline std::vector<std::uint8_t> build_packet(
  int sid, int inst, const std::vector<std::uint8_t> & params)
{
  if (sid < 0 || sid > kBroadcastId || inst < 0 || inst > 255 || params.size() + 2 > 253)
  {
    return {};
  }
  std::vector<std::uint8_t> pkt{
    kHeaderByte, kHeaderByte, static_cast<std::uint8_t>(sid),
    static_cast<std::uint8_t>(params.size() + 2), static_cast<std::uint8_t>(inst)};
  pkt.insert(pkt.end(), params.begin(), params.end());
  pkt.push_back(checksum_of(std::vector<std::uint8_t>(pkt.begin() + 2, pkt.end())));
  return pkt;
}

inline std::vector<std::uint8_t> build_sync_write_packet(
  int address, int data_size,
  const std::vector<std::pair<int, std::vector<std::uint8_t>>> & items)
{
  if (items.empty() || address < 0 || address > 255 || data_size < 1 || data_size > 64)
  {
    return {};
  }
  std::vector<std::uint8_t> params{static_cast<std::uint8_t>(address),
    static_cast<std::uint8_t>(data_size)};
  for (const auto & it : items)
  {
    if (it.first < 0 || it.first > kMaxServoId ||
      static_cast<int>(it.second.size()) != data_size)
    {
      return {};
    }
    params.push_back(static_cast<std::uint8_t>(it.first));
    params.insert(params.end(), it.second.begin(), it.second.end());
  }
  return build_packet(kBroadcastId, kInstSyncWrite, params);
}

inline std::vector<std::uint8_t> build_sync_read_packet(
  const std::vector<int> & ids, int address, int length)
{
  if (ids.empty() || address < 0 || address > 255 || length < 1 || length > 250)
  {
    return {};
  }
  std::vector<std::uint8_t> params{static_cast<std::uint8_t>(address),
    static_cast<std::uint8_t>(length)};
  for (int id : ids)
  {
    if (id < 0 || id > kMaxServoId)
    {
      return {};
    }
    params.push_back(static_cast<std::uint8_t>(id));
  }
  return build_packet(kBroadcastId, kInstSyncRead, params);
}

}  // namespace robot_sts3215_hardware

#endif  // ROBOT_STS3215_HARDWARE__STS_PROTOCOL_HPP_
