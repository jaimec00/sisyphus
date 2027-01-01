// Copyright (c) 2026 Jaime C.
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef ROBOT_STS3215_HARDWARE__STS_TRANSPORT_HPP_
#define ROBOT_STS3215_HARDWARE__STS_TRANSPORT_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "robot_sts3215_hardware/sts3215_safety.hpp"

namespace robot_sts3215_hardware
{

/// One physical STS3215 servo entry (never contains mimic joints).
struct PhysicalSpec
{
  std::size_t joint_idx{0};
  int servo_id{-1};
  std::string bus;
  int kind{kCmdPosition};  // kCmdPosition, kCmdVelocity or kCmdStep
  double direction{1.0};
  double soft_lo{0.0};
  double soft_hi{1.0};
  double max_vel{1.0};
  double lead_m_per_rev{0.020};
  double initial_pos{0.0};
  double zero_servo_steps{2048.0};
};

/// Transport seam between SystemInterface and physical or fake serial buses.
class IStsTransport
{
public:
  virtual ~IStsTransport() = default;
  virtual bool configure(const std::vector<PhysicalSpec> & specs, std::string & err) = 0;
  virtual bool open_bus(std::string & err) = 0;
  virtual void close_bus() = 0;
  virtual bool write_phys(const std::vector<double> & safe_si, std::string & err) = 0;
  virtual bool read_phys(
    double dt_s, std::vector<double> & pos, std::vector<double> & vel,
    std::string & err) = 0;
};

}  // namespace robot_sts3215_hardware

#endif  // ROBOT_STS3215_HARDWARE__STS_TRANSPORT_HPP_
