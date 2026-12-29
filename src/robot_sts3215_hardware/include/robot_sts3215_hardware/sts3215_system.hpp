// Copyright (c) 2026 Jaime C.
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef ROBOT_STS3215_HARDWARE__STS3215_SYSTEM_HPP_
#define ROBOT_STS3215_HARDWARE__STS3215_SYSTEM_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "robot_sts3215_hardware/sts3215_safety.hpp"
#include "robot_sts3215_hardware/sts_transport.hpp"

namespace robot_sts3215_hardware
{

struct JointValues
{
  double pos{0.0};
  double vel{0.0};
  double eff{0.0};
  double pos_cmd{0.0};
  double vel_cmd{0.0};
};

class St3215System : public hardware_interface::SystemInterface
{
public:
  St3215System() = default;
  ~St3215System() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct MimicSpec
  {
    std::size_t joint_idx{0};
    std::size_t driven_idx{0};
    double multiplier{-1.0};
    double offset{0.0};
  };

  double steady_now_s() const;
  void refresh_mimic_states();
  int safe_bus_commands(bool force_trip);
  bool dispatch_safe(bool force_trip);

  std::vector<MimicSpec> mimics_;
  std::vector<std::unique_ptr<JointValues>> vals_;
  std::vector<PhysicalSpec> phys_specs_;

  // Pre-sized contiguous arrays for compute_safe_commands (never resized).
  std::vector<double> req_buf_, meas_buf_, lo_buf_, hi_buf_, maxv_buf_, safe_buf_;
  std::vector<int> kind_buf_;
  std::vector<double> rd_pos_, rd_vel_;

  std::vector<hardware_interface::StateInterface> state_interfaces_;
  std::vector<hardware_interface::CommandInterface> command_interfaces_;

  std::unique_ptr<IStsTransport> transport_;
  std::unique_ptr<CommandWatchdog> watchdog_;

  bool active_{false};
  bool watchdog_tripped_{false};
  int comm_error_streak_{0};
  std::int64_t write_seq_{0};
  double prev_write_s_{0.0};
  double watchdog_timeout_s_{0.2};
};

}  // namespace robot_sts3215_hardware

#endif  // ROBOT_STS3215_HARDWARE__STS3215_SYSTEM_HPP_
