// Copyright (c) 2026 Jaime C.
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "robot_sts3215_hardware/sts3215_system.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <map>
#include <set>
#include <thread>
#include <unordered_map>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "robot_sts3215_hardware/sts_protocol.hpp"

namespace robot_sts3215_hardware
{
namespace
{
rclcpp::Logger log_hw()
{
  return rclcpp::get_logger("sts3215_system");
}

std::string get_param_s(
  const std::unordered_map<std::string, std::string> & m,
  const std::string & key, const std::string & def)
{
  auto it = m.find(key);
  return (it == m.end()) ? def : it->second;
}

double get_param_d(
  const std::unordered_map<std::string, std::string> & m,
  const std::string & key, double def)
{
  auto it = m.find(key);
  if (it == m.end() || it->second.empty())
  {
    return def;
  }
  std::size_t pos = 0;
  double v = std::stod(it->second, &pos);
  if (pos != it->second.size() || !std::isfinite(v))
  {
    throw std::runtime_error("invalid numeric joint/hardware parameter " + key);
  }
  return v;
}

int get_param_int(
  const std::unordered_map<std::string, std::string> & m,
  const std::string & key, int def)
{
  auto it = m.find(key);
  if (it == m.end() || it->second.empty())
  {
    return def;
  }
  std::size_t pos = 0;
  long v = std::stol(it->second, &pos);
  if (pos != it->second.size() || v < -2147483648L || v > 2147483647L)
  {
    throw std::runtime_error("invalid integer parameter " + key);
  }
  return static_cast<int>(v);
}

bool write_all_fd(int fd, const std::vector<std::uint8_t> & data, int budget_ms)
{
  std::size_t off = 0;
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(budget_ms);
  while (off < data.size())
  {
    ssize_t n = ::write(fd, data.data() + off, data.size() - off);
    if (n > 0)
    {
      off += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
    {
      return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline)
    {
      return false;
    }
    int remain_ms = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
    struct pollfd pfd {fd, POLLOUT, 0};
    (void)poll(&pfd, 1, std::max(1, std::min(remain_ms, 5)));
  }
  return true;
}

speed_t baud_speed_t(int baud)
{
  switch (baud)
  {
#ifdef B1000000
    case 1000000: return B1000000;
#endif
#ifdef B500000
    case 500000: return B500000;
#endif
#ifdef B250000
    case 250000: return B250000;
#endif
    case 115200: return B115200;
    case 57600: return B57600;
    case 38400: return B38400;
    default: return 0;
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// Fake transport: deterministic in-memory servo model (CI / load tests).
// ---------------------------------------------------------------------------
class FakeTransport : public IStsTransport
{
public:
  bool configure(const std::vector<PhysicalSpec> & specs, std::string & err) override
  {
    (void)err;
    specs_ = specs;
    const std::size_t n = specs_.size();
    pos_.assign(n, 0.0);
    vel_.assign(n, 0.0);
    last_cmd_.assign(n, 0.0);
    open_ = false;
    configured_ = true;
    return true;
  }

  bool open_bus(std::string & err) override
  {
    if (!configured_)
    {
      err = "fake transport not configured";
      return false;
    }
    for (std::size_t i = 0; i < specs_.size(); ++i)
    {
      pos_[i] = specs_[i].initial_pos;
      vel_[i] = 0.0;
      last_cmd_[i] = (specs_[i].kind == kCmdVelocity) ? 0.0 : specs_[i].initial_pos;
    }
    open_ = true;
    return true;
  }

  void close_bus() override { open_ = false; }

  bool write_phys(const std::vector<double> & safe_si, std::string & err) override
  {
    if (!open_ || safe_si.size() != last_cmd_.size())
    {
      err = "fake write_phys rejected (not open or size mismatch)";
      return false;
    }
    last_cmd_ = safe_si;
    return true;
  }

  bool read_phys(
    double dt_s, std::vector<double> & pos, std::vector<double> & vel,
    std::string & err) override
  {
    if (!open_)
    {
      err = "fake read_phys on closed bus";
      return false;
    }
    const double dt = (dt_s > 0.0 && dt_s < 0.5) ? dt_s : 0.02;
    for (std::size_t i = 0; i < specs_.size(); ++i)
    {
      if (specs_[i].kind == kCmdVelocity)
      {
        vel_[i] = last_cmd_[i];
        pos_[i] += vel_[i] * dt;
      }
      else
      {
        const double alpha = std::min(1.0, dt * 15.0);
        const double next_p = pos_[i] + (last_cmd_[i] - pos_[i]) * alpha;
        vel_[i] = (next_p - pos_[i]) / dt;
        pos_[i] = next_p;
      }
    }
    pos = pos_;
    vel = vel_;
    return true;
  }

private:
  std::vector<PhysicalSpec> specs_;
  std::vector<double> pos_, vel_, last_cmd_;
  bool open_{false};
  bool configured_{false};
};

// ---------------------------------------------------------------------------
// Serial transport: POSIX non-blocking multi-bus STS3215 sync_write/sync_read.
// Protocol byte layout matches verified robot_hardware_sts3215.protocol (#213).
// Real-hardware bench validation is manual-only (see PR/spec); CI never touches
// serial ports because tests pass transport:=fake.
// ---------------------------------------------------------------------------
class SerialTransport : public IStsTransport
{
public:
  SerialTransport(
    const std::map<std::string, std::string> & bus_ports, int baudrate,
    double step_chunk_m)
  : bus_ports_(bus_ports), baudrate_(baudrate), step_chunk_m_(step_chunk_m)
  {}

  ~SerialTransport() override { close_bus(); }

  bool configure(const std::vector<PhysicalSpec> & specs, std::string & err) override
  {
    specs_ = specs;
    const std::size_t n = specs_.size();
    pos_state_.assign(n, 0.0);
    vel_state_.assign(n, 0.0);
    last_cmd_si_.assign(n, 0.0);
    last_raw_pos_.assign(n, 0);
    have_last_raw_.assign(n, false);
    for (std::size_t i = 0; i < n; ++i)
    {
      if (bus_ports_.find(specs_[i].bus) == bus_ports_.end() ||
        bus_ports_.at(specs_[i].bus).empty())
      {
        err = "no serial port configured for bus " + specs_[i].bus;
        return false;
      }
      pos_state_[i] = specs_[i].initial_pos;
      last_cmd_si_[i] = (specs_[i].kind == kCmdVelocity) ? 0.0 : specs_[i].initial_pos;
    }
    configured_ = true;
    return true;
  }

  bool open_bus(std::string & err) override
  {
    if (!configured_)
    {
      err = "serial transport not configured";
      return false;
    }
    std::map<std::string, int> fds;
    for (const auto & kv : bus_ports_)
    {
      int fd = ::open(kv.second.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
      if (fd < 0)
      {
        err = "serial open failed on " + kv.second + ": " + std::strerror(errno);
        for (const auto & open_kv : fds) {::close(open_kv.second);}
        return false;
      }
      struct termios tio;
      if (tcgetattr(fd, &tio) != 0)
      {
        err = "tcgetattr failed on " + kv.second;
        ::close(fd);
        for (const auto & open_kv : fds) {::close(open_kv.second);}
        return false;
      }
      speed_t sp = baud_speed_t(baudrate_);
      if (sp == 0)
      {
        err = "unsupported serial baudrate " + std::to_string(baudrate_);
        ::close(fd);
        for (const auto & open_kv : fds) {::close(open_kv.second);}
        return false;
      }
      cfmakeraw(&tio);
      tio.c_cflag |= (CLOCAL | CREAD);
      tio.c_cc[VMIN] = 0;
      tio.c_cc[VTIME] = 0;
      cfsetispeed(&tio, sp);
      cfsetospeed(&tio, sp);
      if (tcsetattr(fd, TCSANOW, &tio) != 0)
      {
        err = "tcsetattr failed on " + kv.second;
        ::close(fd);
        for (const auto & open_kv : fds) {::close(open_kv.second);}
        return false;
      }
      tcflush(fd, TCIOFLUSH);
      fds[kv.first] = fd;
    }

    // Explicitly set operating mode (addr 33) on every physical servo on open:
    // 0=position, 1=velocity, 3=STEP. Failure is fail-closed.
    for (const auto & spec : specs_)
    {
      int mode_byte = 0;
      if (spec.kind == kCmdVelocity) {mode_byte = 1;}
      else if (spec.kind == kCmdStep) {mode_byte = 3;}
      std::vector<std::uint8_t> params{
        static_cast<std::uint8_t>(kAddrOperatingMode), static_cast<std::uint8_t>(mode_byte)};
      auto pkt = build_packet(spec.servo_id, kInstWrite, params);
      if (pkt.empty() || !write_all_fd(fds[spec.bus], pkt, 20))
      {
        err = "operating mode write failed for servo " + std::to_string(spec.servo_id);
        for (const auto & kv : fds) {::close(kv.second);}
        return false;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    for (const auto & kv : fds) {tcflush(kv.second, TCIFLUSH);}

    fds_ = fds;
    open_ = true;
    return true;
  }

  void close_bus() override
  {
    for (const auto & kv : fds_)
    {
      if (kv.second >= 0) {::close(kv.second);}
    }
    fds_.clear();
    open_ = false;
  }

  bool write_phys(const std::vector<double> & safe_si, std::string & err) override
  {
    if (!open_ || safe_si.size() != specs_.size())
    {
      err = "serial write_phys on closed bus or bad size";
      return false;
    }
    std::map<std::string, std::vector<std::pair<int, std::vector<std::uint8_t>>>> pos_items;
    std::map<std::string, std::vector<std::pair<int, std::vector<std::uint8_t>>>> vel_items;

    for (std::size_t i = 0; i < specs_.size(); ++i)
    {
      const auto & s = specs_[i];
      std::vector<std::uint8_t> val;
      if (s.kind == kCmdVelocity)
      {
        long st = rad_s_to_velocity_steps(safe_si[i] * s.direction);
        if (st > 32767 || st < -32767 || !encode_sign_mag_2(static_cast<int>(st), val))
        {
          err = "velocity steps out of sign-mag range for servo " + std::to_string(s.servo_id);
          return false;
        }
        vel_items[s.bus].push_back({s.servo_id, val});
      }
      else if (s.kind == kCmdStep)
      {
        const double delta_m = clamp_value(safe_si[i] - last_cmd_si_[i], -step_chunk_m_, step_chunk_m_);
        const double spm = static_cast<double>(kResolutionSteps) / s.lead_m_per_rev;
        long dst = std::lround(delta_m * spm * s.direction);
        if (dst > 32767 || dst < -32767 || !encode_sign_mag_2(static_cast<int>(dst), val))
        {
          err = "STEP delta steps out of range for servo " + std::to_string(s.servo_id);
          return false;
        }
        pos_items[s.bus].push_back({s.servo_id, val});
        // Advance cumulative STEP target by exact metres represented by dst steps:
        // dst = delta_m * spm * direction -> delta_m_sent = dst / spm / direction.
        last_cmd_si_[i] += static_cast<double>(dst) / spm / s.direction;
      }
      else
      {
        long st = revolute_angle_to_steps(safe_si[i], s.direction, s.zero_servo_steps);
        if (st > 32767 || st < -32767 || !encode_sign_mag_2(static_cast<int>(st), val))
        {
          err = "position steps out of range for servo " + std::to_string(s.servo_id);
          return false;
        }
        pos_items[s.bus].push_back({s.servo_id, val});
      }
    }

    for (auto & kv : pos_items)
    {
      auto pkt = build_sync_write_packet(kAddrGoalPosition, 2, kv.second);
      if (pkt.empty() || !write_all_fd(fds_[kv.first], pkt, 10))
      {
        err = "serial sync_write position failed on bus " + kv.first;
        return false;
      }
    }
    for (auto & kv : vel_items)
    {
      auto pkt = build_sync_write_packet(kAddrGoalSpeed, 2, kv.second);
      if (pkt.empty() || !write_all_fd(fds_[kv.first], pkt, 10))
      {
        err = "serial sync_write velocity failed on bus " + kv.first;
        return false;
      }
    }
    return true;
  }

  bool read_phys(
    double dt_s, std::vector<double> & pos, std::vector<double> & vel,
    std::string & err) override
  {
    (void)dt_s;
    if (!open_)
    {
      err = "serial read_phys on closed bus";
      return false;
    }
    std::map<std::string, std::vector<int>> bus_ids;
    std::map<int, std::size_t> sid_to_idx;
    for (std::size_t i = 0; i < specs_.size(); ++i)
    {
      bus_ids[specs_[i].bus].push_back(specs_[i].servo_id);
      sid_to_idx[specs_[i].servo_id] = i;
    }

    std::vector<std::pair<int, int>> meas(specs_.size(), {0, 0});
    std::vector<bool> got(specs_.size(), false);

    for (const auto & bkv : bus_ids)
    {
      const std::string & bus = bkv.first;
      int fd = fds_[bus];
      auto rp = build_sync_read_packet(bkv.second, kAddrPresentPosition, 4);
      if (rp.empty() || !write_all_fd(fd, rp, 10))
      {
        err = "serial sync_read write failed on bus " + bus;
        pos = pos_state_;
        vel = vel_state_;
        return false;
      }

      std::vector<std::uint8_t> rx;
      int received = 0;
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(15);
      while (std::chrono::steady_clock::now() < deadline && received < static_cast<int>(bkv.second.size()))
      {
        struct pollfd pfd {fd, POLLIN, 0};
        int pr = poll(&pfd, 1, 3);
        if (pr > 0 && (pfd.revents & POLLIN))
        {
          std::uint8_t chunk[256];
          ssize_t n = ::read(fd, chunk, sizeof(chunk));
          if (n > 0)
          {
            rx.insert(rx.end(), chunk, chunk + n);
          }
        }
        // Drain all complete valid status frames from rx.
        while (!rx.empty())
        {
          std::size_t start = 0;
          while (start < rx.size() && !(rx[start] == 0xFF))
          {
            ++start;
          }
          if (start > 0) {rx.erase(rx.begin(), rx.begin() + start);}
          if (rx.size() < 4) {break;}
          if (rx[1] != 0xFF) {rx.erase(rx.begin()); continue;}
          while (rx.size() >= 3 && rx[1] == 0xFF && rx[2] == 0xFF)
          {
            rx.erase(rx.begin());  // collapse runs of >=3 0xFF (StatusStreamParser rule)
          }
          if (rx.size() < 4) {break;}
          int len = rx[3];
          if (len < 2 || len > 253) {rx.erase(rx.begin()); continue;}
          const std::size_t frame_sz = static_cast<std::size_t>(len) + 4;
          if (rx.size() < frame_sz) {break;}
          std::vector<std::uint8_t> body(rx.begin() + 2, rx.begin() + frame_sz - 1);
          if (checksum_of(body) != rx[frame_sz - 1])
          {
            rx.erase(rx.begin());
            continue;
          }
          const int sid = rx[2];
          const std::size_t p_len = frame_sz - 6;  // bytes between err and checksum
          auto it = sid_to_idx.find(sid);
          if (it != sid_to_idx.end() && p_len >= 4)
          {
            const std::size_t base = 5;
            const int p0 = rx[base] | (rx[base + 1] << 8);
            const int p1 = rx[base + 2] | (rx[base + 3] << 8);
            const std::size_t j = it->second;
            if (!got[j])
            {
              meas[j] = {decode_sign_mag(p0), decode_sign_mag(p1)};
              got[j] = true;
              ++received;
            }
          }
          rx.erase(rx.begin(), rx.begin() + frame_sz);
        }
      }
    }

    bool all_ok = true;
    for (std::size_t i = 0; i < specs_.size(); ++i)
    {
      if (!got[i])
      {
        all_ok = false;
        continue;  // keep last measured position/velocity (never fabricate zero)
      }
      const auto & s = specs_[i];
      const double p_steps = static_cast<double>(meas[i].first);
      const double v_steps = static_cast<double>(meas[i].second);
      vel_state_[i] = velocity_steps_to_rad_s(v_steps) / s.direction;
      if (s.kind == kCmdStep)
      {
        if (!have_last_raw_[i])
        {
          have_last_raw_[i] = true;
          last_raw_pos_[i] = meas[i].first;
        }
        else
        {
          int d = (meas[i].first - last_raw_pos_[i]) % 4096;
          if (d > 2048) {d -= 4096;}
          if (d < -2048) {d += 4096;}
          pos_state_[i] += (static_cast<double>(d) * s.lead_m_per_rev /
            static_cast<double>(kResolutionSteps)) * s.direction;
          last_raw_pos_[i] = meas[i].first;
        }
      }
      else
      {
        pos_state_[i] = steps_to_revolute_angle(p_steps, s.direction, s.zero_servo_steps);
      }
    }
    pos = pos_state_;
    vel = vel_state_;
    if (!all_ok)
    {
      err = "serial sync_read missing status packets within deadline";
      return false;
    }
    return true;
  }

private:
  std::map<std::string, std::string> bus_ports_;
  int baudrate_;
  double step_chunk_m_;
  std::vector<PhysicalSpec> specs_;
  std::map<std::string, int> fds_;
  std::vector<double> pos_state_, vel_state_, last_cmd_si_;
  std::vector<int> last_raw_pos_;
  std::vector<bool> have_last_raw_;
  bool open_{false};
  bool configured_{false};
};

// ---------------------------------------------------------------------------
// St3215System lifecycle & runtime methods
// ---------------------------------------------------------------------------

St3215System::~St3215System() = default;

double St3215System::steady_now_s() const
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

hardware_interface::CallbackReturn St3215System::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  try
  {
    if (hardware_interface::SystemInterface::on_init(params) !=
      hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }

    const auto & info = params.hardware_info;
    const auto & hp = info.hardware_parameters;
    const std::string transport_kind = get_param_s(hp, "transport", "fake");
    if (transport_kind != "fake" && transport_kind != "serial")
    {
      RCLCPP_ERROR(log_hw(), "unknown transport '%s' (expected 'fake' or 'serial')", transport_kind.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    watchdog_timeout_s_ = get_param_d(hp, "watchdog_timeout_s", 0.2);
    int max_comm_errors = get_param_int(hp, "max_comm_errors", 3);
    if (watchdog_timeout_s_ <= 0.0 || max_comm_errors < 1)
    {
      RCLCPP_ERROR(log_hw(), "invalid watchdog_timeout_s or max_comm_errors");
      return hardware_interface::CallbackReturn::ERROR;
    }
    watchdog_ = std::make_unique<CommandWatchdog>(watchdog_timeout_s_, max_comm_errors);

    const std::size_t n_joints = info.joints.size();
    vals_.clear();
    vals_.reserve(n_joints);
    for (std::size_t i = 0; i < n_joints; ++i)
    {
      vals_.push_back(std::make_unique<JointValues>());
    }

    phys_specs_.clear();
    mimics_.clear();
    std::set<std::pair<std::string, int>> seen_bus_ids;
    std::map<std::string, std::size_t> name_to_joint_idx;
    for (std::size_t i = 0; i < n_joints; ++i)
    {
      name_to_joint_idx[info.joints[i].name] = i;
    }

    for (std::size_t i = 0; i < n_joints; ++i)
    {
      const auto & jinfo = info.joints[i];
      const std::string mimic_of = get_param_s(jinfo.parameters, "mimic_of", "");
      if (!mimic_of.empty())
      {
        if (!jinfo.command_interfaces.empty())
        {
          RCLCPP_ERROR(
            log_hw(), "mirror joint %s must not declare command interfaces",
            jinfo.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
        auto it = name_to_joint_idx.find(mimic_of);
        if (it == name_to_joint_idx.end() || it->second == i)
        {
          RCLCPP_ERROR(log_hw(), "mimic target '%s' invalid for joint %s", mimic_of.c_str(), jinfo.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
        MimicSpec ms;
        ms.joint_idx = i;
        ms.driven_idx = it->second;
        ms.multiplier = get_param_d(jinfo.parameters, "mimic_multiplier", -1.0);
        ms.offset = get_param_d(jinfo.parameters, "mimic_offset", 0.0);
        if (ms.multiplier == 0.0)
        {
          RCLCPP_ERROR(log_hw(), "mimic_multiplier must be nonzero on %s", jinfo.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
        mimics_.push_back(ms);
        continue;
      }

      // Physical servo joint: require explicit servo_id + bus + valid limits.
      if (jinfo.parameters.find("servo_id") == jinfo.parameters.end())
      {
        RCLCPP_ERROR(log_hw(), "physical joint %s missing required servo_id param", jinfo.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      PhysicalSpec ps;
      ps.joint_idx = i;
      ps.servo_id = get_param_int(jinfo.parameters, "servo_id", -1);
      if (ps.servo_id < 0 || ps.servo_id > kMaxServoId)
      {
        RCLCPP_ERROR(log_hw(), "servo_id %d out of range on %s", ps.servo_id, jinfo.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      ps.bus = get_param_s(jinfo.parameters, "bus", "");
      if (ps.bus.empty())
      {
        RCLCPP_ERROR(log_hw(), "physical joint %s missing non-empty bus param", jinfo.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      if (!seen_bus_ids.insert({ps.bus, ps.servo_id}).second)
      {
        RCLCPP_ERROR(
          log_hw(), "duplicate servo id %d on bus %s", ps.servo_id, ps.bus.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }

      std::string mode = get_param_s(jinfo.parameters, "mode", "");
      bool has_pos_ci = false;
      bool has_vel_ci = false;
      for (const auto & ci : jinfo.command_interfaces)
      {
        if (ci.name == hardware_interface::HW_IF_POSITION) {has_pos_ci = true;}
        if (ci.name == hardware_interface::HW_IF_VELOCITY) {has_vel_ci = true;}
      }
      if (mode.empty())
      {
        mode = has_vel_ci ? "velocity" : "position";
      }
      if (mode == "velocity")
      {
        if (!has_vel_ci || has_pos_ci)
        {
          RCLCPP_ERROR(log_hw(), "velocity mode requires velocity command only on %s", jinfo.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
        ps.kind = kCmdVelocity;
      }
      else if (mode == "position" || mode == "step")
      {
        if (!has_pos_ci)
        {
          RCLCPP_ERROR(log_hw(), "position/step mode requires position command on %s", jinfo.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
        ps.kind = (mode == "step") ? kCmdStep : kCmdPosition;
      }
      else
      {
        RCLCPP_ERROR(log_hw(), "unsupported mode '%s' on %s", mode.c_str(), jinfo.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }

      ps.direction = get_param_d(jinfo.parameters, "direction", 1.0);
      ps.soft_lo = get_param_d(jinfo.parameters, "soft_min", -10.0);
      ps.soft_hi = get_param_d(jinfo.parameters, "soft_max", 10.0);
      ps.max_vel = get_param_d(jinfo.parameters, "max_velocity", 3.5);
      ps.lead_m_per_rev = get_param_d(jinfo.parameters, "lead_m_per_rev", 0.005);
      ps.zero_servo_steps = get_param_d(jinfo.parameters, "zero_servo_steps", 2048.0);
      if (!(ps.direction != 0.0) || !(ps.soft_lo < ps.soft_hi) || !(ps.max_vel > 0.0) ||
        !(ps.lead_m_per_rev > 0.0))
      {
        RCLCPP_ERROR(log_hw(), "invalid limits/direction/max_vel on %s", jinfo.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      double init_p = get_param_d(jinfo.parameters, "initial_position", 0.0);
      ps.initial_pos = (ps.kind == kCmdVelocity) ? init_p : clamp_value(init_p, ps.soft_lo, ps.soft_hi);
      phys_specs_.push_back(ps);
    }

    // Validate every mimic target is physical (not another mimic).
    for (const auto & ms : mimics_)
    {
      const auto & dparams = info.joints[ms.driven_idx].parameters;
      auto pit = dparams.find("mimic_of");
      if (pit != dparams.end() && !pit->second.empty())
      {
        RCLCPP_ERROR(
          log_hw(), "chained mimic target %s not allowed",
          info.joints[ms.driven_idx].name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    }

    // Allocate pre-sized physical contiguous arrays (mimics excluded entirely).
    const std::size_t n_phys = phys_specs_.size();
    req_buf_.assign(n_phys, 0.0);
    meas_buf_.assign(n_phys, 0.0);
    lo_buf_.assign(n_phys, 0.0);
    hi_buf_.assign(n_phys, 0.0);
    maxv_buf_.assign(n_phys, 1.0);
    safe_buf_.assign(n_phys, 0.0);
    kind_buf_.assign(n_phys, kCmdPosition);
    rd_pos_.assign(n_phys, 0.0);
    rd_vel_.assign(n_phys, 0.0);
    for (std::size_t p = 0; p < n_phys; ++p)
    {
      lo_buf_[p] = phys_specs_[p].soft_lo;
      hi_buf_[p] = phys_specs_[p].soft_hi;
      maxv_buf_[p] = phys_specs_[p].max_vel;
      kind_buf_[p] = (phys_specs_[p].kind == kCmdVelocity) ? kCmdVelocity : kCmdPosition;
    }

    // Export state/command interface handles backed by stable heap JointValues.
    state_interfaces_.clear();
    command_interfaces_.clear();
    for (std::size_t i = 0; i < n_joints; ++i)
    {
      const auto & jinfo = info.joints[i];
      auto & jv = *vals_[i];
      for (const auto & si : jinfo.state_interfaces)
      {
        double * ptr = nullptr;
        if (si.name == hardware_interface::HW_IF_POSITION) {ptr = &jv.pos;}
        else if (si.name == hardware_interface::HW_IF_VELOCITY) {ptr = &jv.vel;}
        else if (si.name == hardware_interface::HW_IF_EFFORT) {ptr = &jv.eff;}
        if (ptr != nullptr)
        {
          state_interfaces_.emplace_back(jinfo.name, si.name, ptr);
        }
      }
      for (const auto & ci : jinfo.command_interfaces)
      {
        double * ptr = (ci.name == hardware_interface::HW_IF_VELOCITY) ?
          (&jv.vel_cmd) : (&jv.pos_cmd);
        command_interfaces_.emplace_back(jinfo.name, ci.name, ptr);
      }
    }

    if (transport_kind == "fake")
    {
      transport_ = std::make_unique<FakeTransport>();
    }
    else
    {
      const std::string default_port = get_param_s(hp, "serial_port", "");
      const int baudrate = get_param_int(hp, "baudrate", 1000000);
      const double chunk_m = get_param_d(hp, "max_linear_step_m", 0.02);
      std::map<std::string, std::string> bus_ports;
      for (const auto & ps : phys_specs_)
      {
        std::string port = get_param_s(hp, "port_" + ps.bus, default_port);
        bus_ports[ps.bus] = port;
      }
      transport_ = std::make_unique<SerialTransport>(bus_ports, baudrate, chunk_m);
    }
    active_ = false;
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(log_hw(), "on_init exception: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
}

std::vector<hardware_interface::StateInterface> St3215System::export_state_interfaces()
{
  return std::move(state_interfaces_);
}

std::vector<hardware_interface::CommandInterface> St3215System::export_command_interfaces()
{
  return std::move(command_interfaces_);
}

hardware_interface::CallbackReturn St3215System::on_configure(
  const rclcpp_lifecycle::State &)
{
  std::string err;
  if (!transport_ || !transport_->configure(phys_specs_, err) || !transport_->open_bus(err))
  {
    RCLCPP_ERROR(log_hw(), "on_configure transport open failed: %s", err.c_str());
    if (transport_) {transport_->close_bus();}
    return hardware_interface::CallbackReturn::ERROR;
  }

  std::vector<double> init_pos;
  std::vector<double> init_vel;
  if (transport_->read_phys(0.02, init_pos, init_vel, err) &&
    init_pos.size() == phys_specs_.size())
  {
    for (std::size_t p = 0; p < phys_specs_.size(); ++p)
    {
      vals_[phys_specs_[p].joint_idx]->pos = init_pos[p];
      vals_[phys_specs_[p].joint_idx]->vel = init_vel[p];
    }
  }
  else
  {
    for (const auto & ps : phys_specs_)
    {
      vals_[ps.joint_idx]->pos = ps.initial_pos;
      vals_[ps.joint_idx]->vel = 0.0;
    }
  }

  for (auto & v : vals_)
  {
    v->pos_cmd = v->pos;  // safe hold at measured position (never seed)
    v->vel_cmd = 0.0;
  }
  refresh_mimic_states();
  write_seq_ = 0;
  watchdog_->reset_to_hold(write_seq_);
  prev_write_s_ = steady_now_s();
  comm_error_streak_ = 0;
  watchdog_tripped_ = false;
  active_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn St3215System::on_activate(
  const rclcpp_lifecycle::State &)
{
  // Safe reset = hold current measured positions on position joints and zero
  // velocity on wheels; never jump joint targets to seed poses.
  for (const auto & ps : phys_specs_)
  {
    auto & v = *vals_[ps.joint_idx];
    v.pos_cmd = v.pos;
    v.vel_cmd = 0.0;
  }
  watchdog_->reset_to_hold(write_seq_);
  prev_write_s_ = steady_now_s();
  comm_error_streak_ = 0;
  watchdog_tripped_ = false;
  active_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn St3215System::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  // Best-effort safe stop before closing serial: zero wheel velocities and
  // hold measured positions on position joints.
  dispatch_safe(true);
  if (transport_)
  {
    transport_->close_bus();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn St3215System::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  if (transport_)
  {
    transport_->close_bus();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

void St3215System::refresh_mimic_states()
{
  for (const auto & ms : mimics_)
  {
    const auto & drv = *vals_[ms.driven_idx];
    auto & m = *vals_[ms.joint_idx];
    m.pos = mimic_state(drv.pos, ms.multiplier, ms.offset);
    m.vel = mimic_state(drv.vel, ms.multiplier, 0.0);
    m.eff = drv.eff;
  }
}

int St3215System::safe_bus_commands(bool force_trip)
{
  const std::size_t n_phys = phys_specs_.size();
  for (std::size_t p = 0; p < n_phys; ++p)
  {
    const auto & v = *vals_[phys_specs_[p].joint_idx];
    req_buf_[p] = (phys_specs_[p].kind == kCmdVelocity) ? v.vel_cmd : v.pos_cmd;
    meas_buf_[p] = v.pos;
  }
  return compute_safe_commands(
    req_buf_.data(), meas_buf_.data(), lo_buf_.data(), hi_buf_.data(),
    maxv_buf_.data(), kind_buf_.data(), static_cast<int>(n_phys),
    force_trip ? 1 : 0, safe_buf_.data());
}

bool St3215System::dispatch_safe(bool force_trip)
{
  if (safe_bus_commands(force_trip) != static_cast<int>(phys_specs_.size()))
  {
    return false;
  }
  std::string werr;
  const bool wok = transport_ && transport_->write_phys(safe_buf_, werr);
  return wok;
}

hardware_interface::return_type St3215System::read(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  double dt_s = period.seconds();
  if (!(dt_s > 0.0) || !std::isfinite(dt_s))
  {
    dt_s = 0.02;
  }
  std::string err;
  const bool rok = transport_ && transport_->read_phys(dt_s, rd_pos_, rd_vel_, err);
  if (rok && rd_pos_.size() == phys_specs_.size())
  {
    for (std::size_t p = 0; p < phys_specs_.size(); ++p)
    {
      vals_[phys_specs_[p].joint_idx]->pos = rd_pos_[p];
      vals_[phys_specs_[p].joint_idx]->vel = rd_vel_[p];
    }
    refresh_mimic_states();
    comm_error_streak_ = 0;
  }
  else
  {
    // Failed serial read keeps last measured positions and feeds comm-error
    // streak; watchdog in write() trips to safe hold when threshold reached.
    ++comm_error_streak_;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type St3215System::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_)
  {
    return hardware_interface::return_type::OK;
  }
  const double now = steady_now_s();
  ++write_seq_;
  auto wd_dec = watchdog_->update(now, prev_write_s_, write_seq_, comm_error_streak_);
  prev_write_s_ = now;

  const bool force_safe = (!wd_dec.allowed || wd_dec.tripped);
  if (wd_dec.tripped && !watchdog_tripped_)
  {
    RCLCPP_ERROR(
      log_hw(), "STS3215 watchdog tripped -> latching zero wheel velocity + measured-position hold");
  }
  watchdog_tripped_ = wd_dec.tripped;

  if (!dispatch_safe(force_safe))
  {
    ++comm_error_streak_;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace robot_sts3215_hardware


PLUGINLIB_EXPORT_CLASS(
  robot_sts3215_hardware::St3215System, hardware_interface::SystemInterface)
