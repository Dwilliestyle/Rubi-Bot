#include "rubibot_firmware/rubi_interface.hpp"

#include <cmath>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/logging.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace
{
constexpr double kTwoPi = 2.0 * M_PI;
constexpr int kMaxDrainLines = 10;   // cap on extra lines read per cycle
auto const hwiLogger = rclcpp::get_logger("RubiInterface");
}  // namespace

namespace rubibot_firmware
{

hardware_interface::CallbackReturn RubiInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto & info = params.hardware_info;

  // Read <hardware><param name="...">...</param> values from the URDF,
  // falling back to the defaults set in the header if a key is missing.
  auto get_param = [&info](const std::string & key, const std::string & fallback) {
      auto it = info.hardware_parameters.find(key);
      return it != info.hardware_parameters.end() ? it->second : fallback;
    };

  device_ = get_param("device", device_);
  baud_rate_ = std::stoi(get_param("baud_rate", std::to_string(baud_rate_)));
  timeout_ms_ = std::stoi(get_param("timeout_ms", std::to_string(timeout_ms_)));
  ticks_per_rev_ = std::stod(get_param("ticks_per_rev", std::to_string(ticks_per_rev_)));
  loop_rate_hz_ = std::stod(get_param("loop_rate_hz", std::to_string(loop_rate_hz_)));

  if (info_.joints.size() != 2) {
    RCLCPP_ERROR(hwiLogger, "RubiInterface expects exactly 2 joints, got %zu.",
      info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Each joint: one velocity command interface, position + velocity state.
  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1) {
      RCLCPP_ERROR(hwiLogger, "Joint '%s' must have exactly 1 command interface.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY) {
      RCLCPP_ERROR(hwiLogger, "Joint '%s' command interface must be velocity.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (joint.state_interfaces.size() != 2) {
      RCLCPP_ERROR(hwiLogger, "Joint '%s' must have position + velocity state interfaces.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // Match joints by name so the order in the xacro doesn't matter.
  bool found_left = false, found_right = false;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto & name = info_.joints[i].name;
    if (name.find("left") != std::string::npos) {
      left_idx_ = i;
      found_left = true;
    } else if (name.find("right") != std::string::npos) {
      right_idx_ = i;
      found_right = true;
    }
  }
  if (!found_left || !found_right) {
    RCLCPP_ERROR(hwiLogger, "Need one joint with 'left' and one with 'right' in its name.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(hwiLogger, "Left joint: '%s', right joint: '%s', ticks/rev: %.1f",
    info_.joints[left_idx_].name.c_str(),
    info_.joints[right_idx_].name.c_str(),
    ticks_per_rev_);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RubiInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!serial_.open(device_, baud_rate_)) {
    RCLCPP_ERROR(hwiLogger, "Failed to open serial port '%s' at %d baud.",
      device_.c_str(), baud_rate_);
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(hwiLogger, "Opened '%s' at %d baud.", device_.c_str(), baud_rate_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RubiInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  serial_.close();
  RCLCPP_INFO(hwiLogger, "Closed '%s'.", device_.c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RubiInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  cmd_vel_left_ = 0.0;
  cmd_vel_right_ = 0.0;
  pos_left_ = 0.0;
  pos_right_ = 0.0;
  vel_left_ = 0.0;
  vel_right_ = 0.0;
  have_last_ticks_ = false;

  // Make sure the board starts stopped, not holding a stale command.
  serial_.write_line("V 0 0");

  RCLCPP_INFO(hwiLogger, "RubiInterface activated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RubiInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Stop the motors but keep the port open; on_cleanup() closes it.
  serial_.write_line("V 0 0");
  RCLCPP_INFO(hwiLogger, "RubiInterface deactivated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RubiInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_interfaces.emplace_back(
    info_.joints[left_idx_].name, hardware_interface::HW_IF_POSITION, &pos_left_);
  state_interfaces.emplace_back(
    info_.joints[left_idx_].name, hardware_interface::HW_IF_VELOCITY, &vel_left_);
  state_interfaces.emplace_back(
    info_.joints[right_idx_].name, hardware_interface::HW_IF_POSITION, &pos_right_);
  state_interfaces.emplace_back(
    info_.joints[right_idx_].name, hardware_interface::HW_IF_VELOCITY, &vel_right_);
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> RubiInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  command_interfaces.emplace_back(
    info_.joints[left_idx_].name, hardware_interface::HW_IF_VELOCITY, &cmd_vel_left_);
  command_interfaces.emplace_back(
    info_.joints[right_idx_].name, hardware_interface::HW_IF_VELOCITY, &cmd_vel_right_);
  return command_interfaces;
}

bool RubiInterface::parse_feedback(const std::string & line, long & left_ticks, long & right_ticks)
{
  std::istringstream iss(line);
  return static_cast<bool>(iss >> left_ticks >> right_ticks);
}

hardware_interface::return_type RubiInterface::read(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  // Wait up to timeout_ms_ for one line, then drain anything else queued
  // so we always use the newest reading instead of falling behind.
  std::string line;
  if (!serial_.read_line(line, timeout_ms_)) {
    return hardware_interface::return_type::OK;  // no data: keep last state
  }
  std::string newer;
  for (int i = 0; i < kMaxDrainLines && serial_.read_line(newer, 1); ++i) {
    line = newer;
  }

  long left_ticks = 0, right_ticks = 0;
  if (!parse_feedback(line, left_ticks, right_ticks)) {
    RCLCPP_WARN(hwiLogger, "Bad feedback line: '%s'", line.c_str());
    return hardware_interface::return_type::OK;
  }

  const double rad_per_tick = kTwoPi / ticks_per_rev_;
  const double new_pos_left = left_ticks * rad_per_tick;
  const double new_pos_right = right_ticks * rad_per_tick;

  // Velocity over the time since the last *good* reading, not the
  // controller period — avoids spikes after a missed cycle.
  if (have_last_ticks_) {
    const double dt = (time - last_read_time_).seconds();
    if (dt > 0.0) {
      vel_left_ = (new_pos_left - pos_left_) / dt;
      vel_right_ = (new_pos_right - pos_right_) / dt;
    }
  }

  pos_left_ = new_pos_left;
  pos_right_ = new_pos_right;
  last_ticks_left_ = left_ticks;
  last_ticks_right_ = right_ticks;
  last_read_time_ = time;
  have_last_ticks_ = true;

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RubiInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Protocol: "V <left_rad_s> <right_rad_s>\n"
  std::ostringstream oss;
  oss << "V " << cmd_vel_left_ << " " << cmd_vel_right_;
  if (!serial_.write_line(oss.str())) {
    RCLCPP_ERROR(hwiLogger, "Serial write failed.");
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace rubibot_firmware

PLUGINLIB_EXPORT_CLASS(rubibot_firmware::RubiInterface, hardware_interface::SystemInterface)