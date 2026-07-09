#include "mobile_base_hardware/mobile_base_system.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

#include "mobile_base_hardware/protocol.hpp"

namespace mobile_base_hardware
{

namespace
{
constexpr std::size_t kWheelCount = 4;
constexpr double kTwoPi = 2.0 * M_PI;
constexpr std::size_t kStatePacketSize = sizeof(WheelStatePacket);

bool is_single_char_string(const std::string & value)
{
  return value.size() == 1;
}
}  // namespace

CallbackReturn MobileBaseSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  if (!validate_joint_layout()) {
    return CallbackReturn::ERROR;
  }

  hw_commands_.assign(info_.joints.size(), 0.0);
  hw_states_position_.assign(info_.joints.size(), 0.0);
  hw_states_velocity_.assign(info_.joints.size(), 0.0);
  rx_buffer_.clear();

  const auto serial_port_it = info_.hardware_parameters.find("serial_port");
  if (serial_port_it != info_.hardware_parameters.end()) {
    serial_port_ = serial_port_it->second;
  }

  const auto baud_rate_it = info_.hardware_parameters.find("baud_rate");
  if (baud_rate_it != info_.hardware_parameters.end()) {
    baud_rate_ = std::stoi(baud_rate_it->second);
  }

  const auto mode_char_it = info_.hardware_parameters.find("mode_char");
  if (mode_char_it != info_.hardware_parameters.end() &&
      is_single_char_string(mode_char_it->second))
  {
    mode_char_ = mode_char_it->second[0];
  }

  const auto command_scale_it = info_.hardware_parameters.find("command_scale");
  if (command_scale_it != info_.hardware_parameters.end()) {
    command_scale_ = std::stod(command_scale_it->second);
  }

  const auto feedback_scale_it = info_.hardware_parameters.find("feedback_scale");
  if (feedback_scale_it != info_.hardware_parameters.end()) {
    feedback_scale_ = std::stod(feedback_scale_it->second);
  }

  const auto tx_rate_it = info_.hardware_parameters.find("tx_rate_hz");
  if (tx_rate_it != info_.hardware_parameters.end()) {
    tx_rate_hz_ = std::stod(tx_rate_it->second);
  }

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> MobileBaseSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  state_interfaces.reserve(info_.joints.size() * 2);

  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_position_[i]);
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_states_velocity_[i]);
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> MobileBaseSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  command_interfaces.reserve(info_.joints.size());

  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    command_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]);
  }

  return command_interfaces;
}

CallbackReturn MobileBaseSystem::on_activate(const rclcpp_lifecycle::State &)
{
  zero_state_and_command();
  write_counter_ = 0;
  last_tx_time_ = std::chrono::steady_clock::time_point {};
  rx_buffer_.clear();

  if (!serial_.open_port(serial_port_, baud_rate_)) {
    RCLCPP_ERROR(
      rclcpp::get_logger("MobileBaseSystem"),
      "Failed to open serial port %s at %d baud",
      serial_port_.c_str(), baud_rate_);
    return CallbackReturn::ERROR;
  }

  send_stop_packet();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MobileBaseSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  send_stop_packet();
  serial_.close_port();
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type MobileBaseSystem::read(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  const double dt = std::max(0.0, period.seconds());
  std::array<uint8_t, 64> read_buffer {};
  const ssize_t bytes_read = serial_.read_bytes(read_buffer.data(), read_buffer.size());

  if (bytes_read > 0) {
    rx_buffer_.insert(rx_buffer_.end(), read_buffer.begin(), read_buffer.begin() + bytes_read);

    while (rx_buffer_.size() >= kStatePacketSize) {
      auto packet_start = std::find(rx_buffer_.begin(), rx_buffer_.end(), static_cast<uint8_t>('s'));
      if (packet_start == rx_buffer_.end()) {
        rx_buffer_.clear();
        break;
      }

      if (packet_start != rx_buffer_.begin()) {
        rx_buffer_.erase(rx_buffer_.begin(), packet_start);
      }

      if (rx_buffer_.size() < kStatePacketSize) {
        break;
      }

      WheelStatePacket packet {};
      std::memcpy(&packet, rx_buffer_.data(), sizeof(packet));
      rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + kStatePacketSize);

      if (!is_state_packet(packet)) {
        continue;
      }

      const std::array<double, 4> state_velocity_rad_s {
        feedback_scale_ * static_cast<double>(packet.velocity_feedback[0]) * kTwoPi / 60.0,  // FL
        feedback_scale_ * static_cast<double>(packet.velocity_feedback[2]) * kTwoPi / 60.0,  // FR
        feedback_scale_ * static_cast<double>(packet.velocity_feedback[1]) * kTwoPi / 60.0,  // RL
        feedback_scale_ * static_cast<double>(packet.velocity_feedback[3]) * kTwoPi / 60.0   // RR
      };

      for (std::size_t i = 0; i < kWheelCount; ++i) {
        hw_states_velocity_[i] = state_velocity_rad_s[i];
        hw_states_position_[i] += state_velocity_rad_s[i] * dt;
      }
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MobileBaseSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!serial_.is_open()) {
    return hardware_interface::return_type::ERROR;
  }

  const auto now = std::chrono::steady_clock::now();
  const double min_period_s = tx_rate_hz_ > 0.0 ? (1.0 / tx_rate_hz_) : 0.0;
  if (last_tx_time_.time_since_epoch().count() != 0 && min_period_s > 0.0) {
    const std::chrono::duration<double> elapsed = now - last_tx_time_;
    if (elapsed.count() < min_period_s) {
      return hardware_interface::return_type::OK;
    }
  }

  const auto wheel_commands_rpm = command_rad_s_to_rpm();
  const auto packet = make_packet(mode_char_, wheel_commands_rpm);

  const bool ok = serial_.write_bytes(
    reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));

  if (!ok) {
    RCLCPP_ERROR(
      rclcpp::get_logger("MobileBaseSystem"),
      "Serial write failed on %s",
      serial_port_.c_str());
    return hardware_interface::return_type::ERROR;
  }

  last_tx_time_ = now;
  ++write_counter_;
  if (write_counter_ % 20 == 0) {
    RCLCPP_INFO(
      rclcpp::get_logger("MobileBaseSystem"),
      "TX mode=%c rpm=[%.2f %.2f %.2f %.2f]",
      mode_char_,
      wheel_commands_rpm[0],
      wheel_commands_rpm[1],
      wheel_commands_rpm[2],
      wheel_commands_rpm[3]);
  }

  return hardware_interface::return_type::OK;
}

bool MobileBaseSystem::validate_joint_layout() const
{
  if (info_.joints.size() != kWheelCount) {
    RCLCPP_FATAL(
      rclcpp::get_logger("MobileBaseSystem"),
      "Expected %zu wheel joints in ros2_control, got %zu",
      kWheelCount, info_.joints.size());
    return false;
  }

  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("MobileBaseSystem"),
        "Joint %s must expose exactly one velocity command interface",
        joint.name.c_str());
      return false;
    }

    if (joint.state_interfaces.size() != 2) {
      RCLCPP_FATAL(
        rclcpp::get_logger("MobileBaseSystem"),
        "Joint %s must expose position and velocity state interfaces",
        joint.name.c_str());
      return false;
    }

    const bool has_position = std::any_of(
      joint.state_interfaces.begin(), joint.state_interfaces.end(),
      [](const auto & state_interface) {
        return state_interface.name == hardware_interface::HW_IF_POSITION;
      });
    const bool has_velocity = std::any_of(
      joint.state_interfaces.begin(), joint.state_interfaces.end(),
      [](const auto & state_interface) {
        return state_interface.name == hardware_interface::HW_IF_VELOCITY;
      });

    if (!has_position || !has_velocity) {
      RCLCPP_FATAL(
        rclcpp::get_logger("MobileBaseSystem"),
        "Joint %s must expose both position and velocity state interfaces",
        joint.name.c_str());
      return false;
    }
  }

  return true;
}

std::array<double, 4> MobileBaseSystem::command_rad_s_to_rpm() const
{
  std::array<double, 4> wheel_commands_rpm {};

  // Actual motor wiring discovered from direct wheel tests is [FL, RL, FR, RR], while
  // ros2_control joint order is [FL, FR, RL, RR].
  wheel_commands_rpm[0] = command_scale_ * hw_commands_[0] * 60.0 / kTwoPi;  // FL
  wheel_commands_rpm[1] = command_scale_ * hw_commands_[2] * 60.0 / kTwoPi;  // RL
  wheel_commands_rpm[2] = command_scale_ * hw_commands_[1] * 60.0 / kTwoPi;  // FR
  wheel_commands_rpm[3] = command_scale_ * hw_commands_[3] * 60.0 / kTwoPi;  // RR

  return wheel_commands_rpm;
}

void MobileBaseSystem::zero_state_and_command()
{
  std::fill(hw_commands_.begin(), hw_commands_.end(), 0.0);
  std::fill(hw_states_position_.begin(), hw_states_position_.end(), 0.0);
  std::fill(hw_states_velocity_.begin(), hw_states_velocity_.end(), 0.0);
}

void MobileBaseSystem::send_stop_packet()
{
  if (!serial_.is_open()) {
    return;
  }

  const std::array<double, 4> stop_rpm {0.0, 0.0, 0.0, 0.0};
  const auto packet = make_packet(mode_char_, stop_rpm);
  serial_.write_bytes(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
}

}  // namespace mobile_base_hardware

PLUGINLIB_EXPORT_CLASS(
  mobile_base_hardware::MobileBaseSystem, hardware_interface::SystemInterface)
