#ifndef MOBILE_BASE_HARDWARE__MOBILE_BASE_SYSTEM_HPP_
#define MOBILE_BASE_HARDWARE__MOBILE_BASE_SYSTEM_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

#include "mobile_base_hardware/serial_transport.hpp"
#include "mobile_base_hardware/visibility_control.h"

namespace mobile_base_hardware
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class MobileBaseSystem final : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(MobileBaseSystem)

  MOBILE_BASE_HARDWARE_PUBLIC
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

  MOBILE_BASE_HARDWARE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  MOBILE_BASE_HARDWARE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  MOBILE_BASE_HARDWARE_PUBLIC
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  MOBILE_BASE_HARDWARE_PUBLIC
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  MOBILE_BASE_HARDWARE_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  MOBILE_BASE_HARDWARE_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool validate_joint_layout() const;
  std::array<double, 4> command_rad_s_to_rpm() const;
  void zero_state_and_command();
  void send_stop_packet();

  std::vector<double> hw_commands_;
  std::vector<double> hw_states_position_;
  std::vector<double> hw_states_velocity_;

  std::string serial_port_{"/dev/ttyUSB0"};
  int baud_rate_{115200};
  char mode_char_{'v'};
  double command_scale_{1.0};
  double feedback_scale_{1.0};
  double tx_rate_hz_{20.0};
  std::size_t write_counter_{0};
  std::chrono::steady_clock::time_point last_tx_time_{};
  std::vector<uint8_t> rx_buffer_;
  SerialTransport serial_;
};

}  // namespace mobile_base_hardware

#endif  // MOBILE_BASE_HARDWARE__MOBILE_BASE_SYSTEM_HPP_
