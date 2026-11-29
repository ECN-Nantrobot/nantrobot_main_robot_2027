#include "bridge_node.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace nantrobot_hardware::mcu {
namespace {
using namespace drivers::serial_driver;

SerialPortConfig serial_config(rclcpp::Node &node) {
  const auto baud = node.declare_parameter<std::int64_t>("baud_rate", 115200);
  const auto bits = node.declare_parameter<int>("data_bits", 8);
  const auto parity_name =
      node.declare_parameter<std::string>("parity", "none");
  const auto stops = node.declare_parameter<int>("stop_bits", 1);
  if (baud <= 0 || baud > std::numeric_limits<std::uint32_t>::max())
    throw std::invalid_argument("baud_rate must be a positive 32-bit value");
  if (bits != 8)
    throw std::invalid_argument("The MCU protocol requires 8 data bits");
  if (stops != 1 && stops != 2)
    throw std::invalid_argument("stop_bits must be 1 or 2");
  Parity parity = Parity::NONE;
  if (parity_name == "odd")
    parity = Parity::ODD;
  else if (parity_name == "even")
    parity = Parity::EVEN;
  else if (parity_name != "none")
    throw std::invalid_argument("parity must be none, odd, or even");
  return {static_cast<std::uint32_t>(baud), FlowControl::NONE, parity,
          stops == 1 ? StopBits::ONE : StopBits::TWO};
}

std::uint8_t protocol_version(rclcpp::Node &node) {
  const auto value = node.declare_parameter<int>("protocol_version", 1);
  if (value < 0 || value > 255)
    throw std::invalid_argument("protocol_version must fit in one byte");
  return static_cast<std::uint8_t>(value);
}

std::chrono::nanoseconds command_period(rclcpp::Node &node) {
  const auto rate = node.declare_parameter<double>("command_rate_hz", 25.0);
  const auto period_ns = 1e9 / rate;
  if (!std::isfinite(period_ns) || period_ns < 1 ||
      period_ns >= static_cast<double>(INT64_MAX))
    throw std::invalid_argument(
        "command_rate_hz must yield a positive timer period");
  return std::chrono::nanoseconds(static_cast<std::int64_t>(period_ns));
}

std::chrono::milliseconds positive_timeout(rclcpp::Node &node, const char *name, int fallback) {
  const auto value = node.declare_parameter<int>(name, fallback);
  if (value <= 0)
    throw std::invalid_argument(std::string(name) + " must be positive");
  return std::chrono::milliseconds(value);
}
} // namespace

McuBridgeNode::Settings McuBridgeNode::load_settings() {
  return {
      protocol_version(*this),
      command_period(*this),
      positive_timeout(*this, "command_timeout_ms", 200),
      positive_timeout(*this, "gripper_command_timeout_ms", 200),
      positive_timeout(*this, "drive_feedback_timeout_ms", 100),
      positive_timeout(*this, "gripper_feedback_timeout_ms", 200),
      positive_timeout(*this, "sync_timeout_ms", 3000),
      this->declare_parameter<std::string>("imu_frame", "imu_frame"),
      this->declare_parameter<std::string>("left_wheel_joint", "left_wheel_joint"),
      this->declare_parameter<std::string>("right_wheel_joint", "right_wheel_joint"),
      this->declare_parameter<std::string>("gripper_lift_joint", "gripper_lift_joint"),
      this->declare_parameter<std::string>("gripper_rotation_joint", "gripper_rotation_joint"),
      this->declare_parameter<std::string>("cmd_vel_topic", "/control/cmd_vel"),
      this->declare_parameter<std::string>("gripper_command_topic", "/control/gripper/joint_trajectory"),
      this->declare_parameter<std::string>("suction_command_topic", "/control/gripper/suction"),
      this->declare_parameter<std::string>("suction_state_topic", "/control/gripper/suction_state"),
      this->declare_parameter<std::string>("joint_states_topic", "/joint_states"),
      this->declare_parameter<std::string>("imu_topic", "/imu/data_raw"),
      this->declare_parameter<std::string>("serial_by_id", ""),
      serial_config(*this)};
}

} // namespace nantrobot_hardware::mcu
