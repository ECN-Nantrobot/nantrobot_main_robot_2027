#include "bridge_node.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace nantrobot_hardware::mcu {
namespace {
using namespace drivers::serial_driver;

SerialPortConfig serial_config(rclcpp::Node &node) {
  const auto baud = node.declare_parameter<std::int64_t>("baud_rate", 460800);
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

std::chrono::nanoseconds timer_period(rclcpp::Node &node, const char *name, double fallback) {
  const auto rate = node.declare_parameter<double>(name, fallback);
  const auto period_ns = 1e9 / rate;
  if (!std::isfinite(period_ns) || period_ns < 1 ||
      period_ns >= static_cast<double>(INT64_MAX))
    throw std::invalid_argument(std::string(name) + " must yield a positive timer period");
  return std::chrono::nanoseconds(static_cast<std::int64_t>(period_ns));
}

std::chrono::milliseconds positive_timeout(rclcpp::Node &node, const char *name, int fallback) {
  const auto value = node.declare_parameter<int>(name, fallback);
  if (value <= 0)
    throw std::invalid_argument(std::string(name) + " must be positive");
  return std::chrono::milliseconds(value);
}

unsigned retry_count(rclcpp::Node &node, const char *name, int fallback) {
  const auto value = node.declare_parameter<int>(name, fallback);
  if (value < 0)
    throw std::invalid_argument(std::string(name) + " must not be negative");
  return static_cast<unsigned>(value);
}

double positive_value(rclcpp::Node &node, const char *name, double fallback) {
  const auto value = node.declare_parameter<double>(name, fallback);
  if (!std::isfinite(value) || value <= 0)
    throw std::invalid_argument(std::string(name) + " must be positive");
  return value;
}

std::string serial_device(rclcpp::Node &node) {
  const auto port = node.declare_parameter<std::string>("serial_port", "/dev/serial0");
  const auto by_id = node.declare_parameter<std::string>("serial_by_id", "");
  return port.empty() ? by_id : port;
}
} // namespace

McuBridgeNode::Settings McuBridgeNode::load_settings() {
  return {
      protocol_version(*this),
      timer_period(*this, "drive_command_rate_hz", 50.0),
      timer_period(*this, "gripper_command_rate_hz", 20.0),
      positive_timeout(*this, "cmd_vel_timeout_ms", 200),
      positive_timeout(*this, "drive_feedback_timeout_ms", 100),
      positive_timeout(*this, "gripper_feedback_timeout_ms", 250),
      positive_timeout(*this, "imu_feedback_timeout_ms", 50),
      positive_timeout(*this, "gripper_goal_timeout_ms", 500),
      positive_timeout(*this, "suction_confirm_timeout_ms", 250),
      timer_period(*this, "sync_request_rate_hz", 0.1),
      timer_period(*this, "fault_rate_hz", 10.0),
      positive_timeout(*this, "sync_feedback_timeout_ms", 100),
      retry_count(*this, "sync_request_retries", 3),
      positive_value(*this, "gripper_goal_tolerance_rad", 0.02),
      this->declare_parameter<std::string>("imu_frame", "imu_frame"),
      this->declare_parameter<std::string>("left_wheel_joint", "left_wheel_joint"),
      this->declare_parameter<std::string>("right_wheel_joint", "right_wheel_joint"),
      this->declare_parameter<std::string>("gripper_rotation_joint", "gripper_rotation_joint"),
      this->declare_parameter<std::string>("cmd_vel_topic", "/control/cmd_vel"),
      this->declare_parameter<std::string>("rotate_gripper_action", "/control/gripper/rotate"),
      this->declare_parameter<std::string>("set_suction_service", "/control/gripper/set_suction"),
      this->declare_parameter<std::string>("suction_namespace", "/control/gripper"),
      this->declare_parameter<std::string>("joint_states_topic", "/joint_states"),
      this->declare_parameter<std::string>("imu_topic", "/imu/data_raw"),
      this->declare_parameter<std::string>("fault_namespace", "/hardware/fault"),
      this->declare_parameter<std::string>("game_lock_topic", "/control/lock/game_on"),
      serial_device(*this),
      serial_config(*this)};
}

} // namespace nantrobot_hardware::mcu
