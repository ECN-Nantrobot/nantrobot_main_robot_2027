#include <memory>

#include <rclcpp/logging.hpp>
#include <stdexcept>

#include "bridge_node.hpp"
#include "protocol.hpp"
#include "rclcpp/rclcpp.hpp"

namespace nantrobot_hardware::mcu {

McuBridgeNode::McuBridgeNode()
    : Node("mcu_bridge"), settings(this->load_settings()),
      encoder(this->settings.protocol_version),
      decoder(this->settings.protocol_version),
      clock_sync(this->settings.sync_timeout) {
  if (!this->configure_serial())
    return;

  diagnostics = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10);
  this->command_subscription =
      this->create_subscription<geometry_msgs::msg::TwistStamped>(
          this->settings.cmd_topic, rclcpp::QoS(1),
          [this](const geometry_msgs::msg::TwistStamped &msg) {
            this->receive_command(msg);
          });
  this->gripper_command_subscription =
      this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
          this->settings.gripper_topic, rclcpp::QoS(1),
          [this](const trajectory_msgs::msg::JointTrajectory &msg) {
            this->receive_gripper_target(msg);
          });
  this->suction_command_subscription =
      this->create_subscription<std_msgs::msg::Bool>(
          this->settings.suction_topic, rclcpp::QoS(1),
          [this](const std_msgs::msg::Bool &msg) {
            this->receive_suction_command(msg);
          });
  this->joint_state_publisher =
      this->create_publisher<sensor_msgs::msg::JointState>(
          this->settings.joint_topic, 10);
  this->imu_publisher = this->create_publisher<sensor_msgs::msg::Imu>(
      this->settings.imu_topic, 10);
  this->suction_state_publisher = this->create_publisher<std_msgs::msg::Bool>(
      this->settings.suction_state_topic, 10);
  this->command_timer =
      this->create_wall_timer(this->settings.command_period, [this] {
        this->send_drive_command();
        this->send_gripper_command();
      });
  this->serial_read_timer = this->create_wall_timer(
      std::chrono::milliseconds(2), [this] { this->read_serial(); });
  this->time_sync_timer =
      this->create_wall_timer(std::chrono::seconds(1), [this] {
        publish_diagnostics();
        if (!this->connected_since)
          this->open_serial();
        else if (!clock_sync.awaiting_reply())
          this->request_time_sync();
      });
  this->open_serial();
}

bool McuBridgeNode::is_command_fresh(const rclcpp::Time &stamp,
                                     std::chrono::milliseconds timeout) const {
  const auto age = (this->now() - stamp).to_chrono<std::chrono::nanoseconds>();
  return age.count() >= 0 && age <= timeout;
}

void McuBridgeNode::request_time_sync() {
  this->write_frame(
      this->encoder.encode(this->clock_sync.start_request(this->now())));
}

std::optional<rclcpp::Time> McuBridgeNode::sample_stamp(std::uint32_t boot_id,
                                                        std::uint64_t time_us) {
  const auto result =
      this->clock_sync.to_ros_time(boot_id, time_us, this->now());
  if (result.request_sync)
    this->request_time_sync();
  return result.stamp;
}

} // namespace nantrobot_hardware::mcu

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<nantrobot_hardware::mcu::McuBridgeNode>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("mcu_bridge"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
