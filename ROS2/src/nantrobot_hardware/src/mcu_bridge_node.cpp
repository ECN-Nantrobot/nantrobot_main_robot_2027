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
      clock_sync(this->settings.sync_reply_timeout, this->settings.sync_request_retries) {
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
  this->rotate_action_server = rclcpp_action::create_server<RotateGripper>(
      this, this->settings.rotate_action,
      [this](const rclcpp_action::GoalUUID &,
             std::shared_ptr<const RotateGripper::Goal> goal) {
        return this->receive_gripper_goal(*goal);
      },
      [](const std::shared_ptr<GripperGoalHandle> &) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GripperGoalHandle> &handle) {
        this->accept_gripper_goal(handle);
      });
  this->suction_service = this->create_service<SetSuction>(
      this->settings.suction_service,
      [this](std::shared_ptr<rmw_request_id_t> header,
             std::shared_ptr<SetSuction::Request> request) {
        this->receive_suction_request(header, *request);
      });
  this->game_lock_subscription = this->create_subscription<std_msgs::msg::Bool>(
      this->settings.game_lock_topic, 10,
      [this](const std_msgs::msg::Bool &msg) { this->receive_game_lock(msg.data); });
  for (std::size_t cup = 0; cup < suction_cups; ++cup)
    this->suction_state_publishers[cup] = this->create_publisher<std_msgs::msg::Bool>(
        this->settings.suction_namespace + "/suction_" + std::to_string(cup) + "/state", 10);
  this->joint_state_publisher =
      this->create_publisher<sensor_msgs::msg::JointState>(
          this->settings.joint_topic, 10);
  this->imu_publisher = this->create_publisher<sensor_msgs::msg::Imu>(
      this->settings.imu_topic, 10);
  this->drive_fault_publisher = this->create_publisher<std_msgs::msg::Bool>(
      this->settings.fault_namespace + "/drive", 10);
  this->imu_fault_publisher = this->create_publisher<std_msgs::msg::Bool>(
      this->settings.fault_namespace + "/imu", 10);
  this->gripper_fault_publisher = this->create_publisher<std_msgs::msg::Bool>(
      this->settings.fault_namespace + "/gripper", 10);
  this->sync_fault_publisher = this->create_publisher<std_msgs::msg::Bool>(
      this->settings.fault_namespace + "/sync", 10);
  // Never cancelled, so the faults stay raised while the MCU is away.
  this->fault_timer = this->create_wall_timer(
      this->settings.fault_period, [this] { this->publish_faults(); });
  this->drive_timer = this->create_wall_timer(
      this->settings.drive_command_period, [this] { this->send_drive_command(); });
  this->gripper_timer = this->create_wall_timer(
      this->settings.gripper_command_period, [this] { this->send_gripper_command(); });
  this->serial_read_timer = this->create_wall_timer(
      std::chrono::milliseconds(2), [this] { this->read_serial(); });
  this->time_sync_timer =
      this->create_wall_timer(this->settings.sync_request_period, [this] {
        if (this->connected_since && !clock_sync.awaiting_reply())
          this->request_time_sync();
      });
  this->status_timer =
      this->create_wall_timer(std::chrono::seconds(1), [this] {
        publish_diagnostics();
        if (!this->connected_since)
          this->open_serial();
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
