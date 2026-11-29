#include "bridge_node.hpp"

#include <cmath>
#include <limits>

namespace nantrobot_hardware::mcu {

void McuBridgeNode::receive_command(
    const geometry_msgs::msg::TwistStamped &command) {
  if (!drive_available())
    return;
  const auto &stamp = command.header.stamp;
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000 ||
      (stamp.sec == 0 && stamp.nanosec == 0) ||
      rclcpp::Time(stamp) < commands_since)
    return;
  const auto representable = [](double v) {
    return std::isfinite(v) && std::abs(v) <= std::numeric_limits<float>::max();
  };
  if (!this->is_command_fresh(rclcpp::Time(stamp),
                              this->settings.command_timeout) ||
      !representable(command.twist.linear.x) ||
      !representable(command.twist.angular.z))
    return;
  if (this->latest_command &&
      std::chrono::steady_clock::now() - this->command_received_at <=
          this->settings.command_timeout &&
      rclcpp::Time(stamp) < rclcpp::Time(this->latest_command->header.stamp))
    return;
  this->latest_command = command;
  this->command_received_at = std::chrono::steady_clock::now();
}

void McuBridgeNode::send_drive_command() {
  if (!this->connected_since)
    return;
  DriveCommand drive{this->command_sequence++, 0, 0, 0};
  if (!feedback_timeout_reported &&
      std::chrono::steady_clock::now() - feedback_received_at >=
          settings.feedback_timeout) {
    feedback_timeout_reported = true;
    publish_diagnostics();
  }
  if (!drive_available())
    latest_command.reset();
  if (this->latest_command) {
    if (this->is_command_fresh(rclcpp::Time(this->latest_command->header.stamp),
                               this->settings.command_timeout) &&
        std::chrono::steady_clock::now() - this->command_received_at <=
            this->settings.command_timeout) {
      drive.speed_mps =
          static_cast<float>(this->latest_command->twist.linear.x);
      drive.yaw_rate_radps =
          static_cast<float>(this->latest_command->twist.angular.z);
      drive.status = drive_command_flags::permit_drive;
    } else {
      this->latest_command.reset();
    }
  }
  this->write_frame(this->encoder.encode(drive));
}

void McuBridgeNode::publish_drive_feedback(const DriveFeedback &feedback) {
  const bool was_available = drive_available();
  const bool new_boot =
      last_feedback && last_feedback->boot_id != feedback.boot_id;
  if (new_boot) {
    latest_gripper_target.reset();
    suction_on.reset();
    last_gripper_feedback.reset();
    clock_sync.reset();
    request_time_sync();
    if (!connected_since)
      return;
  }
  constexpr auto errors = drive_status::command_timeout;
  if (last_feedback && !new_boot &&
      feedback.sample_time_us <= last_feedback->sample_time_us) {
    // A repeated measurement can report a timeout, but cannot clear one or
    // extend the measurement deadline.
    const auto previous_status = last_feedback->status;
    last_feedback->status |= feedback.status & errors;
    if (previous_status != last_feedback->status) {
      latest_command.reset();
      publish_diagnostics();
    }
    return;
  }
  const bool health_changed =
      !feedback_fresh() || new_boot ||
      ((last_feedback->status ^ feedback.status) & errors);
  feedback_timeout_reported = false;
  last_feedback = feedback;
  feedback_received_at = std::chrono::steady_clock::now();
  if (!was_available || new_boot || !drive_available()) {
    latest_command.reset();
    commands_since = now();
  }
  if (health_changed)
    publish_diagnostics();
  const auto stamp =
      this->sample_stamp(feedback.boot_id, feedback.sample_time_us);
  if (!stamp)
    return;
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = *stamp;
  msg.name = {this->settings.left_joint, this->settings.right_joint};
  msg.position = {feedback.left_wheel_position_rad,
                  feedback.right_wheel_position_rad};
  msg.velocity = {feedback.left_wheel_speed_radps,
                  feedback.right_wheel_speed_radps};
  this->joint_state_publisher->publish(msg);
}

} // namespace nantrobot_hardware::mcu
