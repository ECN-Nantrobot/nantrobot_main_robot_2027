#include "bridge_node.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <iterator>
#include <limits>

namespace nantrobot_hardware::mcu {

void McuBridgeNode::receive_gripper_target(
    const trajectory_msgs::msg::JointTrajectory &command) {
  if (!this->connected_since)
    return;
  const auto &stamp = command.header.stamp;
  if (command.joint_names.size() != 2 || command.points.size() != 1)
    return;
  const auto &point = command.points.front();
  if (point.positions.size() != 2 || !point.velocities.empty() ||
      !point.accelerations.empty() || !point.effort.empty() ||
      point.time_from_start.sec != 0 || point.time_from_start.nanosec != 0)
    return;
  const auto lift =
      std::find(command.joint_names.begin(), command.joint_names.end(),
                this->settings.gripper_lift_joint);
  const auto rotation =
      std::find(command.joint_names.begin(), command.joint_names.end(),
                this->settings.gripper_rotation_joint);
  if (lift == command.joint_names.end() ||
      rotation == command.joint_names.end() || lift == rotation)
    return;
  const auto height_m =
      point.positions[std::distance(command.joint_names.begin(), lift)];
  const auto rotation_rad =
      point.positions[std::distance(command.joint_names.begin(), rotation)];
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000 ||
      (stamp.sec == 0 && stamp.nanosec == 0) ||
      !this->is_command_fresh(rclcpp::Time(stamp),
                              this->settings.gripper_command_timeout) ||
      !std::isfinite(height_m) || !std::isfinite(rotation_rad) ||
      std::abs(height_m) > std::numeric_limits<float>::max() ||
      std::abs(rotation_rad) > std::numeric_limits<float>::max())
    return;
  if (this->latest_gripper_target &&
      rclcpp::Time(stamp) < this->latest_gripper_target->stamp)
    return;
  this->latest_gripper_target =
      GripperTarget{rclcpp::Time(stamp), static_cast<float>(height_m),
                    static_cast<float>(rotation_rad)};
  this->gripper_command_received_at = std::chrono::steady_clock::now();
}

void McuBridgeNode::receive_suction_command(
    const std_msgs::msg::Bool &command) {
  if (this->connected_since)
    this->suction_on = command.data;
}

void McuBridgeNode::send_gripper_command() {
  if (!this->connected_since)
    return;
  if (last_gripper_feedback && !gripper_feedback_timeout_reported &&
      !gripper_feedback_fresh()) {
    gripper_feedback_timeout_reported = true;
    publish_diagnostics();
  }
  if (!this->latest_gripper_target && !this->suction_on)
    return;
  std::uint8_t flags = 0;
  if (this->suction_on) {
    flags |= gripper_command_flags::update_suction;
    if (*this->suction_on)
      flags |= gripper_command_flags::suction_on;
  }
  if (this->latest_gripper_target &&
      this->gripper_available() &&
      this->is_command_fresh(this->latest_gripper_target->stamp,
                             this->settings.gripper_command_timeout) &&
      std::chrono::steady_clock::now() - this->gripper_command_received_at <=
          this->settings.gripper_command_timeout)
    flags |= gripper_command_flags::permit_motion;
  this->write_frame(this->encoder.encode(GripperCommand{
      this->gripper_sequence++,
      this->latest_gripper_target ? this->latest_gripper_target->height_m
                                  : 0.0f,
      this->latest_gripper_target ? this->latest_gripper_target->rotation_rad
                                  : 0.0f,
      flags}));
}

void McuBridgeNode::publish_gripper_feedback(const GripperFeedback &feedback) {
  if (!std::isfinite(feedback.height_m) ||
      !std::isfinite(feedback.rotation_rad))
    return;

  const bool new_boot =
      (last_gripper_feedback && last_gripper_feedback->boot_id != feedback.boot_id) ||
      (last_feedback && last_feedback->boot_id != feedback.boot_id);
  if (new_boot) {
    latest_command.reset();
    latest_gripper_target.reset();
    suction_on.reset();
    if (last_feedback && last_feedback->boot_id != feedback.boot_id) {
      last_feedback.reset();
      commands_since = now();
      clock_sync.reset();
      request_time_sync();
      if (!connected_since)
        return;
    }
  }
  if (last_gripper_feedback && !new_boot &&
      feedback.sample_time_us <= last_gripper_feedback->sample_time_us)
    return;

  const bool health_changed =
      !gripper_feedback_fresh() || new_boot ||
      (last_gripper_feedback &&
       ((last_gripper_feedback->status ^ feedback.status) &
        (gripper_status::lift_homed | gripper_status::rotation_homed |
         gripper_status::command_timeout | gripper_status::fault)));
  last_gripper_feedback = feedback;
  gripper_feedback_received_at = std::chrono::steady_clock::now();
  gripper_feedback_timeout_reported = false;
  if (health_changed)
    publish_diagnostics();

  const auto stamp = sample_stamp(feedback.boot_id, feedback.sample_time_us);
  if (!stamp)
    return;
  sensor_msgs::msg::JointState joints;
  joints.header.stamp = *stamp;
  joints.name = {settings.gripper_lift_joint, settings.gripper_rotation_joint};
  joints.position = {feedback.height_m, feedback.rotation_rad};
  joint_state_publisher->publish(joints);

  std_msgs::msg::Bool suction;
  suction.data = (feedback.status & gripper_status::suction_on) != 0;
  suction_state_publisher->publish(suction);
}

} // namespace nantrobot_hardware::mcu
