#include "bridge_node.hpp"

namespace nantrobot_hardware::mcu {

void McuBridgeNode::publish_imu_feedback(const ImuFeedback &feedback) {
  const auto stamp =
      this->sample_stamp(feedback.boot_id, feedback.sample_time_us);
  if (!stamp)
    return;
  sensor_msgs::msg::Imu msg;
  msg.header.stamp = *stamp;
  msg.header.frame_id = this->settings.imu_frame;
  msg.orientation_covariance[0] = -1;
  msg.angular_velocity.x = feedback.angular_velocity_x_radps;
  msg.angular_velocity.y = feedback.angular_velocity_y_radps;
  msg.angular_velocity.z = feedback.angular_velocity_z_radps;
  msg.linear_acceleration.x = feedback.linear_acceleration_x_mps2;
  msg.linear_acceleration.y = feedback.linear_acceleration_y_mps2;
  msg.linear_acceleration.z = feedback.linear_acceleration_z_mps2;
  this->imu_publisher->publish(msg);

  const bool was_fresh = imu_feedback_fresh();
  imu_feedback_received_at = std::chrono::steady_clock::now();
  imu_feedback_timeout_reported = false;
  if (!was_fresh)
    publish_diagnostics();
}

} // namespace nantrobot_hardware::mcu
