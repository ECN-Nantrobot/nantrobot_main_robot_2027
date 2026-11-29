#include "supervisor_node.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>

namespace nantrobot_control::motion {

MotionSupervisorNode::MotionSupervisorNode()
    : Node("motion_supervisor"),
      odometry_timeout(
          this->declare_parameter<int64_t>("odometry_timeout_ms", 200)) {
  if (this->odometry_timeout.count() <= 0) {
    throw std::invalid_argument("odometry_timeout_ms must be positive");
  }
  const auto odom_topic =
      this->declare_parameter("odom_topic", "/odometry/filtered");
  this->command_publisher =
      this->create_publisher<Command>("/control/cmd_vel", 1);
  this->command_subscription = this->create_subscription<Command>(
      "/control/cmd_vel/requested", 1,
      [this](const Command &cmd) { this->receive_command(cmd); });
  this->odometry_subscription =
      this->create_subscription<nav_msgs::msg::Odometry>(
          odom_topic, rclcpp::SensorDataQoS().keep_last(1),
          [this](const nav_msgs::msg::Odometry &odom) {
            this->receive_odometry(odom);
          });
  this->watchdog = this->create_wall_timer(
      std::min(this->odometry_timeout, std::chrono::milliseconds(20)),
      [this]() {
        if (!this->has_fresh_odometry()) {
          this->publish_stop();
        }
      });
}

void MotionSupervisorNode::receive_odometry(
    const nav_msgs::msg::Odometry &odom) {
  const auto &p = odom.pose.pose.position;
  const auto &q = odom.pose.pose.orientation;
  const auto &v = odom.twist.twist;
  const double norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  const auto &stamp = odom.header.stamp;
  if (odom.header.frame_id == "odom" && odom.child_frame_id == "base_link" &&
      std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
      std::isfinite(norm_squared) && std::abs(norm_squared - 1.0) < 0.01 &&
      std::isfinite(v.linear.x) && std::isfinite(v.linear.y) &&
      std::isfinite(v.linear.z) && std::isfinite(v.angular.x) &&
      std::isfinite(v.angular.y) && std::isfinite(v.angular.z) &&
      stamp.sec >= 0 && stamp.nanosec < 1000000000u &&
      (stamp.sec || stamp.nanosec)) {
    const rclcpp::Time sample(stamp, this->get_clock()->get_clock_type());
    const auto age =
        (this->now() - sample).to_chrono<std::chrono::nanoseconds>();
    if (age.count() >= 0 && age <= this->odometry_timeout) {
      if (!this->odometry_stamp || sample != *this->odometry_stamp) {
        this->odometry_received = SteadyClock::now();
      }
      this->odometry_stamp = sample;
      return;
    }
  }
  this->odometry_stamp.reset();
  this->publish_stop();
}

bool MotionSupervisorNode::has_fresh_odometry() const {
  if (!this->odometry_stamp) {
    return false;
  }
  const auto age = (this->now() - *this->odometry_stamp)
                       .to_chrono<std::chrono::nanoseconds>();
  return age.count() >= 0 && age <= this->odometry_timeout &&
         SteadyClock::now() - this->odometry_received <= this->odometry_timeout;
}

void MotionSupervisorNode::receive_command(const Command &command) {
  if (this->has_fresh_odometry()) {
    this->command_publisher->publish(command);
  } else {
    this->publish_stop();
  }
}

void MotionSupervisorNode::publish_stop() {
  Command stop;
  stop.header.stamp = this->now();
  stop.header.frame_id = "base_link";
  this->command_publisher->publish(stop);
}

} // namespace nantrobot_control::motion

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(
      std::make_shared<nantrobot_control::motion::MotionSupervisorNode>());
  rclcpp::shutdown();
  return 0;
}
