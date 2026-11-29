#pragma once

#include <chrono>
#include <optional>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace nantrobot_control::motion
{

class MotionSupervisorNode : public rclcpp::Node
{
public:
  MotionSupervisorNode();

private:
  using Command = geometry_msgs::msg::TwistStamped;
  using SteadyClock = std::chrono::steady_clock;

  void receive_odometry(const nav_msgs::msg::Odometry & odometry);
  void receive_command(const Command & command);
  bool has_fresh_odometry() const;
  void publish_stop();

  std::chrono::milliseconds odometry_timeout;
  std::optional<rclcpp::Time> odometry_stamp;
  SteadyClock::time_point odometry_received;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription;
  rclcpp::Subscription<Command>::SharedPtr command_subscription;
  rclcpp::Publisher<Command>::SharedPtr command_publisher;
  rclcpp::TimerBase::SharedPtr watchdog;
};

}  // namespace nantrobot_control::motion
