#pragma once

// Limits velocity, acceleration and jerk on the drive command, in place of Nav2's velocity
// smoother, which limits acceleration only.
//
// Each cycle, Ruckig plans a time-optimal, jerk-limited transition from the smoother's own state
// to the latest command and advances one step along it. Linear and angular speed are phase
// synchronized, so a change from rest or to a stop keeps the commanded curvature. The smoother
// runs in open loop: its state is what it last sent, not what odometry measured.

#include <array>
#include <chrono>
#include <optional>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ruckig/ruckig.hpp"

namespace nantrobot_control {

// Index 0 is linear x, index 1 is angular z. A differential drive has no other axes.
using Axes = std::array<double, 2>;

struct Limits {
  Axes max_velocity;
  Axes min_velocity;
  Axes max_accel;
  Axes max_decel;  // Positive magnitudes.
  Axes max_jerk;
};

// The command, scaled by one factor so both axes are within their speed limits. Scaling both
// keeps the curvature, where clipping each axis on its own would bend the path.
Axes scale_into_limits(const Axes &command, const Limits &limits);

// True while the speed is moving away from zero, when the acceleration limit applies. Slowing
// down, and reversing through zero, use the deceleration limit.
bool speeding_up(double current, double target);

class VelocitySmoother : public rclcpp::Node {
public:
  VelocitySmoother();

private:
  Limits read_limits();
  void receive(const geometry_msgs::msg::TwistStamped &command);
  void smooth();
  void reset_state();

  Limits limits;
  std::chrono::duration<double> timeout;
  ruckig::Ruckig<2> ruckig;
  ruckig::InputParameter<2> input;
  ruckig::OutputParameter<2> output;
  std::optional<geometry_msgs::msg::TwistStamped> latest;
  std::chrono::steady_clock::time_point received_at;
  bool idle = true;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subscription;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr publisher;
  rclcpp::TimerBase::SharedPtr timer;
};

} // namespace nantrobot_control
