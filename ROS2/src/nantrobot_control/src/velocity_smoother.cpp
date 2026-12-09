#include "velocity_smoother.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace nantrobot_control {

namespace {

// Parameters use Nav2's [x, y, theta] layout so its tuning carries over. y is ignored.
Axes planar(const rclcpp::Node &node, const std::string &name) {
  const auto values = node.get_parameter(name).as_double_array();
  if (values.size() != 3)
    throw std::invalid_argument(name + " needs three values: [x, y, theta]");
  if (!std::isfinite(values[0]) || !std::isfinite(values[2]))
    throw std::invalid_argument(name + " must be finite");
  return {values[0], values[2]};
}

void require(bool condition, const std::string &message) {
  if (!condition)
    throw std::invalid_argument(message);
}

double positive(double value, const std::string &name) {
  require(std::isfinite(value) && value > 0.0, name + " must be positive");
  return value;
}

} // namespace

Axes scale_into_limits(const Axes &command, const Limits &limits) {
  double factor = 1.0;
  for (std::size_t i = 0; i < command.size(); ++i) {
    if (command[i] > limits.max_velocity[i])
      factor = std::min(factor, limits.max_velocity[i] / command[i]);
    else if (command[i] < limits.min_velocity[i])
      factor = std::min(factor, limits.min_velocity[i] / command[i]);
  }
  return {command[0] * factor, command[1] * factor};
}

bool speeding_up(double current, double target) {
  if (current * target < 0.0)
    return false;
  return std::abs(target) > std::abs(current);
}

VelocitySmoother::VelocitySmoother()
    : Node("velocity_smoother"),
      limits(read_limits()),
      timeout(positive(declare_parameter("velocity_timeout", 0.15), "velocity_timeout")),
      ruckig(1.0 / positive(declare_parameter("smoothing_frequency", 50.0), "smoothing_frequency")) {
  input.control_interface = ruckig::ControlInterface::Velocity;
  input.synchronization = ruckig::Synchronization::Phase;
  input.min_acceleration = input.max_acceleration;
  input.max_jerk = {limits.max_jerk[0], limits.max_jerk[1]};
  reset_state();

  subscription = create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped &msg) { receive(msg); });
  publisher = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel_smoothed", 10);
  timer = create_wall_timer(std::chrono::duration<double>(ruckig.delta_time), [this] { smooth(); });
}

Limits VelocitySmoother::read_limits() {
  declare_parameter("max_velocity", std::vector<double>{1.0, 0.0, 3.0});
  declare_parameter("min_velocity", std::vector<double>{-1.0, 0.0, -3.0});
  declare_parameter("max_accel", std::vector<double>{2.0, 0.0, 8.0});
  declare_parameter("max_decel", std::vector<double>{-2.5, 0.0, -10.0});
  declare_parameter("max_jerk", std::vector<double>{10.0, 0.0, 40.0});
  Limits result{planar(*this, "max_velocity"), planar(*this, "min_velocity"),
                planar(*this, "max_accel"), planar(*this, "max_decel"),
                planar(*this, "max_jerk")};
  for (std::size_t i = 0; i < 2; ++i) {
    require(result.max_velocity[i] > 0.0, "max_velocity must be positive");
    require(result.min_velocity[i] < 0.0, "min_velocity must be negative");
    require(result.max_accel[i] > 0.0, "max_accel must be positive");
    require(result.max_decel[i] < 0.0, "max_decel must be negative");
    require(result.max_jerk[i] > 0.0, "max_jerk must be positive");
    result.max_decel[i] = -result.max_decel[i];
  }
  return result;
}

void VelocitySmoother::receive(const geometry_msgs::msg::TwistStamped &command) {
  if (!std::isfinite(command.twist.linear.x) || !std::isfinite(command.twist.angular.z))
    return;
  latest = command;
  received_at = std::chrono::steady_clock::now();
  idle = false;
}

void VelocitySmoother::reset_state() {
  input.current_position = {0.0, 0.0};
  input.current_velocity = {0.0, 0.0};
  input.current_acceleration = {0.0, 0.0};
  input.target_acceleration = {0.0, 0.0};
}

void VelocitySmoother::smooth() {
  if (idle)
    return;
  const bool stale = std::chrono::steady_clock::now() - received_at > timeout;
  const Axes target = stale ? Axes{0.0, 0.0}
                            : scale_into_limits({latest->twist.linear.x, latest->twist.angular.z},
                                                limits);
  for (std::size_t i = 0; i < 2; ++i) {
    input.target_velocity[i] = target[i];
    const double accel = speeding_up(input.current_velocity[i], target[i]) ? limits.max_accel[i]
                                                                           : limits.max_decel[i];
    input.max_acceleration[i] = accel;
    input.min_acceleration->at(i) = -accel;
  }

  const auto result = ruckig.update(input, output);
  if (result < 0) {
    // The bridge stops the robot when commands stop arriving.
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Ruckig failed with %d on%s",
                          static_cast<int>(result), input.to_string().c_str());
    return;
  }
  // Ruckig replans only when the input changes, and otherwise keeps following its trajectory.
  // Replanning every cycle would lose phase synchronization to rounding.
  output.pass_to_input(input);

  geometry_msgs::msg::TwistStamped smoothed;
  smoothed.header.stamp = now();
  smoothed.header.frame_id = latest->header.frame_id;
  smoothed.twist.linear.x = output.new_velocity[0];
  smoothed.twist.angular.z = output.new_velocity[1];
  publisher->publish(smoothed);

  // After a timeout, the smoother stops publishing once the robot is at rest, as Nav2's does.
  if (stale && result == ruckig::Result::Finished) {
    reset_state();
    idle = true;
  }
}

} // namespace nantrobot_control

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<nantrobot_control::VelocitySmoother>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("velocity_smoother"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
