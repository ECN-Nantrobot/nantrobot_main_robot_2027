#pragma once

// Arbitrates gripper commands between sources, as twist_mux does for velocity.
//
// Each source gets its own RotateGripper action and SetSuction service under its namespace.
// Requests are forwarded to the hardware bridge. A source is blocked while a lock of higher
// priority is engaged, and a goal is rejected while a source of higher priority has a goal
// running. A goal from the same or a higher source replaces the running one: the bridge runs one
// goal at a time and ends the old one with PREEMPTED.

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "nantrobot_interfaces/action/rotate_gripper.hpp"
#include "nantrobot_interfaces/srv/set_suction.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"

namespace nantrobot_control {

using RotateGripper = nantrobot_interfaces::action::RotateGripper;
using SetSuction = nantrobot_interfaces::srv::SetSuction;
using ServerHandle = rclcpp_action::ServerGoalHandle<RotateGripper>;
using ClientHandle = rclcpp_action::ClientGoalHandle<RotateGripper>;
using Clock = std::chrono::steady_clock;

// Engaged when the last message was true, or when the timeout is positive and no message arrived
// within it, which includes before the first message. These are twist_mux's rules, so the same
// lock topic means the same thing for driving and for the gripper.
struct Lock {
  std::string name;
  int priority;
  std::chrono::duration<double> timeout;
  bool value = false;
  std::optional<Clock::time_point> received_at;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscription;

  bool engaged(Clock::time_point now) const;
};

struct Source {
  std::string name;
  int priority;
  rclcpp_action::Server<RotateGripper>::SharedPtr rotate;
  rclcpp::Service<SetSuction>::SharedPtr suction;
};

// One upstream goal and the bridge goal it was forwarded to.
struct Forward {
  const Source *source;
  std::shared_ptr<ServerHandle> upstream;
  std::shared_ptr<ClientHandle> hardware;  // Unset until the bridge accepts the goal.
  std::optional<std::uint8_t> interrupt;   // CANCELED or LOCKED, once the goal is being stopped.
  std::string interrupt_message;
};

class GripperMux : public rclcpp::Node {
public:
  GripperMux();

private:
  // Parameters (gripper_mux.cpp)
  void add_lock(const std::string &name);
  void add_source(const std::string &name);
  std::vector<std::string> group_names(const std::string &prefix);
  std::string get_string(const std::string &name, std::optional<std::string> fallback = {});
  int get_int(const std::string &name);
  double get_double(const std::string &name, double fallback);

  // Locks (gripper_mux/locks.cpp)
  const Lock *blocking_lock(const Source &source) const;
  void receive_lock(Lock &lock, bool value);
  void check_locks();

  // Rotation (gripper_mux/rotate.cpp)
  rclcpp_action::GoalResponse accept_goal(const Source &source);
  rclcpp_action::CancelResponse cancel_goal(const std::shared_ptr<ServerHandle> &upstream);
  void forward_goal(const Source &source, const std::shared_ptr<ServerHandle> &upstream);
  void receive_hardware_goal(const std::shared_ptr<ServerHandle> &upstream,
                             const std::shared_ptr<ClientHandle> &hardware);
  void finish(const std::shared_ptr<ServerHandle> &upstream,
              const ClientHandle::WrappedResult &outcome);
  void stop(Forward &forward, std::uint8_t code, const std::string &message);
  Forward *find(const std::shared_ptr<ServerHandle> &upstream);
  void erase(const std::shared_ptr<ServerHandle> &upstream);

  // Suction (gripper_mux/suction.cpp)
  void forward_suction(const Source &source, const std::shared_ptr<rmw_request_id_t> &header,
                       const std::shared_ptr<SetSuction::Request> &request);

  rclcpp_action::Client<RotateGripper>::SharedPtr hardware_rotate;
  rclcpp::Client<SetSuction>::SharedPtr hardware_suction;
  std::vector<std::unique_ptr<Lock>> locks;
  std::vector<std::unique_ptr<Source>> sources;
  std::vector<std::unique_ptr<Forward>> forwards;
  rclcpp::TimerBase::SharedPtr lock_timer;
};

} // namespace nantrobot_control
