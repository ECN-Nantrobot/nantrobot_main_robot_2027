#include "gripper_mux.hpp"

#include <algorithm>
#include <limits>

namespace nantrobot_control {

using Result = RotateGripper::Result;

rclcpp_action::GoalResponse GripperMux::accept_goal(const Source &source) {
  if (blocking_lock(source))
    return rclcpp_action::GoalResponse::REJECT;
  for (const auto &forward : forwards)
    if (forward->source->priority > source.priority)
      return rclcpp_action::GoalResponse::REJECT;
  if (!hardware_rotate->action_server_is_ready())
    return rclcpp_action::GoalResponse::REJECT;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse GripperMux::cancel_goal(const std::shared_ptr<ServerHandle> &upstream) {
  if (auto *forward = find(upstream))
    stop(*forward, Result::CANCELED, "Canceled");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void GripperMux::forward_goal(const Source &source, const std::shared_ptr<ServerHandle> &upstream) {
  forwards.push_back(std::make_unique<Forward>(Forward{&source, upstream, nullptr, {}, {}}));
  rclcpp_action::Client<RotateGripper>::SendGoalOptions options;
  options.goal_response_callback = [this, upstream](const std::shared_ptr<ClientHandle> &hardware) {
    receive_hardware_goal(upstream, hardware);
  };
  options.feedback_callback = [upstream](const std::shared_ptr<ClientHandle> &,
                                         const std::shared_ptr<const RotateGripper::Feedback> &feedback) {
    if (upstream->is_executing())
      upstream->publish_feedback(std::make_shared<RotateGripper::Feedback>(*feedback));
  };
  options.result_callback = [this, upstream](const ClientHandle::WrappedResult &outcome) {
    finish(upstream, outcome);
  };
  hardware_rotate->async_send_goal(*upstream->get_goal(), options);
}

// A null handle means the bridge rejected the goal.
void GripperMux::receive_hardware_goal(const std::shared_ptr<ServerHandle> &upstream,
                                       const std::shared_ptr<ClientHandle> &hardware) {
  auto *forward = find(upstream);
  if (!forward)
    return;
  if (!hardware) {
    auto result = std::make_shared<Result>();
    result->code = Result::FAULT;
    result->message = "The bridge rejected the goal";
    result->rotation_rad = std::numeric_limits<double>::quiet_NaN();
    upstream->abort(result);
    erase(upstream);
    return;
  }
  forward->hardware = hardware;
  // Stopped while the bridge was still deciding.
  if (forward->interrupt)
    hardware_rotate->async_cancel_goal(hardware);
}

void GripperMux::finish(const std::shared_ptr<ServerHandle> &upstream,
                        const ClientHandle::WrappedResult &outcome) {
  auto *forward = find(upstream);
  if (!forward)
    return;
  auto result = std::make_shared<Result>(*outcome.result);
  if (forward->interrupt == Result::LOCKED) {
    result->code = Result::LOCKED;
    result->message = forward->interrupt_message;
    upstream->abort(result);
  } else if (outcome.code == rclcpp_action::ResultCode::SUCCEEDED) {
    upstream->succeed(result);
  } else if (outcome.code == rclcpp_action::ResultCode::CANCELED && upstream->is_canceling()) {
    upstream->canceled(result);
  } else {
    upstream->abort(result);
  }
  erase(upstream);
}

// Cancels the bridge goal. The upstream goal ends when the bridge reports the result.
void GripperMux::stop(Forward &forward, std::uint8_t code, const std::string &message) {
  if (forward.interrupt)
    return;
  forward.interrupt = code;
  forward.interrupt_message = message;
  if (forward.hardware)
    hardware_rotate->async_cancel_goal(forward.hardware);
}

Forward *GripperMux::find(const std::shared_ptr<ServerHandle> &upstream) {
  for (const auto &forward : forwards)
    if (forward->upstream == upstream)
      return forward.get();
  return nullptr;
}

void GripperMux::erase(const std::shared_ptr<ServerHandle> &upstream) {
  forwards.erase(std::remove_if(forwards.begin(), forwards.end(),
                                [&](const auto &forward) { return forward->upstream == upstream; }),
                 forwards.end());
}

} // namespace nantrobot_control
