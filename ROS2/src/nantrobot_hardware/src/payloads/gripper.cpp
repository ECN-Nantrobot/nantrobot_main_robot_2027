#include "bridge_node.hpp"

#include <cmath>
#include <limits>

namespace nantrobot_hardware::mcu {

namespace {
using Result = nantrobot_interfaces::action::RotateGripper::Result;

std::chrono::nanoseconds to_chrono(const builtin_interfaces::msg::Duration &duration) {
  return std::chrono::seconds(duration.sec) + std::chrono::nanoseconds(duration.nanosec);
}
} // namespace

rclcpp_action::GoalResponse
McuBridgeNode::receive_gripper_goal(const RotateGripper::Goal &goal) const {
  const auto finite_float = [](double value) {
    return std::isfinite(value) && std::abs(value) <= std::numeric_limits<float>::max();
  };
  if (game_locked || gripper_fault() || !finite_float(goal.rotation_rad) ||
      !std::isfinite(goal.tolerance_rad) || goal.tolerance_rad < 0 ||
      goal.timeout.sec < 0 || goal.timeout.nanosec >= 1000000000)
    return rclcpp_action::GoalResponse::REJECT;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void McuBridgeNode::accept_gripper_goal(const std::shared_ptr<GripperGoalHandle> &handle) {
  finish_gripper_goal(Result::PREEMPTED, "Preempted by a newer goal");
  const auto goal = handle->get_goal();
  const auto timeout = to_chrono(goal->timeout).count() > 0
                           ? to_chrono(goal->timeout)
                           : std::chrono::nanoseconds(settings.gripper_goal_timeout);
  gripper_target = static_cast<float>(goal->rotation_rad);
  gripper_goal = GripperGoal{
      handle, goal->tolerance_rad > 0 ? goal->tolerance_rad : settings.gripper_goal_tolerance,
      std::chrono::steady_clock::now() +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(timeout)};
  send_gripper_command();
}

void McuBridgeNode::finish_gripper_goal(std::uint8_t code, const std::string &reason) {
  if (!gripper_goal)
    return;
  const auto handle = gripper_goal->handle;
  gripper_goal.reset();
  auto result = std::make_shared<Result>();
  result->code = code;
  result->message = reason;
  result->rotation_rad = last_gripper_feedback
                             ? last_gripper_feedback->rotation_rad
                             : std::numeric_limits<double>::quiet_NaN();
  if (code == Result::SUCCEEDED)
    handle->succeed(result);
  else if (code == Result::CANCELED)
    handle->canceled(result);
  else
    handle->abort(result);
}

void McuBridgeNode::receive_suction_request(const std::shared_ptr<rmw_request_id_t> &header,
                                            const SetSuction::Request &request) {
  const auto refuse = [&](const char *reason) {
    SetSuction::Response response;
    response.success = false;
    response.message = reason;
    suction_service->send_response(*header, response);
  };
  if (request.cup >= suction_cups)
    return refuse("cup must be 0, 1 or 2");
  if (game_locked)
    return refuse("Game lock engaged");
  if (!connected_since)
    return refuse("MCU disconnected");
  const auto cup = request.cup;
  answer_suction_request(cup, false, "Superseded by a newer request");
  suction_on[cup] = request.on;
  suction_requests[cup] = SuctionRequest{
      header, request.on,
      std::chrono::steady_clock::now() + settings.suction_confirm_timeout};
  send_gripper_command();
}

void McuBridgeNode::answer_suction_request(std::size_t cup, bool success,
                                           const std::string &message) {
  auto &pending = suction_requests[cup];
  if (!pending)
    return;
  const auto header = pending->header;
  pending.reset();
  SetSuction::Response response;
  response.success = success;
  response.message = message;
  suction_service->send_response(*header, response);
}

// Cups keep their state, so engaging the lock does not drop a held part.
void McuBridgeNode::receive_game_lock(bool locked) {
  if (locked == game_locked)
    return;
  game_locked = locked;
  if (locked) {
    finish_gripper_goal(Result::LOCKED, "Game lock engaged");
    send_gripper_command();
  }
  publish_diagnostics();
}

void McuBridgeNode::reset_gripper(const std::string &reason) {
  finish_gripper_goal(Result::FAULT, reason);
  for (std::size_t cup = 0; cup < suction_cups; ++cup) {
    answer_suction_request(cup, false, reason);
    suction_on[cup].reset();
  }
  gripper_target.reset();
}

void McuBridgeNode::send_gripper_command() {
  if (!this->connected_since)
    return;
  if (last_gripper_feedback && !gripper_feedback_timeout_reported &&
      !gripper_feedback_fresh()) {
    gripper_feedback_timeout_reported = true;
    publish_diagnostics();
  }
  const auto now = std::chrono::steady_clock::now();
  if (gripper_goal) {
    if (gripper_goal->handle->is_canceling())
      finish_gripper_goal(Result::CANCELED, "Canceled");
    else if (gripper_fault())
      finish_gripper_goal(Result::FAULT, gripper_fault());
    else if (now > gripper_goal->deadline)
      finish_gripper_goal(Result::TIMED_OUT, "Gripper did not reach the target in time");
  }
  for (std::size_t cup = 0; cup < suction_cups; ++cup)
    if (suction_requests[cup] && now > suction_requests[cup]->deadline)
      answer_suction_request(cup, false, "The MCU did not confirm the suction state");

  // The command carries every cup's state, so wait until the MCU has reported them.
  if (!last_gripper_feedback)
    return;
  std::uint8_t cups = 0;
  for (std::size_t cup = 0; cup < suction_cups; ++cup)
    if (suction_on[cup].value_or(last_gripper_feedback->suction & suction::cup(cup)))
      cups |= suction::cup(cup);
  // Sent on every tick, so the MCU's command timeout means a lost link, not
  // an idle gripper. Rotation is enabled only while a goal is active.
  const std::uint8_t flags = gripper_goal ? gripper_command_flags::enable : 0;
  this->write_frame(this->encoder.encode(GripperCommand{
      this->gripper_sequence++, gripper_target.value_or(0.0f), cups, flags}));
}

void McuBridgeNode::publish_gripper_feedback(const GripperFeedback &feedback) {
  if (!std::isfinite(feedback.rotation_rad))
    return;

  const bool new_boot =
      (last_gripper_feedback && last_gripper_feedback->boot_id != feedback.boot_id) ||
      (last_drive_feedback && last_drive_feedback->boot_id != feedback.boot_id);
  if (new_boot) {
    latest_command.reset();
    reset_gripper("MCU rebooted");
    if (last_drive_feedback && last_drive_feedback->boot_id != feedback.boot_id) {
      last_drive_feedback.reset();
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
        (gripper_status::command_timeout | gripper_status::fault)));
  last_gripper_feedback = feedback;
  gripper_feedback_received_at = std::chrono::steady_clock::now();
  gripper_feedback_timeout_reported = false;
  if (health_changed)
    publish_diagnostics();

  for (std::size_t cup = 0; cup < suction_cups; ++cup)
    if (suction_requests[cup] &&
        ((feedback.suction & suction::cup(cup)) != 0) == suction_requests[cup]->on)
      answer_suction_request(cup, true, "");

  if (gripper_goal) {
    const double error = static_cast<double>(*gripper_target) - feedback.rotation_rad;
    if (gripper_fault()) {
      finish_gripper_goal(Result::FAULT, gripper_fault());
    } else if (std::abs(error) <= gripper_goal->tolerance) {
      finish_gripper_goal(Result::SUCCEEDED, "");
    } else {
      auto progress = std::make_shared<RotateGripper::Feedback>();
      progress->rotation_rad = feedback.rotation_rad;
      progress->error_rad = error;
      gripper_goal->handle->publish_feedback(progress);
    }
  }

  const auto stamp = sample_stamp(feedback.boot_id, feedback.sample_time_us);
  if (!stamp)
    return;
  sensor_msgs::msg::JointState joints;
  joints.header.stamp = *stamp;
  joints.name = {settings.gripper_rotation_joint};
  joints.position = {feedback.rotation_rad};
  joint_state_publisher->publish(joints);

  for (std::size_t cup = 0; cup < suction_cups; ++cup) {
    std_msgs::msg::Bool state;
    state.data = (feedback.suction & suction::cup(cup)) != 0;
    suction_state_publishers[cup]->publish(state);
  }
}

} // namespace nantrobot_hardware::mcu
