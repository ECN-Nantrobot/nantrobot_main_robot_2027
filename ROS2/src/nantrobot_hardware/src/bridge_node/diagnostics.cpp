#include "bridge_node.hpp"

namespace nantrobot_hardware::mcu {

bool McuBridgeNode::feedback_fresh() const {
  return last_feedback &&
         std::chrono::steady_clock::now() - feedback_received_at < settings.feedback_timeout;
}

bool McuBridgeNode::drive_available() const {
  return feedback_fresh() &&
         !(last_feedback->status & drive_status::command_timeout);
}

bool McuBridgeNode::gripper_feedback_fresh() const {
  return last_gripper_feedback &&
         std::chrono::steady_clock::now() - gripper_feedback_received_at <
             settings.gripper_feedback_timeout;
}

bool McuBridgeNode::gripper_available() const {
  constexpr auto homed =
      gripper_status::lift_homed | gripper_status::rotation_homed;
  return gripper_feedback_fresh() &&
         (last_gripper_feedback->status & homed) == homed &&
         !(last_gripper_feedback->status & gripper_status::fault);
}

void McuBridgeNode::publish_diagnostics() {
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  Status status;
  status.name = std::string(get_fully_qualified_name()) + "/drive";
  status.hardware_id = settings.serial_by_id;
  const bool fresh = feedback_fresh();
  status.level = Status::ERROR;
  if (!connected_since)
    status.message = "MCU disconnected";
  else if (!fresh)
    status.message = "Drive feedback missing or stale";
  else if (last_feedback->status & drive_status::command_timeout)
    status.message = "ESP command timeout";
  else {
    status.level = Status::OK;
    status.message = "Drive feedback healthy";
  }

  const auto add = [&status](const std::string &key, const std::string &value) {
    diagnostic_msgs::msg::KeyValue item;
    item.key = key;
    item.value = value;
    status.values.push_back(item);
  };
  add("feedback_fresh", fresh ? "true" : "false");
  if (last_feedback) {
    const auto flags = last_feedback->status;
    add("boot_id", std::to_string(last_feedback->boot_id));
    add("drive_enabled", flags & drive_status::enabled ? "true" : "false");
    add("command_timeout", flags & drive_status::command_timeout ? "true" : "false");
    add("last_applied_sequence", std::to_string(last_feedback->last_applied_sequence));
  }

  Status gripper;
  gripper.name = std::string(get_fully_qualified_name()) + "/gripper";
  gripper.hardware_id = settings.serial_by_id;
  const bool gripper_fresh = gripper_feedback_fresh();
  gripper.level = Status::ERROR;
  if (!connected_since)
    gripper.message = "MCU disconnected";
  else if (!gripper_fresh)
    gripper.message = "Gripper feedback missing or stale";
  else if (last_gripper_feedback->status & gripper_status::fault)
    gripper.message = "Gripper fault";
  else if (last_gripper_feedback->status & gripper_status::command_timeout) {
    gripper.level = Status::WARN;
    gripper.message = "Gripper command timeout";
  } else if (!gripper_available()) {
    gripper.level = Status::WARN;
    gripper.message = "Gripper axes not homed";
  } else {
    gripper.level = Status::OK;
    gripper.message = "Gripper feedback healthy";
  }
  const auto add_gripper = [&gripper](const std::string &key,
                                      const std::string &value) {
    diagnostic_msgs::msg::KeyValue item;
    item.key = key;
    item.value = value;
    gripper.values.push_back(item);
  };
  add_gripper("feedback_fresh", gripper_fresh ? "true" : "false");
  if (last_gripper_feedback) {
    const auto flags = last_gripper_feedback->status;
    add_gripper("boot_id", std::to_string(last_gripper_feedback->boot_id));
    add_gripper("suction_on", flags & gripper_status::suction_on ? "true" : "false");
    add_gripper("lift_homed", flags & gripper_status::lift_homed ? "true" : "false");
    add_gripper("rotation_homed", flags & gripper_status::rotation_homed ? "true" : "false");
    add_gripper("motion_enabled", flags & gripper_status::motion_enabled ? "true" : "false");
    add_gripper("command_timeout", flags & gripper_status::command_timeout ? "true" : "false");
    add_gripper("fault", flags & gripper_status::fault ? "true" : "false");
    add_gripper("last_applied_sequence",
                std::to_string(last_gripper_feedback->last_applied_sequence));
  }
  diagnostic_msgs::msg::DiagnosticArray report;
  report.header.stamp = now();
  report.status.push_back(status);
  report.status.push_back(gripper);
  diagnostics->publish(report);
}

} // namespace nantrobot_hardware::mcu
