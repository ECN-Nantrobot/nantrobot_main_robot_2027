#include "bridge_node.hpp"

namespace nantrobot_hardware::mcu {

bool McuBridgeNode::drive_feedback_fresh() const {
  return last_drive_feedback &&
         std::chrono::steady_clock::now() - drive_feedback_received_at < settings.drive_feedback_timeout;
}

// Freshness uses arrival time, so drive works without clock sync.
const char *McuBridgeNode::drive_fault() const {
  if (!connected_since)
    return "MCU disconnected";
  if (!drive_feedback_fresh())
    return "Drive feedback missing or stale";
  return nullptr;
}

const char *McuBridgeNode::imu_fault() const {
  if (!connected_since)
    return "MCU disconnected";
  if (!imu_feedback_fresh())
    return "IMU feedback missing or stale";
  return nullptr;
}

const char *McuBridgeNode::sync_fault() const {
  if (!connected_since)
    return "MCU disconnected";
  if (!clock_sync.synced())
    return "Clock not synced";
  return nullptr;
}

const char *McuBridgeNode::gripper_fault() const {
  if (!connected_since)
    return "MCU disconnected";
  if (!gripper_feedback_fresh())
    return "Gripper feedback missing or stale";
  if (last_gripper_feedback->status & gripper_status::fault)
    return "Gripper fault";
  return nullptr;
}

void McuBridgeNode::publish_faults() {
  std_msgs::msg::Bool fault;
  fault.data = drive_fault() != nullptr;
  drive_fault_publisher->publish(fault);
  fault.data = imu_fault() != nullptr;
  imu_fault_publisher->publish(fault);
  fault.data = gripper_fault() != nullptr;
  gripper_fault_publisher->publish(fault);
  fault.data = sync_fault() != nullptr;
  sync_fault_publisher->publish(fault);
}

bool McuBridgeNode::drive_available() const {
  return !drive_fault() &&
         !(last_drive_feedback->status & drive_status::command_timeout);
}

bool McuBridgeNode::gripper_feedback_fresh() const {
  return last_gripper_feedback &&
         std::chrono::steady_clock::now() - gripper_feedback_received_at <
             settings.gripper_feedback_timeout;
}

bool McuBridgeNode::imu_feedback_fresh() const {
  return imu_feedback_received_at &&
         std::chrono::steady_clock::now() - *imu_feedback_received_at <
             settings.imu_feedback_timeout;
}

void McuBridgeNode::publish_diagnostics() {
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  Status status;
  status.name = std::string(get_fully_qualified_name()) + "/drive";
  status.hardware_id = settings.serial_device;
  const bool fresh = drive_feedback_fresh();
  status.level = Status::ERROR;
  if (const auto fault = drive_fault())
    status.message = fault;
  else if (last_drive_feedback->status & drive_status::command_timeout)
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
  add("clock_synced", clock_sync.synced() ? "true" : "false");
  if (last_drive_feedback) {
    const auto flags = last_drive_feedback->status;
    add("boot_id", std::to_string(last_drive_feedback->boot_id));
    add("drive_enabled", flags & drive_status::enabled ? "true" : "false");
    add("command_timeout", flags & drive_status::command_timeout ? "true" : "false");
    add("last_applied_sequence", std::to_string(last_drive_feedback->last_applied_sequence));
  }

  Status gripper;
  gripper.name = std::string(get_fully_qualified_name()) + "/gripper";
  gripper.hardware_id = settings.serial_device;
  const bool gripper_fresh = gripper_feedback_fresh();
  gripper.level = Status::ERROR;
  if (const auto fault = gripper_fault())
    gripper.message = fault;
  else if (last_gripper_feedback->status & gripper_status::command_timeout) {
    gripper.level = Status::WARN;
    gripper.message = "Gripper command timeout";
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
  add_gripper("game_locked", game_locked ? "true" : "false");
  if (last_gripper_feedback) {
    const auto flags = last_gripper_feedback->status;
    add_gripper("boot_id", std::to_string(last_gripper_feedback->boot_id));
    for (std::size_t cup = 0; cup < suction_cups; ++cup)
      add_gripper("suction_" + std::to_string(cup),
                  last_gripper_feedback->suction & suction::cup(cup) ? "true" : "false");
    add_gripper("rotation_enabled", flags & gripper_status::enabled ? "true" : "false");
    add_gripper("command_timeout", flags & gripper_status::command_timeout ? "true" : "false");
    add_gripper("fault", flags & gripper_status::fault ? "true" : "false");
    add_gripper("last_applied_sequence",
                std::to_string(last_gripper_feedback->last_applied_sequence));
  }
  Status imu;
  imu.name = std::string(get_fully_qualified_name()) + "/imu";
  imu.hardware_id = settings.serial_device;
  const bool imu_fresh = imu_feedback_fresh();
  imu.level = Status::ERROR;
  if (const auto fault = imu_fault())
    imu.message = fault;
  else {
    imu.level = Status::OK;
    imu.message = "IMU feedback healthy";
  }
  diagnostic_msgs::msg::KeyValue imu_item;
  imu_item.key = "feedback_fresh";
  imu_item.value = imu_fresh ? "true" : "false";
  imu.values.push_back(imu_item);

  Status sync;
  sync.name = std::string(get_fully_qualified_name()) + "/sync";
  sync.hardware_id = settings.serial_device;
  sync.level = Status::ERROR;
  if (const auto fault = sync_fault())
    sync.message = fault;
  else {
    sync.level = Status::OK;
    sync.message = "Clock synced";
  }

  diagnostic_msgs::msg::DiagnosticArray report;
  report.header.stamp = now();
  report.status.push_back(status);
  report.status.push_back(gripper);
  report.status.push_back(imu);
  report.status.push_back(sync);
  diagnostics->publish(report);
  // Diagnostics are published on every health change, so the faults follow at once.
  publish_faults();
}

} // namespace nantrobot_hardware::mcu
