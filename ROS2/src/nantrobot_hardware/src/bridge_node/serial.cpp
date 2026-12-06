#include "bridge_node.hpp"

#include <system_error>

namespace nantrobot_hardware::mcu {
bool McuBridgeNode::configure_serial() {
  if (this->settings.serial_device.empty()) {
    RCLCPP_ERROR(this->get_logger(), "serial_port and serial_by_id are both empty");
    return false;
  }
  this->serial.init_port(this->settings.serial_device, this->settings.serial_config);
  return true;
}

McuBridgeNode::~McuBridgeNode() { this->io_context.waitForExit(); }

void McuBridgeNode::disconnect_serial(const char *reason) {
  this->connected_since.reset();
  last_drive_feedback.reset();
  last_gripper_feedback.reset();
  imu_feedback_received_at.reset();
  publish_diagnostics();
  this->latest_command.reset();
  this->reset_gripper("MCU disconnected");
  this->clock_sync.reset();
  this->decoder.reset();
  this->drive_timer->cancel();
  this->gripper_timer->cancel();
  this->serial_read_timer->cancel();
  this->time_sync_timer->cancel();
  if (this->serial.port()->is_open())
    this->serial.port()->close();
  RCLCPP_WARN(this->get_logger(),
              "MCU port %s unavailable (%s); retrying in one second",
              this->serial.port()->device_name().c_str(), reason);
  this->status_timer->reset();
}

void McuBridgeNode::open_serial() {
  // The driver captures its port in read handlers. Retire cancelled reads on
  // the closed port before reopening it; only this executor polls the context.
  this->io_context.ios().poll();
  try {
    this->serial.port()->open();
    this->serial.port()->async_receive([this](const Frame &bytes, std::size_t size) {
      if (!this->connected_since)
        return;
      for (const auto &message : this->decoder.consume(bytes.data(), size)) {
        if (!this->connected_since)
          break;
        if (const auto *reply = std::get_if<TimeSyncReply>(&message)) {
          const bool was_synced = clock_sync.synced();
          this->clock_sync.accept_reply(*reply, this->now(), this->get_logger());
          if (!was_synced && clock_sync.synced())
            publish_diagnostics();
        }
        else if (const auto *drive = std::get_if<DriveFeedback>(&message))
          this->publish_drive_feedback(*drive);
        else if (const auto *gripper = std::get_if<GripperFeedback>(&message))
          this->publish_gripper_feedback(*gripper);
        else
          this->publish_imu_feedback(std::get<ImuFeedback>(message));
      }
    });
    this->connected_since = this->now();
    drive_feedback_received_at = std::chrono::steady_clock::now();
    drive_feedback_timeout_reported = false;
    gripper_feedback_timeout_reported = false;
    imu_feedback_timeout_reported = false;
    this->send_drive_command();
    if (!this->connected_since)
      return;
    this->request_time_sync();
    if (!this->connected_since)
      return;
    this->drive_timer->reset();
    this->gripper_timer->reset();
    this->serial_read_timer->reset();
    this->time_sync_timer->reset();
    RCLCPP_INFO(this->get_logger(), "Connected to MCU port %s",
                this->serial.port()->device_name().c_str());
  } catch (const std::system_error &error) {
    this->disconnect_serial(error.what());
  }
}

void McuBridgeNode::read_serial() {
  try {
    this->io_context.ios().poll_one();
    if (this->connected_since) {
      const bool was_synced = clock_sync.synced();
      if (auto retry = clock_sync.retry_if_due(now()))
        write_frame(encoder.encode(*retry));
      else if (!clock_sync.awaiting_reply() && !clock_sync.synced()) {
        if (was_synced)
          publish_diagnostics();
        request_time_sync();
      }
    }
    if (this->connected_since && !this->serial.port()->is_open())
      this->disconnect_serial("read failed");
  } catch (const std::system_error &error) {
    this->disconnect_serial(error.what());
  }
}

void McuBridgeNode::write_frame(Frame remaining) {
  try {
    while (!remaining.empty()) {
      const auto sent = this->serial.port()->send(remaining);
      if (sent == 0) {
        this->disconnect_serial("write made no progress");
        return;
      }
      remaining.erase(remaining.begin(), remaining.begin() + sent);
    }
  } catch (const std::system_error &error) {
    this->disconnect_serial(error.what());
  }
}

} // namespace nantrobot_hardware::mcu
