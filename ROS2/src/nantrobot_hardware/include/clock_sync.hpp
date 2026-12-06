#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include "rclcpp/logger.hpp"
#include "rclcpp/time.hpp"
#include "protocol.hpp"

namespace nantrobot_hardware::mcu {

class ClockSync {
public:
  ClockSync(std::chrono::milliseconds reply_timeout, unsigned max_retries);

  TimeSyncRequest start_request(const rclcpp::Time &sent);
  std::optional<TimeSyncRequest> retry_if_due(const rclcpp::Time &now);
  bool awaiting_reply() const { return pending_time_sync.has_value(); }
  bool synced() const { return clock_mapping_.has_value(); }
  void reset();
  void accept_reply(const TimeSyncReply &reply, const rclcpp::Time &received,
                    const rclcpp::Logger &logger);

  struct Conversion {
    std::optional<rclcpp::Time> stamp;
    bool request_sync = false;
  };
  Conversion to_ros_time(std::uint32_t boot_id, std::uint64_t time_us,
                         const rclcpp::Time &now);

private:
  struct PendingTimeSync {
    std::uint32_t request_id;
    rclcpp::Time ros_send_time;
    std::chrono::steady_clock::time_point deadline;
    unsigned retries;
  };
  struct ClockMapping {
    std::uint32_t boot_id;
    std::uint64_t sync_time_us;
    rclcpp::Time sync_time;
  };

  std::chrono::milliseconds reply_timeout;
  unsigned max_retries;
  std::uint32_t next_request_id_ = 0;
  std::optional<PendingTimeSync> pending_time_sync;
  std::optional<ClockMapping> clock_mapping_;
};

} // namespace nantrobot_hardware::mcu
