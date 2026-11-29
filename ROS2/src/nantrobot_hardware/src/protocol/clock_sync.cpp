#include "clock_sync.hpp"

#include <stdexcept>

#include "rclcpp/duration.hpp"
#include "rclcpp/logging.hpp"

namespace nantrobot_hardware::mcu {

namespace {
constexpr auto reply_timeout = std::chrono::milliseconds(100);
constexpr unsigned max_retries = 5;
}

ClockSync::ClockSync(std::chrono::milliseconds timeout)
    : sync_timeout(timeout) {
  if (timeout.count() <= 0)
    throw std::invalid_argument("sync_timeout_ms must be positive");
}

TimeSyncRequest ClockSync::start_request(const rclcpp::Time &sent) {
  const TimeSyncRequest request{next_request_id_++};
  pending_time_sync = PendingTimeSync{request.id, sent, std::chrono::steady_clock::now() + reply_timeout, 0};
  return request;
}

std::optional<TimeSyncRequest> ClockSync::retry_if_due(const rclcpp::Time &now) {
  if (!pending_time_sync || std::chrono::steady_clock::now() < pending_time_sync->deadline)
    return std::nullopt;
  const auto retries = pending_time_sync->retries;
  if (retries == max_retries) {
    pending_time_sync.reset();
    return std::nullopt;
  }
  auto request = start_request(now);
  pending_time_sync->retries = retries + 1;
  return request;
}

void ClockSync::reset() {
  pending_time_sync.reset();
  clock_mapping_.reset();
}

void ClockSync::accept_reply(const TimeSyncReply &reply,
                             const rclcpp::Time &received,
                             const rclcpp::Logger &logger) {
  if (!pending_time_sync) {
    RCLCPP_ERROR(logger, "Time-sync received without prior request");
    return;
  }
  if (reply.id != pending_time_sync->request_id) {
    RCLCPP_ERROR(
        logger,
        "Time-sync request id (%u) doesn't match the pending request (%u)",
        reply.id, pending_time_sync->request_id);
    return;
  }

  const auto sent = pending_time_sync->ros_send_time;
  const auto round_trip = received - sent;
  if (round_trip.nanoseconds() < 0 ||
      round_trip.to_chrono<std::chrono::nanoseconds>() >= reply_timeout ||
      std::chrono::steady_clock::now() >= pending_time_sync->deadline) {
    return;
  }
  const auto midpoint =
      sent + rclcpp::Duration::from_nanoseconds(round_trip.nanoseconds() / 2);
  clock_mapping_ = ClockMapping{reply.boot_id, reply.time_us, midpoint,
                                std::chrono::steady_clock::now()};
  pending_time_sync.reset();
  RCLCPP_DEBUG(logger, "Time-sync reply %u (boot %u)", reply.id, reply.boot_id);
}

ClockSync::Conversion ClockSync::to_ros_time(std::uint32_t boot_id,
                                             std::uint64_t time_us,
                                             const rclcpp::Time &now) {
  if (!clock_mapping_)
    return {};
  const auto &mapping = *clock_mapping_;
  const auto ros_age =
      (now - mapping.sync_time).to_chrono<std::chrono::nanoseconds>();
  if (boot_id != mapping.boot_id || ros_age.count() < 0 ||
      ros_age > sync_timeout ||
      std::chrono::steady_clock::now() - mapping.accepted_at > sync_timeout) {
    clock_mapping_.reset();
    return {std::nullopt, true};
  }

  // Bound both directions before converting unsigned MCU microseconds to ROS
  // nanoseconds.
  const auto base = mapping.sync_time.nanoseconds();
  constexpr std::int64_t max_stamp =
      (std::int64_t{INT32_MAX} + 1) * 1000000000 - 1;
  if (base > max_stamp)
    return {};
  const bool earlier = time_us < mapping.sync_time_us;
  const auto delta =
      earlier ? mapping.sync_time_us - time_us : time_us - mapping.sync_time_us;
  const auto room = earlier ? base : max_stamp - base;
  if (delta > static_cast<std::uint64_t>(room / 1000))
    return {};
  const auto ns = static_cast<std::int64_t>(delta * 1000);
  return {rclcpp::Time(earlier ? base - ns : base + ns,
                       mapping.sync_time.get_clock_type())};
}

} // namespace nantrobot_hardware::mcu
