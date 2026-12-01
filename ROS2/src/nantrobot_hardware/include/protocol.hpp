#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <type_traits>
#include <variant>
#include <vector>

namespace nantrobot_hardware::mcu {

using Frame = std::vector<std::uint8_t>;

enum FrameType : std::uint8_t {
  DRIVE_COMMAND = 1,
  DRIVE_FEEDBACK = 2,
  TIME_SYNC_REQUEST = 3,
  TIME_SYNC_REPLY = 4,
  IMU_FEEDBACK = 5,
  GRIPPER_COMMAND = 6,
  GRIPPER_FEEDBACK = 7,
};

constexpr std::uint8_t payload_size(FrameType type) {
  switch (type) {
  case DRIVE_COMMAND: return 13;
  case DRIVE_FEEDBACK: return 33;
  case TIME_SYNC_REQUEST: return 4;
  case TIME_SYNC_REPLY: return 16;
  case IMU_FEEDBACK: return 36;
  case GRIPPER_COMMAND: return 13;
  case GRIPPER_FEEDBACK: return 25;
  }
  return 0;
}

namespace drive_command_flags {
constexpr std::uint8_t permit_drive = 1u << 0;
}
namespace drive_status {
constexpr std::uint8_t enabled = 1u << 0;
constexpr std::uint8_t command_timeout = 1u << 1;
}
namespace gripper_command_flags {
constexpr std::uint8_t permit_motion = 1u << 0;
constexpr std::uint8_t suction_on = 1u << 1;
constexpr std::uint8_t update_suction = 1u << 2;
}
namespace gripper_status {
constexpr std::uint8_t motion_enabled = 1u << 0;
constexpr std::uint8_t lift_homed = 1u << 1;
constexpr std::uint8_t rotation_homed = 1u << 2;
constexpr std::uint8_t suction_on = 1u << 3;
constexpr std::uint8_t command_timeout = 1u << 4;
constexpr std::uint8_t fault = 1u << 5;
}

struct DriveCommand {
  std::uint32_t sequence;
  float speed_mps;
  float yaw_rate_radps;
  std::uint8_t status;
};
struct TimeSyncRequest {
  std::uint32_t id;
};
struct GripperCommand {
  std::uint32_t sequence;
  float height_m;
  float rotation_rad;
  std::uint8_t flags;
};
struct DriveFeedback {
  std::uint32_t boot_id;
  std::uint64_t sample_time_us;
  float left_wheel_position_rad;
  float right_wheel_position_rad;
  float left_wheel_speed_radps;
  float right_wheel_speed_radps;
  std::uint32_t last_applied_sequence;
  std::uint8_t status;
};
struct TimeSyncReply {
  std::uint32_t id;
  std::uint32_t boot_id;
  std::uint64_t time_us;
};
struct ImuFeedback {
  std::uint32_t boot_id;
  std::uint64_t sample_time_us;
  float angular_velocity_x_radps;
  float angular_velocity_y_radps;
  float angular_velocity_z_radps;
  float linear_acceleration_x_mps2;
  float linear_acceleration_y_mps2;
  float linear_acceleration_z_mps2;
};
struct GripperFeedback {
  std::uint32_t boot_id;
  std::uint64_t sample_time_us;
  float height_m;
  float rotation_rad;
  std::uint32_t last_applied_sequence;
  std::uint8_t status;
};

using RobotMessage = std::variant<DriveCommand, TimeSyncRequest, GripperCommand>;
using FirmwareMessage = std::variant<DriveFeedback, TimeSyncReply, ImuFeedback, GripperFeedback>;

template <typename T>
T read_uint(const std::uint8_t *bytes) {
  static_assert(std::is_integral_v<T> && std::is_unsigned_v<T>);
  T value = 0;
  for (std::size_t i = 0; i < sizeof(T); ++i)
    value |= static_cast<T>(bytes[i]) << (8 * i);
  return value;
}

class FrameEncoder {
public:
  explicit FrameEncoder(std::uint8_t version);
  Frame encode(const RobotMessage &message);

private:
  template <typename T>
  void append(T value) {
    static_assert(std::is_integral_v<T> && std::is_unsigned_v<T>);
    for (std::size_t i = 0; i < sizeof(T); ++i)
      bytes.push_back(static_cast<std::uint8_t>(value >> (8 * i)));
  }
  void append(FrameType type);
  void append(float value);
  void encode_payload(const DriveCommand &command);
  void encode_payload(const TimeSyncRequest &request);
  void encode_payload(const GripperCommand &command);
  Frame finish();

  Frame bytes;
};

class FrameDecoder {
public:
  explicit FrameDecoder(std::uint8_t version);
  std::vector<FirmwareMessage> consume(const std::uint8_t *bytes, std::size_t size);
  void reset();

private:
  static float read_float(const std::uint8_t *bytes);
  static FirmwareMessage decode_payload(std::uint8_t type, const std::uint8_t *payload);
  void accept_frame(const Frame &raw, std::vector<FirmwareMessage> &messages) const;

  std::uint8_t version;
  Frame pending_bytes;
  bool discarding = false;
};

} // namespace nantrobot_hardware::mcu
