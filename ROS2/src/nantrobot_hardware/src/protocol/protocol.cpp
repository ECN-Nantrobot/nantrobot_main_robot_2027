#include "protocol.hpp"

#include <cstring>
#include <limits>
#include <stdexcept>

namespace nantrobot_hardware::mcu {

FrameEncoder::FrameEncoder(const std::uint8_t version) : bytes{version} {}

Frame FrameEncoder::encode(const RobotMessage &message) {
  std::visit([this](const auto &payload) { this->encode_payload(payload); },
             message);

  return finish();
}

void FrameEncoder::append(FrameType type) {
  this->bytes.push_back(type);
  this->bytes.push_back(payload_size(type));
}

void FrameEncoder::append(float value) {
  std::uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  this->append(bits);
}

void FrameEncoder::encode_payload(const DriveCommand &command) {
  this->append(DRIVE_COMMAND);
  this->append(command.sequence);
  this->append(command.speed_mps);
  this->append(command.yaw_rate_radps);
  this->append(static_cast<std::uint8_t>(command.status & drive_command_flags::permit_drive));
}

void FrameEncoder::encode_payload(const TimeSyncRequest &request) {
  this->append(TIME_SYNC_REQUEST);
  this->append(request.id);
}

void FrameEncoder::encode_payload(const GripperCommand &command) {
  this->append(GRIPPER_COMMAND);
  this->append(command.sequence);
  this->append(command.height_m);
  this->append(command.rotation_rad);
  this->append(static_cast<std::uint8_t>(
      command.flags & (gripper_command_flags::permit_motion |
                       gripper_command_flags::suction_on |
                       gripper_command_flags::update_suction)));
}

float FrameDecoder::read_float(const std::uint8_t *bytes) {
  const auto bits = read_uint<std::uint32_t>(bytes);
  float value;
  static_assert(sizeof(value) == sizeof(bits) &&
                std::numeric_limits<float>::is_iec559);
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

FirmwareMessage FrameDecoder::decode_payload(std::uint8_t type,
                                             const std::uint8_t *payload) {
  switch (type) {
  case DRIVE_FEEDBACK:
    return DriveFeedback{read_uint<std::uint32_t>(payload),
                         read_uint<std::uint64_t>(payload + 4),
                         read_float(payload + 12),
                         read_float(payload + 16),
                         read_float(payload + 20),
                         read_float(payload + 24),
                         read_uint<std::uint32_t>(payload + 28),
                         payload[32]};
  case TIME_SYNC_REPLY:
    return TimeSyncReply{read_uint<std::uint32_t>(payload),
                         read_uint<std::uint32_t>(payload + 4),
                         read_uint<std::uint64_t>(payload + 8)};
  case IMU_FEEDBACK:
    return ImuFeedback{read_uint<std::uint32_t>(payload),
                       read_uint<std::uint64_t>(payload + 4),
                       read_float(payload + 12),
                       read_float(payload + 16),
                       read_float(payload + 20),
                       read_float(payload + 24),
                       read_float(payload + 28),
                       read_float(payload + 32)};
  case GRIPPER_FEEDBACK:
    return GripperFeedback{read_uint<std::uint32_t>(payload),
                           read_uint<std::uint64_t>(payload + 4),
                           read_float(payload + 12),
                           read_float(payload + 16),
                           read_uint<std::uint32_t>(payload + 20),
                           payload[24]};
  }
  throw std::logic_error("Unexpected MCU payload type");
}

FrameDecoder::FrameDecoder(std::uint8_t version) : version(version) {}

} // namespace nantrobot_hardware::mcu
