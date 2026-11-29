#include "protocol.hpp"

#include <algorithm>
#include <optional>
#include <stdexcept>

namespace nantrobot_hardware::mcu {

namespace {
constexpr std::size_t header_size = 3;
constexpr auto max_payload = std::max({
    payload_size(DRIVE_COMMAND), payload_size(DRIVE_FEEDBACK), payload_size(TIME_SYNC_REQUEST),
    payload_size(TIME_SYNC_REPLY), payload_size(IMU_FEEDBACK),
    payload_size(GRIPPER_COMMAND), payload_size(GRIPPER_FEEDBACK)});
constexpr auto max_raw_size = header_size + max_payload + sizeof(std::uint16_t);
static_assert(max_raw_size < 254, "Short-frame COBS requires fewer than 254 bytes");
constexpr auto max_encoded_size = max_raw_size + 1;

std::uint16_t crc16(const std::uint8_t *bytes, std::size_t size) {
  std::uint16_t crc = 0xFFFF;

  for (std::size_t i = 0; i < size; ++i) {
    crc ^= static_cast<std::uint16_t>(bytes[i] << 8);

    for (int bit = 0; bit < 8; ++bit) {
      const bool high_bit_set = (crc & 0x8000) != 0;
      crc = static_cast<std::uint16_t>(crc << 1);
      if (high_bit_set)
        crc ^= 0x1021;
    }
  }

  return crc;
}

Frame cobs_encode(const Frame &raw) {
  if (raw.size() >= 254)
    throw std::length_error("Short-frame COBS requires fewer than 254 bytes");

  Frame encoded;
  encoded.reserve(raw.size() + 1);
  encoded.push_back(0);  // Placeholder for the first block's code byte.
  std::size_t code_index = 0;

  for (std::uint8_t byte : raw) {
    if (byte == 0) {
      encoded[code_index] =
          static_cast<std::uint8_t>(encoded.size() - code_index);
      code_index = encoded.size();
      encoded.push_back(0);  // Start the next block.
    } else {
      encoded.push_back(byte);
    }
  }

  encoded[code_index] =
      static_cast<std::uint8_t>(encoded.size() - code_index);
  return encoded;
}

std::optional<Frame> cobs_decode(const Frame &encoded) {
  if (encoded.empty()) {
    return std::nullopt;
  }

  Frame raw;
  raw.reserve(encoded.size());
  std::size_t pos = 0;

  while (pos < encoded.size()) {
    const std::uint8_t code = encoded[pos++];
    if (code == 0 || code - 1u > encoded.size() - pos) {
      return std::nullopt;  // Invalid code or truncated block.
    }

    const auto count = static_cast<std::size_t>(code - 1);
    raw.insert(raw.end(), encoded.begin() + pos, encoded.begin() + pos + count);
    pos += count;

    if (code != 0xFF && pos < encoded.size()) {
      raw.push_back(0);
    }
  }

  return raw;
}

} // namespace

Frame FrameEncoder::finish() {
  this->append(crc16(bytes.data(), bytes.size()));
  Frame encoded = cobs_encode(bytes);
  encoded.push_back(0);
  bytes.resize(1);  // Retain the version for the next message.
  return encoded;
}

std::vector<FirmwareMessage> FrameDecoder::consume(const std::uint8_t *bytes,
                                                   std::size_t size) {
  std::vector<FirmwareMessage> messages;
  for (std::size_t i = 0; i < size; ++i) {
    if (bytes[i] != 0) {
      if (pending_bytes.size() == max_encoded_size)
        discarding = true;
      if (!discarding)
        pending_bytes.push_back(bytes[i]);
      continue;
    }

    if (!discarding && !pending_bytes.empty()) {
      const auto raw = cobs_decode(pending_bytes);
      if (raw)
        accept_frame(*raw, messages);
    }
    reset();
  }
  return messages;
}

void FrameDecoder::accept_frame(const Frame &raw, std::vector<FirmwareMessage> &messages) const {
  if (raw.size() < header_size || raw[0] != version)
    return;

  const auto type = static_cast<FrameType>(raw[1]);
  const auto expected = payload_size(type);
  const auto crc_offset = header_size + expected;
  if (expected == 0 || raw[2] != expected || raw.size() != crc_offset + sizeof(std::uint16_t))
    return;
  if (crc16(raw.data(), crc_offset) != read_uint<std::uint16_t>(raw.data() + crc_offset))
    return;

  // Ignore validated outbound echoes.
  if (type != DRIVE_COMMAND && type != TIME_SYNC_REQUEST &&
      type != GRIPPER_COMMAND)
    messages.push_back(decode_payload(type, raw.data() + header_size));
}

void FrameDecoder::reset() {
  pending_bytes.clear();
  discarding = false;
}

} // namespace nantrobot_hardware::mcu
