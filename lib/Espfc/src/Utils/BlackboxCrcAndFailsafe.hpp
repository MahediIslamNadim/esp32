#ifndef ESPFC_UTILS_BLACKBOX_CRC_AND_FAILSAFE_HPP
#define ESPFC_UTILS_BLACKBOX_CRC_AND_FAILSAFE_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace espfc {
namespace utils {

/**
 * CRC-8/DVB-S2 (polynomial 0xD5, init 0x00) used by MSPv2 and CRSF/ELRS frames.
 */
inline uint8_t crc8DvbS2(const uint8_t* data, size_t len, uint8_t init = 0x00u) {
  if (data == nullptr || len == 0u) {
    return init;
  }
  uint8_t crc = init;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      if (crc & 0x80u) {
        crc = static_cast<uint8_t>((crc << 1u) ^ 0xD5u);
      } else {
        crc = static_cast<uint8_t>(crc << 1u);
      }
    }
  }
  return crc;
}

/**
 * CRC-16/CCITT-FALSE (polynomial 0x1021, init 0xFFFF) for telemetry/Blackbox framing.
 */
inline uint16_t crc16Ccitt(const uint8_t* data, size_t len, uint16_t init = 0xFFFFu) {
  if (data == nullptr || len == 0u) {
    return init;
  }
  uint16_t crc = init;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8u;
    for (int bit = 0; bit < 8; ++bit) {
      if (crc & 0x8000u) {
        crc = static_cast<uint16_t>((crc << 1u) ^ 0x1021u);
      } else {
        crc = static_cast<uint16_t>(crc << 1u);
      }
    }
  }
  return crc;
}

struct MspV2FrameView {
  char direction = '<';
  uint8_t flags = 0;
  uint16_t command = 0;
  uint16_t payload_len = 0;
  const uint8_t* payload = nullptr;
};

/**
 * Encodes an MSPv2 frame into out_buf:
 *   '$', 'X', direction ('<' or '>'), flags, cmd_lo, cmd_hi, len_lo, len_hi, payload..., crc8
 * Returns total encoded bytes, or 0 if arguments/capacity are invalid.
 */
inline size_t encodeMspV2Frame(
    uint16_t command,
    const uint8_t* payload,
    uint16_t payload_len,
    uint8_t* out_buf,
    size_t out_cap,
    char direction = '<',
    uint8_t flags = 0u) {
  if (out_buf == nullptr) return 0u;
  if (payload_len > 0u && payload == nullptr) return 0u;
  if (direction != '<' && direction != '>' && direction != '!') return 0u;

  const size_t total_len = 9u + static_cast<size_t>(payload_len);
  if (out_cap < total_len) return 0u;

  out_buf[0] = static_cast<uint8_t>('$');
  out_buf[1] = static_cast<uint8_t>('X');
  out_buf[2] = static_cast<uint8_t>(direction);
  out_buf[3] = flags;
  out_buf[4] = static_cast<uint8_t>(command & 0xFFu);
  out_buf[5] = static_cast<uint8_t>((command >> 8u) & 0xFFu);
  out_buf[6] = static_cast<uint8_t>(payload_len & 0xFFu);
  out_buf[7] = static_cast<uint8_t>((payload_len >> 8u) & 0xFFu);

  if (payload_len > 0u) {
    std::memcpy(out_buf + 8u, payload, payload_len);
  }

  // MSPv2 CRC covers bytes [3 .. 8 + payload_len)
  out_buf[8u + payload_len] = crc8DvbS2(out_buf + 3u, 5u + static_cast<size_t>(payload_len));
  return total_len;
}

/**
 * Validates and decodes an MSPv2 frame without copying the payload.
 * Returns true only if header, length, and CRC-8/DVB-S2 all match.
 */
inline bool decodeMspV2Frame(const uint8_t* buf, size_t len, MspV2FrameView& out_view) {
  if (buf == nullptr || len < 9u) return false;
  if (buf[0] != static_cast<uint8_t>('$') || buf[1] != static_cast<uint8_t>('X')) {
    return false;
  }
  const char dir = static_cast<char>(buf[2]);
  if (dir != '<' && dir != '>' && dir != '!') return false;

  const uint16_t payload_len =
      static_cast<uint16_t>(buf[6]) | (static_cast<uint16_t>(buf[7]) << 8u);
  const size_t expected_len = 9u + static_cast<size_t>(payload_len);
  if (len != expected_len) return false;

  const uint8_t expected_crc = crc8DvbS2(buf + 3u, 5u + static_cast<size_t>(payload_len));
  if (buf[8u + payload_len] != expected_crc) return false;

  out_view.direction = dir;
  out_view.flags = buf[3];
  out_view.command = static_cast<uint16_t>(buf[4]) | (static_cast<uint16_t>(buf[5]) << 8u);
  out_view.payload_len = payload_len;
  out_view.payload = payload_len > 0u ? (buf + 8u) : nullptr;
  return true;
}

enum class FailsafeStage : uint8_t {
  NORMAL = 0,
  STAGE1_HOLD = 1,
  STAGE2_LAND_OR_DROP = 2,
};

/**
 * Two-stage RC failsafe state machine with wrap-safe uint32_t timestamps and
 * consecutive-valid-frame hysteresis recovery.
 */
class FailsafeStateMachine {
 public:
  FailsafeStateMachine(
      uint32_t stage1_timeout_ms = 500u,
      uint32_t stage2_timeout_ms = 1500u,
      uint8_t recovery_frames_required = 5u)
      : stage1_timeout_ms_(stage1_timeout_ms),
        stage2_timeout_ms_(stage2_timeout_ms < stage1_timeout_ms ? stage1_timeout_ms : stage2_timeout_ms),
        recovery_frames_required_(recovery_frames_required == 0u ? 1u : recovery_frames_required) {}

  FailsafeStage update(uint32_t now_ms, bool rx_frame_valid) {
    if (!initialized_) {
      initialized_ = true;
      last_valid_ms_ = now_ms;
    }

    if (rx_frame_valid) {
      last_valid_ms_ = now_ms;
      if (stage_ == FailsafeStage::NORMAL) {
        return stage_;
      }
      if (consecutive_valid_ < 255u) {
        ++consecutive_valid_;
      }
      if (consecutive_valid_ >= recovery_frames_required_) {
        stage_ = FailsafeStage::NORMAL;
        consecutive_valid_ = 0u;
      }
      return stage_;
    }

    consecutive_valid_ = 0u;
    const uint32_t elapsed_ms = now_ms - last_valid_ms_;  // wrap-safe unsigned subtraction
    if (elapsed_ms >= stage2_timeout_ms_) {
      stage_ = FailsafeStage::STAGE2_LAND_OR_DROP;
    } else if (elapsed_ms >= stage1_timeout_ms_) {
      stage_ = FailsafeStage::STAGE1_HOLD;
    }
    return stage_;
  }

  FailsafeStage stage() const { return stage_; }

  void reset(uint32_t now_ms) {
    initialized_ = true;
    last_valid_ms_ = now_ms;
    consecutive_valid_ = 0u;
    stage_ = FailsafeStage::NORMAL;
  }

 private:
  uint32_t stage1_timeout_ms_;
  uint32_t stage2_timeout_ms_;
  uint8_t recovery_frames_required_;
  bool initialized_ = false;
  uint32_t last_valid_ms_ = 0u;
  uint8_t consecutive_valid_ = 0u;
  FailsafeStage stage_ = FailsafeStage::NORMAL;
};

}  // namespace utils
}  // namespace espfc

#endif  // ESPFC_UTILS_BLACKBOX_CRC_AND_FAILSAFE_HPP
