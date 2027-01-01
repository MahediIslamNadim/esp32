#pragma once

#include <cmath>
#include <cstdint>

namespace escdriver {

inline constexpr uint16_t kDshotCmdMotorStop = 0;
inline constexpr uint16_t kDshotMinThrottle = 48;
inline constexpr uint16_t kDshotMaxThrottle = 2047;
inline constexpr uint16_t kDshotTelemetryStopped = 0x0FFF;

struct DshotDecodedFrame {
    uint16_t value = 0;        // 11-bit command (0..47) or throttle (48..2047)
    bool telemetry = false;    // 1-bit telemetry request flag
    uint8_t checksum = 0;      // 4-bit checksum
    bool valid = false;
};

struct DshotTelemetrySample {
    uint32_t periodUs = 0;     // Electrical commutation period in microseconds
    uint32_t erpm = 0;         // Electrical RPM
    uint32_t mechanicalRpm = 0;// Mechanical RPM (erpm / (poleCount / 2))
    bool stopped = true;
    bool valid = false;
};

/**
 * Compute 4-bit DShot checksum over a 12-bit payload (11-bit value + 1-bit telemetry).
 * Bidirectional DShot uses the bitwise-inverted checksum (~crc & 0x0F).
 */
inline constexpr uint8_t computeDshotChecksum(uint16_t payload12Bit, bool invertedCrc = false) {
    const uint8_t crc = static_cast<uint8_t>(
        (payload12Bit ^ (payload12Bit >> 4) ^ (payload12Bit >> 8)) & 0x0Fu
    );
    return invertedCrc ? static_cast<uint8_t>((~crc) & 0x0Fu) : crc;
}

/**
 * Encode a 16-bit DShot frame: [11-bit value][1-bit telemetry][4-bit CRC].
 */
inline constexpr uint16_t encodeDshotFrame(
    uint16_t value11Bit,
    bool telemetryRequest = false,
    bool invertedCrc = false
) {
    const uint16_t clamped = (value11Bit > kDshotMaxThrottle) ? kDshotMaxThrottle : value11Bit;
    const uint16_t payload = static_cast<uint16_t>((clamped << 1) | (telemetryRequest ? 1u : 0u));
    const uint8_t crc = computeDshotChecksum(payload, invertedCrc);
    return static_cast<uint16_t>((payload << 4) | crc);
}

/**
 * Decode and verify a 16-bit DShot frame.
 */
inline bool decodeDshotFrame(
    uint16_t frame,
    DshotDecodedFrame& out,
    bool invertedCrc = false
) {
    const uint16_t payload = static_cast<uint16_t>((frame >> 4) & 0x0FFFu);
    const uint8_t rxCrc = static_cast<uint8_t>(frame & 0x0Fu);
    const uint8_t expectedCrc = computeDshotChecksum(payload, invertedCrc);

    out.value = static_cast<uint16_t>((payload >> 1) & 0x07FFu);
    out.telemetry = (payload & 0x01u) != 0u;
    out.checksum = rxCrc;
    out.valid = (rxCrc == expectedCrc);
    return out.valid;
}

/**
 * Map normalized throttle [0.0, 1.0] to DShot throttle [48, 2047].
 * NaN, Inf, or negative values fail-safe to kDshotCmdMotorStop (0).
 */
inline uint16_t throttleNormalizedToDshot(float normalizedThrottle, bool armed) {
    if (!armed || !std::isfinite(normalizedThrottle) || normalizedThrottle < 0.0f) {
        return kDshotCmdMotorStop;
    }
    const float clamped = (normalizedThrottle > 1.0f) ? 1.0f : normalizedThrottle;
    const float scaled = static_cast<float>(kDshotMinThrottle) +
                         clamped * static_cast<float>(kDshotMaxThrottle - kDshotMinThrottle);
    const uint16_t rounded = static_cast<uint16_t>(std::lround(scaled));
    if (rounded < kDshotMinThrottle) return kDshotMinThrottle;
    if (rounded > kDshotMaxThrottle) return kDshotMaxThrottle;
    return rounded;
}

/**
 * Encode a 12-bit eRPM telemetry value into a 16-bit Bidirectional DShot telemetry packet.
 */
inline constexpr uint16_t encodeBidirErpmPacket(uint16_t value12Bit) {
    const uint16_t payload = static_cast<uint16_t>(value12Bit & 0x0FFFu);
    const uint8_t crc = computeDshotChecksum(payload, /*invertedCrc=*/true);
    return static_cast<uint16_t>((payload << 4) | crc);
}

/**
 * Decode a 16-bit Bidirectional DShot eRPM telemetry packet:
 *   bits [15:13] = 3-bit shift exponent (e)
 *   bits [12:4]  = 9-bit mantissa (m)
 *   bits [3:0]   = 4-bit inverted CRC
 * Period in microseconds = m << e; eRPM = 60,000,000 / periodUs.
 */
inline bool decodeBidirErpmPacket(
    uint16_t raw16Bit,
    uint8_t motorPoleCount,
    DshotTelemetrySample& out
) {
    out = DshotTelemetrySample{};
    const uint16_t payload = static_cast<uint16_t>((raw16Bit >> 4) & 0x0FFFu);
    const uint8_t rxCrc = static_cast<uint8_t>(raw16Bit & 0x0Fu);
    const uint8_t expectedCrc = computeDshotChecksum(payload, /*invertedCrc=*/true);

    if (rxCrc != expectedCrc) {
        out.valid = false;
        return false;
    }

    if (payload == kDshotTelemetryStopped || payload == 0u) {
        out.periodUs = 0;
        out.erpm = 0;
        out.mechanicalRpm = 0;
        out.stopped = true;
        out.valid = true;
        return true;
    }

    const uint8_t exponent = static_cast<uint8_t>((payload >> 9) & 0x07u);
    const uint16_t mantissa = static_cast<uint16_t>(payload & 0x01FFu);
    const uint32_t periodUs = static_cast<uint32_t>(mantissa) << exponent;

    if (periodUs == 0u) {
        out.valid = false;
        return false;
    }

    const uint32_t erpm = 60000000u / periodUs;
    const uint32_t polePairs = (motorPoleCount >= 2u) ? static_cast<uint32_t>(motorPoleCount / 2u) : 1u;

    out.periodUs = periodUs;
    out.erpm = erpm;
    out.mechanicalRpm = erpm / polePairs;
    out.stopped = false;
    out.valid = true;
    return true;
}

}  // namespace escdriver
