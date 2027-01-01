#include "../lib/EscDriver/src/DshotFrameCodec.hpp"

#include <cassert>
#include <iostream>
#include <limits>

namespace {

void testStandardAndBidirectionalDshotRoundTrip() {
    // Known DShot reference vector: throttle=1046, telemetry=false -> payload=2092 (0x82C), crc=8^2^C=6 -> 0x82C6
    const uint16_t refFrame = escdriver::encodeDshotFrame(1046, false, false);
    assert(refFrame == 0x82C6u);

    escdriver::DshotDecodedFrame decoded{};
    assert(escdriver::decodeDshotFrame(refFrame, decoded, false));
    assert(decoded.valid);
    assert(decoded.value == 1046u);
    assert(decoded.telemetry == false);

    // Single-bit flip must fail CRC
    assert(!escdriver::decodeDshotFrame(static_cast<uint16_t>(refFrame ^ 0x0040u), decoded, false));
    assert(!decoded.valid);

    // Bidirectional DShot uses inverted CRC
    const uint16_t bidirFrame = escdriver::encodeDshotFrame(1500, true, true);
    assert(escdriver::decodeDshotFrame(bidirFrame, decoded, true));
    assert(decoded.valid);
    assert(decoded.value == 1500u);
    assert(decoded.telemetry == true);
    assert(!escdriver::decodeDshotFrame(bidirFrame, decoded, false));
}

void testThrottleMappingAndFailSafe() {
    assert(escdriver::throttleNormalizedToDshot(0.5f, /*armed=*/false) == escdriver::kDshotCmdMotorStop);
    assert(escdriver::throttleNormalizedToDshot(0.0f, /*armed=*/true) == escdriver::kDshotMinThrottle);
    assert(escdriver::throttleNormalizedToDshot(1.0f, /*armed=*/true) == escdriver::kDshotMaxThrottle);
    assert(escdriver::throttleNormalizedToDshot(1.5f, /*armed=*/true) == escdriver::kDshotMaxThrottle);
    assert(escdriver::throttleNormalizedToDshot(-0.1f, /*armed=*/true) == escdriver::kDshotCmdMotorStop);
    assert(
        escdriver::throttleNormalizedToDshot(std::numeric_limits<float>::quiet_NaN(), true) ==
        escdriver::kDshotCmdMotorStop
    );
}

void testBidirectionalErpmTelemetryDecoding() {
    escdriver::DshotTelemetrySample sample{};

    // Stopped motor sentinel (0x0FFF)
    const uint16_t stoppedPkt = escdriver::encodeBidirErpmPacket(escdriver::kDshotTelemetryStopped);
    assert(escdriver::decodeBidirErpmPacket(stoppedPkt, 14, sample));
    assert(sample.valid && sample.stopped && sample.erpm == 0u && sample.mechanicalRpm == 0u);

    // Active motor: exponent=2, mantissa=250 -> periodUs = 250 << 2 = 1000 us
    // eRPM = 60,000,000 / 1000 = 60,000 eRPM -> 14-pole motor (7 pole pairs) = 8571 RPM
    const uint16_t payload = static_cast<uint16_t>((2u << 9) | 250u);
    const uint16_t activePkt = escdriver::encodeBidirErpmPacket(payload);
    assert(escdriver::decodeBidirErpmPacket(activePkt, 14, sample));
    assert(sample.valid && !sample.stopped);
    assert(sample.periodUs == 1000u);
    assert(sample.erpm == 60000u);
    assert(sample.mechanicalRpm == 8571u);

    // Corrupted telemetry packet rejected
    assert(!escdriver::decodeBidirErpmPacket(static_cast<uint16_t>(activePkt ^ 0x0001u), 14, sample));
    assert(!sample.valid);
}

}  // namespace

int main() {
    testStandardAndBidirectionalDshotRoundTrip();
    testThrottleMappingAndFailSafe();
    testBidirectionalErpmTelemetryDecoding();
    std::cout << "ALL 3 DSHOT CODEC TEST SUITES PASSED\n";
    return 0;
}
