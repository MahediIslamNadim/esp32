#include <cassert>
#include <cstdint>
#include <iostream>

#include "../lib/Espfc/src/Utils/BlackboxCrcAndFailsafe.hpp"

namespace {

void testCrcVectors() {
  using espfc::utils::crc16Ccitt;
  using espfc::utils::crc8DvbS2;

  const uint8_t ascii[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  // Standard CRC-16/CCITT-FALSE check value for "123456789" is 0x29B1
  assert(crc16Ccitt(ascii, sizeof(ascii)) == 0x29B1u);
  // Standard CRC-8/DVB-S2 check value for "123456789" is 0xBC
  assert(crc8DvbS2(ascii, sizeof(ascii)) == 0xBCu);

  // Null / zero-length guards
  assert(crc8DvbS2(nullptr, 10) == 0x00u);
  assert(crc16Ccitt(nullptr, 10) == 0xFFFFu);
}

void testMspV2RoundTripAndTamperRejection() {
  using espfc::utils::decodeMspV2Frame;
  using espfc::utils::encodeMspV2Frame;
  using espfc::utils::MspV2FrameView;

  const uint8_t payload[] = {0x11, 0x22, 0x33, 0x44};
  uint8_t buf[32] = {};

  // Capacity too small must fail cleanly
  assert(encodeMspV2Frame(0x1002u, payload, 4u, buf, 10u) == 0u);

  const size_t n = encodeMspV2Frame(0x1002u, payload, 4u, buf, sizeof(buf), '>', 0x01u);
  assert(n == 13u);

  MspV2FrameView view{};
  assert(decodeMspV2Frame(buf, n, view));
  assert(view.direction == '>');
  assert(view.flags == 0x01u);
  assert(view.command == 0x1002u);
  assert(view.payload_len == 4u);
  assert(view.payload != nullptr && view.payload[0] == 0x11u && view.payload[3] == 0x44u);

  // Bit-flip in payload must fail CRC check
  buf[9] ^= 0x01u;
  assert(!decodeMspV2Frame(buf, n, view));

  // Truncated frame must fail
  assert(!decodeMspV2Frame(buf, n - 1u, view));
}

void testFailsafeStateMachineAndWrapAround() {
  using espfc::utils::FailsafeStage;
  using espfc::utils::FailsafeStateMachine;

  FailsafeStateMachine fs(500u, 1500u, 3u);
  assert(fs.update(1000u, true) == FailsafeStage::NORMAL);
  assert(fs.update(1499u, false) == FailsafeStage::NORMAL);
  assert(fs.update(1500u, false) == FailsafeStage::STAGE1_HOLD);
  assert(fs.update(2499u, false) == FailsafeStage::STAGE1_HOLD);
  assert(fs.update(2500u, false) == FailsafeStage::STAGE2_LAND_OR_DROP);

  // Hysteresis recovery requires 3 consecutive valid frames
  assert(fs.update(2600u, true) == FailsafeStage::STAGE2_LAND_OR_DROP);
  assert(fs.update(2620u, true) == FailsafeStage::STAGE2_LAND_OR_DROP);
  assert(fs.update(2640u, true) == FailsafeStage::NORMAL);

  // Verify uint32_t millis() wrap-around near UINT32_MAX
  fs.reset(0xFFFFFF00u);
  assert(fs.update(0xFFFFFF00u + 600u, false) == FailsafeStage::STAGE1_HOLD);
}

}  // namespace

int main() {
  testCrcVectors();
  testMspV2RoundTripAndTamperRejection();
  testFailsafeStateMachineAndWrapAround();
  std::cout << "All 3 BlackboxCrcAndFailsafe C++17 tests passed.\n";
  return 0;
}
