#pragma once
#include <common/mavlink.h>
#include <cstdint>
#include <variant>

namespace micovio {
// Both timestamps refer to the end of the host read, not sensor sample time.
struct ReceiveTime {
  int64_t unix_ns;
  int64_t monotonic_ns;
};
struct Sample {
  ReceiveTime received;
  uint32_t system;
  uint8_t component, sequence;
  std::variant<mavlink_odometry_t, mavlink_distance_sensor_t> payload;
};
struct Stats {
  uint64_t bytes{}, odom{}, distance{}, bad_crc{}, bad_signature{}, other{}, v1{};
};
}  // namespace micovio
