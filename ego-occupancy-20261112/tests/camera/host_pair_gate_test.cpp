#include "capture_common.h"

#include <iostream>
#include <stdexcept>

int main() {
  try {
    ego_camera::HostPairGate gate;
    if (!gate.accept(10, 1'000'000, 20, 1'020'000))
      throw std::runtime_error("depth arriving 20 ms after color must pass");
    if (gate.accept(11, 1'021'000, 20, 1'020'000))
      throw std::runtime_error("a newer color must not reuse the last paired depth");
    if (gate.accept(11, 1'021'000, 21, 1'041'001))
      throw std::runtime_error("20.001 ms receive skew must fail");
    if (!gate.accept(12, 1'045'000, 21, 1'041'001))
      throw std::runtime_error("rejecting one pair must leave its new depth available");
    if (gate.accept(13, 0, 22, 1'046'000) || gate.accept(13, 1'045'000, 22, 1'046'000))
      throw std::runtime_error("absent and nonincreasing host timestamps must fail");
    if (!gate.accept(13, 1'066'000, 22, 1'046'000))
      throw std::runtime_error("color arriving 20 ms after depth must pass");

    ego_camera::TimestampGuard timestamps(ego_camera::kMaxRgbdPairSkewSec);
    if (!timestamps.accept(1.0, 1.020, 1, 1).empty())
      throw std::runtime_error("20 ms skew must pass after conversion to seconds");
    if (timestamps.accept(1.1, 1.120001, 1, 1) != "pair_skew_exceeded")
      throw std::runtime_error("20.001 ms skew must fail after conversion to seconds");
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
