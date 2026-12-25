#pragma once
#include "micovio/micovio_data.hpp"
#include <optional>

namespace micovio {
class Parser {
 public:
  std::optional<Sample> push(uint8_t byte, ReceiveTime time);
  const Stats& stats() const { return stats_; }
 private:
  mavlink_message_t rx_{}, message_{};
  mavlink_status_t state_{}, result_{};
  Stats stats_{};
};
}  // namespace micovio
