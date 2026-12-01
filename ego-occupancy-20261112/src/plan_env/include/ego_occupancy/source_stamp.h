#pragma once

#include <cstdint>

namespace ego_occupancy {

/// Identity of the source map and its correction revision.
///
/// A new session, a new map token, or a new revision invalidates every older
/// snapshot derived from the previous identity.
struct SourceStamp {
  std::uint64_t session = 0;
  std::uint64_t map = 0;
  std::uint64_t revision = 0;

  bool operator==(const SourceStamp& other) const {
    return session == other.session && map == other.map && revision == other.revision;
  }

  bool operator!=(const SourceStamp& other) const { return !(*this == other); }
};

}  // namespace ego_occupancy
