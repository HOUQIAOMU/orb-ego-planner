#include "micovio/mavlink_parser.hpp"

namespace micovio {
std::optional<Sample> Parser::push(uint8_t byte, ReceiveTime time) {
  ++stats_.bytes;
  const auto status = mavlink_frame_char_buffer(&rx_, &state_, byte, &message_, &result_);
  if (status != MAVLINK_FRAMING_OK) {
    if (status == MAVLINK_FRAMING_BAD_CRC) ++stats_.bad_crc;
    if (status == MAVLINK_FRAMING_BAD_SIGNATURE) ++stats_.bad_signature;
    return {};
  }
  if (message_.magic != MAVLINK_STX) {
    ++stats_.v1;
    return {};
  }
  switch (message_.msgid) {
    case MAVLINK_MSG_ID_ODOMETRY: {
      mavlink_odometry_t odom{};
      mavlink_msg_odometry_decode(&message_, &odom);
      ++stats_.odom;
      return Sample{time, message_.sysid, message_.compid, message_.seq, odom};
    }
    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
      mavlink_distance_sensor_t distance{};
      mavlink_msg_distance_sensor_decode(&message_, &distance);
      ++stats_.distance;
      return Sample{time, message_.sysid, message_.compid, message_.seq, distance};
    }
    default:
      ++stats_.other;
      return {};
  }
}
}  // namespace micovio
