#include "micovio/mavlink_parser.hpp"
#include <array>
#include <iostream>
#include <stdexcept>

void check(bool ok) {
  if (!ok) throw std::runtime_error("parser regression");
}

int main() {
  micovio::Parser p;
  // Real 51-byte UART frame, including CRC 0xc9cd.
  std::array<uint8_t, 51> d{
      0xfd,0x27,0,0,0xd4,1,0xc5,0x84,0,0,0x13,0x90,5,0,2,0,
      0xb0,4,0x10,1,0,0,0x19,0xff};
  d[48]=100; d[49]=0xcd; d[50]=0xc9;
  p.push(0x12, {});
  d[18] ^= 1;
  for (auto b : d) check(!p.push(b, {}));
  check(p.stats().bad_crc == 1);
  d[18] ^= 1;
  for (size_t i=0; i<50; ++i) check(!p.push(d[i], {}));
  auto out = p.push(d.back(), {3,4});
  check(out && out->component==197 && out->received.monotonic_ns==4);
  check(std::get<mavlink_distance_sensor_t>(out->payload).current_distance==272);

  mavlink_odometry_t od{};
  od.x=1.25f; od.vy=-0.5f; od.q[0]=1; od.time_usec=123456;
  od.frame_id=20; od.child_frame_id=12;
  mavlink_message_t msg{};
  uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
  for (int quality : {-1, 0, 85}) {
    od.quality=quality;
    mavlink_msg_odometry_encode(1,197,&msg,&od);
    const auto len=mavlink_msg_to_send_buffer(bytes,&msg);
    for (int i=0; i<len; ++i) out=p.push(bytes[i], {});
    check(out.has_value());
    const auto& v=std::get<mavlink_odometry_t>(out->payload);
    check(v.x==od.x && v.vy==od.vy && v.quality==quality && v.time_usec==123456);
  }
  check(p.stats().distance==1 && p.stats().odom==3);
  std::cout<<"CRC rejection, 272 cm capture and odometry round trips OK\n";
}
