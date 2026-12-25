#include "micovio/micovio_driver.hpp"
#include <chrono>
#include <iostream>
#include <pty.h>
#include <stdexcept>
#include <unistd.h>

using namespace std::chrono_literals;
void check(bool ok, const char* reason) {
  if (!ok) throw std::runtime_error(reason);
}

int main() {
  int master, slave;
  char path[128];
  check(openpty(&master, &slave, path, nullptr, nullptr)==0, "openpty");
  micovio::Driver driver(path, 921600);
  for (int run=0; run<2; ++run) {
    driver.start();
    check(!driver.latest().odometry, "stale snapshot after restart");
    std::vector<uint8_t> sent, received;
    // Simulate a busy main thread: no pollOnce calls during acquisition.
    for (unsigned i=1; i<=50; ++i) {
      mavlink_odometry_t od{};
      od.time_usec=i*10000;
      od.q[0]=1;
      od.quality=80;
      mavlink_message_t msg{};
      mavlink_msg_odometry_encode(1,197,&msg,&od);
      uint8_t buf[MAVLINK_MAX_PACKET_LEN];
      const auto n=mavlink_msg_to_send_buffer(buf,&msg);
      check(write(master,buf,n)==n,"PTY write");
      sent.insert(sent.end(),buf,buf+n);
      std::this_thread::sleep_for(10ms);
    }
    const auto deadline=std::chrono::steady_clock::now()+1s;
    while (driver.stats().odom<50 && std::chrono::steady_clock::now()<deadline)
      std::this_thread::sleep_for(5ms);
    const auto snap=driver.latest();
    check(snap.stats.odom==50 && snap.odometry,"capture stalled");
    check(std::get<mavlink_odometry_t>(snap.odometry->payload).time_usec==500000,"snapshot");
    driver.stop();
    unsigned count=0;
    auto sample=[&](const micovio::Sample& s) {
      check(std::get<mavlink_odometry_t>(s.payload).time_usec==++count*10000,"sample order");
    };
    auto raw=[&](const uint8_t* b, size_t n){received.insert(received.end(),b,b+n);};
    while (driver.pollOnce(sample,raw)) {}
    check(count==50 && sent==received,"incomplete drain");
    std::cout << "run " << run+1 << ": captured 50, drained 50 in order, raw identical\n";
  }
  close(master);
  close(slave);
}
