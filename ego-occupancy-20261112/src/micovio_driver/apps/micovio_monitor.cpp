#include "micovio/micovio_driver.hpp"
#include "micovio_recorder.hpp"
#include <charconv>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <string_view>

namespace {
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }

int number(std::string_view s) {
  int n{};
  const auto end = s.data() + s.size();
  auto r = std::from_chars(s.data(), end, n);
  if (r.ec != std::errc{} || r.ptr != end || n < 0)
    throw std::invalid_argument("Expected non-negative integer");
  return n;
}

struct Display {
  std::optional<mavlink_odometry_t> odom;
  std::optional<mavlink_distance_sensor_t> distance;
  micovio::Stats prev;

  void show(const micovio::Stats& cur, double dt, double elapsed) {
    std::cout << std::fixed << std::setprecision(1) << elapsed << "s bytes=" << cur.bytes-prev.bytes
              << " ODOM=" << (cur.odom-prev.odom)/dt << "Hz DIST=" << (cur.distance-prev.distance)/dt
              << "Hz crc_bad=" << cur.bad_crc-prev.bad_crc << std::setprecision(3);
    if (odom) {
      const auto& o = *odom;
      std::cout << " xyz_m=(" << o.x << ',' << o.y << ',' << o.z
                << ") v_mps=(" << o.vx << ',' << o.vy << ',' << o.vz
                << ") q_wxyz=(" << o.q[0] << ',' << o.q[1] << ',' << o.q[2] << ',' << o.q[3]
                << ") frames=" << +o.frame_id << '/' << +o.child_frame_id
                << " quality=" << +o.quality << " reset=" << +o.reset_counter;
      if (o.quality < 0) std::cout << " INVALID";
    }
    if (distance) std::cout << " distance_cm=" << distance->current_distance
                            << " signal=" << +distance->signal_quality;
    std::cout << std::endl;
    prev = cur;
    odom.reset();
    distance.reset();
  }
};
}  // namespace

int main(int argc, char** argv) try {
  std::string port="/dev/ttyS4", log;
  micovio::Limits limits;
  int baud=921600, seconds=0;
  for (int i=1; i<argc; ++i) {
    const std::string opt=argv[i];
    if (opt=="--help") {
      std::cout << "micovio_monitor [--port /dev/ttyS4] [--baud 921600] "
                   "[--seconds 0] [--record logs]\n"
                   "[--link-ms 500] [--odom-ms 200] [--good-frames 3] [--min-quality 1]\n"
                   "[--max-speed-mps 0] [--max-jump-cm 0] (0 disables motion limits)\n0 seconds runs until Ctrl+C.\n";
      return 0;
    }
    if (++i == argc) throw std::invalid_argument("Missing value for "+opt);
    if (opt=="--port") port=argv[i];
    else if (opt=="--baud") baud=number(argv[i]);
    else if (opt=="--seconds") seconds=number(argv[i]);
    else if (opt=="--record") log=argv[i];
    else if (opt=="--link-ms") limits.link_ms=number(argv[i]);
    else if (opt=="--odom-ms") limits.odom_ms=number(argv[i]);
    else if (opt=="--good-frames") limits.recovery_frames=number(argv[i]);
    else if (opt=="--min-quality") limits.min_quality=number(argv[i]);
    else if (opt=="--max-speed-mps") limits.max_speed=number(argv[i]);
    else if (opt=="--max-jump-cm") limits.max_jump=number(argv[i])/100.0;
    else throw std::invalid_argument("Unknown option "+opt);
  }
  std::signal(SIGINT, stop);
  std::signal(SIGTERM, stop);
  micovio::Driver driver(port, baud, limits);
  std::cout << "RX only: " << port << ' ' << baud << " 8N1" << std::endl;
  std::optional<Recorder> recorder;
  if (!log.empty()) recorder.emplace(log);
  Display display;
  micovio::Driver::OnSample onSample = [&](const micovio::Sample& s) {
    if (recorder) recorder->record(s);
    if (auto o=std::get_if<mavlink_odometry_t>(&s.payload)) display.odom=*o;
    else display.distance=std::get<mavlink_distance_sensor_t>(s.payload);
  };
  micovio::Driver::OnBytes onBytes;
  if (recorder) onBytes = [&](const uint8_t* b, size_t n){ recorder->raw(b,n); };

  using namespace std::chrono;
  const auto start=steady_clock::now();
  auto last=start;
  driver.start();
  micovio::Health previous;
  while (!stopped) {
    driver.pollOnce(onSample, onBytes);
    const auto now=steady_clock::now();
    const double elapsed=duration<double>(now-start).count();
    const double dt=duration<double>(now-last).count();
    const bool done=seconds && elapsed>=seconds;
    const auto snapshot=driver.latest();
    const auto& h=snapshot.health;
    const bool changed=h.link!=previous.link || h.tracking!=previous.tracking ||
        std::string_view(h.reason)!=previous.reason || h.segment!=previous.segment;
    if (changed || dt>=1 || done || stopped) {
      if (recorder) recorder->status(h,duration_cast<nanoseconds>(now.time_since_epoch()).count());
      std::cout << "LINK=" << name(h.link) << " TRACK=" << name(h.tracking)
                << " reason=" << h.reason << " usable=" << h.usable()
                << " odom_age_ms=" << h.odom_age_ms << " rejected=" << h.rejected
                << " resets=" << h.resets << " segment=" << h.segment << std::endl;
      previous=h;
    }
    if (dt>=1 || (done && dt>0.1)) {
      display.show(snapshot.stats,dt,elapsed);
      if (recorder) recorder->flush();
      last=now;
    }
    if (done) break;
  }
  if (recorder) recorder->flush();
  driver.stop();
  while (driver.pollOnce(onSample, onBytes)) {}
  if (recorder) recorder->flush();
  const auto final=driver.latest();
  if (recorder) {
    recorder->status(final.health,duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count());
    recorder->flush();
  }
  const auto& s=final.stats;
  std::cout << "Total bytes=" << s.bytes << " ODOM=" << s.odom << " DIST=" << s.distance
            << " crc_bad=" << s.bad_crc << " signature_bad=" << s.bad_signature
            << " other=" << s.other << " v1=" << s.v1 << '\n';
  return s.odom ? 0 : (s.distance ? 2 : 3);
} catch (const std::exception& e) {
  std::cerr << "micovio_monitor: " << e.what() << '\n';
  return 1;
}
