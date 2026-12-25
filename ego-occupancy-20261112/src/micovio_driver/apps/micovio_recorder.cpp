#include "micovio_recorder.hpp"
#include <ctime>
#include <iomanip>
#include <iostream>
#include <unistd.h>

Recorder::Recorder(const std::filesystem::path& root) {
  std::filesystem::create_directories(root);
  const auto now = std::time(nullptr);
  char stamp[32];
  std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", std::localtime(&now));
  const auto dir = root / (std::string(stamp) + "_" + std::to_string(getpid()));
  if (!std::filesystem::create_directory(dir)) throw std::runtime_error("Run directory exists");
  for (auto* stream : {&raw_, &odom_, &distance_, &status_})
    stream->exceptions(std::ios::badbit | std::ios::failbit);
  raw_.open(dir / "raw.bin", std::ios::binary);
  odom_.open(dir / "odometry.csv");
  distance_.open(dir / "distance.csv");
  status_.open(dir / "status.csv");
  status_ << "host_mono_ns,link,tracking,reason,usable,link_age_ms,odom_age_ms,good_age_ms,"
             "accepted,rejected,resets,segment,streak\n";
  const char* common = "host_unix_ns,host_mono_ns,sysid,compid,seq,";
  odom_ << std::setprecision(9) << common
        << "time_usec,frame_id,child_frame_id,x_m,y_m,z_m,qw,qx,qy,qz,vx_mps,vy_mps,vz_mps,"
           "rollspeed_rad_s,pitchspeed_rad_s,yawspeed_rad_s,reset_counter,estimator_type,quality\n";
  distance_ << common << "time_boot_ms,id,type,orientation,min_cm,max_cm,current_cm,covariance,signal_quality\n";
  std::cout << "Log: " << std::filesystem::absolute(dir).string() << std::endl;
}

void Recorder::raw(const uint8_t* bytes, std::size_t n) {
  raw_.write(reinterpret_cast<const char*>(bytes), n);
}

void Recorder::record(const micovio::Sample& s) {
  const auto* o = std::get_if<mavlink_odometry_t>(&s.payload);
  auto& out = o ? odom_ : distance_;
  out << s.received.unix_ns << ',' << s.received.monotonic_ns << ',' << s.system
      << ',' << +s.component << ',' << +s.sequence << ',';
  if (o) {
    out << o->time_usec << ',' << +o->frame_id << ',' << +o->child_frame_id
        << ',' << o->x << ',' << o->y << ',' << o->z;
    for (int i=0; i<4; ++i) out << ',' << o->q[i];
    out << ',' << o->vx << ',' << o->vy << ',' << o->vz
        << ',' << o->rollspeed << ',' << o->pitchspeed << ',' << o->yawspeed
        << ',' << +o->reset_counter << ',' << +o->estimator_type << ',' << +o->quality << '\n';
  } else {
    const auto& d = std::get<mavlink_distance_sensor_t>(s.payload);
    out << d.time_boot_ms << ',' << +d.id << ',' << +d.type << ',' << +d.orientation
        << ',' << d.min_distance << ',' << d.max_distance << ',' << d.current_distance
        << ',' << +d.covariance << ',' << +d.signal_quality << '\n';
  }
}

void Recorder::status(const micovio::Health& h, int64_t now) {
  status_ << now << ',' << name(h.link) << ',' << name(h.tracking) << ',' << h.reason
          << ',' << h.usable() << ',' << h.link_age_ms << ',' << h.odom_age_ms
          << ',' << h.good_age_ms << ',' << h.accepted << ',' << h.rejected
          << ',' << h.resets << ',' << h.segment << ',' << h.streak << '\n';
}

void Recorder::flush() {
  status_.flush();
  raw_.flush();
  odom_.flush();
  distance_.flush();
}
