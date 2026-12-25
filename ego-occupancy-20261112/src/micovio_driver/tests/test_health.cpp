#include "micovio/micovio_driver.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace micovio;
static void check(bool value,const char* label) {
  if (!value) throw std::runtime_error(label);
}
int main() {
  Limits cfg;
  cfg.min_quality=30;
  cfg.max_speed=5;
  cfg.max_jump=1;
  HealthMonitor monitor(cfg);
  monitor.start(0);
  auto at=[&](int64_t ms){return monitor.status(ms*1000000);};
  auto send=[&](int64_t ms, auto msg){
    monitor.observe(Sample{{0,ms*1000000},1,197,0,msg});
    return at(ms);
  };
  mavlink_distance_sensor_t dist{};
  mavlink_odometry_t o{};
  o.q[0]=1; o.quality=80; o.frame_id=20; o.child_frame_id=12;
  auto good=[&](int64_t ms){o.time_usec+=10000; return send(ms,o);};
  check(at(0).link==Link::Waiting && at(500).link==Link::Timeout,"startup timeout");
  check(!send(501,dist).usable(),"distance only");
  check(!good(502).usable() && !good(512).usable() && good(522).usable(),"initial recovery");
  check(at(721).usable(),"before timeout");
  auto lost=send(722,dist);
  check(lost.link==Link::Receiving && lost.tracking==Tracking::Lost &&
        std::string(lost.reason)=="ODOM_TIMEOUT","odom-only timeout");
  check(!good(723).usable() && !good(733).usable() && good(743).usable(),"resume");
  check(at(1243).link==Link::Timeout && !at(1243).usable(),"link timeout");
  check(!good(1244).usable() && !good(1254).usable() && good(1264).usable(),"gap between reads");
  ++o.reset_counter;
  o.time_usec=1; o.x=5;
  const auto reset=send(1274,o);
  check(reset.resets==1 && !reset.usable() && reset.streak==1,"reset boundary");
  check(!good(1284).usable() && good(1294).usable(),"after reset");
  auto invalid=[&](mavlink_odometry_t value,const char* reason){
    const auto h=send(1300,value);
    check(!h.usable() && std::string(h.reason)==reason,reason);
  };
  invalid(o,"DUPLICATE");
  auto bad=o; --bad.time_usec; invalid(bad,"TIME_BACKWARD");
  ++o.time_usec;
  bad=o; bad.quality=-1; invalid(bad,"QUALITY_INVALID");
  bad=o; bad.quality=0; invalid(bad,"QUALITY_UNKNOWN");
  bad=o; bad.quality=29; invalid(bad,"QUALITY_LOW");
  check(at(1300).tracking==Tracking::Degraded,"degraded");
  bad=o; bad.vx=NAN; invalid(bad,"NONFINITE");
  bad=o; bad.q[0]=0; invalid(bad,"BAD_QUATERNION");
  bad=o; bad.q[1]=NAN; invalid(bad,"BAD_QUATERNION");
  bad=o; bad.child_frame_id=1; invalid(bad,"FRAME_MISMATCH");
  bad=o; bad.vx=6; invalid(bad,"SPEED");
  bad=o; bad.x+=2; invalid(bad,"JUMP");
  check(at(1300).rejected==11 && at(1300).good_age_ms==6,"invalid frames cannot refresh good age");
  check(!good(1310).usable() && !good(1320).usable() && good(1330).usable(),"recovery");
  Snapshot s;
  s.odometry=Sample{{0,0},1,197,0,o};
  s.health=at(1330);
  check(s.usableOdometry().has_value(),"usable snapshot");
  s.health=at(1530);
  check(!s.usableOdometry(),"stale snapshot");
  std::cout<<"validity, timeout boundaries, reset, recovery OK\n";
}
