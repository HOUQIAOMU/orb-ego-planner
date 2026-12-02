#include <ego_planner/timed_trajectory.h>

#include <cmath>
#include <stdexcept>
#include <utility>

// 轨迹采样

namespace ego_planner {
// 缓存三阶导样条与时间基准，构造时验证轨迹标识和有限时间参数。
TimedTrajectory::TimedTrajectory(Bspline position, std::uint64_t task_id,
                                 std::uint64_t trajectory_id, double start_run_s, double yaw_rad)
    : position_(std::move(position)),
      velocity_(position_.derivative()),
      acceleration_(velocity_.derivative()),
      jerk_(acceleration_.derivative()),
      task_id_(task_id),
      trajectory_id_(trajectory_id),
      start_run_s_(start_run_s),
      yaw_rad_(yaw_rad) {
  if (position_.degree() != 3 || !task_id || !trajectory_id || !std::isfinite(start_run_s) ||
      start_run_s < 0 || !std::isfinite(yaw_rad) || !std::isfinite(start_run_s + duration())) {
    throw std::invalid_argument("invalid timed cubic trajectory identity, time or yaw");
  }
}

// 按段内秒数采样，并由固定航向与 a+g 构造机体到世界的参考姿态。
TrajectorySample TimedTrajectory::sample(double t) const {
  if (!std::isfinite(t) || t < 0 || t > duration()) {
    throw std::out_of_range("trajectory sample outside time interval");
  }
  TrajectorySample out;
  out.task_id = task_id_;
  out.trajectory_id = trajectory_id_;
  out.t_run_s = start_run_s_ + t;
  out.t_rel_s = t;
  out.position = position_.evaluate(t);
  out.velocity = velocity_.evaluate(t);
  out.acceleration = acceleration_.evaluate(t);
  // Degree-zero De Boor selects the right span internally and the last span at the endpoint.
  out.jerk = jerk_.evaluate(t);
  const Vec3 thrust = out.acceleration + Vec3(0, 0, 9.81);
  const double thrust_norm = thrust.stableNorm();
  if (!std::isfinite(thrust_norm) || thrust_norm < 1e-6) {
    throw std::domain_error("reference attitude undefined at zero specific thrust");
  }
  const Vec3 z = thrust / thrust_norm;
  const Vec3 heading(std::cos(yaw_rad_), std::sin(yaw_rad_), 0);
  const Vec3 lateral = z.cross(heading);
  if (lateral.norm() < 1e-6) {
    throw std::domain_error("reference attitude heading parallel to thrust");
  }
  Eigen::Matrix3d rotation;
  rotation.col(2) = z;
  rotation.col(1) = lateral.normalized();
  rotation.col(0) = rotation.col(1).cross(z);
  out.orientation = Eigen::Quaterniond(rotation).normalized();
  if (out.orientation.w() < 0) {
    out.orientation.coeffs() *= -1;
  }
  return out;
}
}  // namespace ego_planner
