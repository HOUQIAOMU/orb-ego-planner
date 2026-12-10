#include <ego_planner/timed_trajectory.h>

#include <cmath>
#include <algorithm>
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

// 三次样条的加速度分段线性；检查力向量及其垂直航向分量的线段最小范数。
// 用整个 span 的力范数上界作分母，给 heading 平行判据一个保守证明。
void TimedTrajectory::validateAttitude() const {
  const Vec3 heading(std::cos(yaw_rad_), std::sin(yaw_rad_), 0);
  const auto minimum_norm = [](const Vec3& a, const Vec3& b) {
    const Vec3 d = b - a;
    const double squared = d.squaredNorm();
    const double u = squared > 0 ? std::clamp(-a.dot(d) / squared, 0., 1.) : 0.;
    return (a + u * d).stableNorm();
  };
  const auto& points = acceleration_.controlPoints();
  const auto& knots = acceleration_.knots();
  for (Eigen::Index span = 1; span < points.cols(); ++span) {
    if (knots[span + 1] <= knots[span]) {
      continue;
    }
    const Vec3 a = points.col(span - 1) + Vec3(0, 0, 9.81);
    const Vec3 b = points.col(span) + Vec3(0, 0, 9.81);
    const double upper = std::max(a.stableNorm(), b.stableNorm());
    const Vec3 perpendicular_a = a - heading * a.dot(heading);
    const Vec3 perpendicular_b = b - heading * b.dot(heading);
    const double force = minimum_norm(a, b);
    const double lateral = minimum_norm(perpendicular_a, perpendicular_b);
    if (!std::isfinite(upper) || !std::isfinite(force) || !std::isfinite(lateral) || force < 1e-6 ||
        lateral < 1e-6 * upper) {
      throw std::domain_error("reference attitude cannot be certified over acceleration span");
    }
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

TrajectorySample TimedTrajectory::sampleReference(double run) const {
  if (!std::isfinite(run) || run < start_run_s_) {
    throw std::out_of_range("reference sample precedes publication");
  }
  const double relative = run - start_run_s_;
  auto out = sample(std::min(relative, duration()));
  out.t_run_s = run;
  out.t_rel_s = relative;
  if (relative >= duration()) {
    out.velocity.setZero();
    out.acceleration.setZero();
    out.jerk.setZero();
    out.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(yaw_rad_, Vec3::UnitZ()));
    if (out.orientation.w() < 0) {
      out.orientation.coeffs() *= -1;
    }
  }
  return out;
}
}  // namespace ego_planner
