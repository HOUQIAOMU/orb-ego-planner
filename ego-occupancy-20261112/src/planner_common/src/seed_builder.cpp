#include <ego_planner/seed_builder.h>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <random>

namespace ego_planner {
namespace {
using Coefficients = Eigen::Matrix<double, 6, 1>;

Coefficients Coeff(double p0, double v0, double a0, double p1, double v1, double a1, double t) {
  Coefficients c;
  c[0] = p0;
  c[1] = v0 * t;
  c[2] = 0.5 * a0 * t * t;
  const double p = p1 - c[0] - c[1] - c[2];
  const double v = v1 * t - c[1] - 2 * c[2];
  const double a = a1 * t * t - 2 * c[2];
  c[3] = 10 * p - 4 * v + 0.5 * a;
  c[4] = -15 * p + 7 * v - a;
  c[5] = 6 * p - 3 * v + 0.5 * a;
  return c;
}
}  // namespace

ReferenceTrajectory ReferenceTrajectory::MinimumJerk(const PlanningRequest& r, double duration) {
  if (!std::isfinite(duration) || duration <= 0 || duration > 600 ||
      r.reference_points.size() > 7) {
    throw std::invalid_argument("invalid reference duration/count");
  }
  std::vector<Vec3> positions{r.start.position};
  positions.insert(positions.end(), r.reference_points.begin(), r.reference_points.end());
  positions.push_back(r.goal.position);
  const int count = static_cast<int>(positions.size()) - 1;
  std::vector<double> times(count);
  double length = 0;
  for (int i = 0; i < count; ++i) {
    times[i] = (positions[i + 1] - positions[i]).norm();
    if (!std::isfinite(times[i]) || times[i] < 1e-5) {
      throw std::invalid_argument("degenerate reference segment");
    }
    length += times[i];
  }
  // 给短段留下最小时长，避免极小距离造成求解病态。
  for (auto& t : times) {
    t = duration * (0.2 / count + 0.8 * t / length);
  }
  return MinimumJerk(r, times);
}

ReferenceTrajectory ReferenceTrajectory::MinimumJerk(
    const PlanningRequest& r, const std::vector<double>& times) {
  if (times.size() != r.reference_points.size() + 1 || r.reference_points.size() > 7)
    throw std::invalid_argument("invalid reference segment count");
  double duration = 0;
  for (double t : times) {
    if (!std::isfinite(t) || t <= 0)
      throw std::invalid_argument("invalid reference segment duration");
    duration += t;
  }
  if (!std::isfinite(duration) || duration > 600)
    throw std::invalid_argument("invalid reference duration");
  std::vector<Vec3> positions{r.start.position};
  positions.insert(positions.end(), r.reference_points.begin(), r.reference_points.end());
  positions.push_back(r.goal.position);
  const int count = static_cast<int>(times.size());
  std::vector<Vec3> velocities(count + 1, Vec3::Zero()), accelerations(count + 1, Vec3::Zero());
  velocities.front() = r.start.velocity;
  velocities.back() = r.goal.velocity;
  accelerations.front() = r.start.acceleration;
  accelerations.back() = r.goal.acceleration;
  const int variables = 2 * (count - 1);
  if (variables > 0) {
    Eigen::MatrixXd h = Eigen::MatrixXd::Zero(variables, variables);
    Eigen::MatrixXd b = Eigen::MatrixXd::Zero(variables, 3);
    for (int s = 0; s < count; ++s) {
      Eigen::Matrix<double, 6, 6> q = Eigen::Matrix<double, 6, 6>::Zero();
      for (int i = 3; i < 6; ++i) {
        for (int j = 3; j < 6; ++j) {
          q(i, j) = static_cast<double>(i * (i - 1) * (i - 2) * j * (j - 1) * (j - 2)) /
                    ((i + j - 5) * std::pow(times[s], 5));
        }
      }
      Eigen::MatrixXd d = Eigen::MatrixXd::Zero(6, variables);
      if (s > 0) {
        d.col(2 * (s - 1)) = Coeff(0, 1, 0, 0, 0, 0, times[s]);
        d.col(2 * (s - 1) + 1) = Coeff(0, 0, 1, 0, 0, 0, times[s]);
      }
      if (s + 1 < count) {
        d.col(2 * s) = Coeff(0, 0, 0, 0, 1, 0, times[s]);
        d.col(2 * s + 1) = Coeff(0, 0, 0, 0, 0, 1, times[s]);
      }
      Eigen::Matrix<double, 6, 3> base;
      for (int axis = 0; axis < 3; ++axis) {
        base.col(axis) = Coeff(positions[s][axis], velocities[s][axis], accelerations[s][axis],
                               positions[s + 1][axis], velocities[s + 1][axis],
                               accelerations[s + 1][axis], times[s]);
      }
      h.noalias() += d.transpose() * q * d;
      b.noalias() -= d.transpose() * q * base;
    }
    const auto decomposition = h.ldlt();
    if (decomposition.info() != Eigen::Success || !decomposition.isPositive()) {
      throw std::runtime_error("minimum-jerk reference is singular");
    }
    const Eigen::MatrixXd x = decomposition.solve(b);
    if (!x.allFinite() || (h * x - b).norm() > 1e-7 * std::max(1.0, b.norm())) {
      throw std::runtime_error("minimum-jerk reference residual too large");
    }
    for (int i = 1; i < count; ++i) {
      velocities[i] = x.row(2 * (i - 1));
      accelerations[i] = x.row(2 * (i - 1) + 1);
    }
  }
  ReferenceTrajectory result;
  for (int i = 0; i < count; ++i) {
    result.segments_.push_back(
        PolynomialTraj::Quintic(positions[i], velocities[i], accelerations[i], positions[i + 1],
                                velocities[i + 1], accelerations[i + 1], times[i]));
  }
  return result;
}

double ReferenceTrajectory::duration() const {
  double sum = 0;
  for (const auto& segment : segments_) {
    sum += segment.duration();
  }
  return sum;
}

Vec3 ReferenceTrajectory::evaluate(double time, int order) const {
  if (!std::isfinite(time) || segments_.empty()) {
    throw std::invalid_argument("invalid reference time");
  }
  time = std::clamp(time, 0.0, duration());
  for (std::size_t i = 0; i < segments_.size(); ++i) {
    if (time <= segments_[i].duration() || i + 1 == segments_.size()) {
      return segments_[i].evaluate(time, order);
    }
    time -= segments_[i].duration();
  }
  throw std::logic_error("empty reference");
}

void enforceBoundary(Eigen::MatrixXd& q, double dt, const BoundaryState& s,
                     const BoundaryState& e) {
  if (q.rows() != 3 || q.cols() < 8 || !q.allFinite() || !std::isfinite(dt) || dt <= 0 ||
      !s.position.allFinite() || !s.velocity.allFinite() || !s.acceleration.allFinite() ||
      !e.position.allFinite() || !e.velocity.allFinite() || !e.acceleration.allFinite()) {
    throw std::invalid_argument("invalid exact spline boundary");
  }
  // p=(q0+4q1+q2)/6, v=(q2-q0)/(2dt), a=(q0-2q1+q2)/dt²。
  q.col(0) = s.position - dt * s.velocity + dt * dt * s.acceleration / 3;
  q.col(1) = s.position - dt * dt * s.acceleration / 6;
  q.col(2) = s.position + dt * s.velocity + dt * dt * s.acceleration / 3;
  const auto n = q.cols();
  q.col(n - 3) = e.position - dt * e.velocity + dt * dt * e.acceleration / 3;
  q.col(n - 2) = e.position - dt * dt * e.acceleration / 6;
  q.col(n - 1) = e.position + dt * e.velocity + dt * dt * e.acceleration / 3;
  if (!q.allFinite()) {
    throw std::overflow_error("spline boundary overflow");
  }
}

double uniformInterval(const Bspline& spline) {
  if (spline.degree() != 3 || spline.controlPoints().cols() < 8) {
    throw std::invalid_argument("planner requires cubic spline with >=8 control points");
  }
  const double dt = spline.knownUniformInterval();
  if (!std::isfinite(dt) || dt <= 0) {
    throw std::invalid_argument("planner requires constructor-known uniform knots");
  }
  return dt;
}

namespace {
double NativeDuration(const PlanningRequest& r, const PlanningConfig& c) {
  const double d = (r.goal.position - r.start.position).norm();
  const double v = c.max_velocity, a = c.max_acceleration;
  return v * v / a > d ? std::sqrt(d / a) : (d - v * v / a) / v + 2 * v / a;
}

double NativeInterval(const PlanningRequest& r, const PlanningConfig& c) {
  return c.control_point_spacing / c.max_velocity *
         ((r.goal.position - r.start.position).norm() > .1 ? 1.2 : 5.);
}

Seed SamplePolynomial(const PlanningRequest& r, const PlanningConfig& c,
                      ReferenceTrajectory reference, double dt) {
  const double duration = reference.duration();
  if (duration > c.max_duration || !std::isfinite(dt) || dt <= 0 ||
      !std::isfinite(1 / (dt * dt)))
    throw std::invalid_argument("seed duration/interval exceeds resource limit");
  std::vector<Vec3> samples;
  double t = 0;
  bool too_far;
  // Native EGO samples t<T, reduces ts by 1.5, and requires >=7 samples.
  dt *= 1.5;
  do {
    dt /= 1.5;
    if (!std::isfinite(duration / dt) || std::ceil(duration / dt) + 2 > c.max_control_points)
      throw std::length_error("native seed exceeds control point limit");
    samples.clear();
    too_far = false;
    Vec3 last = reference.evaluate(0);
    for (t = 0; t < duration; t += dt) {
      const Vec3 point = reference.evaluate(t);
      if ((last - point).norm() > c.control_point_spacing * 1.5) {
        too_far = true;
        break;
      }
      last = point;
      samples.push_back(point);
    }
  } while (too_far || samples.size() < 7);
  t -= dt;
  const std::array<Vec3, 4> boundary{reference.evaluate(0, 1), r.goal.velocity,
                                     reference.evaluate(0, 2), reference.evaluate(t, 2)};
  auto spline = Bspline::Parameterize(samples, boundary, dt);
  return {std::move(reference), std::move(spline), dt, boundary};
}
}  // namespace

Seed SeedBuilder::build(const PlanningRequest& r, const PlanningConfig& c, double scale) const {
  validateRequest(r, c);
  if (!std::isfinite(scale) || scale < 1 || scale > 100)
    throw std::invalid_argument("invalid seed duration scale");
  const double duration = NativeDuration(r, c) * scale;
  return SamplePolynomial(r, c, ReferenceTrajectory::MinimumJerk(r, duration),
                          NativeInterval(r, c));
}

Seed SeedBuilder::buildReplan(const PlanningRequest& request, const PlanningConfig& config,
                              const Bspline* previous, double previous_time, bool force_polynomial,
                              bool random_polynomial) const {
  validateRequest(request, config);
  if (force_polynomial || !previous) {
    if (!random_polynomial) return build(request, config);
    PlanningRequest perturbed = request;
    const Vec3 direction = request.goal.position - request.start.position;
    Vec3 horizontal = direction.cross(Vec3::UnitZ());
    if (horizontal.norm() < 1e-6) horizontal = direction.cross(Vec3::UnitX());
    horizontal.normalize();
    const Vec3 vertical = direction.cross(horizontal).normalized();
    thread_local std::mt19937 generator(std::random_device{}());
    std::uniform_real_distribution<double> random(-.5, .5);
    perturbed.reference_points = {(request.start.position + request.goal.position) / 2. +
                                  direction.norm() * (.8 * random(generator) * horizontal +
                                                      .4 * random(generator) * vertical)};
    const double time = NativeDuration(request, config);
    return SamplePolynomial(request, config,
        ReferenceTrajectory::MinimumJerk(perturbed, std::vector<double>{time / 2, time / 2}),
        NativeInterval(request, config));
  }

  const double dt = NativeInterval(request, config);
  previous_time = std::clamp(previous_time, 0., previous->duration());
  std::vector<Vec3> points;
  std::vector<double> arc;
  const auto append = [&](const Vec3& point) {
    arc.push_back(points.empty() ? 0 : arc.back() + (point - points.back()).norm());
    points.push_back(point);
    if (points.size() > 4096) throw std::length_error("old trajectory sampling limit");
  };
  double t;
  for (t = previous_time; t < previous->duration() + 1e-3; t += dt)
    append(previous->evaluate(t));
  t -= dt;
  if (points.empty()) return build(request, config);
  const Vec3 end = previous->evaluate(t);
  const double extension_time = 2 * (end - request.goal.position).norm() / config.max_velocity;
  if (extension_time > dt) {
    const auto continuation = PolynomialTraj::Quintic(
        end, previous->derivative().evaluate(t), previous->derivative().derivative().evaluate(t),
        request.goal.position, request.goal.velocity, Vec3::Zero(), extension_time);
    for (t = dt; t < extension_time; t += dt) append(continuation.evaluate(t));
  }
  std::vector<Vec3> samples;
  double spacing = config.control_point_spacing * 1.5;
  do {
    spacing /= 1.5;
    samples.clear();
    double length = 0;
    std::size_t id = 0;
    while (id + 1 < arc.size() && length <= arc.back()) {
      if (length >= arc[id] && length < arc[id + 1]) {
        const double u = (length - arc[id]) / (arc[id + 1] - arc[id]);
        samples.push_back((1 - u) * points[id] + u * points[id + 1]);
        length += spacing;
        if (samples.size() + 3 > config.max_control_points)
          return build(request, config);
      } else {
        ++id;
      }
    }
    samples.push_back(request.goal.position);
    if (arc.empty() || arc.back() < 1e-12) return build(request, config);
  } while (samples.size() < 7);
  const std::array<Vec3, 4> boundary{previous->derivative().evaluate(previous_time),
      request.goal.velocity, previous->derivative().derivative().evaluate(previous_time),
      Vec3::Zero()};
  auto spline = Bspline::Parameterize(samples, boundary, dt);
  if (spline.duration() > config.max_duration)
    throw std::length_error("old trajectory duration limit");
  return {ReferenceTrajectory::MinimumJerk(request, NativeDuration(request, config)),
          std::move(spline), dt, boundary};
}

}  // namespace ego_planner
