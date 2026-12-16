#include <ego_odometry/odometry.h>

#include "orb_odometry.h"

#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "test_support.h"

namespace {

using ego_odometry::OdometryConfig;
using ego_odometry::OdometryEstimator;
using ego_odometry::OdometryStatus;
using ego_odometry::PoseObservation;
using Eigen::Vector3d;

OdometryConfig Config() {
  OdometryConfig config;
  config.max_plausible_speed_mps = 4.0;
  return config;
}

PoseObservation Observation(double capture_sec, const Vector3d& position,
                            std::uint64_t state_id = 0) {
  PoseObservation observation;
  observation.source = {1, 1, 1};
  observation.state_id = state_id;
  observation.capture_sec = capture_sec;
  observation.received = std::chrono::steady_clock::time_point{} + std::chrono::seconds(10 + state_id);
  observation.T_W_C.translation() = position;
  observation.valid = true;
  return observation;
}

void StoresBodyStateWithoutEstimatingVelocity() {
  ego_odometry::Odometry odometry;
  ego_odometry::OdometryState sample, result;
  CHECK(!odometry.getLatestState(result));

  sample.capture_sec = 1.0;
  sample.pose_valid = true;
  sample.position_w_m = Vector3d(1, 2, 3);
  odometry.update(sample);
  CHECK(odometry.getStateAt(1.0, result));
  CHECK(result.pose_valid && !result.velocity_valid);

  sample.capture_sec = 1.1;
  sample.velocity_valid = true;
  sample.velocity_w_mps = Vector3d(0.5, 0, 0);
  odometry.update(sample);
  CHECK(odometry.getStateAt(1.0, result));
  CHECK(!odometry.getStateAt(1.05, result));  // 相邻两帧间隔 100 ms，拒绝插值。
  CHECK(odometry.getLatestState(result));
  CHECK(result.velocity_valid && result.velocity_w_mps == sample.velocity_w_mps);
  sample.capture_sec = 1.14;
  sample.position_w_m.x() = 3;
  sample.orientation_w_body = Eigen::AngleAxisd(std::acos(-1.0), Vector3d::UnitZ());
  odometry.update(sample);
  CHECK(odometry.getStateAt(1.12, result));
  CHECK(std::abs(result.position_w_m.x() - 2) < 1e-10);
  CHECK((result.orientation_w_body * Vector3d::UnitX()).isApprox(Vector3d::UnitY(), 1e-10));
  for (int i = 0; i < 100; ++i) {
    sample.capture_sec = 2 + i * .01;
    odometry.update(sample);
  }
  CHECK(!odometry.getStateAt(1.14, result) && odometry.getStateAt(2, result));
  odometry.reset();
  CHECK(!odometry.getLatestState(result));
}

void UsesCaptureIntervalsAndFilterTimeConstant() {
  OdometryEstimator estimator(Config());
  const auto first = estimator.update(Observation(0.0, Vector3d(2.0, 0.0, 0.0)));
  CHECK(first.pose_valid && !first.velocity_valid);
  CHECK(first.status == OdometryStatus::AwaitingVelocity);

  const auto second =
      estimator.update(Observation(0.125, Vector3d(2.125, -0.25, 0.0625), 1));
  CHECK(second.pose_valid && second.velocity_valid);
  CHECK(second.status == OdometryStatus::Ready);
  // Host timestamps are one second apart. The camera timestamps are 0.125 s apart.
  CHECK(second.velocity_w_mps.isApprox(Vector3d(1.0, -2.0, 0.5), 1e-12));

  const auto third =
      estimator.update(Observation(0.375, Vector3d(2.375, -0.75, 0.1875), 2));
  CHECK(third.velocity_valid);
  CHECK(third.velocity_w_mps.isApprox(Vector3d(1.0, -2.0, 0.5), 1e-12));

  const auto stopped =
      estimator.update(Observation(0.475, Vector3d(2.375, -0.75, 0.1875), 3));
  CHECK(stopped.velocity_valid && stopped.raw_speed_mps == 0.0);
  CHECK(stopped.velocity_w_mps.isApprox(Vector3d(0.3678794411714423, -0.7357588823428846,
                                              0.1839397205857212), 1e-12));
}

void EstimatesMotionAtTheBodyOrigin() {
  auto config = Config();
  config.T_C_B.translation() = Vector3d(0.2, 0.0, 0.0);
  OdometryEstimator estimator(config);
  const auto first = estimator.update(Observation(0.0, Vector3d(0.8, 2.0, 3.0)));
  CHECK(first.position_w_m.isApprox(Vector3d(1.0, 2.0, 3.0), 1e-12));

  auto turn = Observation(0.1, Vector3d(1.0, 1.8, 3.0), 1);
  turn.T_W_C.linear() = Eigen::AngleAxisd(1.5707963267948966, Vector3d::UnitZ()).toRotationMatrix();
  const auto state = estimator.update(turn);
  CHECK(state.pose_valid && state.velocity_valid);
  CHECK(state.position_w_m.isApprox(Vector3d(1.0, 2.0, 3.0), 1e-12));
  CHECK(state.velocity_w_mps.isZero(1e-12));
  CHECK((state.orientation_w_body * Vector3d::UnitX()).isApprox(Vector3d::UnitY(), 1e-12));
}

void DiscardsSameSourceJumpBeforeFiltering() {
  OdometryEstimator estimator(Config());
  estimator.update(Observation(0.0, Vector3d::Zero()));
  CHECK(estimator.update(Observation(0.06, Vector3d::Zero(), 1)).velocity_valid);

  const Vector3d new_position(0.3, 0.0, 0.0);
  const auto jump = estimator.update(Observation(0.12, new_position, 2));
  CHECK(jump.status == OdometryStatus::PoseJump);
  CHECK(!jump.pose_valid && !jump.velocity_valid);
  CHECK(jump.raw_speed_mps && std::abs(*jump.raw_speed_mps - 5.0) < 1e-12);

  const auto duplicate = estimator.update(Observation(0.12, new_position, 3));
  CHECK(duplicate.status == OdometryStatus::PoseJump);
  CHECK(!duplicate.pose_valid && !duplicate.velocity_valid);
  CHECK(duplicate.received == jump.received);

  const auto restarted = estimator.update(Observation(0.18, new_position, 3));
  CHECK(restarted.pose_valid && !restarted.velocity_valid);
  const auto stationary = estimator.update(Observation(0.24, new_position, 4));
  CHECK(stationary.pose_valid && stationary.velocity_valid);
  CHECK(stationary.velocity_w_mps.isZero(1e-12));
}

void RestartsOnTrackingLossAndMapCorrection() {
  OdometryEstimator estimator(Config());
  estimator.update(Observation(0.0, Vector3d::Zero()));
  CHECK(estimator.update(Observation(0.1, Vector3d(0.1, 0.0, 0.0), 1)).velocity_valid);
  auto lost = Observation(0.2, Vector3d::Zero(), 2);
  lost.valid = false;
  const auto invalid = estimator.update(lost);
  CHECK(!invalid.pose_valid && !invalid.velocity_valid);

  auto corrected = Observation(0.3, Vector3d(1.0, 0.0, 0.0), 3);
  CHECK(!estimator.update(corrected).velocity_valid);
  corrected.capture_sec = 0.4;
  corrected.state_id = 4;
  corrected.source.revision = 2;
  corrected.T_W_C.translation().x() = 10.0;
  const auto new_source = estimator.update(corrected);
  CHECK(new_source.pose_valid && !new_source.velocity_valid);
  CHECK(new_source.source == corrected.source);
  corrected.capture_sec = 0.5;
  corrected.state_id = 5;
  const auto recovered = estimator.update(corrected);
  CHECK(recovered.velocity_valid && recovered.velocity_w_mps.isZero(1e-12));
}

void KeepsDuplicateAgeAndRestartsAfterGap() {
  OdometryEstimator estimator(Config());
  estimator.update(Observation(0.0, Vector3d::Zero()));
  const auto live = estimator.update(Observation(0.1, Vector3d(0.1, 0.0, 0.0), 1));
  const auto duplicate = estimator.update(Observation(0.1, Vector3d(0.1, 0.0, 0.0), 2));
  CHECK(duplicate.received == live.received && duplicate.state_id == live.state_id);
  CHECK(duplicate.velocity_valid && duplicate.velocity_w_mps == live.velocity_w_mps);

  const auto gap = estimator.update(Observation(0.7, Vector3d(2.0, 0.0, 0.0), 3));
  CHECK(gap.pose_valid && !gap.velocity_valid);
  const auto after_gap = estimator.update(Observation(0.8, Vector3d(2.0, 0.0, 0.0), 4));
  CHECK(after_gap.velocity_valid && after_gap.velocity_w_mps.isZero(1e-12));

  const auto rewind = estimator.update(Observation(0.2, Vector3d::Zero(), 5));
  CHECK(!rewind.pose_valid && !rewind.velocity_valid);
  CHECK(!estimator.update(Observation(0.3, Vector3d::Zero(), 6)).velocity_valid);
  CHECK(estimator.update(Observation(0.4, Vector3d::Zero(), 7)).velocity_valid);
}

void RejectsInvalidConfigurationAndPose() {
  auto config = Config();
  config.max_plausible_speed_mps = std::numeric_limits<double>::infinity();
  planning_test::Reject([&] { OdometryEstimator estimator(config); });
  config = Config();
  config.T_C_B.linear()(0, 0) = -1.0;
  planning_test::Reject([&] { OdometryEstimator estimator(config); });

  OdometryEstimator estimator(Config());
  auto malformed = Observation(0.0, Vector3d::Zero());
  malformed.T_W_C.matrix()(0, 0) = 2.0;
  auto state = estimator.update(malformed);
  CHECK(!state.pose_valid && !state.velocity_valid);
}

}  // namespace

int main() {
  try {
    StoresBodyStateWithoutEstimatingVelocity();
    UsesCaptureIntervalsAndFilterTimeConstant();
    EstimatesMotionAtTheBodyOrigin();
    DiscardsSameSourceJumpBeforeFiltering();
    RestartsOnTrackingLossAndMapCorrection();
    KeepsDuplicateAgeAndRestartsAfterGap();
    RejectsInvalidConfigurationAndPose();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
