#include <ego_planner/timed_trajectory.h>

#include <limits>
#include <sstream>
#include "planning_io.h"
#include "test_support.h"
using namespace ego_planner;
using namespace planning_test;

int main() {
  try {
    Eigen::MatrixXd q = Eigen::MatrixXd::Zero(3, 8);
    for (int i = 0; i < 8; ++i) {
      q(0, i) = i * i * i * i / 100.0;
    }
    const Bspline curve(q, 3, .5);
    const TimedTrajectory timed(curve, 7, 9, 2., .3);
    const auto at = timed.sample(.5);
    CHECK(at.task_id == 7 && at.trajectory_id == 9 && at.t_run_s == 2.5);
    CHECK(at.position.isApprox(curve.evaluate(.5), 1e-12));
    CHECK(at.velocity.isApprox(curve.derivative().evaluate(.5), 1e-12));
    CHECK(at.acceleration.isApprox(curve.derivative().derivative().evaluate(.5), 1e-12));
    const auto expected_jerk = [&](int i) -> Vec3 {
      return (q.col(i + 3) - 3 * q.col(i + 2) + 3 * q.col(i + 1) - q.col(i)).eval() / .125;
    };
    CHECK(timed.sample(.5 - 1e-8).jerk.isApprox(expected_jerk(0), 1e-10));
    CHECK(at.jerk.isApprox(expected_jerk(1), 1e-10));
    CHECK(timed.sample(curve.duration()).jerk.isApprox(expected_jerk(4), 1e-10));
    CHECK(std::abs(at.orientation.norm() - 1) < 1e-12);
    CHECK((at.orientation * Vec3::UnitZ())
              .isApprox((at.acceleration + Vec3(0, 0, 9.81)).normalized(), 1e-12));
    const TimedTrajectory stationary(Bspline(Eigen::MatrixXd::Zero(3, 8), 3, .5), 7, 10, 0., .3);
    CHECK((stationary.sample(0).orientation * Vec3::UnitX())
              .isApprox(Vec3(std::cos(.3), std::sin(.3), 0), 1e-12));
    Reject([&] { timed.sample(-.01); });
    Reject([&] { timed.sample(curve.duration() + .01); });
    Reject([&] { timed.sample(std::numeric_limits<double>::quiet_NaN()); });
    Eigen::MatrixXd falling = Eigen::MatrixXd::Zero(3, 8);
    for (int i = 0; i < 8; ++i) {
      falling(2, i) = -.5 * 9.81 * i * i * .25;
    }
    const TimedTrajectory undefined_attitude(Bspline(falling, 3, .5), 7, 11, 0., 0.);
    Reject([&] { undefined_attitude.sample(.25); });

    Eigen::MatrixXd singular_points = Eigen::MatrixXd::Zero(3, 8);
    for (int i = 0; i < 8; ++i) {
      singular_points(0, i) = .125 * i * i;
      singular_points(2, i) = -i * i * i / 6. - .5 * i * i;
    }
    const TimedTrajectory interior_singularity(Bspline(singular_points, 3, .5), 7, 12, 0., 0.);
    interior_singularity.sample(0);
    interior_singularity.sample(.5);
    Reject([&] { interior_singularity.validateAttitude(); });
    timed.validateAttitude();

    const auto root =
        std::filesystem::temp_directory_path() / ("ego-timed-output-" + std::to_string(getpid()));
    std::filesystem::create_directory(root);
    {
      app::ActiveTrajectoryWriter writer(root, "slam_local");
      writer.activate(timed);
      Reject([&] { writer.activate(TimedTrajectory(curve, 7, 10, 1., .3)); });
      writer.write(2.);
      writer.write(2.01);
      Reject([&] { writer.write(2.005); });
      writer.activate(TimedTrajectory(curve, 7, 10, 2.02, .3));
      writer.write(2.02);
      writer.stop(2.03, "EMERGENCY_STOP");
      Reject([&] { writer.write(2.03); });
      Reject([&] { writer.activate(stationary); });
    }
    std::ifstream csv(root / "active_trajectory.csv");
    std::string line;
    int rows = 0;
    while (std::getline(csv, line)) {
      CHECK(std::count(line.begin(), line.end(), ',') == 19);
      ++rows;
    }
    CHECK(rows == 4);
    std::ifstream events(root / "trajectory-events.jsonl");
    const std::string log((std::istreambuf_iterator<char>(events)), {});
    CHECK(log.find("StopRequested") != std::string::npos);
    CHECK(log.find("EMERGENCY_STOP") != std::string::npos);
    CHECK(log.find("TrajectorySwitched") != std::string::npos);
    const auto endpoint_root = root.string() + "-endpoint";
    std::filesystem::create_directory(endpoint_root);
    {
      const TimedTrajectory short_curve(Bspline(Eigen::MatrixXd::Zero(3, 8), 3, .02), 7, 12, 1.,
                                        0.);
      app::ActiveTrajectoryWriter writer(endpoint_root, "slam_local");
      writer.activate(short_curve);
      writer.write(1.);
      const double end = short_curve.startRunSeconds() + short_curve.duration();
      writer.write(end);  // (start + duration) - start 可能比 duration 大一个 ULP。
      Reject([&] { writer.write(end + .01); });
      writer.stop(end + .02, "ReachedGoal");
    }
    std::filesystem::remove_all(endpoint_root);
    std::filesystem::remove_all(root);
    std::cout << "PASS timed trajectory derivatives, attitude, interval and stop output\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
