#include <ego_occupancy/worker.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace ego_occupancy;
namespace fs = std::filesystem;

#define CHECK(condition)                                                       \
  do {                                                                         \
    if (!(condition)) {                                                        \
      throw std::runtime_error(#condition);                                    \
    }                                                                          \
  } while (false)

struct Scratch {
  Scratch() {
    auto pattern = (fs::temp_directory_path() / "ego-worker-test-XXXXXX").string();
    CHECK(mkdtemp(pattern.data()));
    path = pattern;
  }

  ~Scratch() {
    std::error_code error;
    fs::remove_all(path, error);
  }

  fs::path path;
};

int main() {
  try {
    Config config;
    config.size = Vec3(2, 2, 4);
    config.resolution = 0.1;
    config.inflation = Vec3::Zero();

    CameraModel camera;
    camera.width = 3;
    camera.height = 1;
    camera.fx = camera.fy = 2;
    camera.cx = 1;
    camera.cy = 0;
    camera.depth_scale = 0.001;
    camera.stride = 1;

    Scratch scratch;
    const auto diagnostics = scratch.path / "mapping.csv";
    ego_odometry::Odometry odometry;
    Eigen::Isometry3d T_B_C = Eigen::Isometry3d::Identity();
    T_B_C.translation().x() = 0.2;
    MappingWorker worker(config, camera, odometry, T_B_C, diagnostics);
    const auto started = Clock::now();
    cv::Mat depth(1, 3, CV_16UC1, cv::Scalar(1000));

    // 深度先到，10 帧保留最新的，最旧一帧即使之后有位姿也不能再融合。
    for (std::uint64_t i = 0; i <= 10; ++i) {
      CHECK(worker.submit({depth, 0.01 * i, i, Clock::now()}));
    }
    worker.waitUntilIdle();
    CHECK(worker.stats().dropped == 1 && worker.stats().fused == 0);
    ego_odometry::OdometryState state;
    state.pose_valid = true;
    odometry.update(state);
    state.capture_sec = .025;
    state.position_w_m.x() = .25;
    odometry.update(state);
    worker.notifyOdometry();
    worker.waitUntilIdle();
    // 第 1、2 帧都可插值，只融合第 2 帧。
    CHECK(worker.stats().fused == 1 && worker.stats().dropped == 2);
    auto first = worker.reader().acquire();
    CHECK(first && first->metadata().frame_index == 2);
    // 首张图中心 x = 插值得到的 0.2 m + 外参平移 0.2 m。
    CHECK(std::abs(first->origin().x() + .6) < 1e-9);

    // 只补充里程计，验证之前保留的第 3 帧可以继续融合。
    state.capture_sec = .035;
    odometry.update(state);
    worker.notifyOdometry();
    worker.waitUntilIdle();
    CHECK(worker.stats().fused == 2 && worker.stats().dropped == 2);
    auto next = worker.reader().acquire();
    CHECK(next && next->metadata().frame_index == 3);
    next.reset();

    worker.resetWorld(1);
    CHECK(!worker.reader().isUsable(first));
    CHECK(!worker.submit({depth, .03, 11, Clock::now(), 0}));
    state.world_id = 1;
    state.capture_sec = .04;
    odometry.update(state);
    CHECK(worker.submit({depth, .04, 12, Clock::now(), 1}));
    worker.waitUntilIdle();
    auto second = worker.reader().acquire();
    CHECK(second && second->metadata().epoch != first->metadata().epoch);
    worker.stop();
    CHECK(!worker.reader().isUsable(second));
    CHECK(worker.reader().latestForDisplay());
    CHECK(worker.stats().fused == 3);

    const auto ended = Clock::now();
    std::ifstream log(diagnostics);
    std::string row;
    CHECK(std::getline(log, row) && row.find("completed_monotonic_ns") != std::string::npos);
    auto previous = started;
    for (int update = 0; update < 3; ++update) {
      CHECK(std::getline(log, row));
      const auto stamp = Clock::time_point{
          std::chrono::nanoseconds(std::stoll(row.substr(row.rfind(',') + 1)))};
      CHECK(previous <= stamp && stamp <= ended);
      previous = stamp;
    }

    std::cout << "worker pairing, correction invalidation, recovery and shutdown passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
