// 应用入口负责模块装配、逐帧分发和有序退出。
#include "../src/common/thread_name.h"
#include "live_dispatch.h"
#include "live_source.h"
#include "run_config.h"
#include "run_output.h"

#include <ego_occupancy/io.h>
#include <ego_occupancy/worker.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef EGO_HAS_PLANNER
#include "online_planning_session.h"
#include <ego_occupancy/terminal_plan_input.h>
#endif
#ifdef EGO_HAS_DISPLAY
#include <ego_occupancy/display.h>
#endif

using namespace ego_occupancy;

namespace {

volatile std::sig_atomic_t g_interrupted = 0;

// 信号处理仅置位退出标志，清理与文件写出留给主循环完成。
void SignalHandler(int) {
  g_interrupted = 1;
}

int Run(int argc, char** argv) {
  Options options;
  RunConfig config;
  try {
    options = parseOptions(std::vector<std::string>(argv + 1, argv + argc));
    if (options.help) {
      std::cout << usage() << '\n';
      return 0;
    }
    config = loadRunConfig(options);
    std::cout << "INPUT_VALIDATED mode=" << (options.live ? "live" : "replay")
              << " pairs=" << (config.replay ? config.replay->size() : 0)
              << " resolution_m=" << config.map.resolution
              << " stride=" << options.stride << " no_ROS no_IMU\n";
    if (options.check) {
      return 0;
    }
  } catch (const std::exception& error) {
    std::cerr << "Input rejected: " << error.what() << '\n';
    return 2;
  }

  // 仅实时模式占用相机和 ORB 进程锁，两个锁都在预检后申请。
  std::optional<CaptureLock> camera_lock;
  std::optional<CaptureLock> orb_lock;
  if (options.live) {
    camera_lock.emplace(cameraLockPath(options.lock_root, options.camera_backend));
    orb_lock.emplace(options.lock_root / ".orb-realtime.lock");
  }
  prepareRunOutput(options);

  ego_odometry::Odometry odometry(config.interpolation_gap_sec);
  MappingWorker mapping(config.map, config.camera, odometry, config.orb->cameraToBody(),
                        options.output / "mapping.csv", options.mapping_hz);
  // 局部对象逆序析构，保证 ORB 回调先于建图线程和里程计注销。
  auto orb = std::move(config.orb);

#ifdef EGO_HAS_PLANNER
  std::atomic<bool> planning_input_ready{false};
  std::unique_ptr<ego_planner::app::OnlinePlanningSession> planning;
  if (config.planning) {
    planning = std::make_unique<ego_planner::app::OnlinePlanningSession>(
        mapping.reader(), *config.planning, options.output / "planning", options.probe_start_m,
        options.probe_goal_m, options.odometry_start, std::move(config.mission), options.hand);
  }
#endif

#ifdef EGO_HAS_DISPLAY
  std::unique_ptr<OccupancyDisplay> display;
  if (options.viewer) {
    DisplaySettings display_settings;
    display_settings.world_z_up = !options.odometry_config.empty();
    if (options.display_color == "axis") {
      display_settings.color_mode = ColorMode::MapAxis;
    } else if (options.display_color == "flat") {
      display_settings.color_mode = ColorMode::Flat;
    }
#ifdef EGO_HAS_PLANNER
    if (planning) {
      display_settings.planning_layer = [&planning] { return planning->layer(); };
      display_settings.trigger_planning = [&planning, &planning_input_ready] {
        if (planning_input_ready.load()) {
          planning->trigger();
        }
      };
      display_settings.clear_planning = [&planning] { planning->clear(); };
    }
#endif
    display_settings.metrics_path = options.output / "display.csv";
    display = std::make_unique<OccupancyDisplay>(mapping.reader(), config.camera,
                                                 options.output / "occupancy.png",
                                                 config.map.max_age_sec, display_settings);
  }
#endif

  orb->start(options.vocabulary, options.camera, options.output, odometry, mapping);

#ifdef EGO_HAS_PLANNER
  // ORB 完成配置和词典读取之后才接受手动输入。
  TerminalPlanInput plan_input(options.hand);
  planning_input_ready = true;
  if (options.hand) {
    std::cout << "PLANNING_WAIT_START: press p in terminal/viewer or click Plan P"
              << (plan_input.available() ? " (no Enter needed)" : " (terminal input unavailable)")
              << std::endl;
  }
#endif

  const auto submitDepth = [&mapping](const ego_camera::RGBDFrame& frame) {
    mapping.submit({frame.depth, frame.depth_sec, frame.index, frame.received});
  };
  std::unique_ptr<LiveSource> live;
  if (options.live) {
    live = std::make_unique<LiveSource>(config.capture, config.camera, config.fps, submitDepth);
  }

  // TrackRGBD 同步运行在应用主线程上。
  ego::nameThread("orb-track");
  RunReport report;
  std::string failure;
  const auto checkWorkersAndReport = [&] {
#ifdef EGO_HAS_PLANNER
    if (planning) {
      const auto error = planning->error();
      if (!error.empty()) {
        throw std::runtime_error("online planning failed: " + error);
      }
    }
#endif
    const auto stats = mapping.stats();
    if (!stats.error.empty()) {
      throw std::runtime_error(stats.error);
    }
    report.progress(stats, live.get());
  };

  std::cout << "MAPPING_READY mode=" << (options.live ? "live" : "replay")
            << " output=" << std::filesystem::absolute(options.output)
            << "; Ctrl-C stops input and drains recording\n";

  try {
    while (!g_interrupted) {
#ifdef EGO_HAS_PLANNER
      if (planning && plan_input.pressed()) {
        planning->trigger();
      }
#endif
#ifdef EGO_HAS_DISPLAY
      if (display && display->closed()) {
        break;
      }
#endif

      if (options.max_seconds > 0 &&
          std::chrono::duration<double>(Clock::now() - report.started).count() >= options.max_seconds) {
        break;
      }

      ego_camera::FramePtr frame;
      if (live) {
        if (!live->next(frame, std::chrono::milliseconds(100))) {
          if (live->finished()) break;
          checkWorkersAndReport();
          continue;
        }
        if (options.camera_backend == CameraBackend::Orbbec &&
            !ego_camera::isFreshForTracking(*frame, Clock::now())) {
          ++report.slam_stale_dropped;
          checkWorkersAndReport();
          continue;
        }
      } else {
        frame = config.replay->next();
        if (!frame) break;
        submitDepth(*frame);
      }

      // 跟踪使用彩色图测量时间，建图按深度图测量时间匹配机体位姿。
      const auto tracked = orb->track(*frame, bool(live));
      ++report.processed;
      report.valid += tracked.verified;
      report.tracking_state = tracked.tracking_state;
      report.tracking_revision = tracked.pose.source.revision;

#ifdef EGO_HAS_PLANNER
      if (planning) {
        planning->update(tracked.pose, frame->index, frame->received, tracked.verified,
                         tracked.odometry);
      }
#endif
#ifdef EGO_HAS_DISPLAY
      if (display) {
        display->publishCurrentFrame(frame->color, tracked.pose, frame->index, frame->received,
                                     tracked.verified);
      }
#endif
      // 离线回放逐帧推进，实时模式由建图线程异步消费。
      if (!live) {
        mapping.waitUntilIdle();
      }
      checkWorkersAndReport();
    }
  } catch (const std::exception& error) {
    failure = error.what();
  }

  // 输入窗口不包含停止线程、录制写盘和最终地图导出时间。
  const auto input_ended = Clock::now();
  if (live) {
    live->stop();
    if (!live->error().empty()) {
      failure = live->error();
    }
  }
  orb->closeLogs();
  mapping.waitUntilIdle();
#ifdef EGO_HAS_DISPLAY
  if (display) {
    display->stop();
    if (!display->error().empty()) {
      failure = display->error();
    }
  }
#endif
#ifdef EGO_HAS_PLANNER
  if (planning) {
    planning->stop();
    if (!planning->error().empty()) {
      failure = "online planning failed: " + planning->error();
    }
  }
#endif
  mapping.stop();
  const auto stats = mapping.stats();
  if (!stats.error.empty()) {
    failure = stats.error;
  }

  const auto snapshot = mapping.reader().latestForDisplay();
  if (snapshot) {
    saveMapResults(*snapshot, options.output);
  }
  report.finish(options, stats, live.get(), config.interpolation_gap_sec, input_ended,
                bool(snapshot), failure);
  if (!failure.empty()) {
    return 1;
  }
  return snapshot && stats.fused ? 0 : 3;
}

}  // namespace

// 注册退出信号并处理顶层异常，将应用结果作为进程退出码返回。
int main(int argc, char** argv) {
  std::cout << std::unitbuf;
  std::cerr << std::unitbuf;
  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  int status = 1;
  try {
    status = Run(argc, argv);
  } catch (const std::exception& error) {
    std::cerr << "Mapping failed: " << error.what() << '\n';
  }

  std::cout.flush();
  std::cerr.flush();
  std::_Exit(status);
}
