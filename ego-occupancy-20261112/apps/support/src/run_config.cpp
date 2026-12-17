#include "run_config.h"

#include "live_source.h"

#include <ego_occupancy/depth.h>
#include <opencv2/core.hpp>

#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace ego_occupancy {
namespace fs = std::filesystem;

RunConfig loadRunConfig(const Options& options) {
  if (!fs::is_regular_file(options.vocabulary)) {
    throw std::invalid_argument("vocabulary file missing");
  }
  if (fs::exists(options.output)) {
    throw std::invalid_argument("output must be new; refusing overwrite");
  }

  RunConfig result;
  result.camera = readCameraModel(options.camera.string(), options.stride);
  result.map = readMapConfig(options.map_config.string());
  validateConfig(result.map);

  cv::FileStorage config;
  if (!options.odometry_config.empty()) {
    if (!config.open(options.odometry_config.string(), cv::FileStorage::READ)) {
      throw std::invalid_argument("cannot open odometry config");
    }
    // 同一份配置中，插值间隔属于里程计，安装补偿和估速参数由 ORB 读取。
    const auto gap = config["max_interpolation_gap_sec"];
    if (!gap.empty()) {
      if ((!gap.isReal() && !gap.isInt()) || !std::isfinite(gap.real()) || gap.real() <= 0) {
        throw std::invalid_argument("max_interpolation_gap_sec must be positive and finite");
      }
      result.interpolation_gap_sec = gap.real();
    }
  }
  result.orb = std::make_unique<ego_planner::app::OrbAdapter>(config);

  if (options.live) {
    auto& capture = result.capture;
    capture.camera_backend = options.camera_backend;
    capture.camera = options.camera;
    capture.output = options.output;
    capture.serial = options.serial;
    capture.warmup = options.warmup;
    capture.max_frames = options.max_frames;
    capture.record_hz = options.record_hz;
    capture.orbbec_timing = options.orbbec_timing;
    result.fps = checkLiveCamera(capture);
    if (!fs::is_directory(options.lock_root)) {
      throw std::invalid_argument("live lock root missing");
    }
  } else {
    result.replay.emplace(options.dataset, result.camera, options.max_frames);
  }

#ifndef EGO_HAS_DISPLAY
  if (options.viewer && !options.check) {
    throw std::invalid_argument(
        "build has no display; use --no-viewer or build EGO_BUILD_DISPLAY=ON");
  }
#endif

#ifdef EGO_HAS_PLANNER
  if (!options.planning_config.empty()) {
    result.planning = ego_planner::app::loadPlanningConfig(options.planning_config);
    // 碰撞余量由地图层唯一提供，规划视图不再重复按机体尺寸膨胀。
    if ((result.map.inflation.array() < result.planning->half_extent.array()).any()) {
      throw std::invalid_argument(
          "map inflation_m must cover planning half_extent on every axis");
    }
  }
  if (!options.mission_config.empty()) {
    result.mission = ego_planner::app::loadMissionConfig(options.mission_config);
    if (result.mission->frame_id != result.map.frame_id) {
      throw std::invalid_argument("mission frame_id does not match map frame_id");
    }
  }
#else
  if (!options.planning_config.empty()) {
    throw std::invalid_argument("build has no planner; use the online build entry");
  }
#endif
  return result;
}

}  // namespace ego_occupancy
