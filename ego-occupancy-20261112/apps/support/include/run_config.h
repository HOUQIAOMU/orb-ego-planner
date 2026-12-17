#pragma once

#include "orb_adapter.h"
#include "replay_source.h"
#ifdef EGO_HAS_PLANNER
#include "planning_io.h"
#endif

#include <ego_occupancy/map.h>
#include <ego_occupancy/options.h>
#include <ego_odometry/odometry.h>

#include <memory>
#include <optional>

namespace ego_occupancy {

// 预检结果。此阶段不启动设备、后台线程或 ORB 词典加载。
struct RunConfig {
  CameraModel camera;
  CameraOptions capture;
  int fps = 0;
  std::optional<ReplaySource> replay;
  Config map;
  double interpolation_gap_sec = ego_odometry::Odometry::kDefaultMaxInterpolationGapSec;
  std::unique_ptr<ego_planner::app::OrbAdapter> orb;
#ifdef EGO_HAS_PLANNER
  std::optional<ego_planner::PlanningConfig> planning;
  std::optional<ego_planner::app::MissionConfig> mission;
#endif
};

RunConfig loadRunConfig(const Options& options);

}  // namespace ego_occupancy
