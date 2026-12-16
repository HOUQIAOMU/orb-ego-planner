#pragma once

#include <ego_occupancy/source_stamp.h>
#include <Eigen/Geometry>

#include <functional>
#include <string>

namespace ego_occupancy {

// 规划和显示共用的相机位姿。异步修正世界系的定位源可使已发布的位姿失效。
struct CameraPose {
  SourceStamp source{};
  Eigen::Isometry3d T_world_camera = Eigen::Isometry3d::Identity();
  std::string tracking_label = "UNAVAILABLE";
  std::function<bool()> still_current;

  bool isCurrent() const { return !still_current || still_current(); }
};

}  // namespace ego_occupancy
