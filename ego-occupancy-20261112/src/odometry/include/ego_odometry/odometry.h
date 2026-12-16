#pragma once

#include <ego_odometry/state.h>

#include <deque>
#include <mutex>

namespace ego_odometry {

// 适配器按测量时间依次写入机体状态。时间轴转换在采集端完成。
class Odometry {
 public:
  static constexpr double kDefaultMaxInterpolationGapSec = 0.05;
  explicit Odometry(double max_interpolation_gap_sec = kDefaultMaxInterpolationGapSec);

  void update(const OdometryState& state);
  bool getLatestState(OdometryState& state) const;

  // 精确命中或在相邻有效位姿间插值。缺少任一端时等待新数据，不外推。
  bool getStateAt(double timestamp, OdometryState& state) const;
  void reset();

 private:
  static constexpr std::size_t kCapacity = 100;
  const double max_gap_sec_;
  mutable std::mutex mutex_;
  std::deque<OdometryState> history_;
};

}  // namespace ego_odometry
