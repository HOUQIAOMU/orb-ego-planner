#pragma once

#include <ego_occupancy/options.h>
#include <ego_occupancy/worker.h>

#include <cstdint>
#include <string>

namespace ego_occupancy {

class LiveSource;

void prepareRunOutput(const Options& options);

// 只汇总应用层计数。采集和建图的计数由各自模块维护。
struct RunReport {
  std::uint64_t processed = 0;
  std::uint64_t valid = 0;
  std::uint64_t slam_stale_dropped = 0;
  int tracking_state = -1;
  std::uint64_t tracking_revision = 0;
  const TimePoint started = Clock::now();
  TimePoint last_progress = started;

  void progress(const WorkerStats& stats, const LiveSource* live);
  void finish(const Options& options, const WorkerStats& stats, const LiveSource* live,
              double interpolation_gap_sec, TimePoint input_ended, bool has_snapshot,
              const std::string& failure) const;
};

}  // namespace ego_occupancy
