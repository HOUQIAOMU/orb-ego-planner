#include "run_output.h"

#include "capture_common.h"
#include "live_source.h"

#include <opencv2/core.hpp>
#include <sys/resource.h>

#include <chrono>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace ego_occupancy {
namespace fs = std::filesystem;

void prepareRunOutput(const Options& options) {
  fs::create_directories(options.output);
  const auto copy = [&](const fs::path& path, const char* name) {
    if (!path.empty()) {
      fs::copy_file(path, options.output / name);
    }
  };
  copy(options.camera, "camera.yaml");
  copy(options.map_config, "map-config.yaml");
  copy(options.odometry_config, "odometry-config.yaml");
  copy(options.planning_config, "planning-config.yaml");
  copy(options.mission_config, "mission-config.yaml");
}

void RunReport::progress(const WorkerStats& stats, const LiveSource* live) {
  const auto now = Clock::now();
  if (now - last_progress < std::chrono::seconds(1)) {
    return;
  }
  const auto input = live ? live->stats() : LiveStats{};
  std::cout << "MAP_PROGRESS processed=" << processed << " verified=" << valid
            << " state=" << tracking_state << " revision=" << tracking_revision
            << " fused=" << stats.fused << " rejected=" << stats.rejected
            << " queue_drop=" << stats.dropped << " fuse_ms=" << stats.last_fuse_ms
            << " inflate_ms=" << stats.last_inflate_ms << " age_ms=" << stats.last_age_ms
            << " captured=" << input.captured << " recorded=" << input.recorded
            << " record_queue_dropped=" << input.record_queue_dropped
            << " slam_stale_dropped=" << slam_stale_dropped << '\n';
  last_progress = now;
}

void RunReport::finish(const Options& options, const WorkerStats& stats, const LiveSource* live,
                       double interpolation_gap_sec, TimePoint input_ended, bool has_snapshot,
                       const std::string& failure) const {
  struct rusage memory {};

  getrusage(RUSAGE_SELF, &memory);
  LiveStats live_stats;
  if (live) {
    live_stats = live->stats();
  }

  cv::FileStorage summary((options.output / "summary.yml").string(), cv::FileStorage::WRITE);
  if (!summary.isOpened()) {
    throw std::runtime_error("cannot write summary");
  }
  const double pair_limit = live && options.camera_backend == CameraBackend::RealSense
                                ? 0.010
                                : ego_camera::kMaxRgbdPairSkewSec;
  summary << "mode" << (options.live ? "live" : "replay")
          << "rgbd_pair_limit_sec" << pair_limit
          << "max_interpolation_gap_sec" << interpolation_gap_sec << "processed"
          << static_cast<double>(processed) << "verified_poses" << static_cast<double>(valid)
          << "fused" << static_cast<double>(stats.fused) << "mapping_rejected"
          << static_cast<double>(stats.rejected) << "mapping_queue_dropped"
          << static_cast<double>(stats.dropped) << "snapshot_publish_skipped"
          << static_cast<double>(stats.publish_skipped) << "source_events"
          << static_cast<double>(stats.source_events) << "captured"
          << static_cast<double>(live_stats.captured) << "recorded"
          << static_cast<double>(live_stats.recorded) << "pair_rejected"
          << static_cast<double>(live_stats.pair_rejected) << "sdk_color_gaps"
          << static_cast<double>(live_stats.color_gaps) << "sdk_depth_gaps"
          << static_cast<double>(live_stats.depth_gaps) << "slam_queue_dropped"
          << static_cast<double>(live_stats.slam_dropped) << "slam_stale_dropped"
          << static_cast<double>(slam_stale_dropped) << "record_eligible"
          << static_cast<double>(live_stats.record_eligible) << "record_skipped_by_rate"
          << static_cast<double>(live_stats.record_skipped_by_rate) << "record_queue_dropped"
          << static_cast<double>(live_stats.record_queue_dropped) << "record_queue_high_water"
          << static_cast<double>(live_stats.record_queue_high_water) << "recording_failure"
          << (live ? live->recordingError() : std::string{}) << "peak_rss_mib"
          << memory.ru_maxrss / 1024.0 << "has_snapshot" << static_cast<int>(has_snapshot)
          << "final_snapshot_is_live" << 0 << "failure" << failure;
  if (live) {
    // FileStorage stores the integer stamps as text to preserve nanosecond precision.
    const auto monotonicNs = [](Clock::time_point stamp) {
      return std::to_string(
          std::chrono::duration_cast<std::chrono::nanoseconds>(stamp.time_since_epoch()).count());
    };
    summary << "window_start_monotonic_ns" << monotonicNs(started) << "window_end_monotonic_ns"
            << monotonicNs(input_ended) << "mapping_target_hz" << options.mapping_hz;
  }

  std::cout << "MAPPING_FINISHED processed=" << processed << " verified=" << valid
            << " fused=" << stats.fused << " snapshot=" << has_snapshot
            << " captured=" << live_stats.captured << " recorded=" << live_stats.recorded
            << " record_queue_dropped=" << live_stats.record_queue_dropped
            << " slam_stale_dropped=" << slam_stale_dropped
            << " peak_rss_mib=" << memory.ru_maxrss / 1024.0 << " failure=" << failure << '\n';
}

}  // namespace ego_occupancy
