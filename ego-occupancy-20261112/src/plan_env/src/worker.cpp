#include "../../common/thread_name.h"
#include <ego_occupancy/worker.h>

#include <cmath>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

namespace ego_occupancy {

struct MappingWorker::Impl {
  static constexpr std::size_t kDepthCapacity = 10;

  OccupancyMapper mapper;
  DepthProjector projector;
  const ego_odometry::Odometry& odometry;
  const Eigen::Isometry3d T_B_C;

  mutable std::mutex mutex;
  std::condition_variable ready;
  std::condition_variable idle;
  std::deque<DepthFrame> queue;
  std::thread thread;
  WorkerStats stats;
  std::uint64_t world_id = 0;
  SourceStamp source;
  std::optional<std::uint64_t> last_index;
  double min_interval_sec = 0.0;
  struct Sample {
    std::uint64_t index;
    double timestamp;
  };
  std::optional<Sample> last_sample;
  bool pending = false;
  bool closing = false;
  bool need_reset = true;
  std::ofstream log;

  Impl(const Config& config, const CameraModel& camera, const ego_odometry::Odometry& states,
       const Eigen::Isometry3d& camera_to_body, const std::filesystem::path& diagnostics,
       double mapping_hz)
      : mapper(config), projector(camera), odometry(states), T_B_C(camera_to_body) {
    if (!std::isfinite(mapping_hz) || mapping_hz < 0) {
      throw std::invalid_argument("mapping_hz must be finite and nonnegative");
    }
    if (mapping_hz > 0) {
      min_interval_sec = 1.0 / mapping_hz;
    }

    if (!diagnostics.empty()) {
      if (std::filesystem::exists(diagnostics)) {
        throw std::runtime_error("diagnostics already exist");
      }
      log.open(diagnostics);
      log.exceptions(std::ios::failbit | std::ios::badbit);
      log << "capture_index,depth_timestamp_sec,world_id,source_map,source_revision,"
             "accepted,published,"
             "valid_rays,updated_voxels,fuse_ms,inflate_ms,publish_ms,age_ms,reason,completed_monotonic_ns\n"
          << std::setprecision(17);
    }

    thread = std::thread([this] { Run(); });
  }

  // 新帧按测量时间顺序限频。等待里程计的旧帧已经筛过，唤醒时保留。
  void ApplyRateLimit() {
    if (min_interval_sec == 0) {
      return;
    }
    for (auto it = queue.begin(); it != queue.end();) {
      if (last_sample && it->index <= last_sample->index) {
        ++it;
      } else if (last_sample && it->timestamp - last_sample->timestamp < min_interval_sec) {
        it = queue.erase(it);
      } else {
        last_sample = Sample{it->index, it->timestamp};
        ++it;
      }
    }
  }

  // 取最新可匹配帧，丢弃更旧的帧，保留更新的帧等待里程计。
  bool TakeMatched(DepthFrame& frame, Eigen::Isometry3d& T_W_C) {
    ego_odometry::OdometryState state;
    for (auto it = queue.end(); it != queue.begin();) {
      --it;
      if (!odometry.getStateAt(it->timestamp, state) || state.world_id != world_id) {
        continue;
      }
      Eigen::Isometry3d T_W_B = Eigen::Isometry3d::Identity();
      T_W_B.linear() = state.orientation_w_body.toRotationMatrix();
      T_W_B.translation() = state.position_w_m;
      T_W_C = T_W_B * T_B_C;
      frame = std::move(*it);
      stats.dropped += it - queue.begin();
      queue.erase(queue.begin(), it + 1);
      return true;
    }
    return false;
  }

  void Run() {
    ego::nameThread("map-fusion");
    try {
      for (;;) {
        DepthFrame frame;
        Eigen::Isometry3d T_W_C;
        SourceStamp stamp;
        std::uint64_t matched_world;
        {
          std::unique_lock<std::mutex> lock(mutex);
          ready.wait(lock, [this] { return closing || pending; });
          if (closing) {
            return;
          }
          ApplyRateLimit();
          if (!TakeMatched(frame, T_W_C)) {
            pending = false;
            idle.notify_all();
            continue;
          }
          // 与匹配结果一同保存，融合期间可能发生换系。
          matched_world = world_id;
          stamp = source;
          if (need_reset) {
            mapper.reset(stamp, T_W_C.translation());
            need_reset = false;
          }
        }

        // 融合期间允许继续入队。切换世界系时地图 epoch 失效，旧结果无法发布。
        const auto matched_at = Clock::now();
        auto observation = projector.project(frame.depth, T_W_C, stamp, frame.index,
                                             frame.timestamp, frame.received);
        observation.matched_at = matched_at;
        const auto result = mapper.integrate(observation);
        Record(frame, matched_world, stamp, result);
      }
    } catch (const std::exception& error) {
      std::lock_guard<std::mutex> lock(mutex);
      stats.error = error.what();
      mapper.invalidate(stats.error);
      pending = false;
      idle.notify_all();
    }
  }

  void Record(const DepthFrame& frame, std::uint64_t matched_world, SourceStamp stamp,
              const UpdateResult& result) {
    const auto completed = Clock::now();
    const double age = std::chrono::duration<double, std::milli>(completed - frame.received).count();
    if (log.is_open()) {
      log << frame.index << ',' << frame.timestamp << ',' << matched_world << ',' << stamp.map
          << ',' << stamp.revision << ',' << result.accepted << ',' << result.published
          << ',' << result.valid_rays << ',' << result.updated_voxels << ',' << result.fuse_ms
          << ',' << result.inflate_ms << ',' << result.publish_ms << ',' << age << ',' << result.reason
          << ',' << std::chrono::duration_cast<std::chrono::nanoseconds>(
                        completed.time_since_epoch()).count()
          << '\n';
      log.flush();
    }

    std::lock_guard<std::mutex> lock(mutex);
    if (result.accepted) {
      ++stats.fused;
      if (!result.published) {
        ++stats.publish_skipped;
      }
    } else {
      ++stats.rejected;
    }
    stats.last_fuse_ms = result.fuse_ms;
    stats.last_inflate_ms = result.inflate_ms;
    stats.last_publish_ms = result.publish_ms;
    stats.last_age_ms = age;
  }
};

MappingWorker::MappingWorker(const Config& config, const CameraModel& camera,
                             const ego_odometry::Odometry& odometry, const Eigen::Isometry3d& T_B_C,
                             const std::filesystem::path& diagnostics, double mapping_hz)
    : impl_(std::make_unique<Impl>(config, camera, odometry, T_B_C, diagnostics, mapping_hz)) {}

MappingWorker::~MappingWorker() {
  stop();
}

bool MappingWorker::submit(const DepthFrame& frame) {
  auto& impl = *impl_;
  std::lock_guard<std::mutex> lock(impl.mutex);
  if (impl.closing || !impl.stats.error.empty() || !std::isfinite(frame.timestamp) ||
      (impl.last_index && frame.index <= *impl.last_index)) {
    ++impl.stats.rejected;
    return false;
  }

  if (impl.queue.size() == Impl::kDepthCapacity) {
    impl.queue.pop_front();
    ++impl.stats.dropped;
  }
  impl.queue.push_back(frame);
  impl.last_index = frame.index;
  ++impl.stats.submitted;
  impl.pending = true;
  impl.ready.notify_one();
  return true;
}

void MappingWorker::notifyOdometry() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->queue.empty() && impl_->stats.error.empty()) {
    impl_->pending = true;
    impl_->ready.notify_one();
  }
}

void MappingWorker::waitUntilIdle() {
  std::unique_lock<std::mutex> lock(impl_->mutex);
  impl_->idle.wait(lock, [this] { return !impl_->pending || impl_->closing; });
}

void MappingWorker::resetWorld(std::uint64_t world_id, SourceStamp source,
                               std::optional<double> first_pose_sec) {
  auto& impl = *impl_;
  std::lock_guard<std::mutex> lock(impl.mutex);
  if (impl.closing || world_id <= impl.world_id) {
    return;
  }
  impl.world_id = world_id;
  impl.source = source;
  impl.last_sample.reset();
  // 深度可能早于第一条里程计到达。仅失效而尚无新世界系时清空旧队列。
  while (!impl.queue.empty() && (!first_pose_sec || impl.queue.front().timestamp < *first_pose_sec)) {
    impl.queue.pop_front();
    ++impl.stats.dropped;
  }
  impl.need_reset = true;
  ++impl.stats.source_events;
  impl.mapper.invalidate("world changed");
}

void MappingWorker::stop() {
  auto& impl = *impl_;
  {
    std::lock_guard<std::mutex> lock(impl.mutex);
    if (impl.closing) {
      return;
    }
    impl.closing = true;
    impl.stats.dropped += impl.queue.size();
    impl.queue.clear();
    impl.mapper.invalidate("input stopped");
  }
  impl.ready.notify_all();
  impl.idle.notify_all();
  impl.thread.join();
}

MapReader MappingWorker::reader() const {
  return impl_->mapper.reader();
}

WorkerStats MappingWorker::stats() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->stats;
}

}  // namespace ego_occupancy
