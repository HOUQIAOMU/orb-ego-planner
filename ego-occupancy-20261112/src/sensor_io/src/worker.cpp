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
  bool pending = false;
  bool closing = false;
  bool need_reset = true;
  std::ofstream log;

  Impl(const Config& config, const CameraModel& camera, const ego_odometry::Odometry& states,
       const Eigen::Isometry3d& camera_to_body, const std::filesystem::path& diagnostics)
      : mapper(config), projector(camera), odometry(states), T_B_C(camera_to_body) {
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
    try {
      for (;;) {
        DepthFrame frame;
        Eigen::Isometry3d T_W_C;
        SourceStamp stamp;
        {
          std::unique_lock<std::mutex> lock(mutex);
          ready.wait(lock, [this] { return closing || pending; });
          if (closing) {
            return;
          }
          if (!TakeMatched(frame, T_W_C)) {
            pending = false;
            idle.notify_all();
            continue;
          }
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
        Record(frame, stamp, result);
      }
    } catch (const std::exception& error) {
      std::lock_guard<std::mutex> lock(mutex);
      stats.error = error.what();
      mapper.invalidate(stats.error);
      pending = false;
      idle.notify_all();
    }
  }

  void Record(const DepthFrame& frame, SourceStamp stamp, const UpdateResult& result) {
    const auto completed = Clock::now();
    const double age = std::chrono::duration<double, std::milli>(completed - frame.received).count();
    if (log.is_open()) {
      log << frame.index << ',' << frame.timestamp << ',' << frame.world_id << ',' << stamp.map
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
                             const std::filesystem::path& diagnostics)
    : impl_(std::make_unique<Impl>(config, camera, odometry, T_B_C, diagnostics)) {}

MappingWorker::~MappingWorker() {
  stop();
}

bool MappingWorker::submit(const DepthFrame& frame) {
  auto& impl = *impl_;
  std::lock_guard<std::mutex> lock(impl.mutex);
  if (impl.closing || !impl.stats.error.empty() || frame.world_id != impl.world_id ||
      !std::isfinite(frame.timestamp) || (impl.last_index && frame.index <= *impl.last_index)) {
    ++impl.stats.rejected;
    return false;
  }

  if (impl.queue.size() == Impl::kDepthCapacity) {
    impl.queue.pop_front();
    ++impl.stats.dropped;
  }
  impl.queue.push_back(frame);
  impl.queue.back().depth = frame.depth.clone();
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

void MappingWorker::resetWorld(std::uint64_t world_id, SourceStamp source) {
  auto& impl = *impl_;
  std::lock_guard<std::mutex> lock(impl.mutex);
  if (impl.closing || world_id <= impl.world_id) {
    return;
  }
  impl.world_id = world_id;
  impl.source = source;
  impl.last_index.reset();
  impl.stats.dropped += impl.queue.size();
  impl.queue.clear();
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
