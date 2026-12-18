#include "../../common/thread_name.h"
#include "live_source.h"

#include "capture_backend.h"
#include "live_dispatch.h"
#include "recording.h"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace ego_occupancy {

static bool liveBackendAvailable(CameraBackend backend) {
#ifdef EGO_CAMERA_REALSENSE
  if (backend == CameraBackend::RealSense) {
    return true;
  }
#endif
#ifdef EGO_CAMERA_ORBBEC
  if (backend == CameraBackend::Orbbec) {
    return true;
  }
#endif
  (void)backend;
  return false;
}

namespace {

std::unique_ptr<CaptureBackend> OpenBackend([[maybe_unused]] const CameraOptions& options,
                                            [[maybe_unused]] const CameraModel& camera,
                                            [[maybe_unused]] int fps) {
#ifdef EGO_CAMERA_REALSENSE
  if (options.camera_backend == CameraBackend::RealSense) {
    return openRealSense(options, camera, fps);
  }
#endif
#ifdef EGO_CAMERA_ORBBEC
  if (options.camera_backend == CameraBackend::Orbbec) {
    return openOrbbec(options, camera, fps);
  }
#endif
  throw std::invalid_argument("selected live camera backend was not built");
}

}  // namespace

int checkLiveCamera(const CameraOptions& options) {
  if (!liveBackendAvailable(options.camera_backend)) {
    throw std::invalid_argument("selected live camera backend was not built");
  }
  cv::FileStorage storage(options.camera.string(), cv::FileStorage::READ);
  const double rate = static_cast<double>(storage["Camera.fps"]);
  if (!std::isfinite(rate) || rate < 1 || rate > 90 || std::floor(rate) != rate) {
    throw std::invalid_argument("invalid Camera.fps");
  }
  return static_cast<int>(rate);
}

std::filesystem::path cameraLockPath(const std::filesystem::path& root, CameraBackend backend) {
  return root / (backend == CameraBackend::Orbbec ? ".orbbec-capture.lock" : ".d435i-capture.lock");
}

CaptureLock::CaptureLock(const std::filesystem::path& path)
    : fd_(open(path.c_str(), O_CREAT | O_RDWR, 0600)) {
  if (fd_ < 0) {
    throw std::runtime_error("cannot open camera lock: " + path.string());
  }
  if (flock(fd_, LOCK_EX | LOCK_NB) != 0) {
    close(fd_);
    throw std::runtime_error("camera or SLAM already in use: " + path.string());
  }
}

CaptureLock::~CaptureLock() { close(fd_); }

struct LiveSource::Impl {
  CameraOptions options;
  CameraModel camera;
  int fps = 0;
  DepthCallback on_depth;
  std::unique_ptr<CaptureBackend> backend;
  ego_camera::LiveDispatch dispatch;
  std::unique_ptr<ego_camera::SequenceWriter> writer;
  std::atomic<bool> stopping{false};
  std::atomic<std::uint64_t> captured{0};
  std::atomic<std::uint64_t> recorded{0};
  std::atomic<std::uint64_t> rejected{0};
  std::atomic<std::uint64_t> color_gaps{0};
  std::atomic<std::uint64_t> depth_gaps{0};
  std::thread capture_thread;
  std::thread record_thread;
  std::string capture_error;
  std::string record_error;
  std::atomic<bool> recording_failed{false};
  bool stopped = false;

  Impl(const CameraOptions& source_options, const CameraModel& camera_model, int frame_rate,
       DepthCallback callback)
      : options(source_options),
        camera(camera_model),
        fps(frame_rate),
        on_depth(std::move(callback)),
        dispatch(options.camera_backend == CameraBackend::Orbbec,
                 options.camera_backend == CameraBackend::Orbbec
                     ? std::optional<double>{options.record_hz.value_or(10.0)}
                     : options.record_hz) {
    try {
      backend = OpenBackend(options, camera, fps);
      const bool realsense = options.camera_backend == CameraBackend::RealSense;
      const auto calibration_name =
          realsense ? std::filesystem::path("D435i.yaml") : options.camera.filename();
      const auto data_dir = options.output / "rgbd";
      std::filesystem::create_directories(data_dir);
      std::filesystem::copy_file(options.camera, data_dir / calibration_name);
      cv::FileStorage metadata((data_dir / "device.yml").string(), cv::FileStorage::WRITE);
      if (!metadata.isOpened()) {
        throw std::runtime_error("cannot write camera metadata");
      }
      metadata << "backend" << (realsense ? "realsense" : "orbbec");
      backend->writeDeviceMetadata(metadata);
      metadata.release();

      if (dispatch.recordingEnabled()) {
        try {
          writer = std::make_unique<ego_camera::SequenceWriter>(data_dir);
          record_thread = std::thread([this] { RecordLoop(); });
        } catch (const std::exception& error) {
          if (!dispatch.bestEffortRecording()) throw;
          RecordingFailed(error);
        }
      }
      capture_thread = std::thread([this] { CaptureLoop(); });
    } catch (...) {
      Stop();
      throw;
    }
  }

  void CaptureLoop() {
    ego::nameThread("cam-capture");
    try {
      const double max_pair_skew_sec = options.camera_backend == CameraBackend::Orbbec
                                           ? ego_camera::kMaxRgbdPairSkewSec
                                           : 0.010;
      ego_camera::TimestampGuard timestamps(max_pair_skew_sec);
      // 同一设备的两个流共用偏移，保留测量时间差。首次接收时对齐主机单调时钟。
      std::optional<double> clock_offset_sec;
      int warmup = options.warmup;
      std::uint64_t previous_color = 0;
      std::uint64_t previous_depth = 0;
      auto last_frame = ego_camera::SteadyClock::now();
      unsigned consecutive_bad = 0;

      while (!stopping) {
        const auto sample = backend->read(200);
        if (!sample) {
          if (std::chrono::duration<double>(ego_camera::SteadyClock::now() - last_frame).count() > 5) {
            const auto details = backend->frameTimeoutDetails();
            throw std::runtime_error(details.empty() ? "no RGB-D frames for 5 seconds"
                                                     : "no RGB-D frames for 5 seconds: " + details);
          }
          continue;
        }

        const auto [color_timestamp, depth_timestamp, color_number, depth_number,
                    color_domain, depth_domain, received] = *sample;
        last_frame = received;

        if (previous_color && color_number > previous_color + 1) {
          color_gaps += color_number - previous_color - 1;
        }
        if (previous_depth && depth_number > previous_depth + 1) {
          depth_gaps += depth_number - previous_depth - 1;
        }

        std::string reason =
            (previous_color && color_number <= previous_color) ||
                    (previous_depth && depth_number <= previous_depth)
                ? "duplicate frame"
                : timestamps.accept(color_timestamp, depth_timestamp, color_domain,
                                    depth_domain);
        previous_color = color_number;
        previous_depth = depth_number;

        if (!reason.empty()) {
          ++rejected;
          if (reason == "changed_timestamp_domain" ||
              ++consecutive_bad > static_cast<unsigned>(fps * 5)) {
            throw std::runtime_error("camera timestamp failure: " + reason);
          }
          continue;
        }
        consecutive_bad = 0;

        if (warmup) {
          --warmup;
          continue;
        }

        auto frame = std::make_shared<ego_camera::RGBDFrame>();
        backend->copyImages(*frame);
        frame->validate(camera.width, camera.height);
        frame->index = captured++;
        if (!clock_offset_sec) {
          const double host_sec = std::chrono::duration<double>(received.time_since_epoch()).count();
          clock_offset_sec = host_sec - std::max(color_timestamp, depth_timestamp);
        }
        frame->color_sec = color_timestamp + *clock_offset_sec;
        frame->depth_sec = depth_timestamp + *clock_offset_sec;
        frame->color_number = color_number;
        frame->depth_number = depth_number;
        frame->color_domain = color_domain;
        frame->depth_domain = depth_domain;
        frame->received = received;
        // 深度独立分发，跟踪队列覆盖旧帧时不影响建图。
        if (on_depth) {
          on_depth(*frame);
        }
        frame->enqueued = ego_camera::SteadyClock::now();
        if (!dispatch.publish(std::move(frame))) {
          if (stopping) break;
          throw std::runtime_error(
              "recording queue overflow; stopping without evicting recorded frames");
        }
        if (options.max_frames &&
            captured >= static_cast<std::uint64_t>(options.max_frames)) {
          break;
        }
      }
    } catch (const std::exception& error) {
      capture_error = error.what();
      stopping = true;
    }

    dispatch.close();
  }

  void RecordingFailed(const std::exception& error) {
    record_error = error.what();
    if (!dispatch.bestEffortRecording()) stopping = true;
    dispatch.stopRecording();
    recording_failed = true;
    if (dispatch.bestEffortRecording()) {
      std::cerr << "RECORDING_STOPPED " << record_error << '\n';
    }
  }

  void RecordLoop() {
    ego::nameThread("cam-record");
    try {
      ego_camera::FramePtr frame;
      while (dispatch.nextRecording(frame, std::chrono::milliseconds(100)) ||
             !dispatch.recordingFinished()) {
        if (!frame) continue;
        if (writer->count() % 15 == 0 &&
            std::filesystem::space(options.output).available < 256ULL * 1024 * 1024) {
          throw std::runtime_error("disk free space below 256MiB");
        }
        writer->write(*frame);
        recorded = writer->count();
        frame.reset();
      }
    } catch (const std::exception& error) {
      RecordingFailed(error);
    }
  }

  void Stop() {
    if (stopped) {
      return;
    }
    stopped = true;
    stopping = true;

    if (capture_thread.joinable()) {
      capture_thread.join();
    }
    dispatch.close();
    if (backend) {
      try {
        backend->stop();
      } catch (const std::exception& error) {
        if (capture_error.empty()) capture_error = error.what();
      }
    }
    if (record_thread.joinable()) {
      record_thread.join();
    }
  }
};

LiveSource::LiveSource(const CameraOptions& options, const CameraModel& camera, int fps,
                       DepthCallback on_depth)
    : impl_(std::make_unique<Impl>(options, camera, fps, std::move(on_depth))) {}

LiveSource::~LiveSource() { stop(); }

bool LiveSource::next(ego_camera::FramePtr& frame, std::chrono::milliseconds timeout) {
  return impl_->dispatch.next(frame, timeout);
}

bool LiveSource::finished() const { return impl_->dispatch.finished(); }

void LiveSource::stop() { impl_->Stop(); }

LiveStats LiveSource::stats() const {
  auto& impl = *impl_;
  const auto dispatch = impl.dispatch.stats();
  return {impl.captured, impl.recorded, impl.rejected, impl.color_gaps, impl.depth_gaps,
          dispatch.live_dropped, dispatch.record_eligible, dispatch.record_skipped_by_rate,
          dispatch.record_queue_dropped, dispatch.record_queue_high_water, impl.recording_failed};
}

std::string LiveSource::error() const {
  if (!impl_->stopped) {
    throw std::logic_error("stop live source before reading errors");
  }
  if (!impl_->capture_error.empty() || impl_->dispatch.bestEffortRecording()) {
    return impl_->capture_error;
  }
  return impl_->record_error;
}

std::string LiveSource::recordingError() const {
  if (!impl_->stopped) {
    throw std::logic_error("stop live source before reading errors");
  }
  return impl_->record_error;
}

}  // namespace ego_occupancy
