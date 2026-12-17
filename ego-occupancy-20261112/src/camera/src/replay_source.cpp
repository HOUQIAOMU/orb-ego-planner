#include "replay_source.h"

#include "capture_common.h"

#include <opencv2/imgcodecs.hpp>

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace ego_occupancy {
namespace fs = std::filesystem;
namespace {

// 将回放文件限制在数据集目录内，拒绝绝对路径和目录逃逸。
fs::path ContainedPath(const fs::path& root, const std::string& name) {
  fs::path path(name);
  if (path.is_absolute()) {
    throw std::invalid_argument("absolute sequence image path rejected");
  }

  path = fs::canonical(root / path);
  const auto relative = path.lexically_relative(root);
  if (relative.empty() || *relative.begin() == ".." || !fs::is_regular_file(path)) {
    throw std::invalid_argument("sequence path escapes data directory");
  }
  return path;
}

}  // namespace

ReplaySource::ReplaySource(const fs::path& dataset, const CameraModel& camera, int max_frames)
    : width_(camera.width), height_(camera.height), max_frames_(max_frames) {
  const auto root = fs::canonical(dataset);
  std::ifstream file(root / "associations.txt");
  if (!file) {
    throw std::invalid_argument("missing associations.txt");
  }

  std::string line;
  double previous_color = -1.0;
  double previous_depth = -1.0;
  while (std::getline(file, line)) {
    const auto comment = line.find('#');
    if (comment != std::string::npos) {
      line.erase(comment);
    }
    if (line.find_first_not_of(" \t\r") == std::string::npos) {
      continue;
    }

    Input input;
    std::string color_name;
    std::string depth_name;
    std::string extra;
    std::istringstream stream(line);
    if (!(stream >> input.color_sec >> color_name >> input.depth_sec >> depth_name) ||
        (stream >> extra) || !std::isfinite(input.color_sec) || !std::isfinite(input.depth_sec) ||
        input.color_sec <= previous_color || input.depth_sec <= previous_depth ||
        std::abs(input.color_sec - input.depth_sec) > ego_camera::kMaxRgbdPairSkewSec) {
      throw std::invalid_argument("invalid/unpaired/nonmonotonic RGB-D association");
    }

    input.color = ContainedPath(root, color_name);
    input.depth = ContainedPath(root, depth_name);
    inputs_.push_back(input);
    previous_color = input.color_sec;
    previous_depth = input.depth_sec;
  }

  if (inputs_.size() < 2) {
    throw std::invalid_argument("at least two RGB-D pairs required");
  }

  readFrame(0);
}

ego_camera::FramePtr ReplaySource::readFrame(std::size_t index) const {
  const auto& input = inputs_[index];
  auto frame = std::make_shared<ego_camera::RGBDFrame>();
  frame->received = ego_camera::SteadyClock::now();
  frame->index = index;
  frame->color_sec = input.color_sec;
  frame->depth_sec = input.depth_sec;
  frame->color = cv::imread(input.color.string(), cv::IMREAD_UNCHANGED);
  frame->depth = cv::imread(input.depth.string(), cv::IMREAD_UNCHANGED);
  frame->validate(width_, height_);
  return frame;
}

ego_camera::FramePtr ReplaySource::next() {
  if (index_ == inputs_.size() ||
      (max_frames_ > 0 && index_ >= static_cast<std::size_t>(max_frames_))) {
    return {};
  }
  return readFrame(index_++);
}

}  // namespace ego_occupancy
