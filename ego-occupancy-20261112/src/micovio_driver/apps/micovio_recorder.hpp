#pragma once
#include "micovio/health.hpp"
#include <filesystem>
#include <fstream>

class Recorder {
 public:
  explicit Recorder(const std::filesystem::path& root);
  void raw(const uint8_t* bytes, std::size_t n);
  void record(const micovio::Sample& sample);
  void status(const micovio::Health& h, int64_t now);
  void flush();
 private:
  std::ofstream raw_, odom_, distance_, status_;
};
