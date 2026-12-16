#pragma once

#include <termios.h>
#include <unistd.h>

namespace ego_occupancy {
// 主线程轮询终端；保留 ISIG/Ctrl-C，并在退出和异常展开时恢复原始属性。
class TerminalPlanInput {
 public:
  explicit TerminalPlanInput(bool enabled, int descriptor = STDIN_FILENO);
  ~TerminalPlanInput();
  TerminalPlanInput(const TerminalPlanInput&) = delete;
  TerminalPlanInput& operator=(const TerminalPlanInput&) = delete;
  bool available() const { return active_; }
  bool pressed();

 private:
  int descriptor_;
  termios original_{};
  bool active_ = false;
};
}  // namespace ego_occupancy
