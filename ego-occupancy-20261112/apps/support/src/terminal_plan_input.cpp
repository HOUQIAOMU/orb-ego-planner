#include <ego_occupancy/terminal_plan_input.h>

#include <poll.h>

namespace ego_occupancy {
TerminalPlanInput::TerminalPlanInput(bool enabled, int descriptor) : descriptor_(descriptor) {
  if (!enabled || tcgetattr(descriptor_, &original_) != 0) return;
  auto mode = original_;
  mode.c_lflag &= ~(ICANON | ECHO);
  mode.c_cc[VMIN] = 0;
  mode.c_cc[VTIME] = 0;
  // 丢弃 ORB 加载期间提前输入的按键，必须在就绪提示之后重新按 p。
  active_ = tcsetattr(descriptor_, TCSAFLUSH, &mode) == 0;
}

TerminalPlanInput::~TerminalPlanInput() {
  if (active_) tcsetattr(descriptor_, TCSANOW, &original_);
}

bool TerminalPlanInput::pressed() {
  if (!active_) return false;
  pollfd input{descriptor_, POLLIN, 0};
  bool start = false;
  while (poll(&input, 1, 0) > 0 && (input.revents & POLLIN)) {
    char keys[64];
    const auto count = read(descriptor_, keys, sizeof(keys));
    if (count <= 0) break;
    for (ssize_t i = 0; i < count; ++i) start |= keys[i] == 'p' || keys[i] == 'P';
  }
  return start;
}
}  // namespace ego_occupancy
