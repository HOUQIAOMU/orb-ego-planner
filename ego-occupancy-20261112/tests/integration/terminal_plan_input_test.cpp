#include <ego_occupancy/terminal_plan_input.h>
#include <fcntl.h>
#include <poll.h>

#include <chrono>
#include <csignal>
#include <thread>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace {
volatile std::sig_atomic_t interrupted = 0;
void Interrupt(int) { interrupted = 1; }
void Check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
}
int main(int argc, char** argv) {
  try {
    // Launcher fixture uses the real terminal guard and graceful shutdown writes.
    if (argc > 1) {
      for (int i = 1; i < argc; ++i) if (std::string(argv[i]) == "--check") return 0;
      std::signal(SIGINT, Interrupt);
      ego_occupancy::TerminalPlanInput input(true);
      std::cout << "TERMINAL_SIGNAL_READY" << std::endl;
      while (!interrupted) std::this_thread::sleep_for(std::chrono::milliseconds(5));
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      std::cout << "TERMINAL_SIGNAL_CLEANUP" << std::endl;
      return 0;
    }
    const int master = posix_openpt(O_RDWR | O_NOCTTY);
    Check(master >= 0 && grantpt(master) == 0 && unlockpt(master) == 0, "create PTY");
    const int slave = open(ptsname(master), O_RDWR | O_NOCTTY);
    Check(slave >= 0, "open slave");
    termios original{}, mode{};
    Check(tcgetattr(slave, &original) == 0, "read original attributes");
    Check(write(master, "p\n", 2) == 2, "queue key during ORB initialization");
    pollfd before_ready{slave, POLLIN, 0};
    Check(poll(&before_ready, 1, 500) == 1, "queued startup input");
    {
      ego_occupancy::TerminalPlanInput input(true, slave);
      Check(input.available() && !input.pressed(), "idle input must not block or trigger");
      Check(tcgetattr(slave, &mode) == 0 && (mode.c_lflag & ISIG) == (original.c_lflag & ISIG),
            "preserve Ctrl-C handling");
      Check(write(master, "x", 1) == 1, "send other key");
      pollfd pending{slave, POLLIN, 0};
      Check(poll(&pending, 1, 500) == 1 && !input.pressed(), "other keys must not trigger");
      Check(write(master, "p", 1) == 1, "send p without newline");
      Check(poll(&pending, 1, 500) == 1 && input.pressed(), "p must trigger without Enter");
      Check(!input.pressed(), "consumed key must not retrigger");
      Check(write(master, "P", 1) == 1, "send uppercase P");
      Check(poll(&pending, 1, 500) == 1 && input.pressed(), "uppercase P must trigger");
    }
    Check(tcgetattr(slave, &mode) == 0 && mode.c_lflag == original.c_lflag &&
              mode.c_cc[VMIN] == original.c_cc[VMIN] && mode.c_cc[VTIME] == original.c_cc[VTIME],
          "restore terminal attributes");
    {
      ego_occupancy::TerminalPlanInput disabled(false, slave);
      Check(!disabled.available() && !disabled.pressed(), "automatic mode leaves terminal alone");
      Check(tcgetattr(slave, &mode) == 0 && mode.c_lflag == original.c_lflag, "disabled attributes");
    }
    int descriptors[2];
    Check(pipe(descriptors) == 0, "create pipe");
    ego_occupancy::TerminalPlanInput piped(true, descriptors[0]);
    Check(!piped.available() && !piped.pressed(), "non-terminal must not block");
    close(descriptors[0]); close(descriptors[1]); close(slave); close(master);
    std::cout << "PASS terminal p input and attribute restoration\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
