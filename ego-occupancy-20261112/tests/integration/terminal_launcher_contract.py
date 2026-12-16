"""Ctrl-C through the real launcher must restore the actual terminal guard."""
import errno
import os
from pathlib import Path
import pty
import select
import signal
import sys
import tempfile
import termios
import time

binary, launcher = map(lambda p: str(Path(p).resolve()), sys.argv[1:])
with tempfile.TemporaryDirectory(prefix="ego-terminal-launcher-") as directory:
    pid, master = pty.fork()
    if pid == 0:
        signal.signal(signal.SIGPIPE, signal.SIG_DFL)
        signal.signal(signal.SIGINT, signal.SIG_DFL)
        os.environ["EGO_OCCUPANCY_BINARY"] = binary
        os.environ["EGO_SENSOR_ROOT"] = directory
        os.execvp("bash", ["bash", launcher, "--hand", "--no-viewer"])
    output = b""
    sent = False
    status = None
    deadline = time.monotonic() + 10
    try:
        while time.monotonic() < deadline:
            if select.select([master], [], [], .05)[0]:
                try:
                    output += os.read(master, 8192)
                except OSError as error:
                    if error.errno != errno.EIO:
                        raise
            if not sent and b"TERMINAL_SIGNAL_READY" in output:
                os.write(master, b"\x03")
                sent = True
            done, result = os.waitpid(pid, os.WNOHANG)
            if done:
                status = result
                break
        assert sent, output.decode(errors="replace")
        assert status is not None, "launcher did not finish after Ctrl-C"
        attributes = termios.tcgetattr(master)
        assert attributes[3] & termios.ICANON, "Ctrl-C left terminal noncanonical"
        assert attributes[3] & termios.ECHO, "Ctrl-C left terminal echo disabled"
        assert os.waitstatus_to_exitcode(status) == 0, output.decode(errors="replace")
    finally:
        if status is None:
            os.killpg(pid, signal.SIGKILL)
            os.waitpid(pid, 0)
        os.close(master)
print("PASS launcher Ctrl-C and terminal restoration")
