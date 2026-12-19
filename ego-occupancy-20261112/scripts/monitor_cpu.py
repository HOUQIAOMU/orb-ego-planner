"""Sample one Linux mapper process until it exits. Launched by run_ego_occupancy.sh."""
import csv
import os
from pathlib import Path
import re
import sys
import time

TICKS = os.sysconf("SC_CLK_TCK")
THREAD = re.compile(r"THREAD_NAME tid=(\d+) name=(\S+) error=0\b")


def system_ticks():
    with open("/proc/stat") as stream:
        # guest 时间已包含在 user 和 nice 中。
        ticks = [int(x) for x in stream.readline().split()[1:9]]
    total = sum(ticks)
    return total, total - ticks[3] - ticks[4]


def read_stat(path):
    # comm 可包含空格和括号。右括号之后从字段 3 (state) 开始。
    name, fields = path.read_text().rsplit(")", 1)
    values = fields.split()
    return name.split("(", 1)[1], int(values[11]) + int(values[12]), values[19], values[36]


def snapshot(proc):
    _, process, start, _ = read_stat(proc / "stat")
    total, busy = system_ticks()
    threads = {}
    for task in (proc / "task").iterdir():
        try:
            comm, ticks, birth, core = read_stat(task / "stat")
        except (FileNotFoundError, ProcessLookupError):
            continue  # 短时线程可能在采样期间结束。
        threads[(task.name, birth)] = (comm, ticks, core)
    return time.monotonic_ns(), start, process, total, busy, threads


def monitor(pid, directory):
    proc = Path("/proc") / pid
    roles = {}
    previous = None
    with (directory / "cpu.csv").open("x", newline="") as output, \
            (directory / "run.log").open(errors="replace") as log:
        writer = csv.writer(output)
        writer.writerow(["monotonic_ns", "interval_ms", "pid", "tid", "role", "comm",
                         "last_cpu", "thread_pct", "process_pct", "system_pct"])
        while True:
            try:
                current = snapshot(proc)
            except (FileNotFoundError, ProcessLookupError):
                return  # 建图程序已退出。
            if previous is None:
                previous = current
                time.sleep(1)
                continue

            now, start, process, total, busy, threads = current
            old_time, old_start, old_process, old_total, old_busy, old_threads = previous
            if start != old_start:
                return  # 防止 PID 被复用。

            # 库线程可能继承父线程名，只给明确登记的 TID 标注职责。
            for line in log:
                match = THREAD.search(line)
                if match:
                    roles[match[1]] = match[2]

            elapsed = (now - old_time) / 1e9
            scale = 100 / (TICKS * elapsed)
            process_pct = round((process - old_process) * scale, 2)
            system_pct = round(100 * (busy - old_busy) / (total - old_total), 2)
            for key, (comm, ticks, core) in threads.items():
                tid, _ = key
                usage = round((ticks - old_threads[key][1]) * scale, 2) if key in old_threads else ""
                role = comm if roles.get(tid) == comm else ""
                writer.writerow([now, round(elapsed * 1000, 2), pid, tid, role, comm,
                                 core, usage, process_pct, system_pct])
            output.flush()
            previous = current
            time.sleep(1)


if __name__ == "__main__":
    monitor(sys.argv[1], Path(sys.argv[2]))
