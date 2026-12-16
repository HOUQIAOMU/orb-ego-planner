#!/usr/bin/env python3
"""Plot recorded trajectory position, velocity and acceleration from CSV only."""

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path
import tempfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


GROUPS = (
    (("px_m", "py_m", "pz_m"), ("px", "py", "pz"),
     "Position (m)", "01_position.png"),
    (("vx_mps", "vy_mps", "vz_mps"), ("vx", "vy", "vz"),
     "Velocity (m/s)", "02_velocity.png"),
    (("ax_mps2", "ay_mps2", "az_mps2"), ("ax", "ay", "az"),
     "Acceleration (m/s²)", "03_acceleration.png"),
)
COLORS = ("#d14343", "#30834a", "#3265bb")


@dataclass
class Data:
    time: np.ndarray
    values: np.ndarray
    # Start/end indices of contiguous (task_id, trajectory_id) segments.
    segments: list


def load_data(path):
    """Keep recorded run time and values; never differentiate or smooth them."""
    columns = tuple(column for group in GROUPS for column in group[0])
    required = {"task_id", "trajectory_id", "t_run_s", *columns}
    times, values, starts = [], [], []
    previous_id = None
    with Path(path).open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        missing = required - set(reader.fieldnames or [])
        if missing:
            raise ValueError("missing CSV columns: " + ", ".join(sorted(missing)))
        for row in reader:
            try:
                if None in row or any(row.get(key) is None for key in required):
                    raise ValueError("incomplete row or extra CSV fields")
                identity = (row["task_id"].strip(), row["trajectory_id"].strip())
                if not all(identity):
                    raise ValueError("empty task_id or trajectory_id")
                t = float(row["t_run_s"])
                sample = [float(row[key]) for key in columns]
                if not np.isfinite([t, *sample]).all():
                    raise ValueError("time and p/v/a must be finite")
                if times and t <= times[-1]:
                    raise ValueError("t_run_s must strictly increase; analyze runs separately")
            except (TypeError, ValueError) as error:
                raise ValueError(f"CSV line {reader.line_num}: {error}") from error
            if identity != previous_id:
                starts.append(len(times))
            times.append(t)
            values.append(sample)
            previous_id = identity
    if not times:
        raise ValueError("trajectory CSV has no samples")
    segments = list(zip(starts, starts[1:] + [len(times)]))
    return Data(np.asarray(times), np.asarray(values), segments)


def plot_data(data, output):
    """Save exactly three figures without connecting separate trajectories."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    paths = []
    with tempfile.TemporaryDirectory(prefix=".trajectory-", dir=output) as temporary:
        for group_index, (_, labels, ylabel, filename) in enumerate(GROUPS):
            fig, ax = plt.subplots(figsize=(10, 4.5))
            try:
                for axis, (label, color) in enumerate(zip(labels, COLORS)):
                    for segment_index, (start, end) in enumerate(data.segments):
                        ax.plot(data.time[start:end],
                                data.values[start:end, group_index * 3 + axis],
                                color=color, linewidth=1.2, marker=".", markersize=2,
                                label=label if segment_index == 0 else None)
                for start, _ in data.segments[1:]:
                    ax.axvline(data.time[start], color="0.6", linestyle="--",
                               linewidth=0.8, alpha=0.65)
                if len(data.time) > 1:
                    ax.set_xlim(data.time[0], data.time[-1])
                else:
                    ax.set_xlim(data.time[0] - 0.05, data.time[0] + 0.05)
                ax.set_xlabel("Run time t_run_s (s)")
                ax.set_ylabel(ylabel)
                ax.set_title(f"Trajectory {ylabel.split(' (')[0].lower()} vs time"
                             f" | {len(data.segments)} segment(s)")
                ax.grid(True, alpha=0.25)
                ax.legend(loc="best", ncol=3)
                fig.tight_layout()
                fig.savefig(Path(temporary) / filename, dpi=150)
            finally:
                plt.close(fig)
        for _, _, _, filename in GROUPS:
            target = output / filename
            (Path(temporary) / filename).replace(target)
            paths.append(target)
    return paths


def main():
    parser = argparse.ArgumentParser(
        description="从 active_trajectory.csv 生成位置、速度、加速度时间曲线。")
    parser.add_argument("csv", type=Path, help="手动指定 active_trajectory.csv 路径")
    parser.add_argument("--output", type=Path,
                        help="图片目录，默认 CSV 所在目录/trajectory_analysis")
    args = parser.parse_args()
    try:
        data = load_data(args.csv)
        output = args.output or args.csv.parent / "trajectory_analysis"
        paths = plot_data(data, output)
    except (OSError, ValueError, csv.Error) as error:
        parser.exit(1, f"分析失败: {error}\n")
    print(f"采样点 {len(data.time)}，轨迹段 {len(data.segments)}，"
          f"t_run_s {data.time[0]:.6f}–{data.time[-1]:.6f} s")
    for path in paths:
        print(path.resolve())


if __name__ == "__main__":
    main()
