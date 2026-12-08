#!/usr/bin/env python3
"""Read odometry CSV and produce five offline figures. No planner imports."""

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path
import tempfile
import warnings

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np


OUTPUTS = ("01_trajectory.gif", "02_position.png", "03_velocity.png",
           "04_orientation.png", "05_updates.png")
COLORS = ("#d14343", "#30834a", "#3265bb")


@dataclass
class Data:
    time: np.ndarray
    position: np.ndarray
    velocity: np.ndarray
    quaternion: np.ndarray
    pose_valid: np.ndarray
    velocity_valid: np.ndarray
    source: list
    status: list
    interval: np.ndarray
    break_before: np.ndarray
    gap_seconds: float


def load_data(path, gap_seconds):
    """Validate the recorded flags and retain input order and camera time."""
    if not np.isfinite(gap_seconds) or gap_seconds <= 0:
        raise ValueError("gap seconds must be positive and finite")
    with Path(path).open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        required = {"timestamp_sec", "session", "map_token", "revision", "status",
                    "pose_valid", "velocity_valid", "x_m", "y_m", "z_m",
                    "qx", "qy", "qz", "qw", "vx_mps", "vy_mps", "vz_mps"}
        missing = required - set(reader.fieldnames or [])
        if missing:
            raise ValueError("missing CSV columns: " + ", ".join(sorted(missing)))
        rows = list(reader)
    if rows and any(rows[-1].get(key) is None for key in required):
        warnings.warn(f"Skipping incomplete final CSV row {len(rows)+1}", stacklevel=2)
        rows.pop()
    if not rows:
        raise ValueError("odometry CSV has no samples")

    times, positions, velocities, quaternions = [], [], [], []
    pose_flags, velocity_flags, sources, statuses = [], [], [], []
    for line, row in enumerate(rows, start=2):
        try:
            if any(row.get(key) is None for key in required):
                raise ValueError("incomplete CSV row")
            if row["pose_valid"] not in ("0", "1") or row["velocity_valid"] not in ("0", "1"):
                raise ValueError("validity flags must be 0 or 1")
            pose_valid = row["pose_valid"] == "1"
            velocity_valid = row["velocity_valid"] == "1"
            t = float(row["timestamp_sec"])
            if not np.isfinite(t):
                raise ValueError("timestamp must be finite")
            if times and t < times[-1]:
                raise ValueError("camera clock goes backwards; split clock epochs into separate files")
            position = np.full(3, np.nan)
            quaternion = np.full(4, np.nan)
            velocity = np.full(3, np.nan)
            if pose_valid:
                position = np.array([float(row[k]) for k in ("x_m", "y_m", "z_m")])
                quaternion = np.array([float(row[k]) for k in ("qx", "qy", "qz", "qw")])
                norm = np.linalg.norm(quaternion)
                if not np.all(np.isfinite(position)):
                    raise ValueError("valid pose has nonfinite position")
                if not np.isfinite(norm) or norm < 1e-12:
                    raise ValueError("valid pose has invalid quaternion")
                quaternion /= norm
            if velocity_valid:
                velocity = np.array([float(row[k]) for k in ("vx_mps", "vy_mps", "vz_mps")])
                if not pose_valid or not np.all(np.isfinite(velocity)):
                    raise ValueError("valid velocity requires finite velocity and a valid pose")
            source = tuple(int(row[k]) for k in ("session", "map_token", "revision"))
        except (ValueError, TypeError, KeyError) as error:
            raise ValueError(f"CSV line {line}: {error}") from error
        times.append(t)
        positions.append(position)
        velocities.append(velocity)
        quaternions.append(quaternion)
        pose_flags.append(pose_valid)
        velocity_flags.append(velocity_valid)
        sources.append(source)
        statuses.append(row["status"])

    time = np.asarray(times) - times[0]
    interval = np.r_[np.nan, np.diff(time)]
    pose_flags = np.asarray(pose_flags, dtype=bool)
    breaks = np.ones(len(time), dtype=bool)
    for i in range(1, len(time)):
        breaks[i] = (sources[i] != sources[i-1] or not pose_flags[i-1] or
                     interval[i] <= 0 or interval[i] > gap_seconds)
    return Data(time, np.asarray(positions), np.asarray(velocities), np.asarray(quaternions),
                pose_flags, np.asarray(velocity_flags), sources, statuses, interval, breaks,
                gap_seconds)


def segmented(data, values, valid):
    """Insert NaNs so plotted lines cannot bridge invalid samples or gaps."""
    time, result = [], []
    empty = np.full(np.shape(values)[1:], np.nan)
    for i, t in enumerate(data.time):
        if data.break_before[i]:
            time.append(np.nan)
            result.append(empty)
        time.append(t)
        result.append(values[i] if valid[i] else empty)
    return np.asarray(time), np.asarray(result)


def rotation_matrix(q):
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def orientation_angles(data):
    angles = np.full((len(data.time), 3), np.nan)
    relative = np.full(len(data.time), np.nan)
    baseline = None
    for i, q in enumerate(data.quaternion):
        if i and data.source[i] != data.source[i-1]:
            baseline = None
        if not data.pose_valid[i]:
            continue
        r = rotation_matrix(q)
        angles[i] = [np.arctan2(r[2, 1], r[2, 2]),
                     np.arcsin(np.clip(-r[2, 0], -1, 1)),
                     np.arctan2(r[1, 0], r[0, 0])]
        if i and not data.break_before[i] and data.pose_valid[i-1]:
            # Choose the equivalent 2*pi branch nearest the previous valid sample.
            angles[i] += 2*np.pi*np.round((angles[i-1] - angles[i]) / (2*np.pi))
        if baseline is None:
            baseline = q
        cosine = np.clip(abs(np.dot(baseline, q)), 0, 1)
        relative[i] = np.degrees(2*np.arccos(cosine))
    return np.degrees(angles), relative


def format_axes(axes, title, ylabel, data):
    axes.set_title(title)
    axes.set_xlabel("Time since first sample (s)")
    axes.set_ylabel(ylabel)
    axes.set_xlim(0, max(float(data.time[-1]), .1))
    axes.grid(alpha=.25)


def save_series(data, values, valid, labels, title, ylabel, path):
    figure, axes = plt.subplots(figsize=(9, 4.5))
    time, lines = segmented(data, values, valid)
    for i, label in enumerate(labels):
        axes.plot(time, lines[:, i], color=COLORS[i], label=label, linewidth=1.2,
                  marker=".", markersize=2)
    format_axes(axes, title, ylabel, data)
    axes.legend(loc="best")
    figure.tight_layout()
    figure.savefig(path, dpi=140)
    plt.close(figure)


def save_updates(data, path):
    figure, (interval, flags) = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)
    interval.plot(data.time, data.interval*1000, color=COLORS[2], linewidth=1,
                  marker=".", markersize=3)
    format_axes(interval, "Sample intervals and validity", "Interval (ms)", data)
    time, values = segmented(data, np.column_stack((data.pose_valid, data.velocity_valid)),
                             np.ones(len(data.time), dtype=bool))
    flags.step(time, values[:, 0], where="post", label="Pose valid",
               color=COLORS[1], linewidth=1.5, marker=".", markersize=3)
    flags.step(time, values[:, 1], where="post", label="Velocity valid",
               color=COLORS[2], linestyle="--", linewidth=1.2, marker=".", markersize=3)
    flags.set_ylim(-.12, 1.25)
    flags.set_yticks([0, 1], ["Invalid", "Valid"])
    format_axes(flags, "", "State", data)
    flags.legend(loc="upper right")
    # Label the first occurrence of each abnormal status, keeping the plot readable.
    shown = set()
    for i, status in enumerate(data.status):
        if status in ("ready", "awaiting_velocity") or status in shown:
            continue
        shown.add(status)
        if len(shown) <= 5:
            flags.annotate(status, (data.time[i], 0), xytext=(0, 14),
                           textcoords="offset points", fontsize=8, rotation=25)
    figure.tight_layout()
    figure.savefig(path, dpi=140)
    plt.close(figure)


def save_trajectory(data, path, fps, max_frames):
    figure = plt.figure(figsize=(8, 6))
    axes = figure.add_subplot(111, projection="3d")
    axes.set(xlabel="World X (m)", ylabel="World Y (m)", zlabel="World Z (m)",
             title="Trajectory and reference-frame axes")
    axes.view_init(elev=25, azim=-125)
    axes.set_box_aspect((1, 1, 1))
    valid_positions = data.position[data.pose_valid]
    if len(valid_positions):
        low, high = valid_positions.min(axis=0), valid_positions.max(axis=0)
    else:
        low, high = np.zeros(3), np.zeros(3)
    center = (low + high)/2
    span = max(float(np.max(high-low)), .2)
    radius = .7*span
    axes.set_xlim(center[0]-radius, center[0]+radius)
    axes.set_ylim(center[1]-radius, center[1]+radius)
    axes.set_zlim(center[2]-radius, center[2]+radius)
    _, trail = segmented(data, data.position, data.pose_valid)
    # Each row contributes one point and possibly one break marker.
    end_indices = np.cumsum(1 + data.break_before.astype(int))
    line, = axes.plot([], [], [], color="#444444", label="Path", linewidth=1.2)
    point, = axes.plot([], [], [], "o", color="black", markersize=4)
    triad = [axes.plot([], [], [], color=color, label=f"Reference {axis}", linewidth=2)[0]
             for color, axis in zip(COLORS, "XYZ")]
    label = figure.text(.05, .04, "", fontsize=10)
    axes.legend(loc="upper left", fontsize=8)
    duration = float(data.time[-1])
    count = min(max_frames, max(2, int(np.ceil(duration*fps)) + 1))
    timeline = np.linspace(0, duration, count)
    playback_fps = (count-1)/duration if duration > 0 else fps

    def update(frame):
        t = timeline[frame]
        i = int(np.searchsorted(data.time, t, side="right") - 1)
        points = trail[:end_indices[i]]
        line.set_data_3d(points[:, 0], points[:, 1], points[:, 2])
        fresh = t-data.time[i] <= data.gap_seconds
        if data.pose_valid[i] and fresh:
            p = data.position[i]
            point.set_data_3d([p[0]], [p[1]], [p[2]])
            rotation = rotation_matrix(data.quaternion[i])
            for axis, artist in enumerate(triad):
                end = p + .16*span*rotation[:, axis]
                artist.set_data_3d([p[0], end[0]], [p[1], end[1]], [p[2], end[2]])
        else:
            point.set_data_3d([], [], [])
            for artist in triad:
                artist.set_data_3d([], [], [])
        state = data.status[i] if fresh else "sample gap"
        label.set_text(f"t = {t:.2f} s    {state}    "
                       f"velocity valid = {int(data.velocity_valid[i] and fresh)}")
        return line, point, label, *triad

    figure.tight_layout(rect=(0, .07, 1, 1))
    animation = FuncAnimation(figure, update, frames=count, blit=False)
    animation.save(path, writer=PillowWriter(fps=playback_fps), dpi=90)
    plt.close(figure)


def make_figures(data, output, fps=10, max_frames=120):
    if not np.isfinite(fps) or fps <= 0 or max_frames < 2:
        raise ValueError("fps must be positive and max-frames must be at least 2")
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    # Replace only completed plots on rerun, leaving source data untouched.
    with tempfile.TemporaryDirectory(prefix=".odometry-plots-", dir=output.parent) as directory:
        temporary = Path(directory)
        save_series(data, data.position, data.pose_valid, "XYZ", "Position", "Position (m)",
                    temporary/OUTPUTS[1])
        speed = np.linalg.norm(data.velocity, axis=1)
        figure, axes = plt.subplots(figsize=(9, 4.5))
        time, values = segmented(data, np.column_stack((data.velocity, speed)), data.velocity_valid)
        for i, color in enumerate((*COLORS, "#444444")):
            axes.plot(time, values[:, i], color=color, label=("Vx", "Vy", "Vz", "Speed")[i],
                      linewidth=1.1, linestyle="--" if i == 3 else "-", marker=".", markersize=2)
        format_axes(axes, "Velocity", "Velocity (m/s)", data)
        axes.legend()
        figure.tight_layout()
        figure.savefig(temporary/OUTPUTS[2], dpi=140)
        plt.close(figure)
        angles, relative = orientation_angles(data)
        figure, (rpy, change) = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)
        time, values = segmented(data, angles, data.pose_valid)
        for i, label in enumerate(("Roll", "Pitch", "Yaw")):
            rpy.plot(time, values[:, i], color=COLORS[i], label=label, linewidth=1.1,
                     marker=".", markersize=2)
        format_axes(rpy, "Reference orientation (ZYX convention)", "Angle (deg)", data)
        rpy.legend()
        time, values = segmented(data, relative, data.pose_valid)
        change.plot(time, values, color="#444444", linewidth=1.1, marker=".", markersize=2)
        format_axes(change, "Rotation from first valid pose of each source", "Rotation (deg)", data)
        figure.tight_layout()
        figure.savefig(temporary/OUTPUTS[3], dpi=140)
        plt.close(figure)
        save_updates(data, temporary/OUTPUTS[4])
        save_trajectory(data, temporary/OUTPUTS[0], fps, max_frames)
        output.mkdir(exist_ok=True)
        for name in OUTPUTS:
            (temporary/name).replace(output/name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="run directory or odometry.csv")
    parser.add_argument("--output", type=Path, help="default: <CSV directory>/odometry_analysis")
    parser.add_argument("--gap-seconds", type=float, default=.5, help="break plots across larger gaps")
    parser.add_argument("--fps", type=float, default=10, help="desired GIF frames per second")
    parser.add_argument("--max-frames", type=int, default=120, help="cap GIF memory and rendering work")
    args = parser.parse_args()
    path = args.input/"odometry.csv" if args.input.is_dir() else args.input
    output = args.output or path.parent/"odometry_analysis"
    try:
        data = load_data(path, args.gap_seconds)
        make_figures(data, output, args.fps, args.max_frames)
    except (ValueError, OSError, csv.Error) as error:
        parser.exit(2, f"Analysis failed: {error}\n")
    print(f"Samples {len(data.time)}, valid pose {data.pose_valid.sum()}, "
          f"valid velocity {data.velocity_valid.sum()}")
    for name in OUTPUTS:
        print(output.resolve()/name)


if __name__ == "__main__":
    main()
