import csv
import math
from pathlib import Path
import tempfile
import unittest
import warnings
from unittest.mock import patch

import numpy as np
from PIL import Image

from analyze import load_data, make_figures, orientation_angles, segmented, save_series, save_updates, plt


FIELDS = "timestamp_sec session map_token revision pose_valid velocity_valid status x_m y_m z_m qx qy qz qw vx_mps vy_mps vz_mps".split()


def sample(t, **changes):
    row = dict(zip(FIELDS, [t, 1, 1, 1, 1, 1, "ready", t, 0, 0,
                           0, 0, 0, 1, .1, 0, 0]))
    row.update(changes)
    return row


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)


class AnalysisTest(unittest.TestCase):
    def test_quaternion_sign_and_angle_wrap(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "odometry.csv"
            write_csv(path, [sample(0, qz=math.sin(math.radians(179)/2),
                                    qw=math.cos(math.radians(179)/2)),
                             sample(.1, qz=-math.sin(math.radians(181)/2),
                                    qw=-math.cos(math.radians(181)/2))])
            data = load_data(path, .5)
            angles, relative = orientation_angles(data)
            np.testing.assert_allclose(angles[:, 2], [179, 181], atol=1e-8)
            np.testing.assert_allclose(relative, [0, 2], atol=1e-6)

    def test_invalid_pose_gap_and_source_break_lines(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "odometry.csv"
            write_csv(path, [sample(0), sample(.1, pose_valid=0, velocity_valid=0, x_m="nan"),
                             sample(.2), sample(1), sample(1.1, revision=2)])
            data = load_data(path, .5)
            self.assertEqual(data.break_before.tolist(), [True, False, True, True, True])
            time, values = segmented(data, data.position, data.pose_valid)
            self.assertTrue(np.isnan(values).any())
            self.assertEqual(len(time), len(values))
            np.testing.assert_allclose(data.interval[1:], [.1, .1, .8, .1])

    def test_rejects_bad_valid_pose_and_backwards_clock(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "odometry.csv"
            write_csv(path, [sample(0), sample(.1, qw=0)])
            with self.assertRaisesRegex(ValueError, "quaternion"):
                load_data(path, .5)
            write_csv(path, [sample(1), sample(.5)])
            with self.assertRaisesRegex(ValueError, "backwards"):
                load_data(path, .5)

    def test_five_outputs_and_input_unchanged(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "odometry.csv"
            write_csv(path, [sample(0), sample(.1), sample(.2)])
            original = path.read_bytes()
            output = root / "figures"
            make_figures(load_data(path, .5), output, fps=5, max_frames=4)
            self.assertEqual(sorted(p.name for p in output.iterdir()), [
                "01_trajectory.gif", "02_position.png", "03_velocity.png",
                "04_orientation.png", "05_updates.png"])
            for p in output.iterdir():
                with Image.open(p) as image:
                    image.verify()
            self.assertEqual(path.read_bytes(), original)

    def test_warns_and_skips_only_truncated_final_row(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "odometry.csv"
            write_csv(path, [sample(0), sample(.1)])
            with path.open("a") as stream:
                stream.write("0.2,1,1,1,0,0,invalid_pose,0.2")
            with self.assertWarnsRegex(UserWarning, "incomplete final"):
                data = load_data(path, .5)
            self.assertEqual(len(data.time), 2)
            with path.open("a") as stream:
                stream.write("\n0.3,1,1,1,1,1,ready,0.3\n")
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                with self.assertRaisesRegex(ValueError, "CSV line"):
                    load_data(path, .5)

    def test_chart_keeps_invalid_tail_and_shows_isolated_observations(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "odometry.csv"
            write_csv(path, [sample(0, pose_valid=0, velocity_valid=0), sample(.1),
                             sample(10, pose_valid=0, velocity_valid=0)])
            data = load_data(path, .5)
            with patch("analyze.plt.close"):
                save_series(data, data.position, data.pose_valid, "XYZ", "Position", "m",
                            root / "position.png")
                axes = plt.gcf().axes[0]
                self.assertEqual(axes.get_xlim(), (0, 10))
                self.assertEqual(axes.lines[0].get_marker(), ".")
                save_updates(data, root / "updates.png")
                interval, flags = plt.gcf().axes
                self.assertEqual(interval.lines[0].get_marker(), ".")
                self.assertTrue(np.isnan(flags.lines[0].get_xdata()[-2]))
            plt.close("all")


if __name__ == "__main__":
    unittest.main()
