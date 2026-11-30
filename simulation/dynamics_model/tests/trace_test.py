"""Regression checks for the public file formats and executable."""

import csv
import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import run

BINARY = Path(sys.argv.pop(1)).resolve()


class TraceTest(unittest.TestCase):
    def setUp(self):
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.directory = Path(work.name)

    def write(self, name, header, rows):
        path = self.directory / name
        with path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(header)
            writer.writerows(rows)
        return path

    def test_initial_heading_is_independent_of_target_yaw(self):
        path = self.write(
            "heading.csv",
            (run.TIME, *run.TARGET, "yaw_rad"),
            [(0, 0, 0, 0, 0), (0.04, 0, 0, 0, 0)],
        )
        dest = self.directory / "east-launch"
        subprocess.run(
            [
                sys.executable,
                HERE / "run.py",
                "run",
                path,
                "--executable",
                BINARY,
                "--initial-yaw-rad",
                str(math.pi / 2),
                "--flat-pad",
                "--out",
                dest,
            ],
            check=True,
        )
        with (dest / "model.csv").open() as f:
            first = next(csv.DictReader(f))
        self.assertAlmostEqual(float(first["qw"]), math.sqrt(0.5))
        self.assertAlmostEqual(float(first["qz"]), math.sqrt(0.5))
        self.assertEqual(float(first["yaw_rad"]), 0)
        self.assertEqual(
            json.loads((dest / "run.json").read_text())["initial_yaw_rad"], math.pi / 2
        )

    def test_alignment(self):
        model = self.write(
            "model.csv",
            (run.TIME, *run.MODEL),
            [(1, 0, 0, 0), (2, 2, 0, 0), (3, 4, 0, 0)],
        )
        trace = self.write(
            "truth.csv",
            (run.TIME, *run.TRUTH, *run.TARGET, "phase"),
            [(t, 2 * t - 1, 0, 0, 0, 0, 0, "hover") for t in (0.5, 1, 1.5, 3, 4)],
        )
        run.compare(model, trace, self.directory)
        data = json.loads((self.directory / "comparison.json").read_text())
        self.assertEqual(data["overlap_s"], [1, 3])
        self.assertEqual(data["samples"], 3)
        self.assertEqual(data["model_minus_recording"]["rmse_3d_m"], 1)
        self.assertEqual(data["by_phase"]["hover"]["samples"], 3)
        self.assertIn("Gazebo", (self.directory / "trajectory.svg").read_text())

    def test_path(self):
        path = self.write(
            "path.csv",
            (run.TIME, *run.TARGET, "yaw_rad"),
            [(0.1, 0, 0, 0, 3), (0.3, 1, 0, 0, -3)],
        )
        _, ts, rows = run.table(path, run.TARGET, ("yaw_rad",))
        self.assertEqual(run.reference(ts, rows, 0, "linear")[:6], (0, 0, 0, 0, 0, 0))
        self.assertEqual(run.reference(ts, rows, 0.2, "hold")[0], 0)
        ref = run.reference(ts, rows, 0.2, "linear")
        self.assertAlmostEqual(ref[0], 0.5)
        self.assertAlmostEqual(ref[-1], math.pi)
        self.assertEqual(list(run.samples(ts, rows, "hold"))[-1][0], ts[-1])
        for bad in (0.1, float("nan"), float("inf")):
            invalid = self.write(
                "invalid.csv", (run.TIME, *run.TARGET), [(0.1, 0, 0, 0), (bad, 1, 0, 0)]
            )
            with self.assertRaises(ValueError):
                run.table(invalid, run.TARGET)

    def test_flat_pad_limits_descent_through_launch_height(self):
        path = self.write(
            "descent.csv", (run.TIME, *run.TARGET), [(0, 0, 0, 0), (1, 0, 0, 0.6)]
        )
        for flat in (False, True):
            dest = self.directory / ("pad" if flat else "free")
            subprocess.run(
                [
                    sys.executable,
                    HERE / "run.py",
                    "run",
                    path,
                    "--executable",
                    BINARY,
                    "--out",
                    dest,
                    *(["--flat-pad"] if flat else []),
                ],
                check=True,
            )
            with (dest / "model.csv").open() as f:
                peak_down = max(float(r["model_d_m"]) for r in csv.DictReader(f))
            if flat:
                self.assertLessEqual(peak_down, 1e-10)
            else:
                self.assertGreater(peak_down, 0.01)
            metadata = json.loads((dest / "run.json").read_text())
            self.assertEqual(
                metadata["ground_contact"],
                "frictionless_flat_pad" if flat else "free_flight",
            )

    def test_seeded_closed_loop(self):
        path = self.write(
            "flight.csv", (run.TIME, *run.TARGET), [(0, 0, 0, 0), (0.6, 0.12, 0, -0.12)]
        )
        files = []
        for i in range(2):
            dest = self.directory / str(i)
            subprocess.run(
                [
                    sys.executable,
                    HERE / "run.py",
                    "run",
                    path,
                    "--executable",
                    BINARY,
                    "--out",
                    dest,
                ],
                check=True,
            )
            files.append((dest / "model.csv").read_bytes())
        self.assertEqual(*files)
        with (dest / "model.csv").open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 31)
        self.assertLess(float(rows[-1]["model_d_m"]), -0.005)
        self.assertGreater(float(rows[-1]["model_n_m"]), 0.001)
        for row in rows:
            self.assertGreater(int(row["evaluations"]), 1)
            self.assertAlmostEqual(
                sum(float(row[k]) ** 2 for k in ("qw", "qx", "qy", "qz")), 1
            )


if __name__ == "__main__":
    unittest.main()
