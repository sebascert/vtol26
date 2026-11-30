"""Regression tests for phase filtering and paired contact analysis."""

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_experiments import compare_models


def sample(time, phase, target, model, truth):
    row = {"elapsed_s": str(time), "phase": phase}
    for prefix, xyz in [("target", target), ("model", model), ("gazebo", truth)]:
        for axis, value in zip("ned", xyz):
            row[f"{prefix}_{axis}_m"] = str(value)
    return row


class FlightMetricsTest(unittest.TestCase):
    def test_ground_and_route_errors_are_scored_separately(self):
        origin = (0, 0, 0)
        takeoff = sample(0, "hover", origin, (3, 4, 0), origin)
        approach = sample(1, "touchdown", origin, origin, origin)
        confirmation = sample(2, "landing", (0, 0, 1), (0, 0, 1), origin)
        disarmed = dict(confirmation, phase="disarmed", elapsed_s="3")
        free = [takeoff, approach, confirmation, disarmed]
        pad = [dict(r, model_d_m="0") for r in free]
        metrics = compare_models(free, pad)
        self.assertEqual(metrics["route_tracking"]["samples"], 2)
        self.assertEqual(metrics["confirmed_ground"]["samples"], 1)
        self.assertAlmostEqual(
            metrics["route_tracking"]["free_gap_rms_m"], 5 / math.sqrt(2)
        )
        self.assertEqual(metrics["confirmed_ground"]["free_gap_rms_m"], 1)
        self.assertEqual(metrics["confirmed_ground"]["pad_gap_rms_m"], 0)
        self.assertAlmostEqual(
            metrics["whole_flight"]["free_gap_rms_m"], math.sqrt(27 / 4)
        )

    def test_rejects_unpaired_timestamps_targets_and_measurements(self):
        row = sample(0, "hover", (0, 0, -1), (0, 0, -1), (0, 0, -1))
        for key, value in [
            ("elapsed_s", "0.5"),
            ("phase", "disarmed"),
            ("target_n_m", "2"),
            ("gazebo_d_m", "2"),
        ]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                compare_models([row], [dict(row, **{key: value})])
        with self.assertRaises(ValueError):
            compare_models([row], [])


if __name__ == "__main__":
    unittest.main()
