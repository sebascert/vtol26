"""Check the numerical contract at the JSON / compiled model boundary."""

import json
import subprocess
import sys
import unittest
from hashlib import sha256
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import model_config

BINARY = Path(sys.argv.pop(1)).resolve()
VEHICLE = Path(sys.argv.pop(1))


class ProfileTest(unittest.TestCase):
    def setUp(self):
        self.raw = VEHICLE.read_bytes()
        self.vehicle = json.loads(self.raw)
        self.tuning = json.loads((HERE / "data/tuning.json").read_bytes())

    def test_embedded_profile_and_hover_balance(self):
        fields, points, effective = model_config.prepare(self.vehicle, self.tuning)
        profile = json.loads(subprocess.check_output([BINARY, "--profile"]))
        self.assertEqual(profile["vehicle_sha256"], sha256(self.raw).hexdigest())
        self.assertEqual(profile["metadata"], self.vehicle["metadata"])
        self.assertEqual(profile["tuning"], effective)
        thrust = [
            k * u
            for k, u in zip(fields["coeficiente_empuje"], fields["actuator_initial"])
        ]
        self.assertAlmostEqual(sum(thrust), fields["masa"] * fields["g"])
        for axis in (0, 1):
            self.assertAlmostEqual(
                sum(points[m][axis] * f for m, f in zip(model_config.MOTORS, thrust)), 0
            )

    def test_incompatible_profile(self):
        self.vehicle["interface"]["world_frame"] = "ENU"
        with self.assertRaisesRegex(ValueError, "FRD/NED"):
            model_config.prepare(self.vehicle, self.tuning)
        self.vehicle["interface"]["world_frame"] = "NED"
        self.vehicle["rigid_body"]["mass_kg"] *= 100
        with self.assertRaisesRegex(ValueError, "hover trim"):
            model_config.prepare(self.vehicle, self.tuning)

    def test_motor_order_and_solver_budget(self):
        self.vehicle["actuators"].reverse()
        with self.assertRaisesRegex(ValueError, "actuator count or order"):
            model_config.prepare(self.vehicle, self.tuning)
        self.vehicle["actuators"].reverse()
        self.tuning["pso"]["num_particles"] = 0
        with self.assertRaisesRegex(ValueError, "num_particles"):
            model_config.prepare(self.vehicle, self.tuning)


if __name__ == "__main__":
    unittest.main()
