import json, unittest
import numpy as np
from apa.control import command
from apa.planning.profile import integrate, profile
from apa.storage import ROOT, read
from apa.planning.motion import maneuver
from apa.evaluation.closed_loop import actual_sweep
from apa.contracts import GridSpec


class ControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.v = json.loads(read(ROOT / "config/vehicles/model3.json"))
        cls.p = json.loads(read(ROOT / "config/tracking.json"))
        cls.goal = np.array([-2.0, -6.5, np.pi / 2])
        _, steps = maneuver(cls.goal, 3, cls.v, 0.08)
        cls.plan = profile(
            dict(
                goal=cls.goal,
                hybrid=dict(
                    controls=[
                        [s["signed_m"], np.radians(s["steer_deg"])] for s in steps
                    ]
                ),
            ),
            cls.v,
            cls.p,
        )

    def test_arc(self):
        np.testing.assert_allclose(
            integrate(np.zeros(3), -0.1, np.full(10, 0.25))[-1],
            [4 * np.sin(-0.25), 4 * (1 - np.cos(0.25)), -0.25],
            atol=1e-7,
        )

    def test_profile(self):
        np.testing.assert_allclose(self.plan[-1]["pose"][-1], self.goal, atol=0.005)
        self.assertEqual([a["direction"] for a in self.plan], [1, -1])
        for part in self.plan:
            self.assertLessEqual(abs(part["k"]).max(), 1 / 3 + 1e-8)
            self.assertEqual(part["speed"][0], 0.0)
            self.assertEqual(part["speed"][-1], 0.0)
            self.assertLessEqual(
                (part["speed"] ** 2 * abs(part["k"])).max(),
                self.p["lateral_accel"] + 1e-8,
            )

    def test_stop(self):
        for part in self.plan:
            c = command(part, part["pose"][-1], 0.1, self.p)
            self.assertEqual(c["throttle"], 0.0)
            self.assertGreater(c["brake"], 0.0)

    def test_actual(self):
        a = np.ones((100, 100), np.uint8)
        a[50, 50] = 2
        log = dict(rows=[dict(pose=[-1.0, 0.0, 0.0])], final=[-0.95, 0.0, 0.0])
        self.assertEqual(
            actual_sweep(log, a, GridSpec(100, 100, 0.2), self.v, self.p)["hits"], 1
        )
