import json, unittest
import numpy as np
from apa.control import command, TrackingState
from apa.planning.profile import integrate
from apa.storage import ROOT, read
from apa.planning.aisle import candidates
from apa.evaluation.closed_loop import actual_sweep
from apa.contracts import GridSpec


class ControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.v = json.loads(read(ROOT / "config/vehicles/model3.json"))
        cls.p = json.loads(read(ROOT / "config/tracking.json"))
        cls.goal = np.array([-2.0, -6.5, np.pi / 2])

        def cfg(name):
            return json.loads(read(ROOT / f"config/{name}.json"))

        cls.plan, _ = next(
            candidates(
                np.array([cls.v["rear_axle_x_m"], 0, 0]),
                cls.goal,
                np.ones((400, 400), np.uint8),
                GridSpec(400, 400, 0.05),
                cls.v,
                cls.p,
                cfg("aisle"),
                cfg("parking"),
                cfg("search"),
            )
        )

    def test_pose_jump(self):
        for part in self.plan:
            i = len(part["pose"]) // 2
            pose = part["pose"][i].copy()
            last = command(part, pose, 0.6, self.p).state
            pose[:2] += 0.12 * np.array([-np.sin(pose[2]), np.cos(pose[2])])
            c = command(part, pose, 0.6, self.p, last)
            self.assertLessEqual(abs(c.actuation["steer"] - last.steer), 0.0900001)
            self.assertAlmostEqual(c.state.steer, c.actuation["steer"])
            self.assertGreater(abs(c.diagnostics["requested_steer"] - last.steer), 0.09)

    def test_calibration(self):
        from apa.control import validate_tracking

        for key, value in (
            ("forward_k", [0, 1]),
            ("shift_s", 0.073),
            ("speed_gain", float("nan")),
            ("lateral_limit_m", 0.5),
        ):
            with self.assertRaises(ValueError):
                validate_tracking(dict(self.p, **{key: value}))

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

    def test_rate_and_acceleration_bounds(self):
        for part in self.plan:
            speed = part["speed"]
            ds = np.diff(part["s"])
            acc = np.diff(speed**2) / (2 * ds)
            self.assertLessEqual(acc.max(), self.p["accel"] + 1e-9)
            self.assertGreaterEqual(acc.min(), -self.p["decel"] - 1e-9)
            k = part["k"]
            table = self.p["forward_k" if part["direction"] > 0 else "reverse_k"]
            steer = np.sign(k) * np.interp(abs(k), table, self.p["steer_input"])
            rate = abs(np.diff(steer)) * (speed[1:] + speed[:-1]) / (2 * ds)
            self.assertLessEqual(rate.max(), self.p["steer_rate_s"] + 1e-9)

    def test_delay_and_progress(self):
        part = self.plan[-1]
        pose = part["pose"][-1].copy()
        pose[:2] += 0.02 * np.array([np.cos(pose[2]), np.sin(pose[2])])
        self.assertTrue(command(part, pose, 0.25, self.p).stop)
        self.assertFalse(
            command(part, pose, 0.25, dict(self.p, brake_preview_s=0)).stop
        )
        prev = TrackingState(steer=0.0, progress=part["s"][-1] - 0.06, speed=0.2)
        c = command(part, pose, 0.2, self.p, prev)
        self.assertAlmostEqual(
            c.diagnostics["remaining"], 0.05 - 0.03 * self.p["progress_gain"]
        )
        self.assertEqual(c.actuation["brake"] * c.actuation["throttle"], 0)

    def test_stop(self):
        for part in self.plan:
            c = command(part, part["pose"][-1], 0.1, self.p)
            self.assertEqual(c.actuation["throttle"], 0.0)
            self.assertGreater(c.actuation["brake"], 0.0)

    def test_actual(self):
        a = np.ones((100, 100), np.uint8)
        a[50, 50] = 2
        log = dict(rows=[dict(pose=[-1.0, 0.0, 0.0])], final=[-0.95, 0.0, 0.0])
        self.assertEqual(
            actual_sweep(log, a, GridSpec(100, 100, 0.2), self.v, self.p)["hits"], 1
        )
