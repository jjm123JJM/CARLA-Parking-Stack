import unittest, json
import numpy as np
from apa.contracts import GridSpec
from apa.planning.analytic import decide
from apa.planning.motion import advance, goal, maneuver, footprint
from apa.planning.collision import sweep
from apa.mapping.history import accumulate
from apa.storage import ROOT, read


class ParkingTests(unittest.TestCase):
    def setUp(self):
        self.v = json.loads(read(ROOT / "config/vehicles/model3.json"))
        self.p = json.loads(read(ROOT / "config/parking.json"))
        self.g = GridSpec(100, 100, 0.2)
        self.a = np.ones((100, 100), np.uint8)
        self.s = dict(
            track_id=1,
            occupancy="free",
            center_m=[-2, -5.3],
            heading_deg=-90,
            corners_m=[[-3.4, -2.7], [-0.6, -2.7], [-0.6, -7.9], [-3.4, -7.9]],
        )

    def test_reverse(self):
        x = [1, 2, 0.8]
        np.testing.assert_allclose(
            advance(advance(x, 2, 0.3, self.v), -2, 0.3, self.v), x
        )

    def test_pose(self):
        for sign in [1, -1]:
            target = goal(
                dict(self.s, heading_deg=sign * 90, center_m=[-2, sign * 5.3]), self.v
            )
            path, _ = maneuver(target, 3, self.v, 0.08)
            np.testing.assert_allclose(path[-1], target, atol=1e-9)
            np.testing.assert_allclose(
                footprint(path[-1], self.v).mean(0), [-2, sign * 5.3]
            )

    def run_decision(self):
        return decide([self.s], self.a, self.g, self.v, self.p)

    def test_side_collision(self):
        self.assertEqual(self.run_decision()["target_id"], 1)
        # 车身外摆位置的障碍，后轴轨迹不穿过该格。
        path, _ = maneuver(goal(self.s, self.v), 3, self.v, 0.08)
        xy = footprint(path[len(path) // 2], self.v)[0] * 0.95
        self.assertGreater(np.linalg.norm(path[:, :2] - xy, axis=1).min(), 1)
        u, v = self.g.pixels(xy)
        self.a[v, u] = 2
        self.p["radii_m"] = [3]
        self.assertIsNone(self.run_decision()["candidate_id"])
        self.assertEqual(self.run_decision()["checks"][0]["rejected"]["collision"], 1)

    def test_unknown(self):
        self.a[:] = 0
        self.assertIsNone(self.run_decision()["target_id"])
        self.assertEqual(self.run_decision()["candidate_id"], 1)
        self.s["occupancy"] = "occupied"
        self.assertIsNone(self.run_decision()["candidate_id"])

    def test_boundary(self):
        path, _ = maneuver(goal(self.s, self.v), 3, self.v, 0.08)
        self.assertIsNone(sweep(path, GridSpec(50, 50, 0.2), self.v, self.p, 3))

    def test_size(self):
        self.s["corners_m"] = [[-3, -3], [-1, -3], [-1, -7], [-3, -7]]
        self.assertEqual(self.run_decision()["checks"][0]["status"], "too_small")

    def test_history(self):
        rows = [
            dict(
                frame=i,
                time_s=i * 0.05,
                slots=[dict(track_id=k, center_m=[k - i * 0.2, 0]) for k in range(3)],
            )
            for i in (0, 1, 3)
        ]
        a = np.zeros((3, 10, 10), np.uint8)
        a[0, 2, 5] = 2
        a[1, 3, 5] = 1
        history = list(accumulate(rows, a, 0.2))
        self.assertEqual(history[1][3, 5], 2)
        self.assertFalse(history[2].any())
