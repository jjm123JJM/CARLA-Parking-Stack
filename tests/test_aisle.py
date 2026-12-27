"""独立通道实验的评测与约束回归。"""
import os
import unittest
from pathlib import Path
import numpy as np
from apa.contracts import GridSpec
from apa.scenarios.catalog import expand
from apa.runtime.runner import inputs
from apa.planning.target import select, restricted
from apa.planning.aisle import candidates
from apa.evaluation.aisle import measures
from apa.evaluation.benchmark import load


class Aisle(unittest.TestCase):
    def setUp(self):
        self.cases = expand("aisle")
        self.cfg = inputs(self.cases["adjust"], "robust")
        self.v = self.cfg["config"]["rig"]
        self.p = self.cfg["parameters"]
        self.slot = dict(
            corners_m=[[-3.15, 2.9], [-0.25, 2.9], [-0.25, 7.9], [-3.15, 7.9]],
            width_m=2.9,
            center_m=[-1.7, 5.4],
            track_id=11,
        )
        self.grid = GridSpec(400, 400, 0.05)

    def test_risk_constraints(self):
        from apa.planning.online import risk_space, choose
        from apa.runtime.selection import options

        cells = np.array([[0, 1, 1, 2]], dtype=np.uint8)
        risk = np.array([[0.0, 0.85, 0.86, 0.0]])
        np.testing.assert_array_equal(risk_space(cells, risk, 0.85), [[0, 1, 0, 2]])
        self.assertEqual(cells[0, 2], 1)
        with self.assertRaises(ValueError):
            risk_space(cells, risk * np.nan, 0.85)
        slot = dict(
            self.slot,
            occupancy="free",
            depth_m=5.0,
            heading_deg=90.0,
            scatter_xy_m=[0.0, 0.0],
        )
        cells = np.ones((400, 400), np.uint8)
        parking = dict(options(self.p, cells * 0.45), aisle=self.p["aisle"])
        choice, reasons = choose(
            [slot],
            cells,
            self.grid,
            self.v,
            parking,
            self.p["search"],
            self.p["tracking"],
        )
        self.assertIsNone(choice)
        self.assertEqual(reasons[11], "risk")

    def test_candidate_risk_ranking(self):
        from unittest.mock import patch
        from apa.runtime.selection import options
        from apa.planning.online import choose

        slot = dict(
            self.slot,
            occupancy="free",
            depth_m=5.0,
            heading_deg=90.0,
            scatter_xy_m=[0.0, 0.0],
        )
        cells = np.ones((400, 400), np.uint8)
        risk = np.zeros_like(cells, dtype=float)
        risk[0] = 0.35
        parking = dict(options(self.p, risk), aisle=self.p["aisle"])
        masks = [np.indices(cells.shape)[0] == i for i in range(2)]
        paths = [
            ([dict(s=[0, 10 + i * 0.1], search=dict(attempt=i + 1))], masks[i])
            for i in range(2)
        ]
        with patch("apa.planning.online.candidates", return_value=paths):
            for weight, index in ((0, 0), (1.5, 1)):
                choice, _ = choose(
                    [slot],
                    cells,
                    self.grid,
                    self.v,
                    dict(parking, map_weight=weight),
                    self.p["search"],
                    self.p["tracking"],
                )
                self.assertIs(choice[-1], masks[index])

    def test_targets(self):
        req = self.cases["adjust"]["request"]
        self.assertEqual(select([self.slot], req), [self.slot])
        self.assertFalse(select([self.slot, self.slot], req))
        self.assertFalse(select([self.slot], dict(mode="track", track=2)))
        self.assertFalse(select([self.slot], self.cases["occupied"]["request"]))
        self.assertTrue(self.cases["occupied"]["reject_occupied"])
        self.assertEqual(select([self.slot], dict(mode="track", track=11)), [self.slot])

    def test_user_lock(self):
        from unittest.mock import Mock
        from apa.runtime.mission import Mission

        m = Mission.__new__(Mission)
        m.params = self.p
        m.vehicle = self.v
        m.map = Mock()
        m.t = 1
        m.planner = Mock(return_value=(None, {11: "constrained", 17: "ok"}))
        m.record = Mock()
        m.locked = False
        m.request = dict(mode="user")
        m.slots = [
            dict(self.slot, occupancy="free"),
            dict(self.slot, track_id=17, occupancy="free"),
        ]
        m.plan_id = 0
        m.driver = Mock()
        m.driver.choose.return_value = 17
        m.plan()
        m.plan()
        m.driver.choose.assert_called_once_with(m, {"11": "constrained", "17": "ok"})
        self.assertEqual([s["track_id"] for s in m.slots], [17])

    def test_semantic(self):
        m = np.ones((400, 400), np.uint8)
        m[200, 160] = 2
        m[240, 304] = 0
        a = restricted(m, self.grid, self.slot, self.p["aisle"])
        self.assertEqual(a[240, 304], 0)
        self.assertEqual(a[240, 305], 1)
        self.assertEqual(a[100, 305], 2)
        self.assertEqual(a[150, 157], 2)
        self.assertEqual(m[100, 305], 1)

    def test_replanned_gears(self):
        from apa.evaluation.aisle import valid_sequence

        def valid(names):
            return valid_sequence([dict(name=k) for k in names.split()])

        self.assertTrue(valid("REVERSE"))
        self.assertTrue(valid("FORWARD STOP REPLAN FORWARD REVERSE"))
        self.assertFalse(valid("FORWARD FORWARD REVERSE"))
        self.assertFalse(valid("FORWARD STOP REPLAN"))

    def test_geometry(self):
        q = [[-1, -1], [-1, 1], [1, 1], [1, -1]]
        res = measures(
            np.zeros((2, 3)),
            self.v,
            [dict(id="other", corners=q)],
            dict(test=q),
            "goal",
        )
        self.assertAlmostEqual(res["max_other_m2"], 4.0)
        self.assertEqual(res["min_gap_m"], 0.0)

    def test_plan(self):
        m = restricted(
            np.ones((400, 400), np.uint8), self.grid, self.slot, self.p["aisle"]
        )
        start = np.array([self.v["rear_axle_x_m"], 0, 0])
        end = np.array([-1.7, 6.81, -np.pi / 2])
        plan, mask = next(
            candidates(
                start,
                end,
                m,
                self.grid,
                self.v,
                self.p["tracking"],
                self.p["aisle"],
                self.p["parking"],
                self.p["search"],
            )
        )
        self.assertEqual(
            [r["direction"] for r in plan], list(np.sign(plan[0]["search"]["signed_m"]))
        )
        self.assertTrue((m[mask] == 1).all())
        for a, b in zip(plan, plan[1:]):
            np.testing.assert_allclose(a["pose"][-1], b["pose"][0])
            self.assertEqual(a["speed"][-1], 0.0)
        self.assertLess(np.linalg.norm(plan[-1]["pose"][-1] - end), 0.005)

    def test_direct_motion(self):
        # 相同地图下允许只倒车或只前进，无需补上虚假的换挡段。
        cells = np.ones((400, 400), np.uint8)
        for direction in (-1, 1):
            end = np.array([4.0 * direction, 0.0, 0.0])
            plan, mask = next(
                candidates(
                    np.zeros(3),
                    end,
                    cells,
                    self.grid,
                    self.v,
                    self.p["tracking"],
                    self.p["aisle"],
                    self.p["parking"],
                    self.p["search"],
                )
            )
            self.assertEqual([a["direction"] for a in plan], [direction])
            np.testing.assert_allclose(plan[0]["pose"][-1], end, atol=0.005)

    def test_opposite_row(self):
        cells = np.ones((400, 400), np.uint8)
        opposite = dict(
            center_m=[0, -4], corners_m=[[0, -1.8], [3, -1.8], [3, -7], [0, -7]]
        )
        clipped = restricted(cells, self.grid, self.slot, self.p["aisle"], [opposite])
        self.assertEqual(clipped[200, 160], 2)
        self.assertEqual(clipped[200, 170], 1)

    @unittest.skipUnless(os.environ.get("APA_REQUIRE_REPLAY") == "1", "按需核查闭环记录")
    def test_audit(self):
        from apa.evaluation.benchmark import score_run

        runs = list(Path("results/trials").glob("tracking-*"))
        self.assertTrue(runs)
        for d in runs:
            r = score_run(d, load(d / "run.json"), load(d / "inputs.json"), 0.05)
            self.assertNotEqual(r["status"], "ERROR", r)
            if r["status"] == "PASS" and r["expect"] == "park":
                self.assertEqual(r["max_other_m2"], 0)
                self.assertGreaterEqual(r["min_gap_m"], 0.08)
                events = load(d / "summary.json")["events"]
                gears = [
                    x["name"] for x in events if x["name"] in {"FORWARD", "REVERSE"}
                ]
                self.assertEqual(
                    r["shifts"], sum(a != b for a, b in zip(gears, gears[1:]))
                )
