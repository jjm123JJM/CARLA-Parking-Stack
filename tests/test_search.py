import unittest, json
import numpy as np
from apa.diagnostics.compare import cases, compare, fit
from apa.planning.hybrid import search, rollout, wrap
from apa.perception.refine import refine
from apa.storage import ROOT, read
from apa.contracts import GridSpec


class SearchTests(unittest.TestCase):
    def setUp(self):
        self.g = GridSpec(100, 100, 0.2)
        self.v = json.loads(read(ROOT / "config/vehicles/model3.json"))
        self.p = json.loads(read(ROOT / "config/parking.json"))
        self.cfg = json.loads(read(ROOT / "config/search.json"))
        self.start = np.array([self.v["rear_axle_x_m"], 0.0, 0.0])

    def test_cases(self):
        for name, goal, cells in cases(self.g):
            with self.subTest(name=name):
                r = compare(goal, cells, self.g, self.v, self.p, self.cfg)
                self.assertEqual(r["hybrid"]["ok"], name != "blocked_goal")
                self.assertEqual(r["analytic"]["ok"], name == "perpendicular")
                if name == "parallel":
                    self.assertGreaterEqual(r["hybrid"]["changes"], 2)

    def test_unknown(self):
        cmd, n = search(
            self.start,
            np.array([1.0, 5.0, -1.57]),
            np.zeros((100, 100), np.uint8),
            self.g,
            self.v,
            self.p,
            self.cfg,
        )
        self.assertIsNone(cmd)
        self.assertEqual(n, 0)

    def test_nonzero_start(self):
        a = np.array([-0.7, 0.1, 0.6])
        b = np.array([2.0, 2.0, -1.0])
        commands, _ = search(
            a, b, np.ones((100, 100), np.uint8), self.g, self.v, self.p, self.cfg
        )
        end = rollout(a, commands, self.v, 0.08)[-1]
        np.testing.assert_allclose(end[:2], b[:2], atol=1e-6)
        self.assertLess(abs(wrap(end[2] - b[2])), 1e-6)

    def test_reset_and_margin(self):
        frames = [
            dict(
                frame=i,
                time_s=0.05 * i,
                slots=[
                    dict(
                        track_id=j,
                        score=0.9,
                        occupancy="free",
                        corners_m=[[j, 3], [j + 3, 3], [j + 3, 8.08], [j, 8.08]],
                    )
                    for j in [0, 3, 6]
                ],
            )
            for i in [1, 2, 4]
        ]
        rows = list(refine(frames, self.cfg))
        self.assertEqual([r["slots"][0]["observations"] for r in rows], [1, 2, 1])
        a = fit(rows[-1]["slots"][0], self.v, self.p)
        self.assertTrue(a["fit"])
        self.assertFalse(a["robust"])
