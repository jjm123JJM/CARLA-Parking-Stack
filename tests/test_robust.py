import json
import unittest
from pathlib import Path
import numpy as np
from apa.contracts import GridSpec
from apa.perception.slots import Slot
from apa.perception.boundaries import measure, edge_observations
from apa.perception.refine import estimate
from apa.planning.online import risk_goal
from apa.planning.motion import goal


class RobustTest(unittest.TestCase):
    def setUp(self):
        self.g = GridSpec(500, 500, 0.04)
        x, y = self.g.mesh()
        paint = ((abs(abs(x) - 1.4) < 0.12) & (y >= 2.8) & (y < 8)) | (
            (abs(y - 8) < 0.1) & (abs(x) < 1.4)
        )
        self.img = np.where(paint, 225, 140).astype("uint8")
        self.valid = np.ones_like(paint)
        self.q = np.array([[-1.4, 2.82], [1.4, 2.82], [1.4, 8.02], [-1.4, 8.02]])
        self.s = dict(Slot(self.q, 1, 2).record(), scatter_xy_m=[0.02, 0.02])
        self.s["occupancy"] = "free"

        def load(name):
            return json.loads(
                Path("config/" + name + ".json").read_text(encoding="utf8")
            )

        self.cfg = load("robust")
        self.opt = load("search")
        self.v = load("vehicles/model3")

    def test_brightness(self):
        a = measure(self.img, self.valid, self.g, self.q, self.cfg)
        b = measure(self.img - 80, self.valid, self.g, self.q, self.cfg)
        np.testing.assert_allclose(a, b)
        np.testing.assert_allclose(a, [2.8, 8], atol=0.03)
        c = measure(self.img[:, ::-1], self.valid, self.g, self.q * [1, -1], self.cfg)
        np.testing.assert_allclose(a, c)

    def test_evidence(self):
        self.assertIsNone(measure(self.img * 0, self.valid, self.g, self.q, self.cfg))
        self.assertIsNone(measure(self.img, ~self.valid, self.g, self.q, self.cfg))

    def test_temporal(self):
        rows = [dict(slots=[self.s], time_s=i * 0.05) for i in range(10)]
        views = [(np.repeat(self.img[:, :, None], 3, axis=2), self.valid)] * 10

        def run():
            return estimate(
                [dict(r, frame=i) for i, r in enumerate(rows)],
                views,
                self.g,
                dict(search=self.opt, robust=self.cfg),
            )[0][0]

        self.assertEqual(run()["occupancy"], "free")
        rows[5]["slots"] = []
        self.assertEqual(run()["occupancy"], "unknown")
        rows[5]["slots"] = [self.s]
        rows[-1]["time_s"] = 3
        self.assertEqual(run()["occupancy"], "unknown")

    def test_asymmetric(self):
        end = goal(self.s, self.v)
        for front, back in [(0.06, 0.02), (0.02, 0.06)]:
            shifted, net = risk_goal(
                dict(self.s, edge_risk_m=[0.02, front, back]), self.v
            )
            self.assertAlmostEqual(shifted[1] - end[1], (front - back) / 2)
            self.assertAlmostEqual(net, 2.6 - self.v["body_extent"][0] - 0.04)
        _, net = risk_goal(dict(self.s, edge_risk_m=[0.31, 0.02, 0.02]), self.v)
        self.assertLess(net, 0.08)
        with self.assertRaises(ValueError):
            risk_goal(dict(self.s, edge_risk_m=[np.nan, 0.02, 0.02]), self.v)

    def test_oscillating_boundary(self):
        count = 24
        rows = [dict(slots=[self.s], time_s=i * 0.05) for i in range(count)]
        views = []
        for i in range(count):
            moved = self.img.copy()
            moved[:, 400:] = np.roll(self.img, (i % 3 - 1) * 2, axis=1)[:, 400:]
            views.append((np.repeat(moved[:, :, None], 3, axis=2), self.valid))
        result = estimate(
            [dict(r, frame=i) for i, r in enumerate(rows)],
            views,
            self.g,
            dict(search=self.opt, robust=self.cfg),
        )[0][0]
        self.assertGreater(result["edge_risk_m"][2], 0.07)
        self.assertAlmostEqual(result["edge_risk_m"][1], 0.02)

    def test_never_promote_occupied(self):
        s = dict(self.s, occupancy="occupied")
        self.assertEqual(edge_observations([s], [], [], self.g, self.opt, self.cfg), {})

    def test_reject_changed_threshold(self):
        from tempfile import TemporaryDirectory
        from apa.evaluation.paired import compare

        with TemporaryDirectory() as tmp:
            dirs = [Path(tmp) / name for name in ("baseline", "robust")]
            for i, d in enumerate(dirs):
                d.mkdir()
                (d / "x_01").mkdir()
                (d / "manifest.json").write_text(
                    json.dumps(
                        dict(
                            suite="x",
                            server="0",
                            client="0",
                            version=1,
                            step_s=0.05,
                            planned=1,
                            repeat=1,
                            variant=d.name,
                            runs=[dict(id="x_01", wall_s=1, error="error", clean=True)],
                        )
                    )
                )
                (d / "inputs.json").write_text(
                    json.dumps(
                        dict(schema=1, parameters=dict(robust=self.cfg) if i else {})
                    )
                )
                (d / "x_01/scenario.json").write_text(
                    json.dumps(
                        dict(
                            expect="park",
                            scene=dict(map="map"),
                            limits=dict(margin_m=0.08 + i * 0.01),
                        )
                    )
                )
            with self.assertRaisesRegex(ValueError, "场景不一致"):
                compare(*dirs)
