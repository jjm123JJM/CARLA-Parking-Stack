"""近场证据、坐标与传感器开关。"""
import unittest
import numpy as np
from apa.mapping.live import Map
from apa.mapping.evidence import posterior, complete
from apa.localization import rot
from apa.perception.boundaries import alignment
from apa.perception.refine import fit
from apa.runtime.runner import inputs
from apa.scenarios.catalog import expand


class NearField(unittest.TestCase):
    def setUp(self):
        self.case = expand("nearfield")["stationary"]
        snap = inputs(self.case, "robust", rig="dense")
        self.cfg = snap["parameters"]["nearfield"]
        self.rig = snap["config"]["rig"]

    def test_optional(self):
        self.assertTrue(self.cfg["enabled"])
        self.assertFalse(
            inputs(self.case, "robust")["parameters"]["nearfield"]["enabled"]
        )

    def test_evidence_cap(self):
        support = np.array([[[0, 4, 100, 0]], [[0, 0, 0, 1]]])
        p = posterior(support, self.cfg)[0]
        self.assertEqual(p[0], 0.5)
        self.assertLess(p[1], 0.1)
        self.assertEqual(p[1], p[2])
        self.assertGreater(p[3], 0.5)
        with self.assertRaises(ValueError):
            posterior(support, dict(self.cfg, ground_probability=0.9))

    def test_body_prior(self):
        m = Map(np.zeros(3))
        m.base[200, 200] = 2
        complete(m, self.rig, self.cfg)
        cells = m.cells(10)
        self.assertEqual(cells[200, 200], 2)
        self.assertEqual(cells[200, 201], 1)
        self.assertEqual(m.source[200, 201], 3)
        self.assertEqual(cells[200, 222], 0)
        self.assertEqual(m.probability[200, 201], 0.5)

    def test_gap(self):
        m = Map(np.zeros(3))
        for row in [80, 100, 120, 140]:
            m.base[row, [100, 110]] = 1
            m.support[0, row, [100, 110]] = 4
        m.base[100, 105] = 2
        m.support[0, 120, 100] = 1
        m.base[140, 110] = 0
        complete(m, self.rig, self.cfg)
        self.assertEqual(m.source[80, 105], 4)
        self.assertEqual(m.source[100, 104], 0)
        self.assertEqual(m.source[100, 105], 2)
        self.assertEqual(m.source[120, 105], 0)
        self.assertEqual(m.source[140, 105], 0)

    def test_rotated_slot(self):
        for side in (-1, 1):
            for yaw in (-4, 4):
                a = np.radians(yaw)
                q = (
                    np.array([[-1.4, 3], [1.4, 3], [1.4, 8], [-1.4, 8]])
                    * [1, side]
                    @ rot(a)
                )
                self.assertAlmostEqual(alignment(q), a)
                row = dict(slots=[dict(track_id=1, score=1, occupancy="free")])
                s = fit(
                    row,
                    {1: [q]},
                    dict(noise_floor_m=0.02, stripe_width_m=0),
                    orient=True,
                )[0]
                np.testing.assert_allclose(s["corners_m"], q, atol=1e-9)
