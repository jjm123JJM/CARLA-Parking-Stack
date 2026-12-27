"""近场证据、坐标与传感器开关。"""
import unittest
import numpy as np
from apa.mapping.evidence import posterior
from apa.localization import rot
from apa.perception.boundaries import alignment
from apa.perception.refine import fit
from apa.runtime.runner import inputs
from apa.scenarios.catalog import expand


class NearField(unittest.TestCase):
    def setUp(self):
        self.case = expand("nearfield")["stationary"]
        snap = inputs(self.case, "robust")
        self.cfg = snap["parameters"]["fusion"]
        self.rig = snap["config"]["rig"]

    def test_evidence_cap(self):
        support = np.array([[[0, 4, 100, 0]], [[0, 0, 0, 1]]])
        p = posterior(support, self.cfg)[0]
        self.assertEqual(p[0], 0.5)
        self.assertLess(p[1], 0.1)
        self.assertEqual(p[1], p[2])
        self.assertGreater(p[3], 0.5)
        with self.assertRaises(ValueError):
            posterior(support, dict(self.cfg, ground_probability=0.9))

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
