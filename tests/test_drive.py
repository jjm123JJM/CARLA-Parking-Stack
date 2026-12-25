import unittest
from types import SimpleNamespace
import numpy as np
from apa.contracts import GridSpec
from apa.evaluation.drive import delayed_error, line_center, stats


class MotionTests(unittest.TestCase):
    def test_delay(self):
        old = dict(x=0, y=0, yaw_deg=90, error_m=0.02)
        current = dict(old, y=0.30)
        self.assertAlmostEqual(delayed_error([old, current], 1, 1, [2.0, 1.0]), 0.32)
        self.assertAlmostEqual(delayed_error([old, old], 1, 1, [2.0, 1.0]), 0.02)
        old["error_m"] = None
        self.assertIsNone(delayed_error([old, current], 1, 1, [2.0, 1.0]))

    def test_reference(self):
        grid = GridSpec(200, 200, 0.04)
        xx, yy = grid.mesh()
        view = SimpleNamespace(
            bgr=np.zeros((200, 200, 3), np.uint8), valid=np.ones((200, 200), bool)
        )
        view.bgr[abs(yy - 0.16) < 0.05] = 255

        def measure():
            return line_center(
                view,
                grid,
                dict(x=0, y=0, yaw_deg=0),
                np.array([[2.0, 0.0], [-2.0, 0.0]]),
                dict(search_radius_m=0.6),
                dict(white_min=215, saturation_max=65),
            )

        value, hit = measure()
        self.assertAlmostEqual(value, 0.16, delta=0.025)
        self.assertEqual(hit, 1.0)
        view.valid[:] = False
        self.assertEqual(measure(), (None, 0.0))

    def test_error_summary(self):
        self.assertIsNone(stats([None]))
        self.assertAlmostEqual(stats([None, 0.15, -0.15])["p95_abs_m"], 0.15)
