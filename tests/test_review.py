import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
from apa.storage import experiment
from apa.contracts import GridSpec
from apa.evaluation.town05 import measure
from apa.configuration import settings


class ReviewTests(unittest.TestCase):
    def test_manifest(self):
        with TemporaryDirectory() as tmp:
            target = Path(tmp) / "latest"
            with experiment(target) as d:
                (d / "old.png").touch()
            (target / "personal.txt").touch()
            with experiment(target) as d:
                (d / "new.png").touch()
            self.assertFalse((target / "old.png").exists())
            self.assertTrue((target / "personal.txt").exists())

    def test_black_or_shifted(self):
        grid = GridSpec(200, 200, 0.1)
        xy = np.array([[50, 50], [80, 50], [80, 100], [50, 100]])
        bgr = np.zeros((200, 200, 3), np.uint8)

        def result():
            return measure(
                bgr, np.ones(bgr.shape[:2], bool), xy, grid, settings()["evaluation"]
            )

        self.assertIsNone(result()["p95_to_white_pixel_m"])
        self.assertFalse(result()["passed"])
        import cv2

        cv2.polylines(bgr, [xy.astype(np.int32)], True, (255, 255, 255), 2)
        self.assertTrue(result()["passed"])
        xy[:] += 10
        self.assertFalse(result()["passed"])
        xy[:] -= 100
        self.assertFalse(result()["passed"])

    def test_grid(self):
        for w, h, r in [(500, 500, 0.04), (200, 200, 0.1), (420, 240, 0.05)]:
            g = GridSpec(w, h, r)
            pts = np.array([[1.37, -3], [0, 0], [-2.1, 5.4]])
            uv = g.pixels(pts)
            self.assertTrue(g.contains(uv).all())
            self.assertLessEqual(abs(g.metres(uv) - pts).max(), r / 2 + 1e-10)
