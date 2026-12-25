"""无需 CARLA 服务或私人数据即可验证算法替换和几何约定。"""
import unittest
from dataclasses import replace
import numpy as np
from apa.contracts import Camera, Calibration, GroundModel, Frame, BirdView, VIEWS
from apa.pipeline import process
from apa.geometry import project
from apa.perception.ipm import blocked_by_box


class PipelineTests(unittest.TestCase):
    def setUp(self):
        cam = Camera(
            np.zeros((12, 16, 3), np.uint8), 7, 0.35, Calibration(np.eye(3), np.eye(4))
        )
        self.box = {"matrix": np.eye(4), "extent": [2, 1, 1]}
        self.frame = Frame(
            7, dict.fromkeys(VIEWS, cam), self.box, GroundModel("local", 0)
        )

    @staticmethod
    def alternative(frame):
        return BirdView(
            frame.frame, np.full((8, 8, 3), 42, np.uint8), np.ones((8, 8), bool), 0.1
        )

    def test_substitute_fusion(self):
        view = process(self.frame, self.alternative)
        self.assertTrue((view.bgr == 42).all())
        self.assertEqual(view.resolution_m, 0.1)

    def test_missing_view(self):
        self.frame.cameras.pop("rear")
        with self.assertRaises(ValueError):
            process(self.frame, self.alternative)

    def test_frame_mismatch(self):
        with self.assertRaises(ValueError):
            process(replace(self.frame, frame=8), self.alternative)

    def test_invalid_mask(self):
        with self.assertRaises(ValueError):
            process(
                self.frame,
                lambda x: replace(self.alternative(x), valid=np.ones((2, 2), bool)),
            )

    def test_projection(self):
        uv, depth = project(
            np.array([[5], [1], [0], [1]]),
            np.eye(4),
            np.array([[640, 0, 640], [0, 640, 360], [0, 0, 1]]),
        )
        np.testing.assert_allclose(uv[:, 0], [768, 360])
        self.assertEqual(depth[0], 5)

    def test_body_occlusion(self):
        targets = np.array([[-3, 4, -3], [0, 0, 0], [0, 0, 3], [1, 1, 1]])
        np.testing.assert_array_equal(
            blocked_by_box(np.array([3, 0, 1.5]), targets, self.box),
            [True, False, False],
        )
