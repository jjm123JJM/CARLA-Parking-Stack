from pathlib import Path
from tempfile import TemporaryDirectory
from copy import deepcopy
import unittest
import numpy as np
import cv2
from apa.adapters.recorded import import_group
from apa.camera_models import OpenCVCamera, mount_matrix
from apa.configuration import settings, check_native, intrinsic
from apa.pipeline import load_frame, render, build
from apa.evaluation.surround import validate
from apa.storage import write_json


class SensorTests(unittest.TestCase):
    def test_roundtrip(self):
        points = np.array([[0.3, -0.1, 0.0], [-0.2, 0.1, 0.0], [1.0, 1.0, -1.0]])
        for kind, d in [
            ("pinhole", []),
            ("pinhole", [-0.1, 0.01, 0.001, 0.002, 0]),
            ("fisheye", [0.01, -0.003, 0, 0]),
        ]:
            m = OpenCVCamera(640, 480, intrinsic(640, 480, 100), kind, d)
            uv, z = m.project(points)
            np.testing.assert_array_equal(m.is_valid(uv, z), [True, True, False])
            np.testing.assert_allclose(m.unproject(uv[:, :2]), points[:, :2], atol=1e-7)

    def test_body_guard(self):
        r = settings()["rig"]
        r["sensors"]["front"]["mount"][:3] = [2.45, 0, 0.75]
        with self.assertRaises(ValueError):
            check_native(r)

    def test_pose(self):
        t = mount_matrix([2, 3, 4, 0, 90, 0])
        np.testing.assert_allclose(t @ [1, 0, 0, 1], [2, 4, 4, 1], atol=1e-8)

    def test_distortion_guard(self):
        r = settings()["rig"]
        r["calibration"]["front"]["distortion"] = [0.1, 0, 0, 0]
        with self.assertRaises(ValueError):
            check_native(r)

    def test_recorded_variable_count(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = settings()
            cfg["fusion"].update(
                ground="local", grid=dict(width=100, height=100, resolution_m=0.2)
            )
            rig = cfg["rig"]
            all_views = rig["sensors"]
            all_views["extra"] = deepcopy(all_views["front"])
            for count in (5, 3, 1):
                sensors = dict(list(all_views.items())[:count])
                rig.update(sensors=sensors, calibration={})
                images = {}
                for i, (n, s) in enumerate(sensors.items()):
                    w, h = 160 + i * 20, 120
                    s.update(width=w, height=h, fov_deg=130 + i)
                    rig["calibration"][n] = dict(
                        mount=s["mount"],
                        model="pinhole",
                        K=intrinsic(w, h, 130 + i),
                        distortion=[0.0, 0.0, 0.0, 0.0],
                    )
                    cv2.imwrite(
                        str(root / f"{n}.png"),
                        np.random.default_rng(i).integers(
                            0, 256, (h, w, 3), dtype=np.uint8
                        ),
                    )
                    images[n] = dict(path=n + ".png", time_s=1.0)
                if count == 3:
                    rig["calibration"]["front"].update(
                        model="fisheye", distortion=[0.0, 0.0, 0.0, 0.0]
                    )
                manifest = root / "group.json"
                write_json(manifest, dict(frame=5, session="sequence", images=images))
                run = root / "output"
                import_group(manifest, run, cfg)
                render(run, cfg=cfg)
                frame = load_frame(run, cfg)
                self.assertEqual(len(frame.cameras), count)
                self.assertEqual(len(list(run.glob("*_rgb.png"))), count)
                self.assertIsNone(frame.simulation)
                result = validate(run, fail=False)
                self.assertIsNone(result["calibration_comparison"])
                self.assertTrue(result["checks"]["offline_replay_identical"])
                self.assertEqual(result["passed"], count == 5)

    def test_vehicle_reference(self):
        from apa.geometry import rear_axle_xy, wheelbase_m

        v = settings()["rig"]
        self.assertAlmostEqual(wheelbase_m(v), 3.004645)
        x = np.array([[1.0, 2.0], [-1.386405, 0.0]])
        rear = rear_axle_xy(x, v)
        np.testing.assert_allclose(rear[1], [0, 0])
        np.testing.assert_allclose(rear_axle_xy(rear, v, to_actor=True), x)
