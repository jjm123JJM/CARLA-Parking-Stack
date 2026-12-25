"""合成数据验证完整评估流程，不依赖 CARLA 或本地实验数据。"""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch, Mock
from dataclasses import replace
import numpy as np
import cv2
from apa.contracts import BirdView, VIEWS
from apa.configuration import settings, intrinsic
from apa.pipeline import ALGORITHMS, load_frame, Stream, render, build
from apa.storage import write_json, experiment
from apa.evaluation.surround import validate


def candidate(spec):
    def predict(frame):
        img = frame.cameras["front"].bgr
        return BirdView(
            frame.frame, 255 - img, np.ones(img.shape[:2], bool), spec.resolution_m
        )

    return predict


class IntegrationTests(unittest.TestCase):
    def setUp(self):
        t = TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.root = Path(t.name)
        self.folder = self.root / "latest"
        self.folder.mkdir()
        self.cfg = settings()
        self.cfg["fusion"].update(
            ground="local",
            algorithm="test",
            grid=dict(width=200, height=200, resolution_m=0.1),
        )
        registry = patch.dict(ALGORITHMS, {"test": ("v1", candidate)})
        registry.start()
        self.addCleanup(registry.stop)
        # 数据刻意不含世界位姿、仿真包围盒和地面射线。
        c = dict(
            frame=1,
            width=200,
            height=200,
            simulation_time=0.05,
            K=intrinsic(200, 200, 90),
            mount_to_actor=np.eye(4).tolist(),
            lens_k=0,
            lens_kcube=0,
        )
        write_json(
            self.folder / "capture.json",
            dict(frame=1, snapshot_frame=1, cameras=dict.fromkeys(VIEWS, c)),
        )
        write_json(
            self.folder / "cleanup.json",
            {"settings_restored": True, "actors_absent": True},
        )
        write_json(self.folder / "scenario.json", {})
        for name in VIEWS:
            cv2.imwrite(
                str(self.folder / f"{name}_rgb.png"),
                np.full((200, 200, 3), np.arange(200)[:, None, None], np.uint8),
            )

    def test_candidate(self):
        render(self.folder, cfg=self.cfg)
        self.assertTrue(validate(self.folder)["passed"])
        with self.assertRaises(ValueError):
            validate(self.folder, expected="ipm")
        ALGORITHMS["test"] = ("v2", candidate)
        with self.assertRaises(ValueError):
            validate(self.folder)

    def test_replay_and_black(self):
        render(self.folder, cfg=self.cfg)
        summary = self.root / "validation_summary.json"
        summary.touch()
        for name in VIEWS:
            cv2.imwrite(
                str(self.folder / f"{name}_rgb.png"), np.zeros((200, 200, 3), np.uint8)
            )
        render(self.folder, cfg=self.cfg)
        self.assertFalse(summary.exists())
        report = validate(self.folder, fail=False)
        self.assertFalse(report["passed"])
        self.assertFalse(report["checks"]["front_signal"])

    def test_time_and_reset(self):
        frame = load_frame(self.folder, self.cfg)
        self.assertIsNone(frame.simulation)
        fusion = Mock(side_effect=build(self.cfg)[2])
        stream = Stream(fusion, self.cfg["sync"])

        def feed(n, t, session="A"):
            cams = {k: replace(v, frame=n, time_s=t) for k, v in frame.cameras.items()}
            stream(replace(frame, cameras=cams, frame=n, session=session))

        feed(1, 0.05)
        feed(2, 0.1)
        fusion.reset.assert_not_called()
        feed(4, 0.2)
        feed(5, 0.1)
        feed(6, 0.15, "B")
        feed(7, 0.9, "B")
        self.assertEqual(fusion.reset.call_count, 4)
        frame.cameras["front"] = replace(frame.cameras["front"], time_s=1.05)
        with self.assertRaises(ValueError):
            stream(frame)
        self.assertIsNone(stream.last)

    def test_interrupted_publish(self):
        original = Path.rename

        def fail(path, dest):
            if path.name == "work":
                raise OSError("test")
            return original(path, dest)

        with patch.object(Path, "rename", fail), self.assertRaises(OSError):
            with experiment(self.folder) as work:
                (work / "new").touch()
        self.assertTrue((self.folder / "capture.json").exists())
        self.assertFalse((self.folder / "new").exists())

    def test_config(self):
        self.assertAlmostEqual(intrinsic(1280, 720, 90)[0][0], 640)
        self.cfg["rig"]["unexpected"] = 1
        with self.assertRaises(ValueError):
            build(self.cfg)
