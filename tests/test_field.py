"""传感器采集、稀疏标注和误差注入离线回归。"""
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
from apa.contracts import Camera, Calibration, GridSpec
from apa.runtime.keyframes import Keyframes
from apa.runtime.runner import inputs
from apa.scenarios.catalog import expand
from apa.diagnostics.dataset import aisle_labels, load_example, annotations
from apa.evaluation.slots import ordered
from apa.evaluation.field import stage
from apa.evaluation.stress import corrupt, matches, terminal_sensitivity, map_replay
from apa.localization import rot
from apa.diagnostics.field import stress_stats, decision_stats, sweep_stats
from apa.diagnostics.preview import overlay


class FieldTests(unittest.TestCase):
    def test_sweep_stats(self):
        a = sweep_stats({"1": [5, 200, 0], "2": [2, 180, 1], "3": "margin", "4": "ok"})
        self.assertEqual(
            a,
            dict(sweep_rejected=2, unknown_only=1, with_obstacle=1, min_unknown_only=5),
        )

    def test_weak_overlay(self):
        image = overlay(np.array([[0, 1, 255]], np.uint8))
        self.assertEqual(image.shape, (1, 3, 4))
        self.assertEqual(image[0, :, 3].tolist(), [150, 255, 0])

    def test_decision_stats(self):
        sample = {
            k: dict(selected=v, accepted=int(v is not None), margin=0)
            for k, v in zip(("original", "edges", "risk", "rank"), (None, 0, 0, 2))
        }
        result = decision_stats([{}, dict(ablation=sample)])
        self.assertEqual(result["edges"]["solved"], 1)
        self.assertEqual(result["edges"]["changed"], 1)
        self.assertEqual(result["risk"]["changed"], 0)
        self.assertEqual(result["rank"]["changed"], 1)

    def test_offsets_single_factor(self):
        base = expand()["clear"]["scene"]["ego_spawn"]
        cases = expand("offsets")
        self.assertEqual(set(cases), {"left", "right", "yaw_minus", "yaw_plus"})
        for name, lateral, yaw in [
            ("left", -0.2, 0),
            ("right", 0.2, 0),
            ("yaw_minus", 0, -3),
            ("yaw_plus", 0, 3),
        ]:
            q = cases[name]["scene"]["ego_spawn"]
            d = np.array([q["x"] - base["x"], q["y"] - base["y"]]) @ rot(-np.pi / 2)
            np.testing.assert_allclose(d, [0, lateral], atol=1e-8)
            self.assertEqual(q["yaw_deg"] - base["yaw_deg"], yaw)

    def test_delayed_capture(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = NS(log=[], truth=[])
            writer = Keyframes(Path(tmp))
            imu = NS(
                compass=0, accelerometer=NS(x=0, y=0, z=0), gyroscope=NS(x=0, y=0, z=0)
            )
            img = NS(
                frame=30,
                cameras={
                    "rear": Camera(
                        np.zeros((4, 4, 3), np.uint8),
                        30,
                        1.5,
                        Calibration(np.eye(3), np.eye(4)),
                    )
                },
            )
            for i in [30, 31]:
                record.log.append(
                    dict(frame=i, pose=[i, 0, 0], phase="SEARCH", speed=0)
                )
                record.truth.append([0, i, 0])
                fix = NS(latitude=i, longitude=0, altitude=1, timestamp=i * 0.05)
                writer.add(
                    img if i == 31 else None, fix, imu, np.full((3, 3), i), record
                )
            with np.load(Path(tmp) / "samples/30.npz") as a:
                self.assertEqual(int(a["frame"]), 30)
                self.assertEqual(a["xyz"][0, 0], 30)
                self.assertEqual(a["truth"][1], 30)
                self.assertEqual(a["gnss"][0], 30)

    def test_label_orientation(self):
        labels = aisle_labels()["slots"]
        self.assertEqual(len(labels), 20)
        original = inputs(expand()["clear"], "robust")["reference"]
        for s in original["slots"]:
            alt = next(r for r in labels if r["id"] == s["id"])
            self.assertEqual(alt["state"], s["state"])
            a, b = [ordered(r["corners"], -1.5) for r in [s, alt]]
            self.assertLess(abs(a[0, 0] + 1.5), abs(a[3, 0] + 1.5))
            self.assertLess(
                np.linalg.norm(a - b, axis=1).max(), original["tolerance_m"]
            )

    def test_sparse_mask_and_channels(self):
        snap = inputs(expand()["clear"], "robust")
        grid = GridSpec(**snap["config"]["fusion"]["grid"])
        labels = annotations(
            aisle_labels()["slots"],
            np.array([-1.5, -31.0, np.pi / 2]),
            grid,
            {},
            snap["config"]["rig"],
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "frame.npz"
            (path.parent / "calibration.json").write_text("{}")
            np.savez(
                path,
                frame=3,
                time_s=2.0,
                truth=[4, 0, 0],
                gnss=[0] * 3,
                imu=[0] * 7,
                pose=[0] * 3,
                xyz=[[1, 1, 1]],
                **{
                    n: np.array([[[1, 2, 3]]], np.uint8)
                    for n in ("left", "right", "rear", "front")
                },
            )
            item = dict(
                frame=3, time_s=2.0, supervised=True, path=path.name, slots=labels
            )
            x, y = load_example(tmp, item, snap)
            self.assertEqual(y["lidar_proxy"].shape, (100, 100))
            self.assertNotIn("truth", x)
            self.assertNotIn("slots", x)
            self.assertEqual(x["front"].tolist(), [[[3, 2, 1]]])
            self.assertEqual(set(np.unique(y["weak_mask"])), {0, 1, 255})
            self.assertEqual(y["weak_mask"][250, 250], 255)
            self.assertTrue(all(r["static_state"] == "free" for r in y["slots"]))
            _, ignored = load_example(tmp, dict(item, supervised=False), snap)
            self.assertTrue((ignored["weak_mask"] == 255).all())
            with self.assertRaises(ValueError):
                load_example(tmp, dict(item, frame=4), snap)

    def test_corrupt(self):
        poses = np.array([[0.0, 0, np.pi / 2], [0, 1, np.pi / 2], [0, 2, np.pi / 2]])
        t = [0, 0.05, 0.1]
        np.testing.assert_allclose(corrupt(poses, t), poses)
        a = corrupt(poses, t, drift_m=0.2, drift_deg=1.0)
        self.assertAlmostEqual(a[-1, 0], -0.2)
        self.assertAlmostEqual(a[-1, 2] - poses[-1, 2], np.pi / 180)
        np.testing.assert_allclose(corrupt(poses, t, latency=0.05)[1:], poses[:-1])
        np.testing.assert_equal(
            corrupt(poses, t, sigma=0.01, seed=12),
            corrupt(poses, t, sigma=0.01, seed=12),
        )
        self.assertEqual(poses[2, 0], 0)
        with self.assertRaises(ValueError):
            corrupt(poses, [0, 0, 1])

    def test_unique_and_failure_stage(self):
        ref = aisle_labels()["slots"][0]
        det = dict(corners_m=ref["corners"])
        self.assertEqual(len(matches([ref], [det, det], np.zeros(3))), 1)
        row = dict(status="FAIL", outcome="NO_TARGET")
        self.assertEqual(stage(row, dict(margin=6)), "margin")
        self.assertEqual(stage(row, dict(margin=5, search=1)), "search")
        self.assertEqual(stage(row, {}), "no_free")
        self.assertEqual(stress_stats([])["camera"], [])

    def test_terminal_sensitivity(self):
        snap = inputs(expand()["clear"], "robust")
        rig = snap["config"]["rig"]
        ref = dict(corners=[[-2.6, -1.4], [2.6, -1.4], [2.6, 1.4], [-2.6, 1.4]])
        r = terminal_sensitivity(dict(truth=[[0, 0, 0]]), rig, ref, dict(margin_m=0.08))
        self.assertAlmostEqual(
            r["nominal_m"],
            2.6 - rig["body_extent"][0] - rig["body_center"][0],
            places=5,
        )
        self.assertLess(r["long_m_plus"], r["lat_m_plus"])

        failed = terminal_sensitivity(
            dict(truth=[[0, 0, 0]]), rig, ref, dict(margin_m=0.5)
        )
        self.assertEqual(failed["lat_m_plus"], 0.0)

    def test_map_replay(self):
        snap = inputs(expand()["clear"], "robust")
        with tempfile.TemporaryDirectory() as td:
            f = Path(td)
            (f / "samples").mkdir()
            for i in range(1, 4):
                np.savez(
                    f / "samples" / f"{i}.npz",
                    frame=i,
                    phase="SEARCH",
                    pose=[0.0, 0.0, 0.0],
                    xyz=np.array([[4.0, 0.0, 0.0], [5.0, 2.0, 1.0]]),
                )
            np.save(f / "map.npy", np.zeros((400, 400), np.uint8))
            rows = map_replay(f, 3, snap, 5)
            self.assertEqual(rows[0]["model"], "sampling")
            self.assertEqual(rows[-1]["obstacle_iou"], 1.0)
            self.assertEqual(rows[-1]["changed_cells"], 0)
