"""离线验证验收调度、数据隔离、负例与预期故障。"""
import unittest
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import numpy as np
from apa.apps import acceptance as app
from apa.adapters.injection import Injection
from apa.ultrasonic import Echo
from apa.scenarios.acceptance import schedule, CASES, DRIVER
from apa.diagnostics.acceptance import prepare
from apa.evaluation.driver import EXPECTED
from apa.evaluation.acceptance import category, fault_checks
from apa.evaluation.acceptance_report import summarize, verdict
from apa.storage import write_json


class Preparation(unittest.TestCase):
    def test_clear_history_requires_every_frame(self):
        from apa.evaluation.acceptance import clear_history

        rows = [dict(frame=i, watch_unknown=0, watch_hits=0) for i in range(10, 14)]
        self.assertFalse(clear_history(rows, 11, 4))
        self.assertTrue(clear_history(rows, 13, 4))
        rows[2]["watch_unknown"] = 1
        self.assertFalse(clear_history(rows, 13, 4))
        self.assertFalse(clear_history(rows[:2] + rows[3:], 13, 4))

    def test_reference_ceiling(self):
        from apa.evaluation.acceptance import margin_ceiling

        ref = dict(id="slot", corners=[[1, 0], [1, 3], [6, 3], [6, 0]])
        rig = dict(body_extent=[2.42, 1, 1])
        self.assertAlmostEqual(margin_ceiling([ref], "slot", rig), 0.08)
        self.assertIsNone(margin_ceiling([ref], "other", rig))

    def test_rpc_timeout_needs_verified_stop(self):
        entry = dict(
            clean=True,
            final_collisions=[],
            error="RuntimeError: time-out of 60000ms while waiting for the simulator, make sure the simulator is ready and connected to 127.0.0.1:2000",
        )
        row = dict(score=dict(safety="STOPPED", collisions=0))
        self.assertTrue(app.simulator_timeout(entry, row))
        self.assertFalse(app.simulator_timeout(dict(entry, final_collisions=[1]), row))
        self.assertFalse(
            app.simulator_timeout(dict(entry, error="algorithm timeout"), row)
        )
        row["score"]["safety"] = "UNCONFIRMED"
        self.assertFalse(app.simulator_timeout(entry, row))

    def test_matrix(self):
        keys = list(CASES)
        ids = schedule(keys, 3)
        self.assertEqual(len(set(ids)), 93)
        self.assertEqual(ids, schedule(keys, 3))
        self.assertEqual(ids[31], "E05_02")
        self.assertEqual(
            sorted(Counter(category(k[:3]) for k in ids).values()), [9, 9, 15, 15, 45]
        )
        self.assertEqual(set(DRIVER), set(EXPECTED))
        for k in keys:
            prepare(k)
        for ids in ([], ["B01", "B01"], ["../A01"]):
            with self.assertRaises(ValueError):
                schedule(ids, 1)

    def test_survey_and_margin(self):
        from apa.diagnostics.acceptance import check_geometry
        from apa.evaluation.benchmark import terminal_checks
        from apa.evaluation.acceptance import margin_ceiling
        from apa.configuration import intrinsic

        case, snap = prepare("A05")
        self.assertNotIn("evaluation_slots", snap)
        refs = snap["reference"]["slots"]
        rig = snap["config"]["rig"]
        self.assertEqual(len(refs), 20)
        self.assertEqual(sum(r["state"] == "occupied" for r in refs), 7)
        for start in (0, 10):
            row = refs[start : start + 10]
            for left, right in zip(row, row[1:]):
                self.assertEqual(left["corners"][1][1], right["corners"][0][1])
                self.assertEqual(left["corners"][2], right["corners"][3])
        q = np.array(next(r["corners"] for r in refs if r["id"] == "B03"))
        p = case["scene"]["ego_spawn"]
        yaw = np.deg2rad(p["yaw_deg"])
        lateral = (q.mean(0) - [p["x"], p["y"]]) @ [-np.sin(yaw), np.cos(yaw)]
        self.assertLess(lateral, 0)
        self.assertAlmostEqual(margin_ceiling(refs, "B03", rig), 0.12411, places=5)
        self.assertLess(margin_ceiling(refs, "P02", rig), 0.08)
        limits = case["limits"]
        self.assertTrue(terminal_checks(limits, 0, 0, 0, 0.08)["margin"])
        self.assertFalse(terminal_checks(limits, 0, 0, 0, 0.07999)["margin"])
        limits["margin_m"] = 0.07
        with self.assertRaises(ValueError):
            check_geometry(case, snap)
        limits["margin_m"] = 0.08
        case["layout"]["target"] = "P02"
        del case["scene"]["parked"]["P02"]
        with self.assertRaisesRegex(ValueError, "尺寸"):
            check_geometry(case, snap)
        self.assertEqual(
            np.array(intrinsic(1536, 1152, 90))[:2, 2].tolist(), [767.5, 575.5]
        )

    def test_layout(self):
        left, _ = prepare("A05")
        self.assertNotIn("B03", left["scene"]["parked"])
        self.assertIn("B04", left["scene"]["parked"])
        self.assertEqual(left["layout"]["target"], "B03")
        self.assertLess(left["request"]["click_m"][1], 0)
        self.assertIn("B10", prepare("D02")[0]["scene"]["parked"])
        self.assertEqual(prepare("A06")[0]["scene"]["ego_spawn"]["x"], -1.3)
        self.assertEqual(
            prepare("E05")[1]["parameters"]["localization"]["profile"], "outage"
        )

    def test_injections(self):
        a = Injection("camera")
        a.arm("FORWARD", 0.35)
        self.assertTrue(a.alter("camera", 1, True))
        a.arm("FORWARD", 0.4)
        self.assertIsNone(a.alter("camera", 2, True))
        a.arm("HOLD", 0)
        self.assertIsNone(a.alter("camera", 3, True))
        b = Injection("r3")
        echo = Echo("R3", 0, 0.01, 1, 1, "range")
        b.arm("FORWARD", 1)
        self.assertIs(b.alter("uss/R3", 1, echo), echo)
        b.arm("REVERSE", 0.21)
        self.assertEqual(b.alter("uss/R3", 2, echo).status, "fault")
        self.assertIs(b.alter("uss/R4", 2, echo), echo)
        c = Injection("sector")
        points = np.array([[2.0, 0, 1], [2, 2, 1]])
        c.arm("BRAKE", 0)
        np.testing.assert_equal(c.alter("lidar", 3, points), points[1:])
        c.arm("FORWARD", 0.4)
        self.assertIs(c.alter("lidar", 4, points), points)

    def test_untriggered_fault(self):
        self.assertFalse(
            fault_checks(
                "E01", dict(dropped=[], injected=[]), [], [], None, 0.05, {}, []
            )["injected"]
        )

    def test_distinguish_outcomes(self):
        r = dict(
            id="D15_01", valid=True, checks={"brake": True}, score={"status": "ERROR"}
        )
        self.assertEqual(verdict(r), "符合")
        self.assertEqual(verdict(dict(r, valid=False)), "未完成")
        self.assertEqual(verdict(dict(r, checks={"brake": False})), "不符合")
        self.assertEqual(summarize(["D15_01", "D15_02"], [r])["totals"]["pending"], 1)
        with self.assertRaises(ValueError):
            summarize(["D15_01"], [r, r])

    def test_resume(self):
        def capture(dest, rid, source):
            dest.mkdir()
            write_json(dest / "run.json", dict(session=rid, provenance=source))

        with TemporaryDirectory() as tmp, patch.object(
            app, "provenance", return_value={"head": "test", "dirty": True}
        ), patch.object(app, "capture", side_effect=capture) as start, patch.object(
            app,
            "assess",
            side_effect=lambda d, *args: dict(
                id=d.name, valid=True, checks={"test": True}
            ),
        ):
            root = Path(tmp) / "batch"
            with self.assertRaises(ValueError):
                app.run(root, ["A01"], 1, True, "start")
            app.run(root, ["A01"], 2, False, "start")
            self.assertEqual(
                app.run(root, ["A01"], 2, False, "resume")["totals"]["passed"], 2
            )
            with patch.object(app, "provenance", return_value={"head": "new"}):
                with self.assertRaises(ValueError):
                    app.run(root, ["A01"], 2, False, "resume")
                app.run(root, ["A01"], 2, False, "rescore")
                from apa.evaluation.benchmark import load

                meta = load(root / "report/report.json")["manifest"]
                self.assertEqual(meta["scorer"]["head"], "new")
                self.assertEqual(meta["source"]["head"], "test")
            self.assertEqual(start.call_count, 2)
            with self.assertRaises(ValueError):
                app.run(root, ["A01"], 2, False, "resume", "A01_01", "retry")
            with self.assertRaises(ValueError):
                app.run(root, ["A02"], 2, False, "resume")
            with self.assertRaises(FileExistsError):
                app.run(root, ["A01"], 2, False, "start")
            self.assertTrue((root / "report/index.html").exists())

    def test_stop_and_supplement(self):
        def capture(dest, rid, source):
            dest.mkdir(parents=True)
            write_json(
                dest / "run.json",
                dict(
                    session=rid if "supplements" in dest.parts else None,
                    provenance=source,
                ),
            )

        with TemporaryDirectory() as tmp, patch.object(
            app, "provenance", return_value={}
        ), patch.object(app, "capture", side_effect=capture), patch.object(
            app,
            "assess",
            side_effect=lambda d, *args: dict(
                id=d.name, valid=True, checks={"collision_free": False}
            ),
        ):
            root = Path(tmp) / "batch"
            app.run(root, ["A01"], 2, False, "start")
            data = app.run(
                root, ["A01"], 2, False, "resume", "A01_01", "simulator offline"
            )
            self.assertEqual(data["totals"]["attempts"], 2)
            self.assertEqual(data["totals"]["failed"], 1)
            self.assertFalse((root / "A01_02").exists())
            self.assertTrue((root / "A01_01/run.json").exists())
