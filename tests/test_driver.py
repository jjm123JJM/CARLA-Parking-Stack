"""驾驶员命令、控制权与真实日志的负例检查。"""
import os
import unittest
from types import SimpleNamespace as NS
from pathlib import Path
from unittest.mock import Mock, patch
import numpy as np
from apa.runtime.driver import Driver, Input, Interrupt, validate_driver
from apa.runtime.runner import inputs
from apa.scenarios.catalog import expand
from apa.evaluation.benchmark import load, score_run, recovery_valid


class DriverTests(unittest.TestCase):
    def setUp(self):
        case = expand("nearfield")["stationary"]
        case["request"] = dict(mode="user")
        params = inputs(case, "robust")["parameters"]
        self.m = NS(
            params=params,
            map=None,
            t=100,
            speed=0.0,
            inhibit=None,
            slots=[dict(track_id=i, corners_m=[]) for i in (1, 2, 3)],
        )
        self.panel = Mock()
        self.d = Driver(self.panel, params["driver"])
        self.d.state = "SEARCH"

    def test_confirm_only_matching_available(self):
        self.panel.poll.side_effect = [
            Input("CONFIRM", 1),
            Input("SELECT", 2),
            Input("CONFIRM", 2),
            Input("SELECT", 1),
            Input("SELECT", 3),
            Input("CONFIRM", 1),
            Input("CONFIRM", 3),
        ]
        self.assertEqual(
            self.d.choose(self.m, {"1": "ok", "2": "occupied", "3": "ok"}), 3
        )
        self.assertEqual(self.panel.poll.call_count, 7)

    def test_no_target(self):
        self.assertIsNone(
            self.d.choose(self.m, {"1": "occupied", "2": "unknown", "3": "risk"})
        )
        self.panel.poll.assert_not_called()

    def test_timeout(self):
        with patch(
            "apa.runtime.driver.monotonic", side_effect=[1.0, 500.0]
        ), self.assertRaisesRegex(Interrupt, "SELECTION_TIMEOUT"):
            self.d.choose(self.m, {"1": "ok", "2": "unknown", "3": "risk"})

    def test_policy(self):
        for field, bad in (
            ("pause_s", 0.01),
            ("manual_mps", float("nan")),
            ("manual_steer", 2),
            ("stable_s", 5),
            ("manual_s", 0.05),
            ("pause_s", 0.05),
            ("manual_mps", 0.001),
            ("stop_timeout_s", 0.55),
            ("typo", 1),
        ):
            with self.assertRaises(ValueError):
                validate_driver(
                    dict(load(Path("config/driver.json")), **{field: bad}), 0.05
                )

    def test_priority(self):
        self.panel.poll.side_effect = [
            Input("PAUSE"),
            Input("RESUME"),
            Input("RESUME"),
            Input("TAKEOVER"),
            Input("CLOSE"),
        ]
        self.d.state = "SHIFT"
        self.d.poll(self.m, "REVERSE")
        self.assertFalse(self.d.poll(self.m, "BRAKE"))
        self.assertTrue(self.d.paused)
        self.assertTrue(self.d.poll(self.m, "PAUSED"))
        self.assertFalse(self.d.paused)
        with self.assertRaisesRegex(Interrupt, "TAKEOVER"):
            self.d.poll(self.m, "HOLD")
        self.d.state = "PLANNING"
        with self.assertRaisesRegex(Interrupt, "SAFE_STOP"):
            self.d.poll(self.m, "SHIFT")

    def test_pause_never_self_releases(self):
        rows = [
            dict(frame=i, phase="HOLD", truth_speed_mps=0.0, watch_hits=0, inhibit=None)
            for i in range(50)
        ]
        ev = [
            dict(frame=i, name=n)
            for i, n in [(0, "PAUSE"), (0, "BRAKE"), (1, "STOP"), (45, "REPLAN")]
        ]

        def ok():
            return recovery_valid(
                ev, rows, np.zeros(50), self.m.params["tracking"], 0.05, 0.03
            )

        self.assertFalse(ok())
        ev.insert(3, dict(frame=40, name="RESUME"))
        self.assertTrue(ok())
        rows[41]["watch_hits"] = 1
        self.assertFalse(ok())

    def test_refusal_reasons(self):
        from apa.runtime.driver import rejection

        for key, reason in (
            ("occupied", "ALL_OCCUPIED"),
            ("unknown", "INSUFFICIENT_EVIDENCE"),
            ("risk", "RISK_REJECTED"),
            ("margin", "INSUFFICIENT_MARGIN"),
            ("constrained", "NO_FEASIBLE_PATH"),
        ):
            self.assertEqual(rejection({"1": key}), reason)
        self.assertEqual(rejection({}), "NO_TARGET")
        self.assertIsNone(rejection({"1": "risk", "2": "ok"}))

    def test_illegal_transitions(self):
        with self.assertRaises(RuntimeError):
            self.d.read(self.m, "MANUAL")
        from apa.runtime.driver import allowed

        self.assertFalse(allowed("STOPPING", "TAKEOVER"))
        self.assertFalse(allowed("MANUAL", "RESUME"))
        self.assertTrue(allowed("ARMING", "STOP"))

    def test_focus_and_pending_input(self):
        from apa.apps.panel import Panel

        p = Panel.__new__(Panel)
        p.keys = set()
        p.closed = False
        p.pending = Input()
        p.last = NS(state="STOPPING")
        p.root = Mock()
        p.draw = Mock()
        p.root.update.side_effect = lambda: p.press(NS(keysym="w"))
        self.assertTrue(p.poll(NS(state="ARMING")).held)
        p.last = NS(state="ARMING")
        self.assertEqual(p.poll(NS(state="MANUAL")).drive, 0)
        p.last = NS(state="MANUAL")
        p.lost_focus(None)
        self.assertFalse(p.keys)
        self.assertEqual(p.pending.action, "STOP")
        p.send(Input("TAKEOVER"))
        self.assertEqual(p.pending.action, "STOP")

    def test_fault_window(self):
        from apa.runtime.transport import Bus

        cfg = self.m.params["transport"]
        cfg["channels"]["lidar"]["drop_sequences"] = [2, 3]
        bus = Bus(cfg)
        for i in range(4):
            bus.send("lidar", i, i, None)
        self.assertEqual(bus.stats["lost"], 2)
        cfg["channels"]["lidar"]["drop_sequences"] = [3, 2]
        with self.assertRaises(ValueError):
            Bus(cfg)

    @unittest.skipUnless(os.environ.get("APA_REQUIRE_REPLAY") == "1", "需本地驾驶员试验")
    def test_controls_and_negative_replay(self):
        from apa.diagnostics.aisle import replay

        root = Path("results/trials")
        report = load(Path("results/diagnostics/driver/report.json"))
        from apa.diagnostics.driver import EXPECTED, check_trial

        self.assertEqual(set(report), set(EXPECTED))
        for mode, trial in report.items():
            d = root / ("driver-" + mode)
            snap = load(d / "inputs.json")

            def score():
                return score_run(d, load(d / "run.json"), snap, 0.05)

            self.assertEqual(score(), trial["score"])
            self.assertTrue(trial["passed"], mode)
            self.assertTrue(check_trial(d, mode, trial["score"]), mode)
            if trial["expected"] == "ERROR":
                self.assertTrue(load(d / "emergency.json")["confirmed"])
                self.assertEqual(load(d / "summary.json")["status"], "ERROR")
                evidence = load(d / "emergency.json")
                for sample in evidence["samples"]:
                    sample["frame"] += 500
                with patch(
                    "apa.evaluation.benchmark.load",
                    side_effect=lambda p: evidence
                    if p.name == "emergency.json"
                    else load(p),
                ):
                    self.assertEqual(score()["safety"], "UNCONFIRMED")
            if (d / "plans.json").exists():
                self.assertTrue(replay(d, snap)["reproduced"])
            if mode in ("takeover", "pause"):
                data = load(d / "telemetry.json")
                if mode == "takeover":
                    next(r for r in data["log"] if r["owner"] == "DRIVER")[
                        "owner"
                    ] = "AUTO"
                else:
                    next(r for r in data["log"] if r.get("clear_ticks") == 35)[
                        "control"
                    ]["throttle"] = 0.1
                with patch(
                    "apa.evaluation.driver.load",
                    side_effect=lambda path: data
                    if path.name == "telemetry.json"
                    else load(path),
                ):
                    self.assertEqual(score()["status"], "FAIL")

    @unittest.skipUnless(os.environ.get("APA_REQUIRE_REPLAY") == "1", "需驾驶员反例数据")
    def test_mutated_evidence(self):
        # 仅修改内存副本。核验正式入口能拒绝错误日志，包括原先提前返回的分支。
        for mode, bad in (
            ("choice", "reverse_flags"),
            ("choice", "missing_state"),
            ("choice", "duplicate"),
            ("choice", "stamp"),
            ("choice", "speed_nan"),
            ("choice", "negative_sigma"),
            ("choice", "target_id"),
            ("choice", "endpoint"),
            ("unavailable", "preview"),
            ("pause", "late"),
            ("pause", "missing"),
            ("pause", "owner"),
            ("stop", "shift"),
            ("stop", "pose"),
            ("takeover", "absent"),
            ("reverse_takeover", "gear"),
            ("reverse_takeover", "held"),
            ("choice", "wrong_target"),
            ("repeat", "blind"),
        ):
            with self.subTest(bad=bad):
                d = Path("results/trials") / ("driver-" + mode)
                data = load(d / "telemetry.json")
                log = data["log"]
                trace = load(d / "driver.json")
                summary = load(d / "summary.json")
                if bad == "duplicate":
                    summary["events"].insert(0, summary["events"][0])
                if bad == "endpoint":
                    summary["position_m"] = 0.001
                if bad == "reverse_flags":
                    for r in log:
                        r["control"]["reverse"] = False
                if bad == "stamp":
                    for r in log:
                        r["localization"]["stamp_s"] = 0
                if bad == "negative_sigma":
                    log[0]["localization"]["corner_sigma_m"] = -1
                if bad == "speed_nan":
                    log[0]["speed"] = float("nan")
                if bad == "missing_state":
                    trace = [e for e in trace if e["state"] != "REVERSE"]
                if bad == "late":
                    next(e for e in trace if e.get("action") == "CONFIRM")[
                        "frame"
                    ] = log[-1]["frame"]
                if bad == "missing":
                    trace = [e for e in trace if e.get("action") != "PAUSE"]
                if bad == "owner":
                    next(r for r in log if r["phase"] == "REVERSE")["owner"] = "DRIVER"
                if bad == "shift":
                    idx = next(i for i, r in enumerate(log) if r["phase"] == "SHIFT")
                    log[idx - 1]["truth_speed_mps"] = 0.4
                if bad == "pose":
                    next(r for r in log if r["phase"] == "REVERSE")["pose"][0] += 100
                if bad == "absent":
                    for r in log:
                        if r["phase"] == "MANUAL":
                            r.update(
                                owner="SAFETY",
                                phase="STOPPING",
                                control=dict(
                                    throttle=0, brake=1, steer=r["control"]["steer"]
                                ),
                            )
                if bad == "gear":
                    for i, r in enumerate(log):
                        if r["phase"] == "MANUAL":
                            r["control"]["reverse"] = bool(i % 2)
                if bad == "held":
                    next(r for r in log if r.get("held") is False)["held"] = True
                if bad == "wrong_target":
                    next(e for e in trace if e.get("action") == "CONFIRM")["track"] = -1
                if bad == "blind":
                    next(r for r in log if r.get("clear_ticks") == 30)["watch_hits"] = 1

                def read(p):
                    if p.name == "summary.json":
                        return summary
                    if bad == "preview" and p.name == "preview.json":
                        return {"999": "occupied"}
                    if bad == "target_id" and p.name == "plans.json":
                        plans = load(p)
                        next(iter(plans.values()))["slot"]["track_id"] = 777
                        return plans
                    if p.name == "driver.json":
                        return trace
                    if p.name == "telemetry.json":
                        return data
                    return load(p)

                with patch("apa.evaluation.driver.load", side_effect=read), patch(
                    "apa.evaluation.benchmark.load", side_effect=read
                ), patch("apa.evaluation.aisle.load", side_effect=read):
                    result = score_run(
                        d, load(d / "run.json"), load(d / "inputs.json"), 0.05
                    )
                    self.assertEqual(result["status"], "FAIL", result.get("reason"))
