"""入口迁移和模块依赖回归，全程无需 CARLA 实例。"""
import ast
import json
import os
import unittest
from pathlib import Path
from unittest.mock import patch
from apa.apps import online, benchmark, diagnose
from apa.runtime.runner import inputs, DEFAULT
from apa.scenarios.catalog import expand
from apa.evaluation.benchmark import terminal_checks
from apa.perception.refine import estimate, refine
from apa.contracts import GridSpec


class ArchitectureTests(unittest.TestCase):
    def test_shared_default(self):
        self.assertEqual(DEFAULT, "robust")
        for app in [online, benchmark]:
            for args, variant in [
                ([], DEFAULT),
                (["--variant", "baseline"], "baseline"),
            ]:
                with patch("sys.argv", ["app", *args]), patch.object(
                    app, "inputs", side_effect=StopIteration
                ) as load:
                    with self.assertRaises(StopIteration):
                        app.main()
                    self.assertEqual(load.call_args.args[1], variant)
        case = expand()["crossing"]
        baseline = inputs(case, "baseline")
        robust = inputs(case, "robust")
        self.assertIn("robust", robust["parameters"])
        robust["parameters"].pop("robust")
        self.assertEqual(baseline, robust)

    def test_dependencies(self):
        roots = [Path("apa") / n for n in ("mapping", "planning", "perception")]
        files = [p for root in roots for p in root.glob("*.py")] + [
            Path("apa/control.py"),
            Path("apa/localization.py"),
        ]
        for path in files:
            tree = ast.parse(path.read_text(encoding="utf8"))
            for node in ast.walk(tree):
                names = []
                if isinstance(node, ast.ImportFrom):
                    names = [node.module or ""]
                if isinstance(node, ast.Import):
                    names = [a.name for a in node.names]
                for name in names:
                    self.assertFalse(
                        name.startswith(
                            (
                                "carla",
                                "apa.apps",
                                "apa.adapters",
                                "apa.diagnostics",
                                "apa.runtime",
                                "apa.evaluation",
                            )
                        ),
                        (path, name),
                    )

    def test_registered_tools(self):
        for name in diagnose.TOOLS:
            path = Path("apa/diagnostics") / (name + ".py")
            tree = ast.parse(path.read_text(encoding="utf8"))
            self.assertTrue(
                any(
                    isinstance(n, ast.FunctionDef) and n.name == "main" and n.args.args
                    for n in tree.body
                ),
                name,
            )

    def test_thresholds(self):
        limits = expand()["clear"]["limits"]
        self.assertTrue(all(terminal_checks(limits, 0, 0.049, 1.99, 0.08).values()))
        self.assertFalse(any(terminal_checks(limits, 0.03, 0.05, 2, 0.079).values()))

    def test_shared_geometry(self):
        p = inputs(expand()["clear"], "baseline")["parameters"]
        s = dict(
            occupancy="occupied",
            score=0.9,
            track_id=2,
            corners_m=[[0, 3], [3, 3], [3, 8], [0, 8]],
        )
        rows = [dict(frame=i, time_s=i * 0.05, slots=[s]) for i in range(30)]
        standard = list(refine(rows, p["search"]))[-1]["slots"]
        candidates, elapsed = estimate(rows, [], GridSpec(500, 500, 0.04), p)
        self.assertEqual(standard, candidates)
        self.assertIsNone(elapsed)

    def test_occupied_and_unknown_never_promoted(self):
        params = inputs(expand()["clear"], DEFAULT)["parameters"]
        grid = GridSpec(500, 500, 0.04)
        for state in ("unknown", "occupied", "free"):
            slot = dict(
                track_id=1,
                score=0.8,
                occupancy=state,
                corners_m=[[0, 3], [3, 3], [3, 8], [0, 8]],
            )
            candidates, _ = estimate(
                [dict(frame=0, time_s=0, slots=[slot])], [], grid, params
            )
            self.assertEqual(
                candidates[0]["occupancy"],
                "occupied" if state == "occupied" else "unknown",
            )

    def test_latest_and_baseline_paths(self):
        from apa.runtime.mission import Mission
        from unittest.mock import Mock

        case = expand()["clear"]
        for variant in ("baseline", "robust"):
            snap = inputs(case, variant)
            recorder = Mock()
            m = Mission(
                "test",
                case,
                snap["config"],
                snap["parameters"],
                None,
                None,
                None,
                recorder,
                buffer_factory=Mock(),
            )
            m.slots = []
            m.map = Mock()
            m.t = 1
            m.plan()
            args = recorder.timed_plan.call_args.args
            self.assertEqual(
                args[5]["risk_weight"],
                snap["parameters"].get("robust", {}).get("risk_weight", 0),
            )
            self.assertNotIn("reference", args[5])
            self.assertNotIn("risk_weight", snap["parameters"]["parking"])

    def test_snapshot_replay(self):
        # 干净仓库不分发仿真产物。本地有观测时还要核查配置快照、初次规划及评分。
        from apa.evaluation.benchmark import load, score
        from apa.planning.online import choose
        import numpy as np

        root = Path("results/benchmarks")
        strict = os.environ.get("APA_REQUIRE_REPLAY") == "1"
        cases = expand("native")
        paired = None
        if not strict and not all(
            (root / n / "manifest.json").exists() for n in ("native", "native-robust")
        ):
            self.skipTest("no recorded suites")
        for variant in ("native", "native-robust"):
            d = root / variant
            snap = load(d / "inputs.json")
            p = snap["parameters"]
            manifest = load(d / "manifest.json")
            rows = load(d / "scores.json")["runs"]
            scores = {r["id"]: r for r in rows}
            if strict:
                # 普通回放允许使用旧配置。发布前必须验证当前配置和两批完整证据。
                from apa.runtime.runner import STEP

                mode = "baseline" if variant == "native" else "robust"
                self.assertEqual(manifest["suite"], "native")
                self.assertEqual(manifest.get("variant", "baseline"), mode)
                self.assertEqual(manifest["step_s"], STEP)
                repeat = manifest["repeat"]
                self.assertIn(repeat, range(1, 21))
                identity = (repeat, manifest["server"], manifest["client"])
                if paired is None:
                    paired = identity
                self.assertEqual(identity, paired)
                expected = {
                    f"{name}_{i:02d}": case
                    for name, case in cases.items()
                    for i in range(1, repeat + 1)
                }
                self.assertEqual(manifest["planned"], len(expected))
                for records in (manifest["runs"], rows):
                    self.assertCountEqual([r["id"] for r in records], list(expected))
                current = inputs(next(iter(cases.values())), mode)
                self.assertEqual(snap, json.loads(json.dumps(current)))
            for entry in manifest["runs"]:
                with self.subTest(variant=variant, run=entry["id"]):
                    f = d / entry["id"]
                    result = score(d, entry, snap, manifest["step_s"])
                    saved = scores[entry["id"]]
                    self.assertEqual(result["status"], saved["status"])
                    if strict:
                        self.assertEqual(load(f / "scenario.json"), expected[entry["id"]])
                        self.assertIsNone(entry["error"])
                        self.assertEqual(result["outcome"], saved["outcome"])
                        self.assertEqual(result["collisions"], 0)
                        # 对照组允许保留算法失败，默认组必须通过原有验收。
                        if mode == "robust":
                            self.assertEqual(result["status"], "PASS", result)
                        else:
                            self.assertIn(result["status"], ("PASS", "FAIL"), result)
                        print(variant, entry["id"], result["status"], result["outcome"])
                    if entry["error"]:
                        continue
                    with np.load(f / "views.npz") as a:
                        rows = load(f / "slots.json")
                        slots, _ = estimate(
                            rows,
                            list(zip(a["bgr"], a["valid"], strict=True)),
                            GridSpec(**snap["config"]["fusion"]["grid"]),
                            p,
                        )
                    parking = dict(
                        p["parking"],
                        risk_weight=p.get("robust", {}).get("risk_weight", 0),
                    )
                    result, reasons = choose(
                        slots,
                        np.load(f / "map.npy"),
                        GridSpec(400, 400, 0.05),
                        snap["config"]["rig"],
                        parking,
                        p["search"],
                        p["tracking"],
                    )
                    self.assertEqual(
                        {str(k): v for k, v in reasons.items()},
                        load(f / "decisions.json")[0],
                    )
                    events = load(f / "summary.json")["events"]
                    if result:
                        self.assertEqual(events[1]["name"], "TARGET_" + str(result[1]))
                    else:
                        self.assertEqual(events[0]["name"], "NO_TARGET")
