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

    def test_reject_unsafe_inputs(self):
        from apa.storage import read

        for file, key, value in [
            ("parking", "margin_m", -1),
            ("parking", "radii_m", []),
            ("tracking", "margin_m", -0.4),
            ("search", "history_frames", 0),
            ("transport", "plan_ttl_s", float("nan")),
        ]:

            def bad(p):
                if p.stem != file:
                    return read(p)
                data = json.loads(read(p))
                data[key] = value
                return json.dumps(data)

            with self.subTest(key=key), patch(
                "apa.runtime.runner.read", side_effect=bad
            ), self.assertRaises(ValueError):
                inputs(expand()["clear"], DEFAULT)

    def test_profiles_and_directories(self):
        from apa.runtime.runner import batch_name, RIGS, DEFAULT_RIG
        from apa.apps import compare_benchmarks

        self.assertEqual(DEFAULT_RIG, "production")
        for app in (online, benchmark, compare_benchmarks):
            self.assertEqual(app.DEFAULT_RIG, DEFAULT_RIG)
            self.assertEqual(app.RIGS, RIGS)
        for suite in ("native", "nearfield", "coverage", "visibility"):
            self.assertEqual(
                [batch_name(suite, r) for r in RIGS], [suite + "-production"]
            )
        with self.assertRaises(ValueError):
            batch_name("native", "invalid")
        self.assertTrue(expand("visibility")["white_occupied"]["reject_occupied"])

    @unittest.skipUnless(os.environ.get("APA_REQUIRE_REPLAY") == "1", "按需复核融合配对")
    def test_fusion_matches(self):
        from apa.evaluation.paired import replay

        root = Path("results/benchmarks/coverage-production-robust")
        if not (root / "inputs.json").exists():
            self.fail("指定了强制回放但缺少本地融合批次")
        snap = json.loads((root / "inputs.json").read_text(encoding="utf8"))
        pairs = replay(root / "partial_01", snap, snap["parameters"]["robust"])
        self.assertTrue(any(x.get("robust_iou", 0) >= 0.65 for x in pairs))

    def test_dependencies(self):
        roots = [Path("apa") / n for n in ("mapping", "planning", "perception")]
        files = [p for root in roots for p in root.glob("*.py")] + [
            Path("apa/control.py"),
            Path("apa/localization.py"),
            Path("apa/odometry.py"),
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

    @unittest.skipUnless(os.environ.get("APA_REQUIRE_REPLAY") == "1", "按需核验原始记录")
    def test_snapshot_replay(self):
        # 干净仓库不分发仿真产物。本地有观测时还要核查配置快照、初次规划及评分。
        from apa.evaluation.benchmark import load, score_run, score
        from apa.diagnostics.aisle import replay
        from apa.runtime.runner import STEP

        # 定位专项保留当时控制输入。规划重放用当前控制与风险参数的近场批次。
        for suite in ("nearfield", "obstruction"):
            batch = Path(f"results/benchmarks/{suite}-production-robust")
            snapshot = load(batch / "inputs.json")
            rows = load(batch / "scores.json")["runs"]
            entries = load(batch / "manifest.json")["runs"]
            self.assertEqual([score(batch, e, snapshot, STEP) for e in entries], rows)
            for e in entries:
                self.assertTrue(
                    replay(batch / e["id"], snapshot)["reproduced"], e["id"]
                )
        from apa.diagnostics.wheels import replay as replay_wheels

        wheel_metrics = load(Path("results/diagnostics/wheel_replay.json"))
        for folder, metrics in wheel_metrics.items():
            self.assertEqual(replay_wheels(Path(folder)), metrics)
        runs = list(Path("results/trials").glob("tracking-*"))
        self.assertTrue(runs)
        for d in runs:
            snap = load(d / "inputs.json")
            entry = load(d / "run.json")
            self.assertEqual(entry["step_s"], STEP)
            self.assertEqual(snap["parameters"]["tracking"]["dt"], STEP)
            self.assertEqual(snap["config"]["rig"]["step_s"], STEP)
            self.assertEqual(snap["schema"], 1)
            self.assertTrue(load(d / "candidates.json"))

            result = score_run(d, entry, snap, STEP)
            self.assertNotEqual(result["status"], "ERROR", result)
            self.assertEqual(result, load(d / "score.json"))
            self.assertEqual(
                len(load(d / "telemetry.json")["log"]),
                load(d / "summary.json")["frames"],
            )
