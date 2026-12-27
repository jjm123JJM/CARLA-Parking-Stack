import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from apa.scenarios import catalog
from apa.evaluation.benchmark import evaluate, summarize


class BenchmarkTests(unittest.TestCase):
    def test_catalog(self):
        scenarios = catalog.expand()
        self.assertEqual(len(scenarios), 4)
        self.assertNotEqual(
            scenarios["clear"]["scene"]["weather"],
            scenarios["overcast"]["scene"]["weather"],
        )
        for bad in ("../bad", "con", "x/y"):
            with self.assertRaises(ValueError):
                catalog.expand(bad)
        for field, value in (
            ("expect", "hold"),
            ("speed_mps", float("nan")),
            ("event", {}),
        ):
            case = catalog.expand()["clear"]
            case[field] = value
            with self.assertRaises(ValueError):
                catalog.validate(case)

    def test_map_provider(self):
        original = catalog.record

        def fixture(group, name):
            d = original(group, name)
            if name == "town05":
                d.update(source="roadrunner", map="CustomLot")
            return d

        with patch.object(catalog, "record", side_effect=fixture):
            self.assertEqual(catalog.expand()["clear"]["scene"]["map"], "CustomLot")
        suite = original("suites", "native")
        suite["cases"] *= 2
        with patch.object(
            catalog,
            "record",
            side_effect=lambda g, n: suite if g == "suites" else original(g, n),
        ):
            with self.assertRaises(ValueError):
                catalog.expand()

    def test_projection(self):
        o = np.array([120.0, 30.0])
        project = catalog.affine(
            o, o + [0, 0.001], o + [-0.001, 0], np.array([3.0, 7.0])
        )
        np.testing.assert_allclose(
            project(SimpleNamespace(longitude=119.997, latitude=30.002)), [5, 10]
        )
        with self.assertRaises(ValueError):
            catalog.affine(o, o, o, o)

    def run_case(self, key, names, shift=0, hit=False, roll=False):
        case = catalog.expand()[key]
        q = [[2.6, -1.4], [2.6, 1.4], [-2.6, 1.4], [-2.6, -1.4]]
        inputs = dict(
            config=dict(
                rig=dict(
                    rear_axle_x_m=-1, body_center=[0, 0, 0], body_extent=[2.4, 1, 1]
                )
            ),
            parameters=dict(
                tracking=dict(
                    clear_s=1.6,
                    hold_s=9.0,
                    hold_stop_mps=0.02,
                    max_replans=2,
                    steer_rate_s=1.8,
                )
            ),
            reference=dict(slots=[dict(id="x", corners=q, state="free")]),
        )
        events = [dict(frame=i, name=n) for i, n in enumerate(names.split())]
        if key == "crossing" and "REPLAN" in names:
            for e in events:
                if e["name"] in ("REPLAN", "REVERSE", "PARKED"):
                    e["frame"] += 31
        if key == "persistent":
            events[-1]["frame"] = 180
        s = dict(
            events=events,
            collisions=[1] if hit else [],
            heading_deg=0,
            position_m=0,
            margin_detected_m=0.15,
            localization_p95_m=0,
        )
        log = [
            dict(
                frame=i,
                phase="HOLD",
                watch_hits=int(key == "persistent"),
                inhibit=None,
                control={},
                pose=[0.1, 0, 0],
                speed=0.0,
                truth_speed_mps=0.6
                if (i == 2 and key != "clear") or (roll and i == 100)
                else 0.0,
            )
            for i in range(events[-1]["frame"] + 1)
        ]
        truth = np.zeros((len(log), 3))
        truth[-1, 0] = shift
        return evaluate(
            case, s, dict(log=log, truth=truth, slot=dict(corners_m=q)), inputs, 0.05
        )

    def test_response_boundary(self):
        for n in (12, 13):
            seq = "PLAN FORWARD BLOCK BRAKE " + "WAIT " * (n - 2) + "STOP BLOCKED"
            self.assertEqual(
                self.run_case("persistent", seq)["status"],
                "PASS" if n == 12 else "FAIL",
            )

    def test_hold(self):
        seq = "PLAN FORWARD BLOCK BRAKE STOP BLOCKED"
        self.assertEqual(self.run_case("persistent", seq)["status"], "PASS")
        self.assertEqual(self.run_case("persistent", seq, roll=True)["status"], "FAIL")
        self.assertEqual(self.run_case("persistent", "NO_TARGET")["status"], "FAIL")

    def test_independent_boundary(self):
        seq = "PLAN FORWARD REVERSE PARKED"
        self.assertEqual(self.run_case("clear", seq)["status"], "PASS")
        self.assertLess(self.run_case("clear", seq, shift=0.4)["margin_m"], 0)
        self.assertEqual(self.run_case("clear", seq, hit=True)["status"], "FAIL")
        self.assertEqual(self.run_case("crossing", seq)["status"], "FAIL")
        self.assertEqual(
            self.run_case(
                "crossing", "PLAN FORWARD CROSSING BRAKE STOP REPLAN REVERSE PARKED"
            )["status"],
            "PASS",
        )

    def test_independent_stop_and_position(self):
        seq = "PLAN REVERSE PARKED"
        r = self.run_case("clear", seq, shift=0.01)
        self.assertEqual(r["status"], "FAIL")
        self.assertAlmostEqual(r["localization_p95_m"], 0.1)
        self.assertGreaterEqual(r["speed_end"], 0.19)

    def test_recovery_evidence(self):
        from apa.evaluation.benchmark import recovery_valid

        p = dict(
            clear_s=1.6, hold_s=9.0, hold_stop_mps=0.02, max_replans=2, steer_rate_s=1.8
        )
        log = [
            dict(
                frame=i,
                phase="HOLD",
                watch_hits=0,
                inhibit=None,
                control={},
                truth_speed_mps=0.0,
            )
            for i in range(80)
        ]
        speed = np.zeros(len(log))
        events = [
            dict(name=name, frame=i)
            for i, name in [
                (0, "BRAKE"),
                (1, "STOP"),
                (33, "REPLAN"),
                (35, "BRAKE"),
                (36, "STOP"),
                (68, "REPLAN"),
            ]
        ]

        def valid():
            return recovery_valid(events, log, speed, p, 0.05, 0.03)

        self.assertTrue(valid())
        events[-1]["frame"] = 37
        self.assertFalse(valid())
        events[-1]["frame"] = 68
        for field, bad in (
            ("watch_hits", 1),
            ("watch_unknown", 1),
            ("inhibit", "SENSOR_TIMEOUT"),
            ("phase", "FORWARD"),
        ):
            with patch.dict(log[50], {field: bad}):
                self.assertFalse(valid())
        speed[20] = 0.04
        self.assertFalse(valid())
        speed[20] = 0.0
        p["max_replans"] = 1
        self.assertFalse(valid())

    def test_batch_ids(self):
        from apa.evaluation.benchmark import validate_runs

        for ids in (["a_01", "a_01"], ["a_01"], ["a_01", "a_03"]):
            with self.assertRaises(ValueError):
                validate_runs(
                    dict(
                        planned=2, repeat=2, runs=[dict(id=k, clean=True) for k in ids]
                    )
                )

    def test_denominator(self):
        stats = summarize(
            [
                dict(expect="hold", status="PASS", collisions=0),
                dict(expect="park", status="ERROR"),
            ],
            3,
        )
        self.assertEqual(stats["parking"], dict(passed=0, total=1))
        self.assertEqual(stats["collision_observed"], 1)
        self.assertEqual(stats["executed"], 2)
