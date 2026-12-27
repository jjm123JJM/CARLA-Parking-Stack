"""验证停车后启动、证据来源和离线地图诊断。"""
import unittest
from unittest.mock import Mock
import numpy as np
from apa.runtime.mission import Mission
from apa.scenarios.catalog import expand, validate
from apa.mapping.live import Map
from apa.planning.metrics import profile, add
from apa.diagnostics.feasibility import pose_grid, reference, coverage


class Activation(unittest.TestCase):
    def test_stopped(self):
        case = expand("activation")["stationary"]
        m = Mission.__new__(Mission)
        m.search_m = case["search_m"]
        m.speed_mps = case["speed_mps"]
        m.speed = 0.0
        m.pose = np.zeros(3)
        m.tick = Mock()
        m.buffer = Mock()
        m.buffer.freeze.return_value = Map(m.pose)
        m.estimator = Mock(return_value=([], 0.0))
        m.record = Mock()
        from apa.runtime.runner import inputs

        m.params = inputs(case, "robust")["parameters"]
        m.bus = None
        m.buffer.views = []
        m.buffer.rows = []
        m.t = 53
        m.search()
        self.assertEqual(m.buffer.image.call_count, 35)
        self.assertTrue(all(not call.kwargs for call in m.tick.call_args_list))
        for bad in (-1, 0.25, False):
            with self.assertRaises(ValueError):
                validate(dict(case, search_m=bad))

    def test_plan_failure_reasons(self):
        for state, inhibit, expected in [
            ("free", None, "NO_FEASIBLE_PATH"),
            ("unknown", None, "NO_TARGET"),
            ("occupied", None, "NO_TARGET"),
            ("free", "LOCALIZATION_UNRELIABLE", "LOCALIZATION_UNRELIABLE"),
        ]:
            m = Mission.__new__(Mission)
            m.search = Mock()
            m.plan = Mock(return_value=None)
            m.record = Mock()
            m.slots = [dict(occupancy=state)]
            m.inhibit = inhibit
            m.run()
            m.record.stop.assert_called_once_with(expected, m)

    def test_support(self):
        m = Map(np.zeros(3))
        scan = (np.array([[1.0, 1.0], [1.0, 1.0]]), np.array([[1.0, 1.0]]))
        for t in [10, 11]:
            m.add(t, np.zeros(3), scan, True)
        self.assertEqual(m.support.sum(), 4)
        self.assertEqual(m.last_seen.max(), 11)
        self.assertEqual(m.cells(11).max(), 2)
        self.assertEqual(m.base.max(), 2)

    def test_grid(self):
        points = pose_grid()
        self.assertEqual(len(points), 36)
        self.assertEqual(points.count((0.0, 0.0, 0)), 1)
        ref = reference(
            dict(car=[[9, 9], [9, 11], [11, 11], [11, 9]]),
            np.array([10, 10, np.pi / 2]),
        )
        self.assertEqual(ref[200, 200], 2)
        self.assertEqual(ref[100, 100], 1)
        self.assertEqual(coverage(ref, ref)["free_inside_box"], 0)
        self.assertEqual(coverage(np.zeros_like(ref), ref)["unknown_fraction"], 1)

    def test_instrumentation(self):
        with profile() as first:
            add("checks")
            with profile() as second:
                add("checks", 2)
        self.assertEqual(first["checks"], 1)
        self.assertEqual(second["checks"], 2)
