import unittest
from types import SimpleNamespace
import numpy as np
from apa.mapping.live import Map
from apa.localization import Navigator, local, rot


class OnlineTests(unittest.TestCase):
    def test_town05_coordinates(self):
        nav = Navigator(
            lambda fix: np.array([fix.longitude, fix.latitude]) / 8.986747540211e-6
        )

        def sample(y, t):
            return nav.update(
                SimpleNamespace(
                    longitude=0, latitude=y * 8.986747540211e-6, timestamp=t
                ),
                SimpleNamespace(compass=np.pi),
            )

        a, _ = sample(-37.5, 0)
        b, s = sample(-37.45, 0.05)
        np.testing.assert_allclose(local(b, a), [0.05, 0, 0], atol=1e-7)
        self.assertAlmostEqual(s, 1)
        with self.assertRaises(ValueError):
            sample(-37, 0.4)

    def test_scans(self):
        m = Map(np.zeros(3))
        cloud = np.array([[4.0, 0.0]])
        empty = np.empty((0, 2))
        m.add(5, np.zeros(3), (cloud, empty), True)
        m.add(6, np.array([4.0, -4.0, np.pi / 2]), (empty, cloud))
        u, v = m.grid.pixels([4.0, 0.0])
        self.assertEqual(m.cells(11)[v, u], 2)
        self.assertEqual(m.cells(12)[v, u], 1)
        m.add(13, np.zeros(3), (empty, cloud), True)
        self.assertEqual(m.cells(99)[v, u], 2)
        self.assertEqual(m.cells(99)[0, 0], 0)

    def test_rotation(self):
        np.testing.assert_allclose([1, 0] @ rot(np.pi / 2), [0, 1], atol=1e-8)
