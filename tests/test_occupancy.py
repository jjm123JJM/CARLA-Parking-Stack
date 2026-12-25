import json, unittest
import numpy as np
from apa.apps.local_map import scan_at
from apa.contracts import GridSpec
from apa.perception.occupancy import Occupancy, rasterize
from apa.perception.slots import Slot
from apa.storage import ROOT, read


class OccupancyTests(unittest.TestCase):
    def setUp(self):
        self.grid = GridSpec(100, 100, 0.2)
        self.params = json.loads(read(ROOT / "config/occupancy.json"))
        self.rig = json.loads(read(ROOT / "config/vehicles/model3.json"))
        self.slot = Slot(np.array([[-1.3, 3], [1.3, 3], [1.3, 8], [-1.3, 8]]), 1, 1)
        self.model = Occupancy(self.grid, self.params)

    def test_returns(self):
        pts = np.array([[0, 0, 1.3], [0, 3, 0.6], [0, 3, 0], [0, 4, 0], [30, 0, 0]])
        cells = rasterize(pts, self.grid, self.rig, self.params)
        self.assertEqual(np.count_nonzero(cells), 2)
        self.assertEqual(cells[50, 65], 2)
        self.assertEqual(cells[50, 70], 1)

    def state(self, cells, i):
        return self.model.update(cells, [self.slot], "a", i, i * 0.05)[0]["occupancy"]

    def test_confirm_and_revoke(self):
        a = np.ones((100, 100), np.uint8)
        self.assertEqual(
            [self.state(a, i) for i in [1, 2, 3, 5]],
            ["unknown", "unknown", "free", "unknown"],
        )
        a[50, 75] = 2
        self.assertEqual(self.state(a, 6), "unknown")
        a[50:53, 75:78] = 2
        self.assertEqual(self.state(a, 7), "occupied")
        a[:] = 0
        self.assertEqual(self.state(a, 8), "unknown")

    def test_blind_rear(self):
        a = np.ones((100, 100), np.uint8)
        a[:, 81:] = 0
        for i in range(5):
            self.assertEqual(self.state(a, i), "unknown")

    def test_ground_loss(self):
        a = np.ones((100, 100), np.uint8)
        for i in range(3):
            state = self.state(a, i)
        self.assertEqual(state, "free")
        a[:] = 0
        self.assertEqual(self.state(a, 3), "unknown")
        a[:] = 1
        self.assertEqual(self.state(a, 4), "unknown")

    def test_skew(self):
        row = dict(frame=1, time=0, times={"lidar": 0.1})
        with self.assertRaisesRegex(ValueError, "不同步"):
            scan_at(ROOT, {}, row, 0.001)

    def test_corrupt(self):
        with self.assertRaises(ValueError):
            rasterize(np.array([[0, 3, np.nan]]), self.grid, self.rig, self.params)
