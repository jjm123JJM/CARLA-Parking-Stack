"""固定几何的反例，验证遮挡、冲突和失效输入。"""
import unittest
import numpy as np
from apa.mapping.fusion import fuse, classify, beams
from apa.mapping.live import Map
from apa.runtime.runner import inputs
from apa.scenarios.catalog import expand
from apa.ultrasonic import Echo


class Fusion(unittest.TestCase):
    def setUp(self):
        snap = inputs(expand("coverage")["partial"], "robust")
        self.p = snap["parameters"]
        self.rig = snap["config"]["rig"]
        self.m = Map(np.zeros(3))
        self.image = np.full((400, 400, 3), 170, np.uint8)
        self.valid = np.ones((400, 400), bool)
        self.slot = dict(
            center_m=[0, 5.5],
            corners_m=[[-1.5, 3], [1.5, 3], [1.5, 8], [-1.5, 8]],
            width_m=3,
            depth_m=5,
            occupancy="unknown",
            observations=5,
        )

    def run_map(self, n=5, echoes=()):
        fuse(
            self.m,
            [(self.image, self.valid)] * n,
            [np.zeros(3)] * n,
            self.m.grid,
            echoes,
            self.rig,
            self.p,
        )
        classify([self.slot], self.m, self.p["occupancy"])
        return self.slot["occupancy"]

    def test_occlusion_requires_positive_clearance(self):
        from apa.mapping.live import Map

        m = Map([0.0, 0.0, 0.0])
        m.recent[120, 200] = 100
        region = m.recent == 100
        mount = [0.0, 0.0, 1.58]

        def check(t, xyz):
            m.visibility(t, m.origin, np.array(xyz, float), mount, 0.14)
            return m.unconfirmed(region, 95, t)

        self.assertEqual(check(106, [[2, 0.01, 1.5]]), 1)
        self.assertEqual(check(107, [[8, 3, 1.4]]), 1)
        self.assertEqual(check(108, [[8, 0.05, 1.4]]), 0)
        self.assertEqual(m.unconfirmed(region, 95, 115), 1)

    def test_missing(self):
        self.valid[:] = False
        self.assertEqual(self.run_map(), "unknown")
        self.assertFalse((self.m.base[self.m.source != 3] == 1).any())

    def test_insufficient(self):
        self.assertEqual(self.run_map(2), "unknown")

    def test_half(self):
        self.valid[:, 310:] = False
        self.assertEqual(self.run_map(), "unknown")

    def test_projection(self):
        self.assertEqual(self.run_map(), "free")
        self.assertTrue(np.all((self.m.risk >= 0) & (self.m.risk <= 1)))

    def test_conflict(self):
        self.m.base[200, 300] = 2
        self.m.support[1, 200, 300] = 1
        self.assertNotEqual(self.run_map(), "free")
        self.assertEqual(self.m.cells(0)[200, 300], 2)

    def test_far_projection_stays_blocked(self):
        self.image[180:220, 328:350] = 30
        self.assertEqual(self.run_map(), "unknown")
        self.assertFalse(self.slot["range_supported"])
        self.assertEqual(self.m.base[200, 340], 2)

    def test_ground_conflict_cannot_release(self):
        self.image[170:230, 291:360] = 30
        self.m.support[0, 170:230, 265:300] = 5
        self.assertEqual(self.run_map(), "unknown")
        self.assertGreater(self.slot["entrance_hits"], 0)
        self.assertGreater(self.slot["entrance_ground_fraction"], 0.35)

    def test_direct_obstacle_at_back(self):
        self.m.base[190:210, 330:350] = 2
        self.m.support[1, 190:210, 330:350] = 4
        self.assertEqual(self.run_map(), "occupied")
        self.assertTrue(self.slot["range_supported"])

    def test_shadow(self):
        self.image[165:230, 265:285] = 30
        self.assertEqual(self.run_map(), "occupied")
        self.assertTrue(self.m.layers["occluded"][200, 330])
        self.assertEqual(self.m.base[200, 330], 0)

    def test_arc(self):
        p = self.p["ultrasonic"]
        cfg = self.p["fusion"]
        origin = np.zeros(3)

        def measure(status, d, pose):
            return beams(
                [(Echo("F4", 0, 0.01, d, 0.8, status), pose)],
                origin,
                self.m.grid,
                p,
                cfg,
            )

        a, b = measure("no_echo", None, origin)
        self.assertFalse(a.any() or b.any())
        a, b = measure("range", 1, origin)
        self.assertTrue(a.any() and b.any())
        self.assertTrue((a > 0).sum() > 20)
        c, _ = measure("range", 1, np.array([0.5, 0, 0]))
        self.assertTrue(np.allclose(np.roll(a, -10, axis=0), c))

    def test_occupied_veto(self):
        self.slot["occupancy"] = "occupied"
        self.assertEqual(self.run_map(), "occupied")

    def test_repeated_conflict(self):
        p = self.p["ultrasonic"]
        # 三颗不同探头指向同一局部区域，冲突弧不能直接标为空闲。
        pulses = []
        for key in ("F3", "F4", "F5"):
            a, b, z, yaw = p["mounts"][key]
            pulses.append(
                (Echo(key, 0, 0.01, 1, 0.8, "range"), np.array([3 - a, -b, 0.0]))
            )
        self.run_map(echoes=pulses)
        mask = self.m.layers["echo_arc"] >= 0.65
        self.assertTrue(mask.any())
        self.assertFalse((self.m.base[mask] == 1).any())

    def test_noisy_geometry(self):
        self.p["fusion"]["arc_m"] = -1
        with self.assertRaises(ValueError):
            self.run_map()

    def test_blind_spot(self):
        self.image[200:213, 271:280] = [30, 40, 175]
        self.assertEqual(self.run_map(), "occupied")

    def test_bright_patch_and_stripe(self):
        self.image[180:220, 290:330] = 245
        self.assertNotEqual(self.run_map(), "free")
        self.assertNotEqual(self.m.base[200, 300], 1)
        self.slot["occupancy"] = "unknown"
        self.image[:] = 170
        self.image[200:204, 260:360] = 245
        self.m = Map(np.zeros(3))
        self.assertEqual(self.run_map(), "free")

    def test_live_occluded(self):
        self.image[165:230, 265:285] = 30
        self.run_map()
        m = self.m
        xy = m.grid.metres(np.array([[330, 200]]))
        empty = np.empty((0, 2))
        before = m.snapshot(10)
        self.assertTrue(before.occluded[200, 330])
        m.add(11, m.origin, (xy, empty))
        after = m.snapshot(11)
        self.assertEqual(after.cells[200, 330], 0)
        self.assertEqual(after.version, before.version)
        m.add(12, m.origin, (empty, xy))
        hit = m.snapshot(12)
        self.assertGreater(hit.version, after.version)
        self.assertEqual(
            [
                getattr(hit, k)[200, 330]
                for k in (
                    "cells",
                    "risk",
                    "probability",
                    "source",
                    "uncertainty",
                    "occluded",
                )
            ],
            [2, 1, 1, 6, 0, False],
        )
        with self.assertRaises(ValueError):
            hit.cells[200, 330] = 0
        expired = m.snapshot(18)
        self.assertGreater(expired.version, hit.version)
        for key in (
            "cells",
            "probability",
            "source",
            "risk",
            "uncertainty",
            "occluded",
        ):
            np.testing.assert_array_equal(getattr(expired, key), getattr(before, key))

    def test_partial_is_reject_only(self):
        self.slot["reject_only"] = True
        self.assertEqual(self.run_map(), "unknown")

    def test_occluded_entry_geometry(self):
        from apa.perception.refine import occluded_candidates
        from apa.contracts import GridSpec

        grid = GridSpec(500, 500, 0.04)
        img = np.full((500, 500, 3), 155, np.uint8)
        img[248:253, 320:339] = 245
        img[318:323, 320:447] = 245
        img[248:323, 443:448] = 245
        views = [(img, np.ones(img.shape[:2], bool))] * 3
        rows = [dict(time_s=i * 0.1, pose=[0, 0, 0]) for i in range(3)]
        found = occluded_candidates(rows, views, grid, self.p, np.zeros(3), [])
        self.assertTrue(found and all(s["reject_only"] for s in found))
        self.assertFalse(
            occluded_candidates(rows, views, grid, self.p, np.zeros(3), found)
        )
        rows[-1]["time_s"] = 1.0
        self.assertFalse(
            occluded_candidates(rows, views, grid, self.p, np.zeros(3), [])
        )
