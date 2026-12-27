import json, unittest
from apa.runtime.transport import Bus
from apa.runtime.runner import inputs
from apa.runtime.mission import Mission
from apa.scenarios.catalog import expand
from apa.ultrasonic import Array
from apa.diagnostics.sensors import scene
from apa.storage import ROOT, read


class Sensors(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(read(ROOT / "config/ultrasonic.json"))
        self.a = Array(self.cfg, 0.05)
        self.p = json.loads(read(ROOT / "config/transport.json"))
        self.b = Bus(self.p)

    def test_profiles(self):
        case = expand("coverage")["partial"]
        for rig in ("production", "surround", "dense", "roof"):
            p = inputs(case, "robust", rig=rig)["parameters"]
            self.assertEqual(p["nearfield"]["enabled"], rig == "dense")
            self.assertEqual("ultrasonic" in p, rig in ("production", "surround"))
            self.assertEqual(
                p["occupancy"]["lidar"]["attributes"].get("horizontal_fov", 360),
                120 if rig == "production" else 360,
            )

    def test_geometry(self):
        for kind, d, status in [
            ("ground", 0, "no_echo"),
            ("wall", 0.02, "blind"),
            ("wall", 0.1, "presence"),
            ("pole", 2, "range"),
            ("curb", 1, "range"),
        ]:
            e = self.a.measure("F1", 0, *scene(self.cfg, kind, d))
            self.assertEqual(e.status, status)
            self.assertEqual(e.distance_m is None, status != "range")
        e = self.a.measure("F2", 0, *scene(self.cfg, "wall", 2))
        self.assertAlmostEqual(e.distance_m, 2, delta=0.04)
        self.assertAlmostEqual(e.receive_s, 4 / self.a.speed, delta=0.00012)

    def test_group(self):
        p = self.cfg
        p["crosstalk_probability"] = 1
        p["failed"] = ["R6"]
        clouds = {k: scene(p, "ground", 0) for k in p["mounts"]}
        echoes = [e for i in range(4) for e in self.a.group(i, i * 0.05, clouds)]
        self.assertCountEqual([e.sensor_id for e in echoes], list(clouds))
        for e in echoes:
            self.assertEqual(e.status, "fault" if e.sensor_id == "R6" else "range")
        with self.assertRaises(ValueError):
            Array(p, 0.01)

    def test_latency(self):
        b = self.b
        b.send("lidar", 4, 1, 42)
        self.assertFalse(b.advance(1))
        self.assertEqual(b.advance(1.05)[0].value, 42)
        stamp = b.stamp(2)
        self.assertTrue(stamp.valid(2, 1.1))
        self.assertFalse(stamp.valid(3, 1.1))
        self.assertFalse(stamp.valid(2, 2))
        b.advance(1.2)
        self.assertIsNone(b.latest("lidar"))
        with self.assertRaises(ValueError):
            b.advance(1)
        with self.assertRaises(ValueError):
            b.send("nav", 1, 1, 0, 0.5)

    def test_loss_late_overflow(self):
        b = self.b
        self.p["capacity"] = 1
        b.send("nav", 1, 0, 1)
        b.send("nav", 2, 0.01, 2)
        b.advance(0.02)
        b.send("nav", 1, 0, 1)
        b.advance(0.03)
        b.send("nav", 3, 0.04, 3)
        b.advance(0.2)
        self.p["channels"]["nav"]["loss"] = 1
        b.send("nav", 4, 0.2, 4)
        for k in ("lost", "overflow", "expired", "late"):
            self.assertEqual(b.stats[k], 1)

    def test_lidar_late(self):
        b = self.b
        b.send("camera", 1, 0, "first")
        b.send("camera", 2, 0.05, "second")
        b.send("lidar", 1, 0, 123, 0.09)
        b.advance(0.08)
        self.assertIsNone(b.paired())
        b.advance(0.11)
        self.assertEqual(b.paired(), "first")
        self.assertIsNone(b.paired())
        b.advance(0.4)
        self.assertIsNone(b.paired())

    def test_guard(self):
        m = Mission.__new__(Mission)
        m.params = dict(ultrasonic=self.cfg)
        m.bus = b = self.b
        for topic in ("nav", "lidar", "camera"):
            b.send(topic, 1, 0, 1)
        for k in self.cfg["mounts"]:
            e = self.a.measure(k, 0, *scene(self.cfg, "ground", 0))
            b.send("uss/" + k, 1, 0, e, e.receive_s)
        b.advance(0.01)
        self.assertFalse(m.sensors_ready())
        b.advance(0.04)
        self.assertTrue(m.sensors_ready())
        e = self.a.measure("F1", 0.04, *scene(self.cfg, "wall", 0.17))
        b.send("uss/F1", 2, 0.04, e, e.receive_s)
        b.advance(0.055)
        self.assertFalse(m.sensors_ready())

    def test_reconstruction_only(self):
        b = self.b
        b.send("lidar", 1, 0, 123)
        b.send("camera", 1, 0, "image", 0.17)
        b.advance(0.05)
        b.advance(0.2)
        self.assertIsNone(b.latest("lidar"))
        self.assertIsNone(b.paired())
        self.assertEqual(b.paired(historical=True), "image")
        b.send("lidar", 2, 0.21, 123)
        b.send("camera", 2, 0.22, "image")
        b.advance(0.25)
        self.assertIsNone(b.paired(historical=True))

    def test_pose_contract(self):
        import numpy as np
        from apa.localization import PoseHistory, transform_xy
        from apa.perception.refine import aligned_rows, at_origin

        h = PoseHistory(2)
        a = np.array([0.5, 0.7, 0.12])
        z = np.zeros(3)
        h.add(1, 0, a)
        h.add(2, 0.05, z)
        with self.assertRaises(ValueError):
            h.at(1, 0.02)
        q = np.array([[0, 3], [3, 3], [3, 8], [0, 8]])
        r = transform_xy(q, z, a)
        rows = [
            dict(
                frame=i,
                time_s=i * 0.05,
                pose=h.at(i + 1, i * 0.05).tolist(),
                slots=[dict(track_id=1, corners_m=box, score=1)],
            )
            for i, box in enumerate([r, q])
        ]
        aligned = list(aligned_rows(rows, {"history_frames": 5}))[-1][1]
        np.testing.assert_allclose(aligned[1][1], q, atol=1e-10)
        np.testing.assert_allclose(
            at_origin(rows[0]["slots"], rows[:1], z)[0]["corners_m"], q, atol=1e-10
        )
        h.add(3, 0.1, z)
        with self.assertRaises(ValueError):
            h.at(1, 0)
        with self.assertRaises(ValueError):
            h.add(2, 0.2, z)

    def test_plan_validation(self):
        import numpy as np
        from types import SimpleNamespace
        from apa.runtime.tracking import renew
        from apa.mapping.live import Map

        b = self.b
        b.advance(0)
        m = SimpleNamespace(
            bus=b,
            map=Map(np.zeros(3)),
            poses=SimpleNamespace(version=1),
            t=0,
            stamp=b.stamp(0, 1, 1),
            plan_id=1,
            sensors_ready=lambda: True,
        )
        mask = np.zeros_like(m.map.base, dtype=bool)
        mask[200, 200] = True
        m.map.base[:] = 1
        b.advance(1)
        self.assertFalse(renew(m, mask))
        m.poses.version = 2
        self.assertTrue(renew(m, mask))
        m.map.recent[200, 200] = 1
        m.t = 1
        m.map.active(1)
        m.poses.version = 3
        self.assertFalse(renew(m, mask))
        m.plan_id = 2
        self.assertFalse(renew(m, mask))
