import json
import os
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
from apa.adapters.projection import Receiver
from apa.odometry import Odometry, point_covariance, wheel_speed
from apa.runtime.mission import Mission


class OdometryTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(Path("config/localization.json").read_text())
        self.vehicle = json.loads(Path("config/vehicles/model3.json").read_text())

    def make(self, **kwargs):
        cfg = dict(self.cfg, **kwargs)
        return Odometry(Receiver(lambda f: f.xy, cfg), self.vehicle, cfg)

    def step(self, nav, i, ax=0, wheel=0, yaw=0):
        t = i * 0.05
        imu = NS(
            timestamp=t,
            compass=yaw + np.pi / 2,
            accelerometer=NS(x=ax, y=0),
            gyroscope=NS(z=0),
        )
        return nav.update(NS(timestamp=t, xy=np.zeros(2)), imu, (wheel, wheel, 0.0))

    def test_outage_and_recovery(self):
        for profile, status in [("outage", "missing"), ("multipath", "rejected")]:
            nav = self.make(profile=profile, fault_window_s=[1, 3])
            for i in range(61):
                self.step(nav, i)
                if i % 4 == 0 and 20 <= i < 60:
                    self.assertEqual(nav.diagnostic["gnss"], status)
                self.assertGreaterEqual(np.linalg.eigvalsh(nav.p).min(), -1e-12)
            self.assertEqual(nav.diagnostic["gnss"], "accepted")
            self.assertLess(np.linalg.norm(nav.x[:2]), 0.05)

    def test_reverse_slip_and_lock(self):
        nav = self.make(gnss_period_frames=100)
        for i in range(18):
            self.step(nav, i, ax=10000 if i == 1 else 0)
        origin = nav.x.copy()
        self.step(nav, 18, -1, -0.05)
        self.assertTrue(nav.diagnostic["wheel_used"])
        self.step(nav, 19, 0, -2)
        self.assertFalse(nav.diagnostic["wheel_used"])
        pose, speed = self.step(nav, 20)
        self.assertFalse(nav.diagnostic["wheel_used"])
        self.assertGreater(speed, 0.04)
        self.assertLess(pose[0], origin[0])
        self.assertLess(nav.x[3], 0)

    def test_encoder_sign_and_wrap(self):
        np.testing.assert_allclose(
            wheel_speed(np.array([-179, 179]), np.array([179, -179]), 0.37, 0.05),
            np.radians([2, -2]) * 0.37 / 0.05,
        )

    def test_rear_geometry_and_modes(self):
        nav = self.make()
        nav.previous_wheel = -0.75
        drive = dict(brake=0, reverse=True, throttle=0.2)
        half = self.cfg["rear_track_m"] * 0.1
        v, source = nav.rolling(-0.75 + half, -0.75 - half, 0.2, drive)
        self.assertEqual(source, "calibrated")
        self.assertAlmostEqual(v, -0.62, delta=0.02)
        self.assertEqual(
            nav.rolling(-0.75 + half, -0.75 - half, -0.2, drive)[1], "differential"
        )
        for key, value, expected in [
            ("brake", 0.2, "braking"),
            ("throttle", 0, "coast"),
            ("reverse", False, "uncalibrated"),
        ]:
            self.assertEqual(
                nav.rolling(-0.75, -0.75, 0, {**drive, key: value})[1], expected
            )
        nav.previous_wheel = -0.07
        self.assertIsNone(nav.rolling(-0.07, -0.07, 0, drive)[0])

    def test_reacquisition_keeps_gate_and_limits_jump(self):
        nav = self.make()
        self.step(nav, 0)
        nav.p[:2, :2] = np.eye(2) * 0.01
        before = nav.x.copy()
        self.assertFalse(
            nav.correct([0, 1], np.array([1.0, 0]), 0.025, 9.21, recovery=True)
        )
        np.testing.assert_array_equal(before, nav.x)
        self.assertTrue(
            nav.correct([0, 1], np.array([0.1, 0]), 0.025, 9.21, recovery=True)
        )
        self.assertTrue(0 < nav.x[0] - before[0] <= 0.05)
        self.assertGreaterEqual(np.linalg.eigvalsh(nav.p).min(), -1e-12)

    def test_stamp_and_yaw_wrap(self):
        nav = self.make()
        self.step(nav, 0, yaw=np.pi - 0.001)
        self.step(nav, 1, yaw=-np.pi + 0.001)
        self.assertLess(abs(abs(nav.x[2]) - np.pi), 0.002)
        for i in (1, 5):
            with self.assertRaises(ValueError):
                self.step(nav, i)
        with self.assertRaises(ValueError):
            self.step(nav, 2, wheel=np.nan)

    def test_covariance_and_inhibit(self):
        p = np.diag([0.01, 0.01, 0.04, 0, 0])
        np.testing.assert_allclose(
            point_covariance(p, 0, [2, 0]), np.diag([0.01, 0.17])
        )
        mission = NS(nav=NS(sigma=0.16), params={"localization": self.cfg}, bus=None)
        self.assertFalse(Mission.sensors_ready(mission))
        self.assertEqual(mission.inhibit, "LOCALIZATION_UNRELIABLE")
        mission.nav.sigma = 0.01
        self.assertTrue(Mission.sensors_ready(mission))

    def test_receiver_without_raw_fix(self):
        receiver = Receiver(lambda f: f.xy, self.cfg)
        self.assertEqual(receiver(None, 0), (None, "missing"))
        for i in range(1, 4):
            self.assertEqual(receiver(None, i * 0.05), (None, "skipped"))
        with self.assertRaises(ValueError):
            receiver(NS(timestamp=0), 0.2)

    def test_moving_during_calibration(self):
        nav = self.make()
        self.step(nav, 0)
        self.step(nav, 1)
        with self.assertRaises(ValueError):
            self.step(nav, 2, wheel=0.3)

    @unittest.skipUnless(os.environ.get("APA_REQUIRE_REPLAY") == "1", "本地定位回放")
    def test_replay(self):
        count = 0
        for name in (
            "online",
            "online-outage",
            "online-multipath",
            *(
                f"trials/wheel-{case}-{mode}"
                for case in ("stationary", "partial")
                for mode in ("nominal", "outage", "multipath")
            ),
        ):
            folder = Path("results") / name
            if not (folder / "telemetry.json").exists():
                continue
            snapshot = json.loads((folder / "inputs.json").read_text(encoding="utf8"))
            if snapshot.get("schema") != 1:
                continue
            # 直接消费当时记录的观测，重放时不读取仿真真值。
            nav = Odometry(
                lambda row, t: (
                    None if row["xy"] is None else np.array(row["xy"]),
                    row["gnss"],
                ),
                snapshot["config"]["rig"],
                snapshot["parameters"]["localization"],
            )
            for row in json.loads(
                (folder / "telemetry.json").read_text(encoding="utf8")
            )["log"]:
                r = row["localization"]
                imu = NS(
                    timestamp=r["stamp_s"],
                    compass=r["yaw_rad"] + np.pi / 2,
                    gyroscope=NS(z=r["gyro_rad_s"]),
                    accelerometer=NS(x=r["ax_mps2"], y=r["ay_mps2"]),
                )
                pose, speed = nav.update(
                    r, imu, (*r["wheels_mps"], r["steer_rad"]), row["control"]
                )
                np.testing.assert_allclose(pose, row["pose"], atol=1e-8, rtol=0)
                self.assertAlmostEqual(speed, row["speed"], places=8)
                self.assertAlmostEqual(nav.sigma, r["corner_sigma_m"], places=8)
                count += 1
        if count == 0:
            self.skipTest("无定位数据")
