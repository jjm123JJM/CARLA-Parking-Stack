"""控制输入来自当前传感器。GPU 图像单独按帧号组装。"""
import queue
from apa.odometry import wheel_speed
import carla
import numpy as np
from apa.adapters.carla_capture import attach_rig
from apa.configuration import intrinsic
from apa.contracts import Camera, Calibration, Frame, GroundModel


class Live:
    injection = None

    def __init__(
        self,
        st,
        cfg,
        scene,
        lidar,
        uss,
        transport,
    ):
        self.st = st
        self.map_name = scene["map"]
        overview = scene.get("overview", [-4, -31, 13, 90])
        self.car, mounts, self.rgb = attach_rig(st, cfg, scene)
        self.rig = cfg["rig"]
        self.cal = {}
        for n, m in mounts.items():
            s = self.rig["sensors"][n]
            self.cal[n] = Calibration(
                np.array(intrinsic(s["width"], s["height"], s["fov_deg"])),
                np.array(m.get_matrix()),
            )
        self.wheels = None

        loc = carla.VehicleWheelLocation
        self.encoders = (loc.BL_Wheel, loc.BR_Wheel)
        self.front = (loc.FL_Wheel, loc.FR_Wheel)
        self.radii = (
            np.array([w.radius for w in self.car.get_physics_control().wheels[2:]])
            / 100.0
        )
        self.previous = self.pitch()
        self.video = {}
        self.pending = {}
        self.hits = []
        self.fast = {}
        self.mount = lidar["mount_m"]

        self.trace = []
        self.step_index = 0
        period = 1 / (cfg["rig"]["step_s"] * lidar["publish_hz"])
        self.period = round(period)
        if self.period < 1 or not np.isclose(self.period, period):
            raise ValueError("发布周期必须为仿真步长的整数倍")

        def sensor(name, attrs, location, callback, yaw=0):
            bp = st.world.get_blueprint_library().find("sensor." + name)
            for k, x in attrs.items():
                bp.set_attribute(k, str(x))
            a = st.world.spawn_actor(
                bp,
                carla.Transform(carla.Location(*location), carla.Rotation(yaw=yaw)),
                attach_to=self.car,
            )
            st.actors.append(a)
            a.listen(callback)
            st.listening.append(a)

        for n in ["other.gnss", "other.imu", "lidar.ray_cast"]:
            laser = n.startswith("lidar")
            self.fast[n] = queue.Queue()
            sensor(
                n,
                lidar["attributes"] if laser else {},
                self.mount if laser else [0, 0, 0],
                self.fast[n].put,
            )
        from apa.runtime.transport import Bus
        from apa.ultrasonic import Array

        self.bus = Bus(transport)
        self.array = Array(uss, cfg["rig"]["step_s"])
        self.probes = {}
        # 引擎批量返回局部交点与入射余弦。忽略后两列物体编号和类别。
        hz = round(1 / cfg["rig"]["step_s"])
        attrs = dict(
            range=uss["max_m"],
            channels=uss["rows"],
            rotation_frequency=hz,
            horizontal_fov=uss["horizontal_deg"],
            upper_fov=uss["vertical_deg"] / 2,
            lower_fov=-uss["vertical_deg"] / 2,
            points_per_second=hz * uss["columns"] * uss["rows"],
        )
        for key, (x, y, z, yaw) in uss["mounts"].items():
            q = queue.Queue()
            self.probes[key] = q
            # CARLA 水平扫描包含左端、不含右端，偏移半个采样间隔使波束对称。
            self.half_bin = uss["horizontal_deg"] / (2 * uss["columns"])
            sensor(
                "lidar.ray_cast_semantic",
                attrs,
                [x, y, z],
                q.put,
                yaw + self.half_bin,
            )
        # 独立俯视录像，相机不进入感知队列。
        import cv2

        bp = st.world.get_blueprint_library().find("sensor.camera.rgb")
        for k, value in dict(
            image_size_x=720,
            image_size_y=720,
            fov=79,
            exposure_mode="manual",
            fstop=4.0,
        ).items():
            bp.set_attribute(k, str(value))
        cam = st.world.spawn_actor(
            bp,
            carla.Transform(
                carla.Location(*overview[:3]),
                carla.Rotation(pitch=-90, yaw=overview[3]),
            ),
        )
        st.actors.append(cam)

        def video(im):
            bgr = np.frombuffer(im.raw_data, np.uint8).reshape(720, 720, 4)[:, :, :3]
            self.video[im.frame] = cv2.imencode(
                ".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 90]
            )[1]

        cam.listen(video)
        st.listening.append(cam)
        sensor("other.collision", {}, [0, 0, 0], lambda e: self.hits.append(e.frame))

    def fail_safe(self, evidence, p):
        # 感知或控制回调异常时不依赖定位链路，尽力维持制动直到清理。
        v = self.car.get_control()
        v.throttle = 0.0
        v.brake = 1.0
        self.car.apply_control(v)
        dt = self.rig["step_s"]
        cfg = p.get("driver", p["tracking"])
        stable = 0
        prev = self.car.get_location()
        for _ in range(round(cfg.get("stop_timeout_s", p["tracking"]["hold_s"]) / dt)):
            frame = self.st.world.tick()
            loc = self.car.get_location()
            speed = max(self.car.get_velocity().length(), loc.distance(prev) / dt)
            evidence["samples"].append(dict(frame=frame, speed_mps=speed))
            stable = stable + 1 if speed < p["tracking"]["stop_mps"] else 0
            if stable >= round(cfg.get("stable_s", p["tracking"]["settle_s"]) / dt):
                evidence["confirmed"] = True
                return
            prev = loc

    def pitch(self):
        return np.array([self.car.get_wheel_pitch_angle(i) for i in self.encoders])

    def chassis(self):
        # CARLA 前进时轮转角递减。低速下相邻帧变化小于半圈，按度解缠。
        current = self.pitch()
        speed = wheel_speed(self.previous, current, self.radii, self.rig["step_s"])
        self.previous = current
        steer = np.radians(
            np.mean([self.car.get_wheel_steer_angle(i) for i in self.front])
        )
        return (*speed, steer)

    def tick(self, throttle=0.0, brake=1.0, steer=0.0, reverse=False, parking=False):
        self.car.apply_control(
            carla.VehicleControl(
                throttle=float(throttle),
                brake=float(brake),
                steer=float(steer),
                # 泊车阶段预选一挡或倒挡，避免自动变速器空挡积累油门后突然接合。
                manual_gear_shift=parking,
                gear=(-1 if reverse else 1) if parking else 0,
                reverse=bool(reverse),
            )
        )
        tick = self.st.world.tick()
        # 以 IMU 为主时钟，GNSS 缺报不阻塞整条定位链路。过期定位包丢弃。
        group = [
            q.get(timeout=4) for name, q in self.fast.items() if name != "other.gnss"
        ]
        fixes = self.fast["other.gnss"]
        fix = None
        while True:
            try:
                item = fixes.get(timeout=0.02)
            except queue.Empty:
                break
            if item.frame >= tick:
                fix = item
                break
        if fix is not None:
            group.insert(0, fix)
        if (
            any(a.frame != tick for a in group)
            or np.ptp([a.timestamp for a in group]) > 0.001
        ):
            raise RuntimeError("传感器不同步")
        imu, scan = group[1:] if fix is not None else group
        xyz = (
            np.frombuffer(scan.raw_data, np.float32).reshape(-1, 4)[:, :3] + self.mount
        )
        if len(xyz) < 100 or not np.isfinite(xyz).all():
            raise ValueError("无有效点云")
        while not self.rgb.empty():
            name, img = self.rgb.get_nowait()
            self.pending.setdefault(img.frame, {})[name] = img
        if len(self.pending) > 10:
            raise RuntimeError("图像积压")
        fix, imu, xyz = self.transmit(tick, fix, imu, xyz)
        return tick, fix, imu, xyz

    def transmit(self, tick, fix, imu, xyz):
        from dataclasses import asdict

        now = imu.timestamp
        bus = self.bus
        bus.send("nav", tick, now, (fix, imu, self.chassis()))
        emit = self.step_index % self.period == 0
        if emit:
            if self.injection:
                xyz = self.injection.alter("lidar", tick, xyz)
            bus.send("lidar", tick, now, xyz)
        clouds = {}
        for key, q in self.probes.items():
            sample = q.get(timeout=4)
            if sample.frame != tick or abs(sample.timestamp - now) > 0.001:
                raise RuntimeError("USS 采样失步")
            raw = np.frombuffer(sample.raw_data, np.float32).reshape(-1, 6)
            a = np.deg2rad(self.half_bin)
            c, s = np.cos(a), np.sin(a)
            clouds[key] = (
                raw[:, :3] @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]),
                raw[:, 3],
            )
        for echo in self.array.group(self.step_index, now, clouds):
            if self.injection:
                echo = self.injection.alter("uss/" + echo.sensor_id, tick, echo)
            bus.send("uss/" + echo.sensor_id, tick, now, echo, echo.receive_s)
        self.step_index += 1
        img = self._image(tick)
        if img is not None and self.injection:
            img = self.injection.alter("camera", tick, img)
        if img is not None:
            bus.send("camera", img.frame, img.snapshot_time_s, img, now)
        delivered = bus.advance(now)
        self.arrived = delivered
        nav = bus.latest("nav")
        summary = dict(frame=tick, time=now, messages=[])
        for m in delivered:
            info = dict(
                topic=m.topic,
                frame=m.frame,
                seq=m.sequence,
                sample=m.sampled,
                arrival=m.arrival,
            )
            if m.topic.startswith("uss/"):
                info.update(asdict(m.value))
            if m.topic == "lidar":
                a = m.value - self.mount
                az = np.degrees(np.arctan2(a[:, 1], a[:, 0]))
                info.update(
                    count=len(a),
                    az_min=float(az.min()) if len(a) else None,
                    az_max=float(az.max()) if len(a) else None,
                )
            summary["messages"].append(info)
        self.trace.append(summary)
        if nav is None or nav.frame != tick:
            self.car.apply_control(carla.VehicleControl(brake=1.0))
            raise RuntimeError("定位超时，制动退出")
        fix, imu, self.wheels = nav.value
        return (fix, imu, xyz if emit else np.empty((0, 3)))

    def image(self, tick):
        return self.bus.paired(historical=True)

    def _image(self, tick):
        ids = [k for k, b in self.pending.items() if set(b) == set(self.cal)]
        if not ids:
            return None
        key = max(ids)
        if tick - key > 6:
            raise RuntimeError("图像超时")
        group = self.pending[key]
        self.pending = {k: b for k, b in self.pending.items() if k > key}
        cams = {
            n: Camera(
                np.frombuffer(a.raw_data, np.uint8)
                .reshape(a.height, a.width, 4)[:, :, :3]
                .copy(),
                key,
                a.timestamp,
                self.cal[n],
            )
            for n, a in group.items()
        }
        box = np.eye(4)
        box[:3, 3] = self.rig["body_center"]
        return Frame(
            key,
            cams,
            dict(matrix=box, extent=self.rig["body_extent"]),
            GroundModel("local", 0),
            session=self.st.id,
            snapshot_time_s=next(iter(group.values())).timestamp,
        )
