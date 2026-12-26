"""控制输入来自当前传感器。GPU 图像单独按帧号组装。"""
import queue
import carla
import numpy as np
from apa.adapters.carla_capture import attach_rig
from apa.configuration import intrinsic
from apa.contracts import Camera, Calibration, Frame, GroundModel


class Live:
    def __init__(self, st, cfg, scene, lidar):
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
        self.video = {}
        self.pending = {}
        self.hits = []
        self.fast = {}
        self.mount = lidar["mount_m"]

        def sensor(name, attrs, location, callback):
            bp = st.world.get_blueprint_library().find("sensor." + name)
            for k, x in attrs.items():
                bp.set_attribute(k, str(x))
            a = st.world.spawn_actor(
                bp, carla.Transform(carla.Location(*location)), attach_to=self.car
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

    def tick(self, throttle=0.0, brake=1.0, steer=0.0, reverse=False):
        self.car.apply_control(
            carla.VehicleControl(
                throttle=float(throttle),
                brake=float(brake),
                steer=float(steer),
                reverse=bool(reverse),
            )
        )
        tick = self.st.world.tick()
        group = [q.get(timeout=4) for q in self.fast.values()]
        if (
            any(a.frame != tick for a in group)
            or np.ptp([a.timestamp for a in group]) > 0.001
        ):
            raise RuntimeError("传感器不同步")
        fix, imu, scan = group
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
        return tick, fix, imu, xyz

    def image(self, tick):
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
