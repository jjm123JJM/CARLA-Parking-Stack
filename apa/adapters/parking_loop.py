"""CARLA 低速控制回放：静态地图，仿真定位反馈，不使用人工车位标签。"""
import carla, cv2, time
import numpy as np
from apa.adapters.session import session
from apa.control import command


def run(folder, scene, origin, v, p, segments, images=None, offset_m=0.0):
    rows = []
    hits = []
    with session(folder, scene, p["dt"]) as st:
        w = st.world
        lib = w.get_blueprint_library()
        yaw = np.radians(origin["yaw_deg"])
        start = np.array([origin["x"], origin["y"]])
        spawn = start + offset_m * np.array([-np.sin(yaw), np.cos(yaw)])
        vehicle = w.spawn_actor(
            lib.find(v["vehicle"]),
            carla.Transform(
                carla.Location(*spawn, 0.8), carla.Rotation(yaw=origin["yaw_deg"])
            ),
        )
        st.actors.append(vehicle)
        collision = w.spawn_actor(
            lib.find("sensor.other.collision"), carla.Transform(), attach_to=vehicle
        )
        st.actors.append(collision)
        collision.listen(lambda ev: hits.append(ev.frame))
        st.listening.append(collision)
        if images is not None:
            # 俯视相机仅录制，不参与控制。
            bp = lib.find("sensor.camera.rgb")
            for key, val in dict(
                image_size_x=720,
                image_size_y=720,
                fov=76,
                exposure_mode="manual",
                fstop=4.0,
            ).items():
                bp.set_attribute(key, str(val))
            camera = w.spawn_actor(
                bp,
                carla.Transform(
                    carla.Location(origin["x"] - 3, origin["y"] + 2, 11.5),
                    carla.Rotation(pitch=-90, yaw=origin["yaw_deg"]),
                ),
            )
            st.actors.append(camera)

            def collect(im):
                bgr = np.frombuffer(im.raw_data, np.uint8).reshape(720, 720, 4)[
                    :, :, :3
                ]
                images[im.frame] = cv2.imencode(
                    ".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 91]
                )[1]

            camera.listen(collect)
            st.listening.append(camera)

        def drive(reverse, steer, throttle, brake):
            vehicle.apply_control(
                carla.VehicleControl(
                    reverse=reverse,
                    steer=float(steer),
                    throttle=float(throttle),
                    brake=float(brake),
                )
            )
            w.tick()

        def observe():
            t = vehicle.get_transform()
            rear = t.transform(carla.Location(x=v["rear_axle_x_m"]))
            c, s = np.cos(yaw), np.sin(yaw)
            xy = (np.array([rear.x, rear.y]) - start) @ np.array([[c, -s], [s, c]])
            a = np.radians(t.rotation.yaw) - yaw
            return (
                np.r_[xy, np.arctan2(np.sin(a), np.cos(a))],
                vehicle.get_velocity().length(),
            )

        for _ in range(60):
            drive(False, 0, 0, 1)
        status = "complete"
        for j, segment in enumerate(segments):
            reverse = segment["direction"] < 0
            pose, speed = observe()
            if speed > 0.03 or hits:
                status = "not_stopped"
                break
            steer = command(segment, pose, speed, p)["steer"]
            # 停稳后换挡和预转向，执行中不瞬移、不修改物理状态。
            for _ in range(20):
                drive(reverse, steer, 0, 1)
            for i in range(int(30 / p["dt"])):
                pose, speed = observe()
                cmd = command(segment, pose, speed, p)
                rows.append(
                    dict(
                        frame=w.get_snapshot().frame,
                        segment=j,
                        pose=pose.tolist(),
                        speed=speed,
                        gear=vehicle.get_control().gear,
                        **cmd,
                    )
                )
                if (
                    hits
                    or speed > 1.6
                    or abs(cmd["lateral"]) > 0.32
                    or cmd["remaining"] < -0.15
                ):
                    status = "abort"
                    break
                if cmd["remaining"] < 0.02 and speed < 0.015:
                    break
                drive(reverse, cmd["steer"], cmd["throttle"], cmd["brake"])
            else:
                status = "timeout"
            for _ in range(12):
                drive(reverse, 0, 0, 1)
            print(status, j, observe(), cmd, flush=True)
            if status != "complete":
                break
        pose, speed = observe()
        if images is not None and rows:
            end_frame = w.get_snapshot().frame
            for _ in range(12):
                if end_frame in images:
                    break
                w.tick()
                time.sleep(0.04)
            if end_frame not in images:
                raise RuntimeError("录制未完成")
    return dict(
        end_frame=end_frame if images is not None and rows else None,
        status=status,
        collisions=hits,
        rows=rows,
        final=pose.tolist(),
        speed=speed,
    )
