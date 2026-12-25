"""低速直行实验。按快照编号配对延迟返回的相机，完整记录每一步。"""
import math
import time
import numpy as np
import carla
from apa.adapters.carla_capture import attach_rig
from apa.configuration import intrinsic
from apa.storage import write_json, save_image


def record(folder, state, cfg, scene, drive, *, lidar=None):
    world = state.world
    vehicle, mounts, inbox = attach_rig(state, cfg, scene)
    collision = world.spawn_actor(
        world.get_blueprint_library().find("sensor.other.collision"),
        carla.Transform(),
        attach_to=vehicle,
    )
    state.actors.append(collision)
    hits = []
    collision.listen(lambda e: hits.append(e.frame))
    state.listening.append(collision)
    period = cfg["rig"]["step_s"]
    origin = vehicle.get_transform()
    start = origin.location
    forward = origin.get_forward_vector()
    sensors = cfg["rig"]["sensors"]
    if lidar:
        # 旋转一周对应一个同步步，按同一帧号与相机配对。
        if not math.isclose(period * lidar["attributes"]["rotation_frequency"], 1):
            raise ValueError("雷达转速与同步步长不符")
        bp = world.get_blueprint_library().find("sensor.lidar.ray_cast")
        for key, value in lidar["attributes"].items():
            bp.set_attribute(key, str(value))
        mount = carla.Transform(carla.Location(*lidar["mount_m"]))
        laser = world.spawn_actor(bp, mount, attach_to=vehicle)
        state.actors.append(laser)
        laser.listen(lambda scan: inbox.put(("lidar", scan)))
        state.listening.append(laser)
        sensors = {**sensors, "lidar": lidar}
    calibration = {}
    for name, mount in mounts.items():
        s = sensors[name]
        calibration[name] = dict(
            mount_to_actor=mount.get_matrix(),
            K=intrinsic(s["width"], s["height"], s["fov_deg"]),
        )
    # 预热曝光。行驶控制基于当前仿真状态，不基于滞后的图像回调。
    for _ in range(20):
        world.tick()
    records = []
    pending = {}
    first = None
    braking = False
    stopped = 0
    speed = 0.0
    way = 0.0
    for k in range(math.ceil(drive["max_time_s"] / period)):
        braking |= way >= drive["brake_at_m"]
        error = drive["speed_mps"] - speed
        throttle = 0 if braking else float(np.clip(0.16 + 0.32 * error, 0, 0.45))
        brake = 0.42 if braking else float(np.clip(-0.25 * error, 0, 0.25))
        if k < 5:
            throttle, brake = 0, 1
        vehicle.apply_control(carla.VehicleControl(throttle=throttle, brake=brake))
        tick = world.tick()
        snap = world.get_snapshot()
        if snap.frame != tick:
            raise RuntimeError("存在其他时钟控制器")
        if first is None:
            first = tick
        actor = snap.find(vehicle.id)
        pose = actor.get_transform()
        speed = actor.get_velocity().length()
        delta = pose.location - start
        way = delta.x * forward.x + delta.y * forward.y
        lateral = delta.y * forward.x - delta.x * forward.y
        if hits or abs(lateral) > 0.45 or speed > 3 or way > 9:
            raise RuntimeError("碰撞、偏航或速度/距离超过实验边界")
        records.append(
            dict(
                frame=tick,
                time=snap.timestamp.elapsed_seconds,
                speed=speed,
                way=way,
                lateral=lateral,
                x=pose.location.x,
                y=pose.location.y,
                z=pose.location.z,
                yaw_deg=pose.rotation.yaw,
                pitch=pose.rotation.pitch,
                roll=pose.rotation.roll,
                throttle=throttle,
                brake=brake,
                phase="hold" if k < 5 else "brake" if braking else "drive",
            )
        )
        stopped = stopped + 1 if braking and speed < 0.03 else 0
        # GPU 回调可能比世界状态晚几步，严格按编号分组，绝不替补缺帧。
        while not inbox.empty():
            name, img = inbox.get_nowait()
            if img.frame >= first:
                pending.setdefault(img.frame, {})[name] = img
        flush(folder, records, pending, sensors)
        if len(pending) > 12:
            raise TimeoutError("多相机积压")
        if stopped >= 6:
            break
    if stopped < 6:
        raise RuntimeError("限定时间内未完成行驶和停车")
    # 最后一帧仍在渲染时继续推进空闲步，额外步不计入实验。
    for _ in range(12):
        if all("times" in s for s in records):
            break
        world.tick()
        time.sleep(0.045)
        while not inbox.empty():
            n, img = inbox.get_nowait()
            if first <= img.frame <= tick:
                pending.setdefault(img.frame, {})[n] = img
        flush(folder, records, pending, sensors)
    if hits or not all("times" in s for s in records):
        raise RuntimeError("有碰撞或同步数据不完整")
    write_json(
        folder / "sequence.json",
        dict(
            session=state.id,
            config=cfg,
            scene=scene,
            drive=drive,
            lidar=lidar,
            calibration=calibration,
            frames=records,
            collisions=hits,
        ),
    )


def flush(folder, records, pending, sensors):
    for row in records:
        frame = row["frame"]
        group = pending.get(frame)
        if group is None or set(group) != set(sensors):
            continue
        row["times"] = {n: img.timestamp for n, img in group.items()}
        sub = folder / str(frame)
        sub.mkdir()
        for n, img in group.items():
            if n == "lidar":
                np.save(
                    sub / "lidar.npy",
                    np.frombuffer(img.raw_data, np.float32).reshape(-1, 4),
                )
                continue
            bgr = np.frombuffer(img.raw_data, np.uint8).reshape(
                img.height, img.width, 4
            )[:, :, :3]
            # PNG 无损保存，四路原始输入可脱离服务器重放。
            save_image(sub / f"{n}.png", bgr)
        del pending[frame]
