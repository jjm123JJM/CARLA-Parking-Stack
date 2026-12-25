"""CARLA 适配器。只采集同步数据，释放仿真资源后再由上层调用算法。"""
import queue
import time
import carla
import numpy as np
from apa.geometry import ground_points
from apa.storage import write_json

from apa.configuration import intrinsic
from apa.configuration import channels, check_native


def attach_rig(state, cfg, scene=None, spawn_index=0):
    world = state.world
    actors, listening = state.actors, state.listening
    cameras = {}
    rig = cfg["rig"]
    check_native(rig)
    sensors = channels(rig)
    library = world.get_blueprint_library()
    bp = library.find(rig["vehicle"])
    bp.set_attribute("role_name", "apa_surround")
    if scene:
        # 固定起点不依赖地图道路出生点；停车场通常没有现成 spawn point。
        start = scene["ego_spawn"]
        transform = carla.Transform(
            carla.Location(x=start["x"], y=start["y"], z=start["z"]),
            carla.Rotation(yaw=start["yaw_deg"]),
        )
    else:
        transform = world.get_map().get_spawn_points()[spawn_index]
    ego = world.try_spawn_actor(bp, transform)
    if ego is None:
        raise RuntimeError("出生点被占用")
    actors.append(ego)
    ego.apply_control(carla.VehicleControl(brake=1))
    for _ in range(60):
        world.tick()
    velocity = ego.get_velocity()
    if np.linalg.norm([velocity.x, velocity.y, velocity.z]) > 0.05:
        raise RuntimeError("车辆未静止")
    inbox = queue.Queue()
    mounts = {}
    for name, sensor in sensors.items():
        x, y, z, pitch, yaw, roll = sensor["mount"]
        width, height, fov = sensor["width"], sensor["height"], sensor["fov_deg"]
        bp = library.find("sensor.camera.rgb")
        for key, val in {
            "image_size_x": str(width),
            "image_size_y": str(height),
            "fov": str(fov),
            "sensor_tick": "0",
        }.items():
            bp.set_attribute(key, val)
        # 针孔模型要求无径向畸变，显式关闭相机畸变。
        bp.set_attribute("lens_k", "0")
        bp.set_attribute("lens_kcube", "0")
        # 固定曝光减少相机间亮度跳变；仍保留真实 RGB 渲染，未使用语义标签取色。
        bp.set_attribute("exposure_mode", "manual")
        if scene:
            # 停车场地面较亮，统一缩小光圈，避免白线附近大面积过曝。
            bp.set_attribute("fstop", str(scene.get("camera_fstop", 2.8)))
        mount = carla.Transform(
            carla.Location(x=x, y=y, z=z),
            carla.Rotation(pitch=pitch, yaw=yaw, roll=roll),
        )
        camera = world.spawn_actor(bp, mount, attach_to=ego)
        actors.append(camera)
        cameras[name] = camera
        mounts[name] = mount
        camera.listen(lambda image, n=name: inbox.put((n, image)))
        listening.append(camera)
    return ego, mounts, inbox


def capture(folder, state, cfg, scene=None, spawn_index=0):
    world = state.world
    rig = cfg["rig"]
    sensors = channels(rig)
    ego, mounts, inbox = attach_rig(state, cfg, scene, spawn_index)
    snapshots = {}
    frames = {}
    images = None
    # 按 frame ID 取各路交集，不用“各拿一张最新图”冒充同步。
    first = None
    for _ in range(90):
        frame = world.tick()
        snapshots[frame] = world.get_snapshot()
        if first is None:
            first = frame
        time.sleep(0.035)
        while not inbox.empty():
            name, image = inbox.get_nowait()
            if image.frame >= first + 15:
                frames.setdefault(image.frame, {})[name] = image
        common = [
            f for f, v in frames.items() if set(v) == set(sensors) and f in snapshots
        ]
        if common:
            chosen = max(common)
            images = frames[chosen]
            break
    if images is None:
        raise TimeoutError("未收到全部同帧图像")
    vehicle_snapshot = snapshots[chosen].find(ego.id)
    pose = vehicle_snapshot.get_transform()
    ref = {"x": pose.location.x, "y": pose.location.y, "yaw_deg": pose.rotation.yaw}
    local = cfg["fusion"]["ground"] == "local"
    plane = plane_residual = deviation = None
    ground_z = cfg["fusion"]["local_ground_z_m"]
    queries = []
    ground_labels = []
    if not local:
        heights = []
        queries = []
        surface_points = []
        ground_labels = scene.get("ground_labels", ["Roads"]) if scene else ["Roads"]
        for x, y in [
            (4, 0),
            (8, 0),
            (-4, 0),
            (-8, 0),
            (0, 4),
            (0, -4),
            (5, 4),
            (5, -4),
            (-5, 4),
            (-5, -4),
        ]:
            p = ground_points(np.array(float(x)), np.array(float(y)), ref, 0)
            hits = world.cast_ray(
                carla.Location(x=float(p[0]), y=float(p[1]), z=pose.location.z + 3),
                carla.Location(x=float(p[0]), y=float(p[1]), z=pose.location.z - 3),
            )
            record = [{"z": h.location.z, "label": str(h.label)} for h in hits]
            surface = [h["z"] for h in record if h["label"] in ground_labels]
            if surface:
                # 同一射线可能穿过多个物体，取允许标签中的最上层表面。
                top = max(surface)
                heights.append(top)
                surface_points.append([float(p[0]), float(p[1]), top])
            queries.append(
                {"x": x, "y": y, "world_xy": [float(p[0]), float(p[1])], "hits": record}
            )
        if not heights:
            raise RuntimeError("未查询到道路平面")
        ground_z = float(np.median(heights))
        deviation = float(np.max(np.abs(np.array(heights) - ground_z)))
        if deviation > 0.05 and not scene:
            raise RuntimeError("地面高度变化超过 5cm，不适用本版水平 IPM")
        plane = None
        plane_residual = None
        if scene:
            if len(surface_points) < 6:
                raise RuntimeError("有效地面采样不足，不能拟合停车场平面")
            points = np.array(surface_points)
            design = np.column_stack([points[:, :2], np.ones(len(points))])
            plane = np.linalg.lstsq(design, points[:, 2], rcond=None)[0]
            plane_residual = float(np.max(np.abs(design @ plane - points[:, 2])))
            if plane_residual > 0.02:
                raise RuntimeError("采样地面偏离平面超过 2cm，当前模型不适用")
    box = ego.bounding_box
    meta = {
        "frame": chosen,
        "snapshot_frame": snapshots[chosen].frame,
        "map": world.get_map().name,
        "reference": ref,
        "ego_to_world": pose.get_matrix(),
        "ground_z": ground_z,
        "ground_max_deviation_m": deviation,
        "terrain_queries": queries,
        "spawn_index": spawn_index,
        "reference_description": "CARLA Actor origin; NOT rear axle",
        "cameras": {},
        "box": {
            "matrix": carla.Transform(box.location, box.rotation).get_matrix(),
            "extent": [box.extent.x, box.extent.y, box.extent.z],
        },
    }
    if scene:
        meta["scene_name"] = scene["name"]
        meta["scene_config"] = scene["name"]
        meta["ground_plane"] = plane.tolist() if plane is not None else None
        meta["ground_plane_max_sample_residual_m"] = plane_residual
        meta["ground_labels"] = ground_labels
        meta["camera_fstop"] = scene.get("camera_fstop", 2.8)
    meta.update(
        source="carla",
        session=state.id,
        snapshot_time_s=snapshots[chosen].timestamp.elapsed_seconds,
        ground_source=cfg["fusion"]["ground"],
        rig=rig,
    )
    for name, image in images.items():
        width, height, fov = image.width, image.height, sensors[name]["fov_deg"]
        image.save_to_disk(str(folder / f"{name}_rgb.png"))
        meta["cameras"][name] = {
            "frame": image.frame,
            "simulation_time": image.timestamp,
            "camera_to_world": image.transform.get_matrix(),
            "mount_to_actor": mounts[name].get_matrix(),
            "K": intrinsic(width, height, fov),
            "horizontal_fov_deg": fov,
            "width": width,
            "height": height,
        }
    for camera_meta in meta["cameras"].values():
        camera_meta.update(lens_k=0, lens_kcube=0)
    # 保持固定前后左右顺序，方便查看权重来源图。
    meta["cameras"] = {n: meta["cameras"][n] for n in sensors}
    write_json(folder / "capture.json", meta)
    return folder
