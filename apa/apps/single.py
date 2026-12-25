"""Capture a matched RGB/pose sample and generate planar BEV. No manual files used."""
import argparse
from apa.storage import experiment
from apa.contracts import GridSpec
import json
from pathlib import Path
import queue
import time


import cv2
import numpy as np


from apa.storage import ROOT, save_image, write_json
from apa.geometry import AXES, ground_points, project


def render(folder, metadata):
    rgb = cv2.imread(str(folder / "rgb.png"))
    if rgb is None:
        raise FileNotFoundError(folder / "rgb.png")
    h, w = rgb.shape[:2]
    K = np.array(metadata["K"])
    camera_matrix = np.array(metadata["camera_to_world"])
    inverse = np.linalg.inv(camera_matrix)
    ref = metadata["reference"]
    z = metadata["ground_z_m"]
    spec = GridSpec(480, 480, 0.025, center_x_m=10)
    rows, cols, resolution = spec.height, spec.width, spec.resolution_m
    xx, yy = spec.mesh()
    world = ground_points(xx, yy, ref, z).reshape(4, -1)
    uv, depth = project(world, inverse, K)
    valid = (
        (depth > 1e-6) & (uv[0] >= 0) & (uv[0] < w - 1) & (uv[1] >= 0) & (uv[1] < h - 1)
    )
    maps = [np.where(valid, c, -1).reshape(rows, cols).astype(np.float32) for c in uv]
    bev = cv2.remap(rgb, *maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
    save_image(folder / "bev.png", bev)
    save_image(
        folder / "valid_projection.png",
        valid.reshape(rows, cols).astype(np.uint8) * 255,
    )
    annotated = bev.copy()
    for forward in range(4, 17):
        r = int(spec.pixels([forward, 0])[1])
        r = max(0, min(rows - 1, r))
        cv2.line(annotated, (0, r), (cols - 1, r), (80, 100, 80), 1)
        cv2.putText(
            annotated,
            f"{forward}m",
            (4, max(14, r - 2)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            (255, 255, 255),
            1,
        )
    for right in range(-6, 7):
        c = max(0, min(cols - 1, int(spec.pixels([0, right])[0])))
        cv2.line(annotated, (c, 0), (c, rows - 1), (80, 100, 80), 1)
    cv2.arrowedLine(annotated, (240, 450), (240, 390), (0, 0, 255), 2)
    cv2.putText(
        annotated,
        "forward +x; right +y",
        (120, 475),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (255, 255, 255),
        1,
    )
    save_image(folder / "bev_grid.png", annotated)

    # 数学往返自检，不能当作独立的真实测量精度。
    ray_optical = np.linalg.solve(K, np.vstack([uv, np.ones(uv.shape[1])]))
    ray_world = camera_matrix[:3, :3] @ AXES.T @ ray_optical
    origin = camera_matrix[:3, 3:4]
    scales = (z - origin[2, 0]) / ray_world[2]
    recovered = origin + ray_world * scales
    error = np.linalg.norm(recovered[:, valid] - world[:3, valid], axis=0)
    result = {
        "rows": rows,
        "cols": cols,
        "metres_per_pixel": resolution,
        "forward_range_m": [4, 16],
        "right_range_m": [-6, 6],
        "valid_projection_fraction": float(valid.mean()),
        "algebraic_roundtrip_max_m": float(error.max()),
        "limitations": [
            "planar ground",
            "Actor origin, not rear axle",
            "projection mask is NOT visibility/free space",
            "objects above ground stretch; no obstacle detection",
        ],
    }
    write_json(folder / "bev_report.json", result)
    return result


def capture(args):
    target = (
        ROOT / "results" / "single_bev" / f"pitch{args.pitch:g}_spawn{args.spawn_index}"
    )
    with experiment(target) as folder:
        _capture(args, folder, target)
    (target.parent / "validation_report.json").unlink(missing_ok=True)
    print(target)


def _capture(args, folder, target):
    import carla

    from apa.adapters.session import session
    from apa.configuration import settings, intrinsic

    rig = settings()["rig"]
    with session(folder, step=rig["step_s"]) as state:
        world, client, original, actors = (
            state.world,
            state.client,
            state.original,
            state.actors,
        )
        library = world.get_blueprint_library()
        bp = library.find(rig["vehicle"])
        bp.set_attribute("role_name", "apa_bev_experiment")
        spawn_points = world.get_map().get_spawn_points()
        vehicle = world.try_spawn_actor(bp, spawn_points[args.spawn_index])
        if vehicle is None:
            raise RuntimeError("Selected spawn point occupied.")
        actors.append(vehicle)
        vehicle.apply_control(carla.VehicleControl(brake=1.0))
        for _ in range(60):
            world.tick()
        velocity = vehicle.get_velocity()
        if np.linalg.norm([velocity.x, velocity.y, velocity.z]) > 0.05:
            raise RuntimeError("Vehicle not stationary after settling.")
        bp = library.find("sensor.camera.rgb")
        for key, value in {
            "image_size_x": "1280",
            "image_size_y": "720",
            "fov": "90",
            "sensor_tick": "0",
        }.items():
            bp.set_attribute(key, value)
        mount = carla.Transform(
            carla.Location(x=1.5, z=1.6), carla.Rotation(pitch=args.pitch)
        )
        camera = world.spawn_actor(bp, mount, attach_to=vehicle)
        actors.append(camera)
        inbox = queue.Queue()
        camera.listen(inbox.put)
        state.listening.append(camera)
        # 按 frame ID 配对图像和车辆快照，避免时间错配。
        snapshots = {}
        image = None
        for step in range(40):
            frame = world.tick()
            snapshots[frame] = world.get_snapshot()
            time.sleep(0.02)
            while not inbox.empty():
                candidate = inbox.get_nowait()
                if candidate.frame in snapshots and step >= 12:
                    image = candidate
            if image is not None:
                break
        if image is None:
            raise TimeoutError("No RGB image with a matching world snapshot.")
        ego_snapshot = snapshots[image.frame].find(vehicle.id)
        ego = ego_snapshot.get_transform()
        ref = {
            "x": ego.location.x,
            "y": ego.location.y,
            "yaw_deg": ego.rotation.yaw,
            "description": "Actor origin projected onto horizontal ground, NOT rear axle",
        }
        # Independent server collision-ray queries sample terrain height.
        terrain = []
        for x in (5.0, 8.0, 12.0, 15.0):
            for y in (-3.0, 0.0, 3.0):
                p = ground_points(np.array(x), np.array(y), ref, 0)
                hits = world.cast_ray(
                    carla.Location(x=float(p[0]), y=float(p[1]), z=ego.location.z + 3),
                    carla.Location(x=float(p[0]), y=float(p[1]), z=ego.location.z - 3),
                )
                terrain.append(
                    {
                        "forward_m": x,
                        "right_m": y,
                        "hits": [
                            {"z_m": hit.location.z, "label": str(hit.label)}
                            for hit in hits
                        ],
                    }
                )
        road_heights = [
            h["z_m"] for p in terrain for h in p["hits"] if h["label"] == "Roads"
        ]
        if not road_heights:
            raise RuntimeError(
                "No road collision-ray hits; cannot establish this experiment ground plane."
            )
        ground_z = float(np.median(road_heights))
        metadata = {
            "frame": image.frame,
            "snapshot_frame": snapshots[image.frame].frame,
            "simulation_time_s": image.timestamp,
            "map": world.get_map().name,
            "client_version": client.get_client_version(),
            "server_version": client.get_server_version(),
            "camera_to_world": image.transform.get_matrix(),
            "ego_to_world": ego.get_matrix(),
            "mount_to_actor": mount.get_matrix(),
            "reference": ref,
            "ground_z_m": ground_z,
            "ground_max_deviation_m": float(
                np.max(np.abs(np.array(road_heights) - ground_z))
            ),
            "terrain_ray_queries": terrain,
            "K": intrinsic(image.width, image.height, 90),
            "width": image.width,
            "height": image.height,
            "horizontal_fov_deg": 90,
            "pitch_deg": args.pitch,
            "spawn_index": args.spawn_index,
            "vehicle_speed_m_s": float(
                np.linalg.norm([velocity.x, velocity.y, velocity.z])
            ),
            "original_world_settings": {
                "synchronous_mode": original.synchronous_mode,
                "fixed_delta_seconds": original.fixed_delta_seconds,
            },
        }
        image.save_to_disk(str(folder / "rgb.png"))
        write_json(folder / "capture.json", metadata)
        report = render(folder, metadata)
        print(
            json.dumps(
                {
                    "output": str(target),
                    "frame": image.frame,
                    "ground_z": ground_z,
                    "ground_deviation": metadata["ground_max_deviation_m"],
                    **report,
                },
                indent=2,
            )
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pitch", type=float, default=-25.0)
    parser.add_argument("--spawn-index", type=int, default=0)
    parser.add_argument(
        "--replay",
        type=Path,
        help="Regenerate BEV from an existing run directory; no server needed.",
    )
    args = parser.parse_args()
    if args.replay:
        with experiment(args.replay, source=args.replay) as work:
            print(
                render(
                    work, json.loads((work / "capture.json").read_text(encoding="utf8"))
                )
            )
    else:
        capture(args)
