"""俯视勘察相机：仅保存 RGB、位姿及环境车辆包围盒，不修改原地图。"""
import argparse
import json
from pathlib import Path
import queue

import carla

from apa.storage import ROOT


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x", type=float, default=0)
    parser.add_argument("--y", type=float, default=0)
    parser.add_argument("--height", type=float, default=250)
    parser.add_argument("--name", default="town05_overview")
    args = parser.parse_args()
    from apa.adapters.session import session

    with session(step=None) as state:
        _scout(args, state)


def _scout(args, state):
    world = state.world
    output = ROOT / "results/parking_scout"
    output.mkdir(parents=True, exist_ok=True)
    bp = world.get_blueprint_library().find("sensor.camera.rgb")
    for k, v in {
        "image_size_x": "1600",
        "image_size_y": "1600",
        "fov": "90",
        "sensor_tick": ".1",
        "lens_k": "0",
        "lens_kcube": "0",
    }.items():
        bp.set_attribute(k, v)
    camera = world.spawn_actor(
        bp,
        carla.Transform(
            carla.Location(x=args.x, y=args.y, z=args.height), carla.Rotation(pitch=-90)
        ),
    )
    state.actors.append(camera)
    inbox = queue.Queue()
    camera.listen(inbox.put)
    state.listening.append(camera)
    for _ in range(12):
        image = inbox.get(timeout=20)
    image.save_to_disk(str(output / f"{args.name}.png"))
    vehicles = []
    for obj in world.get_environment_objects(carla.CityObjectLabel.Car):
        box = obj.bounding_box
        vehicles.append(
            {
                "id": obj.id,
                "name": obj.name,
                "center": [box.location.x, box.location.y, box.location.z],
                "extent": [box.extent.x, box.extent.y, box.extent.z],
                "rotation": [
                    box.rotation.pitch,
                    box.rotation.yaw,
                    box.rotation.roll,
                ],
            }
        )
    report = {
        "map": world.get_map().name,
        "frame": image.frame,
        "camera_to_world": image.transform.get_matrix(),
        "width": 1600,
        "height": 1600,
        "fov": 90,
        "environment_cars": vehicles,
    }
    (output / f"{args.name}.json").write_text(
        json.dumps(report, indent=2), encoding="utf-8"
    )
    print(output / f"{args.name}.png")


if __name__ == "__main__":
    main()
