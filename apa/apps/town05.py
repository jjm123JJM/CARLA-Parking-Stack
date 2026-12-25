"""启动固定 Town05 停车场采集实验；复用四路同帧采集和清理流程。"""
from pathlib import Path
import hashlib
import json

import carla

from apa.storage import ROOT, experiment
from apa.adapters.carla_capture import capture
from apa.pipeline import produce, build
from apa.configuration import settings, keys, check_native
from apa.adapters.session import session
import argparse


def environment_manifest(world):
    """地图车辆可能由多个网格组件组成，组件数量不能当作车辆数量。"""
    return sorted(
        [
            {
                "id": o.id,
                "name": o.name,
                "xyz": [
                    o.transform.location.x,
                    o.transform.location.y,
                    o.transform.location.z,
                ],
            }
            for o in world.get_environment_objects(carla.CityObjectLabel.Car)
        ],
        key=lambda o: o["id"],
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    cfg = settings(args.config)
    build(cfg)
    check_native(cfg["rig"])
    target = args.output or ROOT / "results/town05_parking/latest"
    config = json.loads(
        (ROOT / "config/town05_parking.json").read_text(encoding="utf8")
    )
    keys(
        config,
        "name map ego_spawn ground_labels parking_roi_world_xy preserve_parked_vehicles reference note camera_fstop weather",
    )
    keys(config["ego_spawn"], "x y z yaw_deg")
    keys(config["parking_roi_world_xy"], "x_min x_max y_min y_max")
    if config.get("preserve_parked_vehicles") is not True:
        raise ValueError("当前场景仅支持保留原生停放车辆")
    previous = None
    if (target / "scenario.json").exists():
        last = json.loads((target / "scenario.json").read_text(encoding="utf8"))
        if last["config"] == config and last.get("settings") == cfg:
            previous = json.loads((target / "capture.json").read_text(encoding="utf8"))[
                "ego_to_world"
            ]
    with experiment(target) as folder:
        with session(folder, config, cfg["rig"]["step_s"]) as state:
            before = environment_manifest(state.world)
            capture(folder, state, cfg, config)
            after = environment_manifest(state.world)
            if before != after:
                raise RuntimeError("地图停放车辆组件发生变化")
        record = {
            "config": config,
            "settings": cfg,
            "previous_pose": previous,
            "parked_environment_unchanged": True,
            "environment_components": before,
            "manifest_sha256": hashlib.sha256(
                json.dumps(before, sort_keys=True).encode()
            ).hexdigest(),
        }
        (folder / "scenario.json").write_text(
            json.dumps(record, indent=2, ensure_ascii=False), encoding="utf8"
        )
        produce(folder, cfg)
    print(target)


if __name__ == "__main__":
    main()
