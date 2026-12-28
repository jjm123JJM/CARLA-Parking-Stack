"""直行采集共用入口，激光雷达按任务选配。"""
import json
from apa.resources import CONFIG
from apa.storage import experiment, read
from apa.configuration import settings, check_native


def capture(run, lidar=None):
    from apa.adapters.drive import record
    from apa.adapters.session import session
    from apa.adapters.environment import environment_manifest

    cfg = settings(CONFIG / "body.json")
    check_native(cfg["rig"])
    scene = json.loads(read(CONFIG / "town05_parking.json"))
    drive = json.loads(read(CONFIG / "drive.json"))
    if (
        cfg["fusion"]["ground"] != "local"
        or scene["map"] != "Town05_Opt"
        or not (0 < drive["speed_mps"] <= 2 and 0 < drive["brake_at_m"] < 8)
    ):
        raise ValueError("此实验仅用于 Town05 局部平面低速直行")
    scene["ego_spawn"]["y"] = drive["start_y_m"]
    scene["name"] = "town05_drive"
    with experiment(run) as folder:
        with session(folder, scene, cfg["rig"]["step_s"]) as state:
            before = environment_manifest(state.world)
            record(folder, state, cfg, scene, drive, lidar=lidar)
            if before != environment_manifest(state.world):
                raise RuntimeError("原生停放车辆发生变化")
