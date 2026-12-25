"""四路相机与激光雷达同步采集，支持独立离线回放。"""
import json, argparse
from apa.configuration import settings, check_native
from apa.storage import ROOT, experiment, read


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--capture", action="store_true", help="采集新的同步序列")
    p.add_argument("--capture-only", action="store_true")
    args = p.parse_args()
    run = ROOT / "results/occupancy_input"
    params = json.loads(read(ROOT / "config/occupancy.json"))
    if args.capture or args.capture_only:
        from apa.adapters.drive import record
        from apa.adapters.session import session
        from apa.apps.town05 import environment_manifest

        cfg = settings(ROOT / "config/body.json")
        check_native(cfg["rig"])
        scene = json.loads(read(ROOT / "config/town05_parking.json"))
        drive = json.loads(read(ROOT / "config/drive.json"))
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
                record(folder, state, cfg, scene, drive, lidar=params["lidar"])
                if before != environment_manifest(state.world):
                    raise RuntimeError("原生停放车辆发生变化")

    if args.capture_only:
        return
    from apa.apps.local_map import replay

    with experiment(ROOT / "results/occupancy") as out:
        replay(run, out, params)


if __name__ == "__main__":
    main()
