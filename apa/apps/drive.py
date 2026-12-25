"""一个入口完成低速直行、停车、连续 BEV、同步和标定扰动评估。"""
import argparse, json
from apa.configuration import settings, check_native
from apa.evaluation.drive import analyze
from apa.storage import ROOT, experiment, read


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--replay", action="store_true", help="直接读当前序列，不连接 CARLA")
    args = p.parse_args()
    run = ROOT / "results/drive"
    metrics = ROOT / "results/drive_metrics"
    if not args.replay:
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
                record(folder, state, cfg, scene, drive)
                if before != environment_manifest(state.world):
                    raise RuntimeError("原生停放车辆发生变化")
            (metrics / "summary.json").unlink(missing_ok=True)
    with experiment(metrics) as output:
        result = analyze(run, output)
    print(json.dumps(result, indent=2))
    if not result["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
