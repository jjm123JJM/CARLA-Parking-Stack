"""四路相机与激光雷达同步采集，支持独立离线回放。"""
import json, argparse
from apa.diagnostics.capture import capture
from apa.resources import CONFIG
from apa.storage import ROOT, experiment, read


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--capture", action="store_true", help="采集新的同步序列")
    p.add_argument("--capture-only", action="store_true")
    args = p.parse_args(argv)
    run = ROOT / "results/occupancy_input"
    params = json.loads(read(CONFIG / "occupancy.json"))
    if args.capture or args.capture_only:
        capture(run, params["lidar"])
    if args.capture_only:
        return
    from apa.diagnostics.local_map import replay

    with experiment(ROOT / "results/occupancy") as out:
        replay(run, out, params)
