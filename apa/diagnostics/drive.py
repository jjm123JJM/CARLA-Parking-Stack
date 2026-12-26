"""一个入口完成低速直行、停车、连续 BEV、同步和标定扰动评估。"""
import argparse, json
from apa.diagnostics.capture import capture
from apa.evaluation.drive import analyze
from apa.storage import ROOT, experiment


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--replay", action="store_true", help="直接读当前序列，不连接 CARLA")
    args = p.parse_args(argv)
    run = ROOT / "results/drive"
    metrics = ROOT / "results/drive_metrics"
    if not args.replay:
        capture(run)
    with experiment(metrics) as output:
        result = analyze(run, output)
    print(json.dumps(result, indent=2))
    if not result["passed"]:
        raise SystemExit(1)
