"""运行标准场景库中的单一用例。"""
import argparse
from apa.runtime.runner import (
    DEFAULT,
    VARIANTS,
    STEP,
    connect,
    inputs,
    execute,
    RIGS,
    DEFAULT_RIG,
)
from apa.scenarios.catalog import expand
from apa.storage import ROOT, experiment, write_json
from apa.evaluation.benchmark import score_run


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--suite", default="native")
    parser.add_argument("--case", default="crossing")
    parser.add_argument("--variant", choices=VARIANTS, default=DEFAULT)
    parser.add_argument("--select", choices=("auto", "user"), help="通道实验手选或自主选位")
    parser.add_argument("--rig", choices=RIGS, default=DEFAULT_RIG)
    args = parser.parse_args()
    cases = expand(args.suite)
    if args.case not in cases:
        parser.error(", ".join(cases))
    case = cases[args.case]
    if args.select:
        if "layout" in case:
            case["layout"]["target"] = "auto"
        case["reject_occupied"] = False
        case["request"] = dict(mode=args.select)
    snapshot = inputs(case, args.variant, rig=args.rig)
    client = connect(case)
    with experiment(ROOT / "results/online") as out:
        write_json(out / "inputs.json", snapshot)
        entry = execute(client, out, args.case + "_01", case, snapshot)
        write_json(
            out / "run.json",
            dict(entry, variant=args.variant, suite=args.suite, step_s=STEP),
        )
        result = score_run(out, entry, snapshot, STEP)
        write_json(out / "score.json", result)
        print(result)
    if result["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
