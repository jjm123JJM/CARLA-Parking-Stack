"""运行标准场景库中的单一用例。"""
import argparse
from apa.runtime.runner import (
    PROFILES,
    DEFAULT,
    VARIANTS,
    connect,
    inputs,
    run_single,
    RIGS,
    DEFAULT_RIG,
)
from apa.scenarios.catalog import expand
from apa.storage import ROOT


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--suite", default="native")
    parser.add_argument("--case", default="crossing")
    parser.add_argument("--variant", choices=VARIANTS, default=DEFAULT)
    parser.add_argument("--select", choices=("auto", "user"), help="通道实验手选或自主选位")
    parser.add_argument("--rig", choices=RIGS, default=DEFAULT_RIG)
    parser.add_argument("--localization", choices=PROFILES, default="nominal")
    args = parser.parse_args()
    suffix = "" if args.localization == "nominal" else "-" + args.localization
    cases = expand(args.suite)
    if args.case not in cases:
        parser.error(", ".join(cases))
    case = cases[args.case]
    if args.select:
        if "layout" in case:
            case["layout"]["target"] = "auto"
        case["reject_occupied"] = False
        case["request"] = dict(mode=args.select)
    snapshot = inputs(case, args.variant, rig=args.rig, localization=args.localization)
    client = connect(case)
    panel = None
    if args.select == "user":
        from apa.apps.panel import Panel

        panel = Panel()
    result = run_single(
        client,
        ROOT / (("results/driver" if panel else "results/online") + suffix),
        args.suite,
        args.case,
        case,
        snapshot,
        args.variant,
        panel=panel,
    )
    if panel:
        panel.finish(result)
    if result["status"] not in ("PASS", "STOPPED", "REJECTED"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
