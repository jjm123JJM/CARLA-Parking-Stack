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


def options(parser):
    parser.add_argument("--suite", default="native")
    parser.add_argument("--case", "--scenario", default="crossing")
    parser.add_argument("--variant", choices=VARIANTS, default=DEFAULT)
    parser.add_argument("--select", choices=("auto", "user"), help="通道实验手选或自主选位")
    parser.add_argument("--rig", choices=RIGS, default=DEFAULT_RIG)
    parser.add_argument("--localization", choices=PROFILES, default="nominal")


def run(args):
    suffix = "" if args.localization == "nominal" else "-" + args.localization
    cases = expand(args.suite)
    if args.case not in cases:
        raise ValueError(f"{args.suite} 可用场景为 {', '.join(cases)}")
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

        from tkinter import TclError

        try:
            panel = Panel()
        except TclError as exc:
            raise RuntimeError("无法打开 Tk 窗口，请使用可见桌面") from exc
    output = ROOT / (("results/driver" if panel else "results/online") + suffix)
    result = run_single(
        client,
        output,
        args.suite,
        args.case,
        case,
        snapshot,
        args.variant,
        panel=panel,
    )
    print("结果目录", output)
    if panel:
        panel.finish(result)
    if result["status"] not in ("PASS", "STOPPED", "REJECTED"):
        raise SystemExit(1)


def main(argv=None):
    parser = argparse.ArgumentParser()
    options(parser)
    try:
        run(parser.parse_args(argv))
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
