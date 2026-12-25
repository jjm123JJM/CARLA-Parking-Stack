"""采集或回放。未显式指定配置时回放沿用已记录参数。"""
import argparse, json
from pathlib import Path
from apa.pipeline import render, produce, build
from apa.configuration import settings, check_native
from apa.storage import ROOT, experiment, read


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--spawn-index", type=int, default=0)
    source.add_argument("--replay", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--config", type=Path)
    args = parser.parse_args()
    cfg = settings(args.config)
    if args.replay:
        output = args.output or args.replay
        saved = args.replay / "fusion_report.json"
        if not args.config and saved.exists():
            cfg = json.loads(read(saved)).get("config", cfg)
        report = render(args.replay, output, cfg=cfg)
    else:
        from apa.adapters.carla_capture import capture
        from apa.adapters.session import session

        build(cfg)
        check_native(cfg["rig"])
        output = (
            args.output or ROOT / "results/surround_bev" / f"spawn{args.spawn_index}"
        )
        with experiment(output) as folder:
            with session(folder, step=cfg["rig"]["step_s"]) as state:
                capture(folder, state, cfg, spawn_index=args.spawn_index)
            report = produce(folder, cfg)
    print(output, json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
