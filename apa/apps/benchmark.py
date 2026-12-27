"""串行运行同一套具体场景；不同场景共享算法，独立建世界会话。"""
import argparse
import json
from apa.runtime.runner import (
    inputs,
    connect,
    execute,
    DEFAULT,
    VARIANTS,
    STEP,
    RIGS,
    DEFAULT_RIG,
    batch_name,
)
import traceback
from apa.scenarios.catalog import expand, check_name
from apa.storage import ROOT, experiment, write_json
from apa.evaluation.benchmark import report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--suite", default="native")
    parser.add_argument("--variant", choices=VARIANTS, default=DEFAULT)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--list", action="store_true")
    parser.add_argument("--repeat", type=int, default=1)
    modes.add_argument("--rescore", action="store_true")
    parser.add_argument("--collect", action="store_true", help="保存同步四路图像与点云关键帧")
    parser.add_argument("--rig", choices=RIGS, default=DEFAULT_RIG)
    args = parser.parse_args()
    check_name(args.suite)
    target = ROOT / "results/benchmarks" / batch_name(args.suite, args.rig)
    if args.variant == "robust":
        target = target.with_name(target.name + "-robust")
    # 已采集的研究基准只读。日常驾驶与重评分写入独立目录。
    manifest_path = target / "manifest.json"
    if (
        args.rig == "roof"
        and args.suite in ("native", "offsets")
        and (
            (ROOT / "results/field/baseline.sha256.json").exists()
            or (
                manifest_path.exists()
                and json.loads(manifest_path.read_text(encoding="utf8")).get(
                    "collection"
                )
            )
        )
    ):
        target = ROOT / "results/trials" / target.name
        if not args.list:
            print("保留原采集批次，使用", target)
        if args.rescore and not (target / "manifest.json").exists():
            parser.error("无日常试验可重评，基准集用 diagnose baseline 校验")
    if args.rescore:
        return report(target)
    cases = expand(args.suite)
    if args.list:
        print(json.dumps(cases, ensure_ascii=False, indent=2))
        return
    if not 1 <= args.repeat <= 20:
        parser.error("重复次数应为1到20")
    first = next(iter(cases.values()))
    snapshot = inputs(first, args.variant, rig=args.rig)
    c = connect(first)
    with experiment(target) as out:
        write_json(out / "inputs.json", snapshot)
        manifest = dict(
            version=1,
            variant=args.variant,
            step_s=STEP,
            repeat=args.repeat,
            planned=len(cases) * args.repeat,
            suite=args.suite,
            server=c.get_server_version(),
            client=c.get_client_version(),
            runs=[],
        )
        if args.collect:
            from apa.runtime.keyframes import provenance

            manifest["collection"] = provenance()
        for key, case in cases.items():
            for i in range(args.repeat):
                run_id = f"{key}_{i+1:02d}"
                folder = out / run_id
                folder.mkdir()
                print("BEGIN", run_id, flush=True)
                entry = execute(c, folder, run_id, case, snapshot, collect=args.collect)
                manifest["runs"].append(entry)
                write_json(out / "manifest.json", manifest)
                print("END", entry, flush=True)
                if not entry["clean"]:
                    manifest["aborted"] = run_id
                    write_json(out / "manifest.json", manifest)
                    break
            if "aborted" in manifest:
                break
        try:
            report(out)
        except Exception:
            traceback.print_exc()
            manifest["report_error"] = True
            write_json(out / "manifest.json", manifest)
    if manifest.get("aborted"):
        raise RuntimeError(manifest["aborted"])
    if manifest.get("report_error"):
        raise RuntimeError("report failed")


if __name__ == "__main__":
    main()
