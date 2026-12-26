"""串行运行同一套具体场景；不同场景共享算法，独立建世界会话。"""
import argparse
import json
from apa.runtime.runner import inputs, connect, execute, DEFAULT, VARIANTS, STEP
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
    args = parser.parse_args()
    check_name(args.suite)
    target = ROOT / "results/benchmarks" / args.suite
    if args.variant == "robust":
        target = target.with_name(target.name + "-robust")
    if args.rescore:
        return report(target)
    cases = expand(args.suite)
    if args.list:
        print(json.dumps(cases, ensure_ascii=False, indent=2))
        return
    if not 1 <= args.repeat <= 20:
        parser.error("重复次数应为1到20")
    first = next(iter(cases.values()))
    snapshot = inputs(first, args.variant)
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
        for key, case in cases.items():
            for i in range(args.repeat):
                run_id = f"{key}_{i+1:02d}"
                folder = out / run_id
                folder.mkdir()
                print("BEGIN", run_id, flush=True)
                entry = execute(c, folder, run_id, case, snapshot)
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
