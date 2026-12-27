"""生成两批算法的配对报告。"""
import argparse
from apa.runtime.runner import RIGS, DEFAULT_RIG, batch_name
from apa.evaluation.paired import compare, html
from apa.scenarios.catalog import check_name
from apa.storage import ROOT, experiment, write_json


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--suite", default="native")
    parser.add_argument("--trials", action="store_true")
    parser.add_argument("--rig", choices=RIGS, default=DEFAULT_RIG)
    args = parser.parse_args()
    check_name(args.suite)
    if args.trials and args.rig != "roof":
        parser.error("--trials 仅用于历史 roof 数据")
    suite = batch_name(args.suite, args.rig)
    root = ROOT / ("results/trials" if args.trials else "results/benchmarks")
    data = compare(root / suite, root / (suite + "-robust"))
    with experiment(root / (suite + "-comparison")) as out:
        write_json(out / "comparison.json", data)
        (out / "report.html").write_text(html(data, suite), encoding="utf8")
    print(data["summary"])


if __name__ == "__main__":
    main()
