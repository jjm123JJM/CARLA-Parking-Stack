"""生成两批算法的配对报告。"""
import argparse
from apa.evaluation.paired import compare, html
from apa.scenarios.catalog import check_name
from apa.storage import ROOT, experiment, write_json


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--suite", default="native")
    suite = parser.parse_args().suite
    check_name(suite)
    root = ROOT / "results/benchmarks"
    data = compare(root / suite, root / (suite + "-robust"))
    with experiment(root / (suite + "-comparison")) as out:
        write_json(out / "comparison.json", data)
        (out / "report.html").write_text(html(data, suite), encoding="utf8")
    print(data["summary"])


if __name__ == "__main__":
    main()
