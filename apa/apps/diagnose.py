"""专项诊断。旧命令 python -m apa.apps.NAME 对应 diagnose NAME。"""
import argparse
from importlib import import_module

TOOLS = (
    "sensors",
    "fusion",
    "single",
    "surround",
    "town05",
    "scout",
    "drive",
    "slots",
    "occupancy",
    "parking",
    "compare",
    "turning",
    "closed_loop",
    "field",
    "baseline",
    "aisle",
    "feasibility",
    "nearfield",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tool", choices=TOOLS)
    parser.add_argument("options", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    import_module("apa.diagnostics." + args.tool).main(args.options)


if __name__ == "__main__":
    main()
