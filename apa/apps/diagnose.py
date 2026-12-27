"""专项诊断。用 diagnose NAME 运行指定工具。"""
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
    "tracking",
    "driver",
    "wheels",
    "closed_loop",
    "aisle",
    "feasibility",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tool", choices=TOOLS)
    parser.add_argument("options", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    import_module("apa.diagnostics." + args.tool).main(args.options)


if __name__ == "__main__":
    main()
