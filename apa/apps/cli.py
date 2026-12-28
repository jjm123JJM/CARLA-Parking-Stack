"""统一入口，保留原有 python -m apa.apps.* 命令。"""
import argparse
import sys
from apa import __version__


def main(argv=None):
    parser = argparse.ArgumentParser(prog="carla-parking", description="CARLA 自动泊车")
    parser.add_argument(
        "--version", action="version", version="%(prog)s " + __version__
    )
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("check", help="检查依赖、配置与 CARLA").add_argument(
        "--offline", action="store_true", help="不连接仿真器"
    )
    sub.add_parser("scenarios", help="列举套件及可用场景")
    sub.add_parser("demo", help="静止起步，右侧泊入")
    sub.add_parser("interactive", help="打开驾驶员选位界面")
    single = sub.add_parser("run", help="指定套件和场景")
    ev = sub.add_parser("evaluate", help="独立复现八个代表场景")
    ev.add_argument(
        "action",
        choices=("start", "list", "resume", "rescore"),
        nargs="?",
        default="start",
    )
    ev.add_argument("--name", default="representative", help="批次名，小写字母开头，可用数字和下划线")
    argv = sys.argv[1:] if argv is None else argv
    try:
        if argv[:1] == ["run"]:
            from apa.apps.online import options

            options(single)
        args = parser.parse_args(argv)
        if args.command == "check":
            from apa.apps.check import check

            return check(args.offline)
        if args.command == "scenarios":
            from apa.resources import SCENARIOS
            from apa.scenarios.catalog import expand

            for path in sorted((SCENARIOS / "suites").glob("*.json")):
                print(
                    path.stem,
                    ", ".join(expand(path.stem)),
                    "（模板）" if path.stem == "rr_example" else "",
                )
            return
        if args.command == "evaluate":
            from apa.apps.acceptance import representative

            return representative(args.action, args.name)
        from apa.apps import online

        if args.command == "run":
            return online.run(args)
        if args.command == "demo":
            return online.main(["--suite", "nearfield", "--case", "stationary"])
        return online.main(
            ["--suite", "driver", "--case", "choice", "--select", "user"]
        )
    except ImportError as exc:
        print(f"依赖不可用，请安装 .[simulation] 并检查 Tk 支持。{exc}", file=sys.stderr)
    except (OSError, ValueError, RuntimeError, KeyError) as exc:
        print(f"运行失败。{exc}。请运行 carla-parking check 排查。", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
