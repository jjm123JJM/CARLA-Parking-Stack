"""支持未安装命令行脚本时使用 python -m apa。"""
from apa.apps.cli import main

if __name__ == "__main__":
    raise SystemExit(main())
