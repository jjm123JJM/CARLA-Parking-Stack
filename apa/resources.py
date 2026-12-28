"""只从当前安装或源码读取资源，输出目录由 storage 单独管理。"""
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent
SOURCE = PACKAGE.parent
# wheel 将 JSON 放在包内，源码和可编辑安装沿用仓库布局。
BUNDLED = (PACKAGE / "_config").is_dir() or (PACKAGE / "_scenarios").is_dir()
CONFIG = PACKAGE / "_config" if BUNDLED else SOURCE / "config"
SCENARIOS = PACKAGE / "_scenarios" if BUNDLED else SOURCE / "scenarios"
