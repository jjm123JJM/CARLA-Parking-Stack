"""只读自检。不切图、不推进世界，不创建仿真对象。"""
import sys
from importlib import import_module
from importlib.metadata import version
from pathlib import Path
from tempfile import TemporaryFile

from apa.resources import CONFIG, SCENARIOS


def server_status():
    from apa.runtime.runner import client_for_map
    from apa.adapters.session import require_idle

    try:
        client = client_for_map("Town05_Opt", timeout=5)
        versions = (client.get_client_version(), client.get_server_version())
        if not all(v.split("-")[0] == "0.9.16" for v in versions):
            raise ValueError(f"需要 CARLA 0.9.16，客户端和服务端分别为 {versions}")
        world = client.get_world()
        require_idle(world)
        return f"CARLA {versions[1]}，{world.get_map().name}，异步空闲，Town05_Opt 可用"
    except RuntimeError as exc:
        raise RuntimeError(f"请检查本机 2000 端口及 CARLA 服务状态。{exc}") from exc


def dependency(module, distribution, required=None):
    import_module(module)
    if module == "rsplan" and not callable(
        getattr(import_module("rsplan.planner"), "_solve_path", None)
    ):
        raise ImportError("缺少 Reeds–Shepp 求解接口")
    installed = version(distribution)
    if required and installed != required:
        raise ValueError(f"需要 {required}，检测到 {installed}")
    return installed


def resources():
    from apa.scenarios.catalog import expand
    from apa.scenarios.acceptance import REPRESENTATIVE
    from apa.diagnostics.acceptance import prepare

    suites = sorted((SCENARIOS / "suites").glob("*.json"))
    for path in suites:
        expand(path.stem)
    for key in REPRESENTATIVE:
        prepare(key)
    return f"{len(suites)} 套场景，{len(REPRESENTATIVE)} 个复现条件，配置 {CONFIG}"


def writable():
    dest = Path.cwd() / "results"
    with TemporaryFile(dir=dest if dest.exists() else dest.parent):
        pass
    return str(dest)


def check(offline=False):
    failures = []

    def probe(label, fn, *args, optional=False):
        try:
            print(f"[OK] {label}  {fn(*args)}")
            return True
        except Exception as exc:
            print(f"[{'提示' if optional else '失败'}] {label}  {exc}")
            if not optional:
                failures.append(label)
            return False

    print("Python", sys.version.split()[0], sys.executable)
    if sys.version_info[:2] != (3, 10):
        print("[提示] 依赖约束按 Python 3.10 验证")
    for module, dist in (
        ("numpy", "numpy"),
        ("cv2", "opencv-python"),
        ("scipy", "scipy"),
        ("rsplan", "rsplan"),
    ):
        probe(dist, dependency, module, dist, "1.0.10" if module == "rsplan" else None)
    probe("交互界面 Tk（可选）", lambda: import_module("tkinter").TkVersion, optional=True)
    probe("配置与场景", resources)
    probe("输出位置", writable)
    if not offline and probe("CARLA 客户端", dependency, "carla", "carla", "0.9.16"):
        probe("仿真服务", server_status)
    if failures:
        print("请核对安装依赖与上述失败项。仅检查离线功能可用 check --offline。")
        return 1
    print("离线检查通过" if offline else "在线环境检查通过")
    return 0
