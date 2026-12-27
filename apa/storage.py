"""同一实验只发布一套有效结果，发布失败则恢复原目录。"""
import json, shutil
from pathlib import Path
from contextlib import contextmanager
from tempfile import TemporaryDirectory
from uuid import uuid4
import cv2

ROOT = Path.cwd()
MANIFEST = "artifacts.json"
STALE = {
    "robustness.json",
    "validation.json",
    "evaluation_slots_overlay.png",
    "validation_summary.json",
}
INPUTS = {
    "capture.json",
    "scenario.json",
    "weather_cleanup.json",
    "cleanup.json",
    "rgb.png",
}


def read(path):
    return path.read_text(encoding="utf8")


def write_json(path, value):
    data = json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False)
    tmp = path.with_name("." + uuid4().hex + ".tmp")
    try:
        tmp.write_text(data, encoding="utf8")
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)


def save_image(path, data):
    if not cv2.imwrite(str(path), data):
        raise IOError(path)


def managed(target):
    file = target / MANIFEST
    if file.exists():
        return set(json.loads(read(file))["files"]) | {MANIFEST}
    # 兼容首次迁移前的标准产物，只认约定文件名。
    if not (target / "capture.json").exists():
        return set()
    return (
        INPUTS
        | {
            n + "_rgb.png"
            for n in json.loads(read(target / "capture.json")).get("cameras", {})
        }
        | STALE
        | {
            "fused.png",
            "coverage.png",
            "fusion_report.json",
            "camera_views.png",
            "dominant_camera.png",
            "overlap_count.png",
            "fused_grid.png",
            "bev.png",
            "bev_grid.png",
            "valid_projection.png",
            "bev_report.json",
        }
        | {
            a + "_" + b + ".png"
            for a in ("front", "rear", "left", "right")
            for b in ("bev", "valid", "weight")
        }
    )


@contextmanager
def experiment(target, *, source=None):
    target = Path(target).absolute()
    target.parent.mkdir(parents=True, exist_ok=True)
    if (
        target.is_symlink()
        or target.resolve() != target
        or target in (ROOT, Path.home())
        or target.parent == target
    ):
        raise ValueError("请选择独立实验目录")
    if target.exists() and any(target.iterdir()) and not managed(target):
        raise ValueError("输出目录已有非实验文件，请选择独立实验子目录")
    with TemporaryDirectory(dir=target.parent, prefix=".running-") as tmp:
        work = Path(tmp) / "work"
        work.mkdir()
        if source:
            capture = json.loads(read(source / "capture.json"))
            import re

            names = capture.get("cameras", {})
            if any(not re.fullmatch("[a-z][a-z0-9_]*", n) for n in names):
                raise ValueError("通道名称无效")
            for name in INPUTS | {n + "_rgb.png" for n in names}:
                if (source / name).is_file():
                    shutil.copy2(source / name, work / name)
        yield work
        # 清单只登记本次生成的文件。旧版目录条目不能证明其子文件的归属。
        files = sorted(
            p.relative_to(work).as_posix() for p in work.rglob("*") if p.is_file()
        )
        if not files:
            raise ValueError("实验没有输出")
        old = managed(target)
        if target.exists():
            for p in target.rglob("*"):
                rel = p.relative_to(target)
                if p.is_symlink() or p.resolve() != p.absolute():
                    raise ValueError(f"拒绝跟随链接 {p}")
                if p.is_dir() or rel.as_posix() in old:
                    continue
                dest = work / rel
                if dest.exists():
                    raise ValueError(f"拒绝覆盖未登记文件 {p}")
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(p, dest)
        report = work / "fusion_report.json"
        identifier = (
            json.loads(read(report))["result_id"] if report.exists() else uuid4().hex
        )
        write_json(work / MANIFEST, {"files": files, "id": identifier})
        # 文件夹级切换，旧目录只在提交期间存在。汇总先失效，防止新图配旧结论。
        if (work / "scenario.json").exists() and target.name == "latest":
            (target.parent / "validation_summary.json").unlink(missing_ok=True)
        if (work / "rgb.png").exists() and target.parent.name == "single_bev":
            (target.parent / "validation_report.json").unlink(missing_ok=True)
        previous = target.parent / (".publishing-" + uuid4().hex)
        if target.exists():
            target.rename(previous)
        try:
            work.rename(target)
        except BaseException:
            if previous.exists():
                previous.rename(target)
            raise
        if previous.exists():
            if (
                previous.resolve().parent != target.parent
                or not previous.name.startswith(".publishing-")
            ):
                raise RuntimeError("异常发布路径")
            shutil.rmtree(previous)


@contextmanager
def refresh(target):
    """在隔离副本重算，渲染异常时保留完整的旧报告。"""
    target = Path(target).absolute()
    with experiment(target) as out:
        for name in json.loads(read(target / MANIFEST))["files"]:
            src = target / name
            if (
                not src.is_file()
                or not src.resolve().is_relative_to(target)
                or src.absolute() != src.resolve()
            ):
                raise ValueError(f"清单路径无效或尚未登记到文件 {name}")
            dest = out / src.relative_to(target)
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dest)
        yield out
