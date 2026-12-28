"""仿真采集旁路。只读传感器和记录器，绝不向决策提供真值。"""
from collections import deque
import numpy as np
from apa.storage import write_json


class Keyframes:
    def __init__(self, folder):
        self.folder = folder / "samples"
        self.folder.mkdir()
        self.history = deque(maxlen=10)
        self.last = -1000
        self.phase = None

    def add(self, img, fix, imu, xyz, record):
        if fix is None:
            return
        # GPU 有延迟，真值、控制和点云均取拍摄帧，不能取收到图像的当前帧。
        row = record.log[-1]
        self.history.append(
            (
                row,
                record.truth[-1],
                xyz.astype(np.float32),
                [fix.latitude, fix.longitude, fix.altitude],
                [
                    imu.compass,
                    imu.accelerometer.x,
                    imu.accelerometer.y,
                    imu.accelerometer.z,
                    imu.gyroscope.x,
                    imu.gyroscope.y,
                    imu.gyroscope.z,
                ],
                fix.timestamp,
            )
        )
        if img is None:
            return
        match = next((e for e in self.history if e[0]["frame"] == img.frame), None)
        if match is None or not len(match[2]):
            return
        r, truth, points, gnss, inertial, stamp = match
        stride = 10 if r["phase"] == "SEARCH" else 40
        if r["phase"] == self.phase and img.frame - self.last < stride:
            return
        if max(abs(c.time_s - stamp) for c in img.cameras.values()) > 0.001:
            raise ValueError("采集图像时间戳不一致")
        if self.phase is None:
            write_json(
                self.folder / "calibration.json",
                {
                    n: dict(
                        K=c.calibration.K.tolist(),
                        mount_to_actor=c.calibration.mount_to_actor.tolist(),
                    )
                    for n, c in img.cameras.items()
                },
            )
        # 原始像素无损保存，点云为车体坐标 xyz。采集不包含自动标签。
        np.savez(
            self.folder / f"{img.frame}.npz",
            xyz=points,
            frame=img.frame,
            time_s=stamp,
            truth=truth,
            pose=r["pose"],
            speed=r["speed"],
            phase=r["phase"],
            gnss=gnss,
            imu=inertial,
            **{n: c.bgr for n, c in img.cameras.items()},
        )
        self.phase, self.last = r["phase"], img.frame


def source_digest():
    """按逻辑路径排序，忽略 Windows 换行差异与安装目录名。"""
    import hashlib
    from apa.resources import PACKAGE, CONFIG, SCENARIOS

    digest = hashlib.sha256()
    for name, root, pattern in (
        ("apa", PACKAGE, "*.py"),
        ("config", CONFIG, "*.json"),
        ("scenarios", SCENARIOS, "*.json"),
    ):
        for path in sorted(
            root.rglob(pattern), key=lambda p: p.relative_to(root).as_posix()
        ):
            data = path.read_bytes().replace(b"\r\n", b"\n")
            digest.update(f"{name}/{path.relative_to(root).as_posix()}\0".encode())
            digest.update(len(data).to_bytes(8, "big"))
            digest.update(data)
    return digest.hexdigest()


def provenance():
    import platform
    import subprocess
    from importlib.metadata import version
    from apa import __version__
    from apa.resources import SOURCE, BUNDLED

    def git(*args):
        return subprocess.check_output(
            ["git", *args], cwd=SOURCE, text=True, stderr=subprocess.DEVNULL
        ).strip()

    head = dirty = None
    # ZIP 或 wheel 不应借用调用者所在仓库的 Git 身份。
    if not BUNDLED and (SOURCE / ".git").exists():
        try:
            head = git("rev-parse", "HEAD")
            dirty = bool(
                git("status", "--porcelain", "--", "apa", "config", "scenarios")
            )
        except (OSError, subprocess.CalledProcessError):
            head = dirty = None
    return dict(
        head=head,
        dirty=dirty,
        version=__version__,
        source_sha256=source_digest(),
        python=platform.python_version(),
        platform=platform.platform(),
        packages={p: version(p) for p in ("numpy", "opencv-python", "scipy", "rsplan")},
        schema=2,
        search_stride=10,
        other_stride=40,
        random_seed=None,
    )
