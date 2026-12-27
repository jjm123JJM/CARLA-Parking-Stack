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


def provenance():
    import hashlib
    import platform
    import subprocess
    from importlib.metadata import version
    from pathlib import Path

    try:
        head = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
        dirty = bool(
            subprocess.check_output(
                ["git", "status", "--porcelain", "--", "apa", "config", "scenarios"],
                text=True,
            ).strip()
        )
    except (OSError, subprocess.CalledProcessError):
        dirty = None
        head = None
    # 记录实际代码摘要，不能仅靠 HEAD 标识尚未提交的采集修改。
    digest = hashlib.sha256()
    for d, kind in [("apa", "*.py"), ("config", "*.json"), ("scenarios", "*.json")]:
        for path in sorted(Path(d).rglob(kind)):
            digest.update(path.as_posix().encode())
            digest.update(path.read_bytes())
    return dict(
        head=head,
        dirty=dirty,
        source_sha256=digest.hexdigest(),
        python=platform.python_version(),
        platform=platform.platform(),
        packages={p: version(p) for p in ("numpy", "opencv-python", "scipy", "rsplan")},
        schema=1,
        search_stride=10,
        other_stride=40,
        random_seed=None,
    )
