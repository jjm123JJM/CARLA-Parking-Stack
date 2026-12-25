"""静态直行对照。利用共同车位中心估计纵向位移，只使用过去的观测。"""
import numpy as np


def accumulate(frames, maps, resolution, diagnostics=None):
    history = []
    for row, cells in zip(frames, maps, strict=True):
        centers = {s["track_id"]: np.asarray(s["center_m"]) for s in row["slots"]}
        if history and (
            history[-1][0]["frame"] + 1 != row["frame"]
            or not 0 < row["time_s"] - history[-1][0]["time_s"] <= 0.15
        ):
            history = []
        merged = cells.copy()
        for prev, points, old in history:
            common = points.keys() & centers.keys()
            if len(common) < 3:
                continue
            diffs = np.array([points[i] - centers[i] for i in common])
            dx = np.median(diffs[:, 0])
            if np.percentile(np.linalg.norm(diffs - [dx, 0], axis=1), 75) > 0.15:
                continue
            # 自车沿 x 前进时，旧观测在当前栅格中朝行号增大方向移动。
            shift = int(round(dx / resolution))
            if diagnostics is not None:
                diagnostics.append(
                    (prev["frame"], row["frame"], dx, shift * resolution)
                )
            if abs(shift) >= len(cells):
                continue
            src = old[: len(cells) - shift] if shift >= 0 else old[-shift:]
            dst = merged[shift:] if shift >= 0 else merged[:shift]
            # 过去的障碍优先于地面。没有观测的区域永远保持未知。
            np.maximum(dst, src, out=dst)
        history = [h for h in history if row["time_s"] - h[0]["time_s"] < 6]
        history.append((row, centers, cells))
        yield merged
