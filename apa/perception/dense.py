"""静态直行序列的细栅格重建，保留每一帧的实测障碍回波。"""
import cv2
import numpy as np
from apa.contracts import GridSpec
from apa.adapters.sequence import scan_at


def dense(run, seq, frames, index, v, p):
    r = p["cell_m"]
    n = round(20 / r)
    grid = GridSpec(n, n, r)
    cells = np.zeros((n, n), np.uint8)

    def centers(row):
        return {s["track_id"]: np.array(s["center_m"]) for s in row["slots"]}

    now = centers(frames[index])
    offsets = []
    for i in range(index + 1):
        row = seq["frames"][i]
        if row["frame"] != frames[i]["frame"]:
            raise ValueError("原始观测错帧")
        old = centers(frames[i])
        keys = now.keys() & old.keys()
        if len(keys) < 3:
            continue
        diff = np.array([old[k] - now[k] for k in keys])
        dx = np.median(diff[:, 0])
        if np.percentile(np.linalg.norm(diff - [dx, 0], axis=1), 75) > 0.15:
            continue
        offsets.append((i, float(dx)))
        a = scan_at(run, seq["lidar"], row, 0.001)
        keep = np.any(
            abs(a[:, :2] - v["body_center"][:2])
            > np.array(v["body_extent"][:2]) + 0.08,
            axis=1,
        )
        a[:, 0] -= dx
        uv = grid.pixels(a[:, :2])
        valid = grid.contains(uv) & keep
        z = a[:, 2]
        for label, mask in [(1, abs(z) <= 0.09), (2, (z >= 0.14) & (z <= 2.1))]:
            u, w = uv[valid & mask].T
            cells[w, u] = np.maximum(cells[w, u], label)
    # 只插补临近实测地面的空洞，单独记录插补范围。障碍点不被覆盖。
    ground = (
        cv2.distanceTransform(
            (cells != 1).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE
        )
        * r
    )
    inferred = (cells == 0) & (ground <= p["ground_gap_m"])
    cells[inferred] = 1
    return grid, cells, inferred, offsets
