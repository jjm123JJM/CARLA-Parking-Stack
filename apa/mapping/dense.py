"""静态直行序列的细栅格重建，保留每一帧的实测障碍回波。"""
from apa.mapping.grid import centers, displacement, returns, insert, fill_ground
import numpy as np
from apa.contracts import GridSpec


def dense(run, seq, frames, index, v, p, occupancy, scan_at):
    r = p["cell_m"]
    n = round(20 / r)
    grid = GridSpec(n, n, r)
    cells = np.zeros((n, n), np.uint8)

    now = centers(frames[index])
    offsets = []
    for i in range(index + 1):
        row = seq["frames"][i]
        if row["frame"] != frames[i]["frame"]:
            raise ValueError("原始观测错帧")
        old = centers(frames[i])
        dx = displacement(old, now)
        if dx is None:
            continue
        offsets.append((i, float(dx)))
        a = scan_at(run, seq["lidar"], row, 0.001)
        insert(cells, grid, returns(a, v, occupancy), dx)
    inferred = fill_ground(cells, grid, p["ground_gap_m"])
    return grid, cells, inferred, offsets
