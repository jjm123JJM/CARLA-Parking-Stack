"""保守检查矩形车身扫掠区域与完整栅格单元的交集。"""
import numpy as np
from apa.planning.motion import footprint


def sweep(path, grid, vehicle, p, radius):
    # 每段均匀采样，相邻采样之间任意车身点的位移用半步平移加转动上界覆盖。
    reach = np.linalg.norm(footprint([0, 0, 0], vehicle, p["margin_m"]), axis=1).max()
    pad = p["sample_m"] * 0.5 * (1 + reach / radius)
    boxes = footprint(path, vehicle, p["margin_m"] + pad)
    if not grid.contains(grid.pixels(boxes)).all():
        return None
    # 投影半格到车身双轴，避免漏掉只碰到栅格一角的障碍。
    half = grid.resolution_m / 2
    u, v = grid.pixels(boxes).reshape(-1, 2).T
    top, left = max(0, v.min() - 1), max(0, u.min() - 1)
    bottom, right = min(grid.height, v.max() + 2), min(grid.width, u.max() + 2)
    j, i = np.mgrid[top:bottom, left:right]
    xy = grid.metres(np.stack([i, j], -1))
    mask = np.zeros((grid.height, grid.width), bool)
    local = mask[top:bottom, left:right]
    ext = np.array(vehicle["body_extent"][:2]) + p["margin_m"] + pad
    for a, center in zip(path[:, 2], boxes.mean(1)):
        c, s = np.cos(a), np.sin(a)
        x, y = xy[..., 0] - center[0], xy[..., 1] - center[1]
        hx, hy = ext + half * (abs(c) + abs(s))
        local |= (abs(x * c + y * s) <= hx) & (abs(y * c - x * s) <= hy)
    return mask
