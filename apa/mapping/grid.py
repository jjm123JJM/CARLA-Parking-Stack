"""静态重建、在线地图及逐帧占用共用的点云和栅格操作。"""
import cv2
import numpy as np


def returns(points, v, p):
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("无效点云")
    outside = np.any(
        abs(points[:, :2] - v["body_center"][:2])
        > np.array(v["body_extent"][:2]) + 0.08,
        axis=1,
    )
    a = points[outside]
    z = a[:, 2]
    return (
        a[abs(z) <= p["ground_tol_m"], :2],
        a[(z >= p["obstacle_min_m"]) & (z <= p["obstacle_max_m"]), :2],
    )


def insert(cells, grid, scan, dx=0):
    for state, points in enumerate(scan, 1):
        shifted = points.copy()
        if dx:
            shifted[:, 0] -= dx
        uv = grid.pixels(shifted)
        u, v = uv[grid.contains(uv)].T
        cells[v, u] = np.maximum(cells[v, u], state)


def fill_ground(cells, grid, gap, mask=cv2.DIST_MASK_PRECISE):
    distance = cv2.distanceTransform((cells != 1).astype(np.uint8), cv2.DIST_L2, mask)
    inferred = (cells == 0) & (distance * grid.resolution_m <= gap)
    cells[inferred] = 1
    return inferred


def centers(row):
    return {s["track_id"]: np.asarray(s["center_m"]) for s in row["slots"]}


def displacement(old, now):
    keys = old.keys() & now.keys()
    if len(keys) < 3:
        return None
    diff = np.array([old[k] - now[k] for k in keys])
    dx = np.median(diff[:, 0])
    if np.percentile(np.linalg.norm(diff - [dx, 0], axis=1), 75) > 0.15:
        return None
    return dx
