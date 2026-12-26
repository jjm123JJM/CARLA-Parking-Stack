"""依据局部明暗剖面细化垂直车位。一次只处理搜位结束前的短窗口。"""
import cv2
import numpy as np


def measure(gray, valid, grid, q, cfg):
    # 朝车位内部为正。两条分隔线分别取横截面的亮部，避免空白地面稀释边缘。
    r = grid.resolution_m
    sign = np.sign(q[0, 1])
    n = round(cfg["window_m"] / r)
    if n < 5:
        return None

    def profile(x, y, half, percent):
        u, v = grid.pixels([x, y])
        h = round(half / r)
        if u < n or v < h or u + n >= grid.width or v + h >= grid.height:
            return None
        patch = np.s_[v - h : v + h + 1, u - n : u + n + 1]
        if not valid[patch].all():
            return None
        values = np.percentile(gray[patch], percent, axis=0)
        if sign < 0:
            values = values[::-1]
        d = grid.metres([u, v])[1] * sign + np.arange(-n, n + 1) * r
        return d, values

    entries = []
    for x, y in q[:2]:
        data = profile(x, y, 0.2, 80)
        if data is None:
            return None
        d, z = data
        road, paint = np.median(z[:4]), np.median(z[-4:])
        if paint - road < cfg["min_contrast"]:
            return None
        level = (road + paint) / 2
        edges = np.flatnonzero((z[:-1] < level) & (z[1:] >= level))
        if len(edges) != 1:
            return None
        i = edges[0]
        entries.append(d[i] + r * (level - z[i]) / (z[i + 1] - z[i]))
    # 底线受远处透视模糊影响，按局部背景以上的亮度重心定位。
    data = profile(*q[2:].mean(0), 0.65, 50)
    if data is None:
        return None
    d, z = data
    z = z - np.linspace(np.median(z[:3]), np.median(z[-3:]), len(z))
    if z.max() < cfg["min_contrast"]:
        return None
    weights = np.maximum(0, z - z.max() * 0.2)
    back = np.average(d, weights=weights)
    if abs(back - abs(q[2, 1])) > 0.16 or np.ptp(entries) > 0.14:
        return None
    return np.mean(entries), back


def edge_observations(slots, rows, views, grid, opt, cfg):
    # 每一帧均在自己的车体坐标采样。仅对短时直行且连续跟踪的同一编号聚合。
    if not (
        0 < cfg["min_contrast"] <= 255
        and 3 <= cfg["min_frames"] <= opt["history_frames"]
        and 0 <= cfg["edge_floor_m"] <= 0.25
        and 5 * grid.resolution_m <= cfg["window_m"] <= 1
    ):
        raise ValueError("invalid robust configuration")
    obs = {s["track_id"]: [] for s in slots if s["occupancy"] == "free"}
    frames = list(zip(rows[len(rows) - len(views) :], views, strict=True))
    last = None
    for row, (img, valid) in frames:
        if last is not None and not 0 < row["time_s"] - last <= 0.15:
            for a in obs.values():
                a.clear()
        last = row["time_s"]
        free = {s["track_id"] for s in row["slots"] if s["occupancy"] == "free"}
        for key in obs.keys() - free:
            obs[key].clear()
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        for s in row["slots"]:
            key = s["track_id"]
            if key not in obs or s["occupancy"] != "free":
                continue
            edges = measure(gray, valid, grid, np.array(s["corners_m"]), cfg)
            if edges is not None:
                obs[key].append(edges)
    result = {}
    for key, values in obs.items():
        if len(values) < cfg["min_frames"]:
            result[key] = (len(values), None, None)
            continue
        a = np.asarray(values)
        med = np.median(a, axis=0)
        # 连续帧相关，不按独立采样缩小误差。
        mad = 1.4826 * np.median(abs(a - med), axis=0)
        floor = max(cfg["edge_floor_m"], opt["noise_floor_m"], grid.resolution_m / 2)
        result[key] = (len(values), med, np.maximum(mad, floor))
    return result
