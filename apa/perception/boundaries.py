"""依据局部明暗剖面细化垂直车位。一次只处理搜位结束前的短窗口。"""
import cv2
import numpy as np


def alignment(q):
    dx, dy = (q[3] - q[0] + q[2] - q[1]) / 2
    return -np.arctan(dx / dy) if abs(dy) > 1e-6 else 0.0


def measure(gray, valid, grid, q, cfg):
    from apa.localization import rot

    angle = alignment(q) if cfg.get("orient", False) else 0.0
    if abs(angle) > np.radians(1):
        # 围绕车体原点旋转采样网格，入口和底线沿同一法线测量。
        q = q @ rot(-angle)
        h, w = gray.shape
        mat = cv2.getRotationMatrix2D(((w - 1) / 2, (h - 1) / 2), np.degrees(angle), 1)
        gray = cv2.warpAffine(gray, mat, (w, h))
        valid = cv2.warpAffine(
            valid.astype("uint8"), mat, (w, h), flags=cv2.INTER_NEAREST
        )
        q[:2, 1] = q[:2, 1].mean()
        q[2:, 1] = q[2:, 1].mean()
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
    # 每帧先在原图测量，再将边界线投影到末帧的车位法线方向。
    if not (
        0 < cfg["min_contrast"] <= 255
        and 3 <= cfg["min_frames"] <= opt["history_frames"]
        and 0 <= cfg["edge_floor_m"] <= 0.25
        and 5 * grid.resolution_m <= cfg["window_m"] <= 1
    ):
        raise ValueError("invalid robust configuration")
    allowed = ("free", "unknown") if cfg.get("include_unknown") else ("free",)
    obs = {s["track_id"]: [] for s in slots if s["occupancy"] in allowed}
    final = {s["track_id"]: np.asarray(s["corners_m"]) for s in slots}
    frames = list(zip(rows[len(rows) - len(views) :], views, strict=True))
    last = None
    for row, (img, valid) in frames:
        if last is not None and not 0 < row["time_s"] - last <= 0.15:
            for a in obs.values():
                a.clear()
        last = row["time_s"]
        free = {s["track_id"] for s in row["slots"] if s["occupancy"] in allowed}
        for key in obs.keys() - free:
            obs[key].clear()
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        for s in row["slots"]:
            key = s["track_id"]
            if key not in obs or s["occupancy"] not in allowed:
                continue
            edges = measure(gray, valid, grid, np.array(s["corners_m"]), cfg)
            if edges is not None:
                if "pose" in row and "pose" in rows[-1]:
                    from apa.localization import transform_xy, rot

                    def angle(q):
                        a = alignment(q) if cfg.get("orient") else 0.0
                        return a if abs(a) > np.radians(1) else 0.0

                    q = np.asarray(s["corners_m"])
                    a = angle(q)
                    box = q @ rot(-a)
                    points = np.column_stack(
                        [
                            np.full(2, box[:, 0].mean()),
                            np.sign(box[0, 1]) * np.array(edges),
                        ]
                    ) @ rot(a)
                    mapped = transform_xy(points, row["pose"], rows[-1]["pose"])
                    edges = np.abs((mapped @ rot(-angle(final[key])))[:, 1])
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
