"""车体局部三态栅格。只接受车体点云、车辆尺寸和车位几何。"""
import cv2
import numpy as np

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


def rasterize(points, grid, rig, p):
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("无效点云")
    cells = np.zeros((grid.height, grid.width), np.uint8)
    # 去除车身回波，不用射线穿过的高空推断地面可通行。
    outside = np.any(
        abs(points[:, :2] - rig["body_center"][:2])
        > np.array(rig["body_extent"][:2]) + 0.08,
        axis=1,
    )
    uv = grid.pixels(points[:, :2])
    inside = grid.contains(uv) & outside
    z = points[:, 2]
    for label, mask in [
        (FREE, abs(z) <= p["ground_tol_m"]),
        (OCCUPIED, (z >= p["obstacle_min_m"]) & (z <= p["obstacle_max_m"])),
    ]:
        u, v = uv[inside & mask].T
        cells[v, u] = label
    return cells


def contours(cells, grid):
    # 输出可见回波簇的外轮廓，不外推车辆背面。
    cs, _ = cv2.findContours(
        (cells == OCCUPIED).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    return [grid.metres(c[:, 0]).tolist() for c in cs if cv2.contourArea(c) >= 2]


class Occupancy:
    def __init__(self, grid, params):
        self.g = grid
        self.p = params
        self.history = {}
        self.last = None

    def update(self, cells, slots, session, frame, time):
        if self.last and (
            self.last[0] != session
            or frame != self.last[1] + 1
            or not 0 < time - self.last[2] <= 0.15
        ):
            self.history.clear()
        self.last = session, frame, time
        current = {}
        result = []
        for s in slots:
            mask = np.zeros_like(cells)
            cv2.fillConvexPoly(mask, self.g.pixels(s.corners_m), 1)
            # 去掉一圈边界，减少相邻车位和标线定位偏差的干扰。
            mask = cv2.erode(mask, np.ones((3, 3), np.uint8))
            values = cells[mask > 0]
            hits = int(np.count_nonzero(values == OCCUPIED))
            fraction = float(np.count_nonzero(values == FREE) / max(1, len(values)))
            # 少量回波也阻止空闲判定。每一半都需要地面证据，避免仅看入口。
            u, v = np.where(mask)
            deep = (self.g.metres(np.column_stack([v, u])) - s.center) @ s.axis > 0
            coverage = min(
                np.count_nonzero(values[k] == FREE) / max(1, k.sum())
                for k in [deep, ~deep]
            )
            clear = (
                hits == 0
                and fraction >= self.p["min_free_fraction"]
                and coverage >= self.p["min_half_fraction"]
            )
            streak = self.history.get(s.track_id, 0) + 1 if clear else 0
            current[s.track_id] = streak
            status = "unknown"
            if hits >= self.p["min_hits"]:
                status = "occupied"
            elif streak >= self.p["confirm_frames"]:
                status = "free"
            result.append(
                dict(
                    s.record(),
                    occupancy=status,
                    hit_cells=hits,
                    ground_fraction=fraction,
                )
            )
        self.history = current
        return result
