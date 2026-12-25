"""直行通道两侧的垂直车位。只接收米制 BEV，不访问场景或仿真位姿。"""
from dataclasses import dataclass, replace
import cv2
import numpy as np


@dataclass(frozen=True)
class Slot:
    # 前两个点是入口，后两个点是对应的远端（沿轮廓环绕）。
    corners_m: np.ndarray
    score: float
    track_id: int = 0

    @property
    def center(self):
        return self.corners_m.mean(0)

    @property
    def axis(self):
        return self.corners_m[3] - self.corners_m[0]

    def record(self):
        return dict(
            track_id=self.track_id,
            corners_m=self.corners_m.tolist(),
            center_m=self.center.tolist(),
            width_m=float(np.linalg.norm(self.corners_m[1] - self.corners_m[0])),
            depth_m=float(np.linalg.norm(self.axis)),
            heading_deg=float(np.degrees(np.arctan2(*self.axis[::-1]))),
            score=self.score,
            occupancy="unknown",
        )


class StripeDetector:
    def __init__(self, grid, params):
        self.grid, self.p = grid, params

    def __call__(self, view):
        p, g = self.p, self.grid
        r = g.resolution_m
        if view.bgr.shape[:2] != (g.height, g.width) or not np.isclose(
            view.resolution_m, r
        ):
            raise ValueError("BEV 网格不匹配")
        white = cv2.inRange(
            cv2.cvtColor(view.bgr, cv2.COLOR_BGR2HSV),
            (0, 0, p["white_min"]),
            (179, p["saturation_max"], 255),
        )
        white[~view.valid.astype(bool)] = 0
        # 横向开运算去除纵向底线，分别提取每条分隔线的入口和方向。
        k = max(3, round(p["min_segment_m"] / r) | 1)
        kernel = np.ones((1, k), np.uint8)
        stripes = cv2.morphologyEx(
            white, cv2.MORPH_OPEN, kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0
        )
        backs = cv2.morphologyEx(
            white,
            cv2.MORPH_OPEN,
            kernel.T,
            borderType=cv2.BORDER_CONSTANT,
            borderValue=0,
        )
        contours, _ = cv2.findContours(
            stripes, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE
        )
        lines = []
        for contour in contours:
            pts = g.metres(contour[:, 0])
            vx, vy, x, y = cv2.fitLine(
                pts.astype(np.float32), cv2.DIST_L2, 0, 0.01, 0.01
            ).flatten()
            if abs(vy) < 0.98 or np.ptp(pts[:, 0]) > 0.65:
                continue
            side = np.sign(y)
            start, end = np.min(pts[:, 1] * side), np.max(pts[:, 1] * side)
            if not 1 <= start <= 4.5 or end - start < p["min_segment_m"] - r:
                continue
            slope = vx / vy
            lines.append(
                (
                    float(x + (side * start - y) * slope),
                    side * start,
                    end - start,
                    float(slope),
                )
            )
        found = []
        for sign in [-1, 1]:
            row = sorted(l for l in lines if l[1] * sign > 0)
            measured = []
            for a, b in zip(row, row[1:]):
                width = b[0] - a[0]
                if (
                    not p["width_m"][0] <= width <= p["width_m"][1]
                    or abs(a[1] - b[1]) > p["max_entry_offset_m"]
                    or abs(a[3] - b[3]) > 0.1
                ):
                    continue
                # 沿车位深度搜索纵向底线。遮挡时允许同一排完整分隔线提供深度。
                entry = (a[1] + b[1]) / 2
                d = np.arange(*p["depth_m"], r)
                xs = np.linspace(a[0] + 0.25, b[0] - 0.25, 40)
                u, v = g.pixels(
                    np.stack(np.meshgrid(xs, entry + sign * d), -1)
                ).transpose(2, 0, 1)
                ok = (u >= 0) & (v >= 0) & (u < g.width) & (v < g.height)
                hit = np.zeros_like(ok)
                hit[ok] = backs[v[ok], u[ok]] > 0
                support = hit.mean(1)
                choices = d[support >= max(0.3, support.max() * 0.85)]
                measured.append(
                    (
                        a,
                        b,
                        entry,
                        (a[3] + b[3]) / 2,
                        np.median(choices) if len(choices) else None,
                        support.max(),
                    )
                )
            # 同排优先用可见底线中心，避免把标线外边缘当成中心。
            for a, b, entry, slope, depth, strength in measured:
                if depth is None:
                    full = [
                        m[4]
                        for m in measured
                        if m[4] is not None
                        and abs(m[2] - entry) < p["max_entry_offset_m"]
                    ]
                    if not full:
                        full = [
                            l[2]
                            for l in row
                            if p["depth_m"][0] <= l[2] <= p["depth_m"][1]
                            and abs(l[1] - entry) < p["max_entry_offset_m"]
                        ]
                    if not full:
                        continue
                    depth = np.median(full)
                delta = sign * depth * np.array([slope, 1])
                near = np.array([[a[0], entry], [b[0], entry]])
                quad = np.vstack([near, near[::-1] + delta])
                if not g.contains(g.pixels(quad)).all():
                    continue
                score = (
                    0.35 * sum(min(l[2] / depth, 1) for l in [a, b]) + 0.3 * strength
                )
                found.append(Slot(quad, float(score)))
        return found


class SlotTracker:
    """局部坐标匀速预测和一对一关联，短时漏检仅保留状态，不输出虚构观测。"""

    def __init__(self, params):
        self.p = params
        self.next_id = 1
        self.tracks = {}
        self.last = None

    def update(self, session, frame, time, slots):
        if self.last and (
            session != self.last[0]
            or frame != self.last[1] + 1
            or not 0 < time - self.last[2] <= 0.15
        ):
            self.tracks.clear()
        self.last = session, frame, time
        pairs = []
        for key, (s, v, t, f) in self.tracks.items():
            for i, c in enumerate(slots):
                dist = np.linalg.norm(s.center + v * (time - t) - c.center)
                if dist < self.p["gate_m"] and s.axis @ c.axis > 0:
                    pairs.append((dist, key, i))
        ids = {}
        for _, key, i in sorted(pairs):
            if i not in ids and key not in ids.values():
                ids[i] = key
        out = []
        for i, c in enumerate(slots):
            if i in ids:
                key = ids[i]
                s, v, t, _ = self.tracks[key]
                velocity = 0.65 * v + 0.35 * (c.center - s.center) / (time - t)
            else:
                key = self.next_id
                self.next_id += 1
                velocity = np.zeros(2)
            self.tracks[key] = (c, velocity, time, frame)
            out.append(replace(c, track_id=key))
        self.tracks = {
            k: z for k, z in self.tracks.items() if frame - z[3] <= self.p["max_missed"]
        }
        return out
