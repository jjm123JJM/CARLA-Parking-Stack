"""对当前传感器地图搜索，选择有几何余量且平滑后扫掠可验证的车位。"""
import cv2
import numpy as np
from apa.planning.hybrid import search
from apa.planning.motion import goal, footprint
from apa.planning.profile import profile
from apa.planning.collision import sweep
from apa.contracts import GridSpec


def risk_goal(s, v):
    # 沿车位轴向移动半个边界风险差，使扣除不确定量后的前后余量相等。
    end = goal(s, v)
    if "edge_risk_m" not in s:
        return end, None
    errors = np.asarray(s["edge_risk_m"], float)
    if errors.shape != (3,) or not np.isfinite(errors).all() or (errors < 0).any():
        raise ValueError("invalid edge risk")
    side, front, back = errors
    q = np.asarray(s["corners_m"])
    axis = q[3] - q[0]
    end[:2] += axis / np.linalg.norm(axis) * (front - back) / 2
    slack = min(
        s["width_m"] / 2 - v["body_extent"][1] - side,
        (s["depth_m"] - front - back) / 2 - v["body_extent"][0],
    )
    return end, slack


def choose(slots, cells, grid, v, p, search_cfg, tracking, start=None):
    # 粗网格用于快速搜索，严格复核使用原始细网格。
    blocks = cells.reshape(100, 4, 100, 4)
    coarse = np.where(
        (blocks == 2).any((1, 3)), 2, np.where((blocks == 1).any((1, 3)), 1, 0)
    )
    g = GridSpec(100, 100, 0.2)
    if start is None:
        start = np.array([v["rear_axle_x_m"], 0.0, 0.0])
    reasons = {}
    options = []
    for s in slots:
        if s["occupancy"] != "free":
            continue
        key = s["track_id"]
        end, slack = risk_goal(s, v)
        clearance = min(
            cv2.pointPolygonTest(np.array(s["corners_m"], np.float32), tuple(pt), True)
            for pt in footprint(end, v)
        )
        reject = (
            clearance < p["margin_m"] + max(s["scatter_xy_m"])
            if slack is None
            else min(slack, clearance) < p["margin_m"]
        )
        if reject:
            reasons[key] = "margin"
            continue
        cmd, n = search(start, end, coarse, g, v, p, search_cfg)
        if (
            not cmd
            or cmd[0][0] < 0
            or sum(a[0] * b[0] < 0 for a, b in zip(cmd, cmd[1:])) != 1
        ):
            reasons[key] = "search"
            continue
        try:
            plan = profile(
                dict(start=start, hybrid=dict(controls=cmd), goal=end), v, tracking
            )
        except RuntimeError:
            reasons[key] = "smooth"
            continue
        path = np.vstack([z["pose"] for z in plan])
        mask = sweep(
            path, grid, v, dict(sample_m=tracking["step_m"], margin_m=p["margin_m"]), 3
        )
        if mask is None or (cells[mask] != 1).any():
            reasons[key] = (
                "outside"
                if mask is None
                else np.bincount(cells[mask], minlength=3).tolist()
            )
            continue
        reasons[key] = "ok"
        penalty = p.get("risk_weight", 0) * max(s.get("edge_risk_m", [0]))
        options.append(
            (sum(z["s"][-1] for z in plan) + penalty, key, plan, s, end, mask)
        )
    return min(options, key=lambda a: a[:2], default=None), reasons
