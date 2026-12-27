"""对当前传感器地图搜索，选择有几何余量且平滑后扫掠可验证的车位。"""
import cv2
from apa.planning.metrics import timing
import numpy as np
from apa.planning.aisle import candidates
from apa.planning.target import restricted
from apa.planning.motion import goal, footprint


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


def risk_space(cells, risk, limit):
    # 保留未知和占用语义，风险过高的自由格退出搜索及扫掠。
    if (
        risk.shape != cells.shape
        or not np.isfinite(risk).all()
        or risk.min() < 0
        or risk.max() > 1
        or not 0 < limit <= 1
    ):
        raise ValueError("风险地图或阈值无效")
    return np.where((cells == 1) & (risk > limit), 0, cells).astype(cells.dtype)


def choose(slots, cells, grid, v, p, search_cfg, tracking, start=None):
    if start is None:
        start = np.array([v["rear_axle_x_m"], 0.0, 0.0])
    if "map_risk" in p:
        cells = risk_space(cells, p["map_risk"], p["risk_limit"])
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
        policy = p["aisle"]
        with timing("space_s"):
            safe = restricted(cells, grid, s, policy, p.get("observed", slots))
        # 在同一目标的多条可行轨迹间比较整车扫掠风险和换挡代价。
        result = None
        best = np.inf
        for path, area in candidates(
            start, end, safe, grid, v, tracking, policy, p, search_cfg
        ):
            length = sum(z["s"][-1] for z in path)
            cost = length + search_cfg["change_cost_m"] * (len(path) - 1)
            if "map_risk" in p:
                exposure = float(np.mean(p["map_risk"][area]))
                if exposure > p["exposure_limit"]:
                    reasons[key] = "risk"
                    continue
                cost += p["map_weight"] * exposure
            if cost < best:
                best = cost
                result = path, area
            if "map_risk" not in p or path[0]["search"]["attempt"] >= 2:
                break
        if result is None:
            reasons.setdefault(key, "constrained")
            continue
        plan, mask = result
        penalty = p.get("risk_weight", 0) * max(s.get("edge_risk_m", [0]))
        if "map_risk" in p:
            exposure = float(np.mean(p["map_risk"][mask]))
            plan[0]["search"]["map_exposure"] = exposure
            plan[0]["search"]["peak_risk"] = float(p["map_risk"][mask].max())

        reasons[key] = "ok"
        options.append(
            (
                best + penalty,
                key,
                plan,
                s,
                end,
                mask,
            )
        )
    return min(options, key=lambda a: a[:2], default=None), reasons
