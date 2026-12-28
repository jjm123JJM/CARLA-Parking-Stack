"""用连续车位轨迹估计直行通道内的可用矩形和重复观测离散度。"""
import numpy as np
from apa.perception.slots import Slot
from apa.perception.boundaries import edge_observations
import time
from apa.localization import transform_xy


def aligned_rows(rows, p):
    history = []
    last = None
    for row in rows:
        if last and (
            row["frame"] != last["frame"] + 1
            or not 0 < row["time_s"] - last["time_s"] <= 0.15
        ):
            history.clear()
        last = row
        current = {s["track_id"]: np.asarray(s["corners_m"]) for s in row["slots"]}
        aligned = {k: [q] for k, q in current.items()}
        for past, pose in history:
            keys = current.keys() & past.keys()
            if pose is not None and "pose" in row:
                # 有位姿时按实际横移与偏航变换，最后一帧用于边界测量。
                previous = {k: transform_xy(past[k], pose, row["pose"]) for k in keys}
            else:
                # 无位姿的历史数据只支持原直行模型。
                if len(keys) < 3:
                    continue
                diff = np.array([(past[k] - current[k]).mean(0) for k in keys])
                shift = np.array([np.median(diff[:, 0]), 0])
                if np.median(np.linalg.norm(diff - shift, axis=1)) > 0.12:
                    continue
                previous = {k: past[k] - shift for k in keys}
            for k, q in previous.items():
                if np.linalg.norm(q.mean(0) - current[k].mean(0)) < 0.3:
                    aligned[k].append(q)
        history.append((current, row.get("pose")))
        history = (
            history[-(p["history_frames"] - 1) :] if p["history_frames"] > 1 else []
        )
        yield row, aligned


def fit(row, aligned, p, edges=None, orient=False):
    """先选边界来源，每个车位只构建一次矩形。证据不足保留基础几何供诊断。"""
    slots = []
    for s in row["slots"]:
        key = s["track_id"]
        stack = np.array(aligned[key])
        q = np.median(stack, axis=0)
        mad = np.median(abs(stack - q), axis=0)
        scatter = np.maximum(p["noise_floor_m"], 1.4826 * mad.max(0))
        meta = dict(
            occupancy=s["occupancy"],
            scatter_xy_m=scatter.tolist(),
            observations=len(stack),
        )
        from apa.perception.boundaries import alignment
        from apa.localization import rot

        angle = alignment(q) if orient else 0.0
        if abs(angle) <= np.radians(1):
            angle = 0.0
        q = q @ rot(-angle)
        y = q[:2, 1].mean()
        end = q[2:, 1].mean()
        if edges is not None and key in edges:
            count, med, uncertainty = edges[key]
            meta["edge_frames"] = count
            if med is None:
                meta["occupancy"] = "unknown"
            else:
                y, end = np.sign(y) * med
                meta["edge_risk_m"] = [scatter[0].item(), *uncertainty.tolist()]
        # 细化后的底线是实测亮度中心，与车位轴线标注同义。粗检测才使用线宽先验。
        if "edge_risk_m" not in meta:
            end -= np.sign(y) * p["stripe_width_m"] / 2
        x0, x1 = q[:2, 0]
        rect = np.array([[x0, y], [x1, y], [x1, end], [x0, end]])
        slots.append({**s, **Slot(rect @ rot(angle), s["score"], key).record(), **meta})
    return slots


def at_origin(slots, rows, origin):
    """拟合结果从最后图像车体系转换到地图原点，状态字段保持不变。"""
    if not rows or "pose" not in rows[-1]:
        return slots
    for s in slots:
        q = transform_xy(s["corners_m"], rows[-1]["pose"], origin)
        geometry = Slot(q, s["score"], s["track_id"]).record()
        geometry.pop("occupancy")
        s.update(geometry)
    return slots


def refine(rows, p):
    for row, aligned in aligned_rows(rows, p):
        yield dict(row, slots=fit(row, aligned, p))


def estimate(rows, views, grid, params):
    opt = params["search"]
    if not rows:
        raise ValueError("缺少搜位观测")
    row, aligned = list(aligned_rows(rows[-opt["history_frames"] :], opt))[-1]
    if "robust" not in params:
        return fit(row, aligned, opt), None
    before = time.perf_counter()
    # 融合占用在几何精化之后判定，不能用原雷达的未知状态提前丢掉边界。
    edge_cfg = dict(params["robust"], include_unknown="fusion" in params)
    edges = edge_observations(row["slots"], rows, views, grid, opt, edge_cfg)
    elapsed = time.perf_counter() - before
    return fit(row, aligned, opt, edges, params["robust"].get("orient", False)), elapsed


def occluded_candidates(rows, views, grid, params, origin, existing):
    """只用于确认占用。短入口须多帧稳定且不重复正式候选。"""
    from types import SimpleNamespace
    from apa.perception.slots import StripeDetector
    from apa.localization import transform_xy

    n = params["occupancy"]["confirm_frames"]
    if len(views) < n or len(rows) < n:
        return []
    times = np.array([r["time_s"] for r in rows[-n:]])
    if np.any(np.diff(times) <= 0) or np.any(np.diff(times) > 0.15):
        return []
    short = params["fusion"]["partial_segment_m"]
    if not 0 < short < params["slots"]["min_segment_m"]:
        raise ValueError("遮挡入口长度无效")
    detector = StripeDetector(grid, dict(params["slots"], min_segment_m=short))
    groups = []
    for row, (im, valid) in zip(rows[-n:], list(views)[-n:], strict=True):
        view = SimpleNamespace(bgr=im, valid=valid, resolution_m=grid.resolution_m)
        groups.append(
            [transform_xy(s.corners_m, row["pose"], origin) for s in detector(view)]
        )
    result = []
    for q in groups[-1]:
        center = q.mean(0)
        if any(
            np.linalg.norm(center - s["center_m"]) < params["slots"]["gate_m"]
            for s in existing + result
        ):
            continue
        if not all(
            any(np.max(np.linalg.norm(a - q, axis=1)) < 0.2 for a in group)
            for group in groups
        ):
            continue
        s = Slot(q, 0.0, -1 - len(result)).record()
        s.update(reject_only=True, observations=n)
        result.append(s)
    return result
