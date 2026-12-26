"""用连续车位轨迹估计直行通道内的可用矩形和重复观测离散度。"""
import numpy as np
from apa.perception.slots import Slot
from apa.perception.boundaries import edge_observations
import time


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
        for past in history:
            keys = current.keys() & past.keys()
            if len(keys) < 3:
                continue
            diff = np.array([(past[k] - current[k]).mean(0) for k in keys])
            shift = np.array([np.median(diff[:, 0]), 0])
            if np.median(np.linalg.norm(diff - shift, axis=1)) > 0.12:
                continue
            for k in keys:
                q = past[k] - shift
                if np.linalg.norm(q.mean(0) - current[k].mean(0)) < 0.3:
                    aligned[k].append(q)
        history.append(current)
        history = (
            history[-(p["history_frames"] - 1) :] if p["history_frames"] > 1 else []
        )
        yield row, aligned


def fit(row, aligned, p, edges=None):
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
        end -= np.sign(y) * p["stripe_width_m"] / 2
        x0, x1 = q[:2, 0]
        rect = np.array([[x0, y], [x1, y], [x1, end], [x0, end]])
        slots.append({**s, **Slot(rect, s["score"], key).record(), **meta})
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
    edges = edge_observations(row["slots"], rows, views, grid, opt, params["robust"])
    elapsed = time.perf_counter() - before
    return fit(row, aligned, opt, edges), elapsed
