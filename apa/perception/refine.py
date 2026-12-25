"""用连续车位轨迹估计直行通道内的可用矩形和重复观测离散度。"""
import numpy as np
from apa.perception.slots import Slot


def refine(rows, p):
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
        slots = []
        for s in row["slots"]:
            stack = np.array(aligned[s["track_id"]])
            q = np.median(stack, axis=0)
            # 仅用于直行垂直车位，同排分隔线与通道垂直。底线中心向入口收半个标线宽度。
            x0, x1 = q[:2, 0]
            y = q[:2, 1].mean()
            end = q[2:, 1].mean() - np.sign(y) * p["stripe_width_m"] / 2
            rect = np.array([[x0, y], [x1, y], [x1, end], [x0, end]])
            fitted = Slot(rect, s["score"], s["track_id"]).record()
            mad = np.median(abs(stack - q), axis=0)
            scatter = np.maximum(p["noise_floor_m"], 1.4826 * mad.max(0))
            slots.append(
                {
                    **s,
                    **fitted,
                    "occupancy": s["occupancy"],
                    "scatter_xy_m": scatter.tolist(),
                    "observations": len(stack),
                }
            )
        yield dict(row, slots=slots)
