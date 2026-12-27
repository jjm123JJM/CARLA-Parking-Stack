"""仅在评分时读取人工标注和世界位姿。"""
import numpy as np
import cv2


def iou(a, b):
    a, b = [x.astype(np.float32) for x in (a, b)]
    area = max(0, cv2.intersectConvexConvex(a, b)[0])
    return area / (cv2.contourArea(a) + cv2.contourArea(b) - area)


def evaluate(rows, predictions, grid, refs, threshold):
    stats = {s["id"]: dict(in_grid=0, hits=0, id_switches=0, ids=[]) for s in refs}
    errors = []
    overlaps = []
    frames = []
    total = 0
    for row, pred in zip(rows, predictions, strict=True):
        if row["frame"] != pred["frame"]:
            raise ValueError("帧号不一致")
        candidates = pred["slots"]
        total += len(candidates)
        edges = []
        for ref in refs:
            key = ref["id"]
            quad = grid.world_xy(ref["corners_world_m"], row)
            if not grid.contains(grid.pixels(quad)).all():
                continue
            stats[key]["in_grid"] += 1
            for slot in candidates:
                det = np.array(slot["corners_m"])
                overlap = iou(quad, det)
                if overlap >= threshold:
                    edges.append(
                        (
                            overlap,
                            key,
                            slot["track_id"],
                            np.linalg.norm(quad.mean(0) - det.mean(0)),
                        )
                    )
        matched = {}
        for overlap, key, tid, err in sorted(edges, reverse=True):
            if key in matched or tid in matched.values():
                continue
            matched[key] = tid
            st = stats[key]
            st["hits"] += 1
            if not st["ids"] or st["ids"][-1] != tid:
                st["ids"].append(tid)
                st["id_switches"] = len(st["ids"]) - 1
            errors.append(err)
            overlaps.append(overlap)
        frames.append(dict(frame=row["frame"], matches=matched))
    count = sum(s["in_grid"] for s in stats.values())
    return (
        dict(
            references=stats,
            eligible=count,
            hits=len(errors),
            recall=len(errors) / count if count else None,
            center_p95_m=float(np.percentile(errors, 95)) if errors else None,
            mean_iou=float(np.mean(overlaps)) if errors else None,
            unmatched_unscored=total - len(errors),
            id_switches=sum(s["id_switches"] for s in stats.values()),
        ),
        frames,
    )


def ordered(corners, aisle_x):
    # Town05 两排沿世界 y 延伸。入口是靠近通道的短边，按世界 y 递增排序。
    q = np.asarray(corners, float)
    if abs(q[2:, 0].mean() - aisle_x) < abs(q[:2, 0].mean() - aisle_x):
        q = q[::-1]
    if q[0, 1] > q[1, 1]:
        q = q[[1, 0, 3, 2]]
    return q
