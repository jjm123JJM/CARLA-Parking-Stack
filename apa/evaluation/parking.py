"""同一路径叠加到单帧与历史地图，黄色表示尚未验证的扫掠区域。"""
import cv2
import numpy as np
from apa.planning.motion import footprint, maneuver
from apa.planning.collision import sweep
from apa.storage import save_image


def render(out, grid, vehicle, p, row, decision, raw, merged):
    key = decision["candidate_id"]
    if key is None:
        return None
    choice = next(c for c in decision["checks"] if c["track_id"] == key)
    radius = choice["radius_m"]
    path, segments = maneuver(
        np.array(choice["goal_rear_m_rad"]), radius, vehicle, p["sample_m"]
    )
    mask = sweep(path, grid, vehicle, p, radius)
    scale = 6
    panels = []
    fractions = []

    def pixel(xy):
        return np.round(
            np.stack(
                [
                    300 + xy[..., 1] * scale / grid.resolution_m,
                    300 - xy[..., 0] * scale / grid.resolution_m,
                ],
                -1,
            )
        ).astype(np.int32)

    for cells, title in [(raw, "Single scan"), (merged, "Aligned scans")]:
        canvas = np.array([[48, 37, 29], [106, 83, 49], [73, 71, 243]], np.uint8)[cells]
        canvas[mask & (cells == 1)] = (144, 133, 62)
        canvas[mask & (cells == 0)] = (48, 169, 241)
        canvas = cv2.resize(canvas, (600, 600), interpolation=cv2.INTER_NEAREST)
        for slot in row["slots"]:
            selected = slot["track_id"] == key
            cv2.polylines(
                canvas,
                [pixel(np.array(slot["corners_m"]))],
                True,
                (111, 248, 156) if selected else (157, 147, 133),
                3 if selected else 1,
                cv2.LINE_AA,
            )
        path_px = pixel(path[:, :2])
        first = segments[0]["steps"] if segments[0]["signed_m"] > 0 else 0
        cv2.polylines(
            canvas, [path_px[: first + 1]], False, (245, 171, 93), 3, cv2.LINE_AA
        )
        cv2.polylines(canvas, [path_px[first:]], False, (251, 249, 246), 3, cv2.LINE_AA)
        frac = float(np.mean(cells[mask] == 0))
        fractions.append(frac)
        cv2.rectangle(canvas, (0, 0), (600, 40), (32, 24, 19), -1)
        cv2.putText(
            canvas,
            f"{title}   |   Unknown in sweep  {frac:.1%}",
            (17, 27),
            0,
            0.66,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        panels.append(canvas)
    img = np.full((690, 1200, 3), (34, 26, 19), np.uint8)
    img[:600] = np.hstack(panels)
    cv2.putText(
        img,
        f"Frame {row['frame']}    /    Slot #{key}    /    Radius {radius:.1f} m    /    Length {choice['length_m']:.2f} m    /    {('MAP ONLY' if choice['status']=='verified' else 'UNVERIFIED')}",
        (20, 635),
        0,
        0.73,
        (240, 246, 250),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        img,
        "Amber: unknown sweep     Teal: observed sweep     Red: obstacle     White: reverse rear-axle path     Green: goal",
        (20, 669),
        0,
        0.59,
        (210, 220, 230),
        1,
        cv2.LINE_AA,
    )
    boxes = pixel(footprint(path, vehicle))
    video = cv2.VideoWriter(
        str(out / "maneuver.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 20, (1200, 690)
    )
    if not video.isOpened():
        raise RuntimeError("无法编码")
    try:
        for i, box in enumerate(boxes):
            frame = img.copy()
            for offset in [0, 600]:
                for j in [0, len(boxes) - 1]:
                    cv2.polylines(
                        frame,
                        [boxes[j] + np.array([offset, 0], np.int32)],
                        True,
                        (190, 190, 190),
                        1,
                        cv2.LINE_AA,
                    )
                cv2.polylines(
                    frame,
                    [box + np.array([offset, 0], np.int32)],
                    True,
                    (255, 255, 255),
                    3,
                    cv2.LINE_AA,
                )
                cv2.line(
                    frame, box[0] + [offset, 0], box[1] + [offset, 0], (255, 185, 55), 5
                )
            video.write(frame)
            if i == len(boxes) // 2:
                save_image(out / "preview.png", frame)
    finally:
        video.release()
    return dict(
        frame=row["frame"],
        candidate=key,
        unknown_single=fractions[0],
        unknown_history=fractions[1],
        samples=len(path),
    )


def alignment(diagnostics, seq):
    # 位姿只在候选产生之后用于评价，不回传到地图或决策。
    poses = {r["frame"]: r["way"] for r in seq["frames"]}
    if not diagnostics:
        return None
    errors = np.array(
        [
            [dx - (poses[b] - poses[a]), q - (poses[b] - poses[a])]
            for a, b, dx, q in diagnostics
        ]
    )
    return dict(
        pairs=len(errors),
        translation_p95_m=float(np.percentile(abs(errors[:, 0]), 95)),
        rounded_p95_m=float(np.percentile(abs(errors[:, 1]), 95)),
    )


def audit(row, result, pose, refs, grid, v, p, cells):
    # 独立事后复核。按几何重叠匹配参考，避免将跟踪 ID 当作标注编号。
    from apa.evaluation.slots import iou
    from apa.planning.analytic import decide

    tid = result["target_id"]
    if tid is None:
        return None
    slot = next(s for s in row["slots"] if s["track_id"] == tid)
    choice = next(s for s in result["checks"] if s["track_id"] == tid)
    check = {}
    for n in [1, 2]:
        inflated = cells.copy()
        kernel = np.ones((2 * n + 1, 2 * n + 1), np.uint8)
        inflated[cv2.dilate((cells == 2).astype(np.uint8), kernel) > 0] = 2
        check[str(n)] = decide(row["slots"], inflated, grid, v, p)["target_id"]
    candidates = []
    for ref in refs:
        poly = grid.world_xy(ref["corners_world_m"], pose).astype(np.float32)
        candidates.append((iou(np.array(slot["corners_m"]), poly), ref["id"], poly))
    overlap, name, poly = max(candidates, key=lambda x: x[0])
    report = dict(target=tid, inflated_target_by_cells=check)
    if overlap >= 0.65:
        distances = [
            cv2.pointPolygonTest(poly, tuple(x), True)
            for x in footprint(choice["goal_rear_m_rad"], v)
        ]
        report.update(
            reference=name,
            corner_clearances_m=distances,
            passes_margin=min(distances) >= p["margin_m"],
        )
    return report
