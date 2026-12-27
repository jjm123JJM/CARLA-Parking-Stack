"""评估和俯视录像均在仿真车辆停止后运行。"""
import cv2
import numpy as np
from apa.planning.motion import footprint
from apa.contracts import GridSpec
from apa.evaluation.slots import iou
from apa.storage import save_image


def grade(log, goal, v, origin, refs, slot):
    final = np.array(log["final"])
    err = final - goal
    rows = log["rows"]
    if not rows:
        raise RuntimeError("无控制数据")
    stats = dict(
        status=log["status"],
        collisions=len(log["collisions"]),
        speed_end=log["speed"],
        position_error_m=float(np.linalg.norm(err[:2])),
        yaw_error_deg=float(abs(np.degrees(err[2]))),
        lateral_p95_m=float(np.percentile([abs(a["lateral"]) for a in rows], 95)),
        speed_mae=float(np.mean([abs(a["speed"] - a["desired"]) for a in rows])),
        peak_mps=max(a["speed"] for a in rows),
        gears=sorted(set(a["gear"] for a in rows)),
    )
    grid = GridSpec(100, 100, 0.2)
    corners = footprint(final, v)
    for ref in refs:
        poly = grid.world_xy(ref["corners_world_m"], origin).astype(np.float32)
        if iou(poly, np.array(slot["corners_m"])) >= 0.65:
            stats.update(
                reference=ref["id"],
                min_margin_m=min(
                    cv2.pointPolygonTest(poly, tuple(x), True) for x in corners
                ),
            )
            break
    return stats


def movie(out, images, log, grid, cells, segments, v, p):
    rows = {r["frame"]: r for r in log["rows"]}
    first = min(rows)
    last = log["end_frame"]
    panel = cv2.resize(
        np.array([[44, 34, 25], [92, 69, 50], [75, 73, 245]], np.uint8)[cells],
        (540, 540),
        interpolation=cv2.INTER_NEAREST,
    )

    def pix(xy):
        return np.rint((grid.pixels(xy) + 0.5) * 540 / grid.width).astype(np.int32)

    for j, s in enumerate(segments):
        cv2.polylines(
            panel,
            [pix(s["pose"][:, :2])],
            False,
            [(255, 194, 69), (122, 241, 143)][int(s["direction"] < 0)],
            3,
            cv2.LINE_AA,
        )
    video = cv2.VideoWriter(
        str(out / "closed_loop.mp4"),
        cv2.VideoWriter_fourcc(*"mp4v"),
        1 / p["dt"],
        (1260, 720),
    )
    if not video.isOpened():
        raise RuntimeError("视频编码失败")
    try:
        for f in range(first, last + 1):
            if f not in images:
                raise RuntimeError(f"缺少录像帧 {f}")
            image = np.full((720, 1260, 3), (33, 25, 18), np.uint8)
            image[:, :720] = cv2.imdecode(images[f], cv2.IMREAD_COLOR)
            image[0:540, 720:] = panel
            if f in rows:
                r = rows[f]
            box = pix(footprint(r["pose"], v)) + np.array([720, 0], np.int32)
            cv2.polylines(image, [box], True, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.line(image, box[0], box[1], (255, 190, 52), 4)
            mode = (
                ("FORWARD" if segments[r["segment"]]["direction"] > 0 else "REVERSE")
                if f in rows
                else "HOLD"
            )
            lines = [
                f"Town05     /     {mode}     /     {(f-first)*p['dt']:.1f} s",
                f"Speed   {r['speed']:.2f} m/s      Target   {r['desired'] if f in rows else 0:.2f} m/s",
                f"Lateral error    {100*r['lateral']:+.1f} cm",
                "Map  5 cm/cell    |    CARLA pose feedback",
            ]
            for k, t in enumerate(lines):
                cv2.putText(
                    image,
                    t,
                    (740, 579 + 38 * k),
                    0,
                    0.65,
                    (248, 241, 232),
                    1,
                    cv2.LINE_AA,
                )
            video.write(image)
            if f == last:
                save_image(out / "parked.png", image)
    finally:
        video.release()


def actual_sweep(log, cells, grid, v, p):
    from apa.planning.collision import sweep

    path = np.array([row["pose"] for row in log["rows"]] + [log["final"]])
    # 使用实测相邻采样的最大平移和角增量上界，检查整个车身。
    delta = np.diff(path, axis=0)
    step = max(0.001, float(np.linalg.norm(delta[:, :2], axis=1).max()))
    radius = step / max(0.00001, float(abs(delta[:, 2]).max()))
    mask = sweep(path, grid, v, dict(sample_m=step, margin_m=p["margin_m"]), radius)
    if mask is None:
        return dict(outside=True)
    occupied = (cells == 2).astype(np.uint8)
    k = round(0.2 / grid.resolution_m)
    stress = cv2.dilate(occupied, np.ones((2 * k + 1, 2 * k + 1), np.uint8))
    return dict(
        outside=False,
        hits=int(occupied[mask].sum()),
        unknown=int((cells[mask] == 0).sum()),
        inflated_20cm_hits=int(stress[mask].sum()),
    )


def curves(folder, log, dt):
    image = np.full((500, 1000, 3), (36, 27, 21), np.uint8)
    rows = log["rows"]
    start = rows[0]["frame"]
    duration = (log["end_frame"] - start) * dt

    def label(text, x, y, color=(225, 225, 225)):
        cv2.putText(image, text, (x, y), 0, 0.55, color, 1, cv2.LINE_AA)

    for top, lo, hi, title, keys in [
        (60, 0, 1.2, "Speed (m/s)", ["desired", "speed"]),
        (299, -1.5, 1.5, "Lateral error (cm)", ["lateral"]),
    ]:
        label(title, 25, top - 24)
        for j in range(5):
            y = top + 38 * j
            cv2.line(image, (78, y), (966, y), (67, 57, 51), 1)
            label(f"{hi-(hi-lo)*j/4:.2f}", 14, y + 5)
        for key in keys:
            color = (241, 177, 61) if key == "desired" else (167, 227, 89)
            for gear in sorted({r["segment"] for r in rows}):
                pts = [
                    (
                        round(78 + 888 * (r["frame"] - start) * dt / duration),
                        round(
                            top
                            + 152
                            * (hi - r[key] * (100 if key == "lateral" else 1))
                            / (hi - lo)
                        ),
                    )
                    for r in rows
                    if r["segment"] == gear
                ]
                if pts:
                    cv2.polylines(
                        image, [np.array(pts, np.int32)], False, color, 2, cv2.LINE_AA
                    )
    label("Target", 725, 36, (241, 177, 61))
    label("Measured", 839, 36, (167, 227, 89))
    for t in range(0, int(duration) + 1, 4):
        label(str(t), int(78 + 888 * t / duration) - 6, 480)
    label("Time (s)", 824, 274)
    save_image(folder / "tracking.png", image)
