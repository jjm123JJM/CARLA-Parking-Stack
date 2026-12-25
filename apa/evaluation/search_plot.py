"""同一目标下显示被拒绝的解析路径与搜索结果。"""
import cv2
import numpy as np
from apa.planning.motion import footprint, maneuver
from apa.planning.hybrid import rollout
from apa.planning.collision import sweep
from apa.storage import save_image


def render(out, data, grid, maps):
    v, p = data["vehicle"], data["parking"]
    eligible = [
        s
        for s in data["runs"]
        if s["robust"] and s["hybrid"]["ok"] and not s["analytic"]["ok"]
    ]
    if not eligible:
        return None
    case = eligible[-1]
    r = min(p["radii_m"])
    goal = np.array(case["goal"])
    template = maneuver(goal, r, v, p["sample_m"])
    if template is None:
        return None
    cells = maps[case["index"]]
    slots = data["refined"][case["index"]]["slots"]
    start = np.array([v["rear_axle_x_m"], 0.0, 0.0])
    search = rollout(start, case["hybrid"]["controls"], v, p["sample_m"])

    def pix(xy):
        return np.rint(
            np.stack([300 + 30 * xy[..., 1], 300 - 30 * xy[..., 0]], -1)
        ).astype(np.int32)

    def text(im, t, x, y, color=(244, 244, 244), size=0.55):
        cv2.putText(im, t, (x, y), 0, size, color, 1, cv2.LINE_AA)

    panels = []
    boxes = []
    counts = []
    for i, path in enumerate([template[0], search]):
        mask = sweep(path, grid, v, p, r)
        if mask is None:
            return None
        hits = np.argwhere(mask & (cells == 2))
        counts.append(len(hits))
        canvas = np.array([[42, 31, 22], [84, 66, 50], [86, 83, 238]], np.uint8)[cells]
        canvas[mask & (cells == 1)] = (130, 110, 61) if i else (100, 78, 98)
        canvas[mask & (cells == 0)] = (30, 157, 244)
        canvas = cv2.resize(canvas, (600, 600), interpolation=cv2.INTER_NEAREST)
        for s in slots:
            chosen = s["track_id"] == case["track"]
            cv2.polylines(
                canvas,
                [pix(np.array(s["corners_m"]))],
                True,
                (120, 245, 137) if chosen else (142, 133, 124),
                3 if chosen else 1,
                cv2.LINE_AA,
            )
        pos = pix(path[:, :2])
        for j, (a, b) in enumerate(zip(pos, pos[1:])):
            forward = (
                np.diff(path[j : j + 2, :2], axis=0)[0]
                @ np.array([np.cos(path[j, 2]), np.sin(path[j, 2])])
                > 0
            )
            cv2.line(
                canvas,
                a,
                b,
                (255, 190, 72) if forward else (250, 250, 250),
                3,
                cv2.LINE_AA,
            )
        for y, x in hits:
            cv2.circle(
                canvas,
                (int(6 * x + 3), int(6 * y + 3)),
                10,
                (0, 230, 255),
                2,
                cv2.LINE_AA,
            )
        image = np.full((730, 600, 3), (34, 26, 19), np.uint8)
        image[70:670] = canvas
        text(
            image,
            "Hybrid A*  +  Reeds-Shepp" if i else "Analytic  /  R = %.1f m" % r,
            20,
            30,
            size=0.72,
        )
        text(
            image,
            f"Occupied cells in sweep   {len(hits)}",
            20,
            55,
            (104, 229, 156) if i else (121, 158, 255),
        )
        text(
            image,
            f"Frame {case['frame']}   /   Track {case['track']}   /   Forward: blue   Reverse: white",
            20,
            705,
        )
        panels.append(image)
        boxes.append(pix(footprint(path, v)) + np.array([0, 70], np.int32))
    video = cv2.VideoWriter(
        str(out / "comparison.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 20, (1200, 730)
    )
    if not video.isOpened():
        raise RuntimeError("视频写入失败")
    try:
        for k in range(161):
            images = []
            for panel, series in zip(panels, boxes):
                a = panel.copy()
                box = series[round((len(series) - 1) * k / 160)]
                cv2.polylines(a, [box], True, (255, 255, 255), 2, cv2.LINE_AA)
                cv2.line(a, box[0], box[1], (254, 180, 69), 5)
                images.append(a)
            frame = np.hstack(images)
            video.write(frame)
            if k == 90:
                save_image(out / "preview.png", frame)
    finally:
        video.release()
    return dict(
        frame=case["frame"],
        track=case["track"],
        analytic_hits=counts[0],
        hybrid_hits=counts[1],
    )
