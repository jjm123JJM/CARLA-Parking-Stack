"""用 OpenCV 导出视频与有符号误差曲线，无需额外绘图库。"""
import cv2
import numpy as np
from apa.storage import save_image


def title(img, text, x, y, size=0.55, color=(238, 241, 245)):
    cv2.putText(
        img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA
    )


def video_frame(view, spec, pose, edge, start):
    left = view.bgr.copy()
    right = left.copy()
    uv = spec.pixels(spec.world_xy(edge, pose))
    cv2.line(right, tuple(uv[0]), tuple(uv[1]), (15, 215, 255), 2, cv2.LINE_AA)
    panel = np.full((588, 1000, 3), (38, 28, 21), np.uint8)
    panel[44:544] = np.hstack([cv2.resize(im, (500, 500)) for im in (left, right)])
    title(panel, "LOCAL BEV    /    forward up", 18, 29)
    title(panel, "EVALUATION    /    P01-P02 reference", 515, 29, color=(15, 215, 255))
    title(
        panel,
        f'{pose["time"]-start:4.2f} s      {pose["speed"]*3.6:4.1f} km/h      {pose["way"]:4.2f} m      {pose["phase"].upper()}      frame {pose["frame"]}',
        18,
        573,
    )
    return panel


def chart(rows, params, dt, output):
    canvas = np.full((570, 1080, 3), (38, 28, 21), np.uint8)
    lags = params["delay_frames"]
    colors = [(182, 222, 70), (34, 196, 255), (110, 112, 255), (255, 172, 195)]
    fields = ["error_m", *[f"lag_{n}_m" for n in lags], "pitch_injected_error_m"]
    labels = [
        "Synchronized",
        *[f"Delay {n*dt*1000:.0f} ms" for n in lags],
        f"Pitch +{params['pitch_error_deg']} deg",
    ]
    title(canvas, "P01 / P02   |   Signed line offset along world Y (cm)", 42, 44, 0.85)
    for i, (label, c) in enumerate(zip(labels, colors)):
        x = 45 + 252 * i
        cv2.line(canvas, (x, 86), (x + 29, 86), c, 3)
        title(canvas, label, x + 39, 92, 0.57)
    duration = rows[-1]["time"] - rows[0]["time"]
    limit = max(
        40, 10 * int(1 + max(abs(row[k] or 0) * 10 for row in rows for k in fields))
    )
    X = lambda t: round(84 + 945 * t / duration)
    Y = lambda cm: round(315 - 185 * cm / limit)
    for y in range(-limit, limit + 1, 10):
        cv2.line(
            canvas,
            (84, Y(y)),
            (1029, Y(y)),
            (105, 98, 92) if y == 0 else (66, 56, 49),
            1,
        )
        title(canvas, str(y), 36, Y(y) + 5, 0.48)
    for t in range(int(duration) + 1):
        title(canvas, str(t), X(t) - 4, 531)
    title(canvas, "time (s)", 940, 535)
    for k, color in zip(fields, colors):
        last = None
        for r in rows:
            point = (
                None
                if r[k] is None
                else (X(r["time"] - rows[0]["time"]), Y(100 * r[k]))
            )
            if point and last:
                cv2.line(canvas, last, point, color, 2, cv2.LINE_AA)
            last = point
    save_image(output / "offsets.png", canvas)
