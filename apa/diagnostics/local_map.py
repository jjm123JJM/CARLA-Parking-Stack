"""局部地图与车位状态的联合回放。"""
import json
from apa.evaluation.references import town05
import cv2
import numpy as np
from apa.contracts import GridSpec
from apa.adapters.sequence import sample_at, scan_at
from apa.runtime.observations import Observations
from apa.mapping.occupancy import contours
from apa.evaluation.occupancy import score
from apa.resources import CONFIG
from apa.storage import read, save_image, write_json


def render(view, grid, cells, states):
    colors = {
        "unknown": (38, 182, 255),
        "free": (106, 231, 97),
        "occupied": (82, 82, 255),
    }
    chart = np.array([[60, 51, 46], [145, 106, 42], [72, 72, 245]], np.uint8)[cells]
    chart = cv2.resize(chart, (500, 500), interpolation=cv2.INTER_NEAREST)
    vis = np.full((590, 1000, 3), (34, 26, 20), np.uint8)
    vis[42:542] = np.hstack([cv2.resize(view.bgr, (500, 500)), chart])

    def label(t, x, y, c=(236, 240, 243), scale=0.5):
        cv2.putText(vis, t, (x, y), 0, scale, c, 1, cv2.LINE_AA)

    label(f"CAMERAS   /   Slot state      {view.frame}", 16, 27)
    label("LIDAR   /   Ground returns and obstacles", 520, 27)
    for s in states:
        quad = grid.pixels(s["corners_m"])
        center = grid.pixels(s["center_m"])
        color = colors[s["occupancy"]]
        for offset in (0, 500):
            pts = quad + [offset, 42]
            cv2.polylines(vis, [pts.astype(np.int32)], True, color, 2, cv2.LINE_AA)
        x, y = center + [0, 42]
        cv2.rectangle(vis, (x - 42, y - 10), (x + 42, y + 10), (30, 24, 20), -1)
        label(f'{s["track_id"]} {s["occupancy"].upper()}', x - 39, y + 4, color, 0.38)
    for i, k in enumerate(colors):
        label(k.upper(), 16 + i * 155, 572, colors[k])
    label("Blue: ground     Red: obstacle     Dark: unobserved", 520, 572)
    return vis


def replay(run, out, p):
    seq = json.loads(read(run / "sequence.json"))
    cfg = seq["config"]
    if cfg["fusion"]["ground"] != "local" or not seq.get("lidar"):
        raise ValueError("缺少局部标定或雷达")
    opts = json.loads(read(CONFIG / "slots.json"))
    sensor = Observations(cfg, opts, p)
    bev = sensor.grid
    if bev != GridSpec(500, 500, 0.04):
        raise ValueError("当前可视化要求20米居中网格")
    maps = []
    results = []
    video = cv2.VideoWriter(
        str(out / "occupancy.mp4"),
        cv2.VideoWriter_fourcc(*"mp4v"),
        1 / cfg["rig"]["step_s"],
        (1000, 590),
    )
    if not video.isOpened():
        raise RuntimeError("视频编码失败")
    try:
        for i, row in enumerate(seq["frames"]):
            points = scan_at(run, seq["lidar"], row, cfg["sync"]["max_skew_s"])
            img = sample_at(run, seq, row)
            view, cells, states = sensor.update(
                seq["session"], img.frame, row["time"], img, points
            )
            maps.append(cells)
            results.append(
                dict(
                    frame=view.frame,
                    time_s=row["time"],
                    slots=states,
                    contours_m=contours(cells, sensor.coarse),
                )
            )
            image = render(view, bev, cells, states)
            if i == len(seq["frames"]) // 2:
                save_image(out / "preview.png", image)
            video.write(image)
    finally:
        video.release()
    np.save(out / "grids.npy", np.stack(maps))
    write_json(
        out / "map.json",
        dict(session=seq["session"], params=p, slot_params=opts, frames=results),
    )
    refs = town05()["slots"]
    report = score(seq["frames"], results, bev, refs, opts["match_iou"])
    report.update(
        session=seq["session"],
        frames=len(results),
        max_skew_s=max(
            max(r["times"].values()) - min(r["times"].values()) for r in seq["frames"]
        ),
    )
    write_json(out / "summary.json", report)
    print(json.dumps(report, indent=2))
