"""同一条车位线的跨帧稳定性。参考标注与仿真位姿仅用于评价。"""
import json, csv
from dataclasses import replace
from pathlib import Path
import cv2
import numpy as np
from apa.adapters.sequence import sample_at
from apa.evaluation.drive_plot import chart, video_frame
from apa.pipeline import build, Stream
from apa.camera_models import mount_matrix
from apa.storage import read, ROOT, write_json, save_image


def line_center(view, spec, pose, edge, params, e):
    # 在固定世界线段中间 70% 取样，沿法向查找白色条带中心。有效窗口与命中率均纳入报告。
    t = np.linspace(0.15, 0.85, 41)[:, None]
    xy = (1 - t) * edge[0, :2] + t * edge[1, :2]
    normal = np.array([edge[1, 1] - edge[0, 1], edge[0, 0] - edge[1, 0]])
    normal /= np.linalg.norm(normal)
    offsets = np.arange(
        -params["search_radius_m"],
        params["search_radius_m"] + 0.001,
        spec.resolution_m / 2,
    )
    pts = xy[:, None, :] + normal * offsets[:, None]
    uv = spec.pixels(spec.world_xy(pts.reshape(-1, 2), pose)).reshape(len(t), -1, 2)
    white = cv2.inRange(
        cv2.cvtColor(view.bgr, cv2.COLOR_BGR2HSV),
        (0, 0, e["white_min"]),
        (179, e["saturation_max"], 255),
    )
    inside = spec.contains(uv)
    on = np.zeros_like(inside)
    u, v = uv[inside].T
    on[inside] = view.valid[v, u] & (white[v, u] > 0)
    centers = []
    for line in on:
        ids = np.flatnonzero(line)
        if len(ids) < 2:
            continue
        bands = np.split(ids, np.where(np.diff(ids) > 1)[0] + 1)
        good = [
            b
            for b in bands
            if 2 <= len(b)
            and offsets[b[-1]] - offsets[b[0]] < 0.32
            and b[0] > 0
            and b[-1] < len(line) - 1
        ]
        if good:
            centers.append(min((float(offsets[b].mean()) for b in good), key=abs))
    return (float(np.median(centers)) if len(centers) >= len(t) * 0.5 else None), len(
        centers
    ) / len(t)


def delayed_error(rows, i, lag, point):
    # 旧观测误用当前位姿时，分隔线中点沿世界 y 的偏差。保留真实航向变化。
    old, now = rows[i - lag], rows[i]
    d = old["error_m"]
    if d is None:
        return None
    a = np.deg2rad(now["yaw_deg"] - old["yaw_deg"])
    return float(
        now["y"]
        + np.sin(a) * (point[0] - old["x"])
        + np.cos(a) * (point[1] + d - old["y"])
        - point[1]
    )


def stats(values):
    x = np.asarray([v for v in values if v is not None])
    if not x.size:
        return None
    return dict(
        n=int(x.size),
        median_m=float(np.median(x)),
        std_m=float(x.std()),
        p95_abs_m=float(np.percentile(abs(x), 95)),
    )


def analyze(run, output):
    seq = json.loads(read(run / "sequence.json"))
    cfg, params = seq["config"], seq["drive"]
    source = seq["frames"]
    _, grid, fn = build(cfg)
    stream = Stream(fn, cfg["sync"])
    refs = json.loads(read(ROOT / "config/town05_parking_slots_reference.json"))
    slot = next(s for s in refs["slots"] if s["id"] == "P01")
    edge = np.array(slot["corners_world_m"])[[1, 2]]
    mid = edge.mean(axis=0)
    rows = []
    lags = params["delay_frames"]
    perturbed = Stream(build(cfg)[2], cfg["sync"])
    delta = mount_matrix([0, 0, 0, params["pitch_error_deg"], 0, 0])
    if cfg["fusion"]["ground"] != "local" or set(seq["calibration"]) != set(
        cfg["rig"]["sensors"]
    ):
        raise ValueError("相机标定或地面模型不符")
    dt = cfg["rig"]["step_s"]
    if len(lags) != 2 or any(type(k) != int or not 0 < k < len(source) for k in lags):
        raise ValueError("需要两个有效延迟帧数")
    video = cv2.VideoWriter(
        str(output / "drive.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 1 / dt, (1000, 588)
    )
    if not video.isOpened():
        raise RuntimeError("无法写出视频")
    try:
        for i, row in enumerate(source):
            sample = sample_at(run, seq, row)
            view = stream(sample)
            video.write(video_frame(view, grid, row, edge, source[0]["time"]))
            error, hit = line_center(view, grid, row, edge, params, cfg["evaluation"])
            tilted = {
                n: replace(
                    c,
                    calibration=replace(
                        c.calibration,
                        mount_to_actor=c.calibration.mount_to_actor @ delta,
                    ),
                )
                for n, c in sample.cameras.items()
            }
            other = perturbed(replace(sample, cameras=tilted))
            shifted, _ = line_center(other, grid, row, edge, params, cfg["evaluation"])
            out = {k: v for k, v in row.items() if k != "times"}
            out.update(
                error_m=error,
                hit_fraction=hit,
                pitch_injected_error_m=shifted,
                skew_s=max(abs(t - row["time"]) for t in row["times"].values()),
            )
            rows.append(out)
            for lag in lags:
                out[f"lag_{lag}_m"] = (
                    delayed_error(rows, i, lag, mid) if i >= lag else None
                )
            if i in (0, len(source) // 2, len(source) - 1):
                save_image(output / f"bev_{i}.png", view.bgr)
            if i % 20 == 0:
                print("BEV", i, len(source), flush=True)
    finally:
        video.release()
    chart(rows, params, dt, output)
    with (output / "frames.csv").open("w", encoding="utf8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    moving = [r for r in rows if r["speed"] > 0.3]
    if not moving:
        raise ValueError("无运动样本")
    base = stats(r["error_m"] for r in moving)
    coverage = sum(r["error_m"] is not None for r in moving) / len(moving)
    paired = [
        r
        for r in moving
        if all(r[f"lag_{k}_m"] is not None for k in lags) and r["error_m"] is not None
    ]
    results = {
        k: stats(r[k] for r in paired)
        for k in ["error_m"] + [f"lag_{k}_m" for k in lags]
    }
    cleanup = json.loads(read(run / "cleanup.json"))
    tilted = stats(r["pitch_injected_error_m"] for r in moving)
    checks = dict(
        tilt_coverage=bool(tilted and tilted["n"] >= len(moving) * params["min_visible_fraction"]),
        continuous=all(
            b["frame"] == a["frame"] + 1
            and abs(b["time"] - a["time"] - cfg["rig"]["step_s"]) < 1e-4
            for a, b in zip(rows, rows[1:])
        ),
        stopped=rows[-1]["speed"] < 0.03 and rows[-1]["way"] >= params["brake_at_m"],
        no_collision=not seq["collisions"],
        visible=coverage >= params["min_visible_fraction"],
        stable=bool(base and base["std_m"] <= params["max_jitter_m"]),
        aligned=bool(base and base["p95_abs_m"] <= cfg["evaluation"]["max_line_p95_m"]),
        cleanup={"weather_restored", "settings_restored", "actors_absent"}.issubset(cleanup)
        and all(v is True for v in cleanup.values()),
    )
    checks["delay_pairs"] = len(paired) >= len(moving) * params["min_visible_fraction"]
    result = dict(
        session=seq["session"],
        delay_ms=[round(k * dt * 1000) for k in lags],
        tilt_deg=params["pitch_error_deg"],
        frames=len(rows),
        moving=len(moving),
        duration_s=rows[-1]["time"] - rows[0]["time"],
        distance_m=rows[-1]["way"],
        peak_speed_mps=max(r["speed"] for r in rows),
        max_skew_s=max(r["skew_s"] for r in rows),
        pitch_range_deg=[min(r["pitch"] for r in rows), max(r["pitch"] for r in rows)],
        visible_fraction=coverage,
        baseline=base,
        paired_delay=results,
        tilted=tilted,
        checks=checks,
        passed=all(checks.values()),
    )
    write_json(output / "summary.json", result)
    return result
