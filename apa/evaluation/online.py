"""控制完成后计算真值误差，俯视录像与控制日志按世界帧号匹配。"""
import numpy as np
import cv2
from apa.storage import write_json, save_image
from apa.localization import local, rot, rear_pose
from apa.planning.motion import footprint


def video_rows(out, live, log, dt):
    # 同步仿真结束后只等待在途 GPU 回调，不额外推动车辆或补造帧。
    import time

    deadline = time.monotonic() + 0.35
    while log[-1]["frame"] not in live.video and time.monotonic() < deadline:
        time.sleep(0.01)
    end = len(log)
    while end and log[end - 1]["frame"] not in live.video:
        end -= 1
    if not end or any(r["frame"] not in live.video for r in log[:end]):
        raise RuntimeError("录像丢帧")
    write_json(
        out / "video.json",
        dict(
            first=log[0]["frame"],
            last=log[end - 1]["frame"],
            frames=end,
            missing_tail_s=(len(log) - end) * dt,
        ),
    )
    return log[:end]


def finish(
    out,
    live,
    log,
    truth,
    base,
    events,
    maps,
    paths,
    slot,
    v,
    goal,
    sightings,
    dt,
):
    rear = rear_pose(truth[-1], truth[base], v)
    box = footprint(rear, v)
    margin = min(
        cv2.pointPolygonTest(np.array(slot["corners_m"], np.float32), tuple(pt), True)
        for pt in box
    )
    estimates = np.array([r["pose"] for r in log])
    error = np.linalg.norm(estimates[:, :2] - truth[:, :2], axis=1)
    event = {e["name"]: e["frame"] - log[0]["frame"] for e in events}
    result = dict(
        position_m=float(np.linalg.norm(rear[:2] - goal[:2])),
        heading_deg=float(abs(np.degrees(rear[2] - goal[2]))),
        margin_detected_m=margin,
        localization_p95_m=float(np.percentile(error, 95)),
        collisions=live.hits,
        speed_end=log[-1]["truth_speed_mps"],
        track=slot["track_id"],
        frames=len(log),
        events=events,
    )
    brakes = []
    for e in events:
        if e["name"] == "BRAKE":
            a = e["frame"] - log[0]["frame"]
        if e["name"] == "STOP":
            b = e["frame"] - log[0]["frame"]
            brakes.append(
                dict(
                    speed_mps=log[a]["truth_speed_mps"],
                    seconds=(b - a) * dt,
                    distance_m=float(np.linalg.norm(truth[a, :2] - truth[b, :2])),
                )
            )
    result.update(
        brakes=brakes,
        seconds=(len(log) - 1) * dt,
        images=len(sightings),
        replans=sum(e["name"] == "REPLAN" for e in events),
    )
    print(result, flush=True)
    write_json(out / "summary.json", result)
    write_json(out / "telemetry.json", dict(log=log, truth=truth.tolist(), slot=slot))

    video = cv2.VideoWriter(
        str(out / "online.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 1 / dt, (1260, 720)
    )
    if not video.isOpened():
        raise RuntimeError("无法编码")

    def pixel(xy):
        return np.rint(
            np.stack([270 + xy[..., 1] * 27, 270 - xy[..., 0] * 27], axis=-1)
        ).astype(np.int32)

    last_view = None
    try:
        recorded = video_rows(out, live, log, dt)
        for i, r in enumerate(recorded):
            f = r["frame"]
            if f not in live.video:
                raise RuntimeError("录像丢帧")
            image = np.full((720, 1260, 3), (38, 29, 22), np.uint8)
            image[:, :720] = cv2.imdecode(live.video[f], cv2.IMREAD_COLOR)
            panel = image[:540, 720:]
            if i < base:
                last_view = next(
                    (s for s in reversed(sightings) if s["sensor_frame"] <= f), None
                )
                if last_view:
                    for slot0 in last_view["slots"]:
                        cv2.polylines(
                            panel,
                            [pixel(np.array(slot0["corners_m"]))],
                            True,
                            {
                                "unknown": (42, 172, 243),
                                "occupied": (70, 66, 248),
                                "free": (135, 239, 120),
                            }[slot0["occupancy"]],
                            2,
                        )
                pose = np.zeros(3)
            else:
                cells = maps[max(t for t in maps if t <= f)]
                panel[:] = cv2.resize(
                    np.array([[50, 39, 30], [98, 75, 49], [79, 79, 238]], np.uint8)[
                        cells
                    ],
                    (540, 540),
                    interpolation=cv2.INTER_NEAREST,
                )
                pose = local(estimates[i], estimates[base])
                plan, s = paths[max(t for t in paths if t <= f)]
                cv2.polylines(
                    panel, [pixel(np.array(s["corners_m"]))], True, (135, 239, 120), 2
                )
                for j, z in enumerate(plan):
                    cv2.polylines(
                        panel,
                        [pixel(z["pose"][:, :2])],
                        False,
                        [(255, 192, 89), (127, 248, 154)][int(z["direction"] < 0)],
                        3,
                    )
            pose[:2] += np.array([v["rear_axle_x_m"], 0]) @ rot(pose[2])
            vehicle = pixel(footprint(pose, v))
            cv2.polylines(panel, [vehicle], True, (255, 255, 255), 2)
            cv2.line(panel, vehicle[0], vehicle[1], (255, 185, 77), 5)
            n = sum(e["name"] == "REPLAN" and e["frame"] <= f for e in events)
            lines = [
                f"{live.map_name}    /    {r['phase']}    /    {i*dt:.1f} s",
                f"Speed   {r['speed']:.2f} m/s      Replans   {n}",
                "Wheel + IMU EKF / GNSS " + r["localization"]["gnss"]
                if "localization" in r
                else "GNSS + IMU     /     LiDAR     /     4 RGB",
                "Live slot detection"
                if i < base
                else "Local map    /    5 cm per cell",
            ]
            for k, line in enumerate(lines):
                cv2.putText(
                    image,
                    line,
                    (740, 580 + 38 * k),
                    0,
                    0.65,
                    (223, 238, 248),
                    1,
                    cv2.LINE_AA,
                )
            video.write(image)
            if i == event.get("STOP", -100) + 12:
                save_image(out / "crossing.png", image)
            if i == len(recorded) - 1:
                save_image(out / "parked.png", image)
    finally:
        video.release()


def hold_video(out, live, log, dt):
    video = cv2.VideoWriter(
        str(out / "hold.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 1 / dt, (720, 720)
    )
    if not video.isOpened():
        raise RuntimeError("视频创建失败")
    try:
        for row in video_rows(out, live, log, dt):
            a = cv2.imdecode(live.video[row["frame"]], cv2.IMREAD_COLOR)
            cv2.rectangle(a, (0, 0), (720, 43), (34, 26, 19), -1)
            cv2.putText(
                a,
                f"{row['phase']}     {row['speed']:.2f} m/s",
                (18, 29),
                0,
                0.68,
                (255, 255, 255),
                2,
            )
            video.write(a)
    finally:
        video.release()
