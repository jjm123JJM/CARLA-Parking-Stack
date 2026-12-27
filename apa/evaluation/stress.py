"""相同记录的单因素压力回放。不会重新驱动车辆，也不会修改原始观测。"""
import numpy as np
import cv2
from apa.camera_models import mount_matrix
from apa.contracts import Calibration, Camera, Frame, GridSpec, GroundModel
from dataclasses import replace
from apa.evaluation.slots import iou
from apa.localization import rot, rear_pose
from apa.mapping.occupancy import rasterize
from apa.perception.ipm import fuse
from apa.perception.slots import StripeDetector
from apa.planning.motion import footprint
from apa.mapping.grid import returns
from apa.mapping.live import Map


def matches(refs, predictions, pose, limit=0.65):
    """局部多边形与参考车位一对一关联，忽略没有标注覆盖的预测。"""
    edges = []
    for i, s in enumerate(predictions):
        q = np.array(s["corners_m"]) @ rot(pose[2]) + pose[:2]
        for j, r in enumerate(refs):
            b = np.array(r["corners"])
            if np.linalg.norm(q.mean(0) - b.mean(0)) > 2:
                continue
            overlap = iou(q, b)
            if overlap >= limit:
                edges.append((overlap, i, j))
    used, result = set(), {}
    for overlap, i, j in sorted(edges, reverse=True):
        if i in used or j in result:
            continue
        result[j] = (predictions[i], overlap)
        used.add(i)
    return result


def eligible(refs, truth, grid):
    return [
        s
        for s in refs
        if grid.contains(
            grid.pixels((np.array(s["corners"]) - truth[:2]) @ rot(-truth[2]))
        ).all()
    ]


def camera_replay(data, calibration, grid, rig, slot_cfg, refs):
    """只改侧相机俯仰标定或全图光强。保持同一个停稳关键帧与同一初检器。"""
    detect = StripeDetector(grid, slot_cfg)
    pose = data["truth"]
    free = [r for r in eligible(refs, pose, grid) if r["state"] == "free"]
    box = np.eye(4)
    box[:3, 3] = rig["body_center"]
    t = int(data["frame"])
    result = []
    for pitch in (0, -0.5, 0.5, -1.0, 1.0, -2.0, 2.0):
        cams = {}
        for n, c in calibration.items():
            m = np.asarray(c["mount_to_actor"])
            if n in ("left", "right"):
                m = m @ mount_matrix([0, 0, 0, pitch, 0, 0])
            cams[n] = Camera(
                data[n], t, float(data["time_s"]), Calibration(np.array(c["K"]), m)
            )
        view = fuse(
            Frame(
                t,
                cams,
                dict(matrix=box, extent=rig["body_extent"]),
                GroundModel("local", 0),
            ),
            grid,
        )
        for gain in (
            [1.0, 0.95, 0.9, 0.89, 0.88, 0.87, 0.86, 0.85, 0.8, 0.75]
            if pitch == 0
            else [1.0]
        ):
            # 这是渲染后数字增益，不能替代真实的不同曝光采集。
            v = replace(view, bgr=cv2.convertScaleAbs(view.bgr, alpha=gain))
            slots = [s.record() for s in detect(v)]
            pairs = matches(free, slots, pose)
            result.append(
                dict(
                    pitch_deg=pitch,
                    gain=gain,
                    eligible=len(free),
                    hits=len(pairs),
                    detections=len(slots),
                    iou_sum=sum(o for s, o in pairs.values()),
                )
            )
    return result


def lidar_replay(data, rig, params, refs, seed):
    """逐级删除同一随机序列中的点。参考框固定，仅诊断占用证据是否充分。"""
    from apa.mapping.occupancy import Occupancy
    from apa.perception.slots import Slot

    pts, pose = data["xyz"], data["truth"]
    grid = GridSpec(100, 100, params["grid_m"])
    group = eligible(refs, pose, grid)
    boxes = [
        Slot((np.array(r["corners"]) - pose[:2]) @ rot(-pose[2]), 1.0, i)
        for i, r in enumerate(group)
    ]
    order = np.random.default_rng(seed).random(len(pts))
    result = []
    for drop in (0, 0.25, 0.5, 0.75, 0.9, 0.99):
        cells = rasterize(pts[order >= drop], grid, rig, params)
        # 一帧只报告证据，不把同帧复制三次伪造时序确认。
        states = Occupancy(grid, dict(params, confirm_frames=1)).update(
            cells, boxes, "offline", 0, 0.0
        )
        result.append(
            dict(
                drop=drop,
                seed=seed,
                free=sum(s["state"] == "free" for s in group),
                occupied=sum(s["state"] == "occupied" for s in group),
                free_support=sum(
                    s["occupancy"] == "free" and r["state"] == "free"
                    for r, s in zip(group, states, strict=True)
                ),
                occupied_support=sum(
                    s["occupancy"] == "occupied" and r["state"] == "occupied"
                    for r, s in zip(group, states, strict=True)
                ),
                false_free=sum(
                    s["occupancy"] == "free" and r["state"] == "occupied"
                    for r, s in zip(group, states, strict=True)
                ),
            )
        )
    return result


def corrupt(
    poses, times, *, drift_m=0.0, drift_deg=0.0, sigma=0.0, latency=0.0, seed=0
):
    """定位输出级误差。延迟使用过去观测，漂移在整个记录中线性增长，白噪声独立。"""
    poses = np.asarray(poses, float)
    times = np.asarray(times, float)
    if len(times) < 2 or np.any(np.diff(times) <= 0) or latency < 0 or sigma < 0:
        raise ValueError("无效时间或噪声参数")
    elapsed = times - times[0]
    scale = elapsed / elapsed[-1]
    shifted = np.stack(
        [
            np.interp(elapsed - latency, elapsed, v)
            for v in (*poses[:, :2].T, np.unwrap(poses[:, 2]))
        ],
        1,
    )
    shifted[:, :2] += np.outer(scale * drift_m, rot(poses[0, 2])[1])
    shifted[:, 2] += scale * np.deg2rad(drift_deg)
    shifted[:, :2] += np.random.default_rng(seed).normal(0, sigma, (len(times), 2))
    return shifted


def localization_replay(telemetry, step, rig, limits, seed, start):
    """固定真实驾驶记录。以搜位终点为原点，量化后轴观测偏离与速度差分放大。"""
    log = telemetry["log"][start:]
    poses = np.array([r["pose"] for r in log])
    times = np.arange(len(log)) * step
    if len(times) < 2:
        return []

    def rear(p):
        return p[:, :2] + rig["rear_axle_x_m"] * np.c_[np.cos(p[:, 2]), np.sin(p[:, 2])]

    result = []
    for key, values in dict(
        drift_m=[0, 0.02, 0.05, 0.1, 0.2],
        drift_deg=[0.5, 1, 2, 3],
        sigma=[0.005, 0.01, 0.02, 0.05],
        latency=[0.05, 0.1, 0.2, 0.3],
    ).items():
        for v in values:
            a = corrupt(poses, times, seed=seed, **{key: v})
            delta = np.linalg.norm(rear(a) - rear(poses), axis=1)
            speed = np.linalg.norm(np.diff(a[:, :2], axis=0), axis=1) / step
            diff = np.diff(a[:, :2] - poses[:, :2], axis=0)
            result.append(
                dict(
                    model=key,
                    level=v,
                    seed=seed,
                    rear_p95_m=float(np.percentile(delta, 95)),
                    rear_end_m=float(delta[-1]),
                    position_rmse_m=float(
                        np.sqrt(np.mean(np.sum((a[:, :2] - poses[:, :2]) ** 2, axis=1)))
                    ),
                    relative_rmse_m=float(np.sqrt(np.mean(np.sum(diff**2, axis=1)))),
                    speed_peak=float(speed.max()),
                    overspeed=bool(speed.max() > 2.5),
                    budget_exceeded=bool(
                        delta[-1] >= limits["position_m"] - 1e-9
                        or abs(np.degrees(a[-1, 2] - poses[-1, 2]))
                        >= limits["heading_deg"] - 1e-9
                    ),
                )
            )
    return result


def terminal_sensitivity(telemetry, rig, ref, limits):
    # 假设后轴相对目标出现残差。保持其他条件不变，求首次破坏参考余量的采样值。
    end = rear_pose(np.array(telemetry["truth"][-1]), np.zeros(3), rig)
    q = np.array(ref["corners"], np.float32)

    def margin(p):
        return min(cv2.pointPolygonTest(q, tuple(x), True) for x in footprint(p, rig))

    out = dict(nominal_m=margin(end))
    for sign, label in [(-1, "minus"), (1, "plus")]:
        for dim, name, step, count in [
            (0, "long_m", 0.005, 100),
            (1, "lat_m", 0.005, 100),
            (2, "yaw_deg", 0.1, 100),
        ]:
            if out["nominal_m"] < limits["margin_m"]:
                out[name + "_" + label] = 0.0
                continue
            out[name + "_" + label] = None
            for i in range(1, count + 1):
                p = end.copy()
                if dim == 2:
                    p[2] += np.deg2rad(sign * i * step)
                else:
                    p[:2] += sign * i * step * rot(p[2])[dim]
                if margin(p) < limits["margin_m"]:
                    out[name + "_" + label] = i * step
                    break
    return out


def map_replay(folder, origin_frame, inputs, seed):
    """相同稀疏搜位帧重建地图，度量定位误差传播。参照为同采样无注入地图。"""
    rig = inputs["config"]["rig"]
    p = inputs["parameters"]
    keys, poses, scans = [], [], []
    files = sorted((folder / "samples").glob("*.npz"), key=lambda f: int(f.stem))
    for f in files:
        if int(f.stem) > origin_frame:
            break
        with np.load(f) as a:
            if str(a["phase"]) != "SEARCH":
                continue
            keys.append(int(a["frame"]))
            poses.append(a["pose"])
            scans.append(returns(a["xyz"], rig, p["occupancy"]))
    if len(scans) < 2:
        return []

    def rebuild(states):
        layer = Map(states[-1], p["tracking"]["ground_gap_m"])
        for t, pose, scan in zip(keys, states, scans, strict=True):
            layer.add(t, pose, scan, True)
        return layer.cells(keys[-1])

    poses = np.array(poses)
    times = np.array(keys) * rig["step_s"]
    base = rebuild(poses)
    online = np.load(folder / "map.npy")

    def compare(a, b):
        both = np.count_nonzero((a == 2) & (b == 2))
        either = np.count_nonzero((a == 2) | (b == 2))
        return dict(
            obstacle_iou=both / either if either else None,
            obstacle_to_free=int(np.count_nonzero((a == 2) & (b == 1))),
            occupied=int(np.count_nonzero(a == 2)),
            changed_cells=int(np.count_nonzero(a != b)),
        )

    rows = [dict(model="sampling", level=0, **compare(online, base))]
    for model, levels in dict(
        drift_m=[0.05, 0.1, 0.2],
        drift_deg=[0.5, 1.0, 2.0],
        sigma=[0.01, 0.02, 0.05],
        latency=[0.05, 0.1, 0.2],
    ).items():
        for value in levels:
            changed = corrupt(poses, times, seed=seed, **{model: value})
            rows.append(
                dict(model=model, level=value, **compare(base, rebuild(changed)))
            )
    return rows
