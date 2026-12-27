"""只读已完成的批次。多视角样本和人工稀疏监督分离，避免把真值作为网络输入。"""
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
from apa.contracts import VIEWS, GridSpec, Calibration, Camera, Frame, GroundModel
from apa.geometry import project
from apa.localization import rot
from apa.evaluation.benchmark import load
from apa.evaluation.slots import ordered
from apa.scenarios.catalog import record, validate_reference
from apa.perception.ipm import blocked_by_box, fuse
from apa.mapping.occupancy import rasterize


def projections(xy, calibration, rig):
    # 仅表明在视锥内且未被自身包围盒挡住。外界遮挡、地形起伏另行处理。
    pts = np.vstack([xy.T, np.zeros(len(xy)), np.ones(len(xy))])
    box = np.eye(4)
    box[:3, 3] = rig["body_center"]
    uv = {}
    for name, cal in calibration.items():
        m = np.array(cal["mount_to_actor"])
        pix, depth = project(pts, np.linalg.inv(m), np.array(cal["K"]))
        sensor = rig["sensors"][name]
        keep = (depth > 0) & (pix >= 0).all(0)
        keep &= (pix[0] < sensor["width"]) & (pix[1] < sensor["height"])
        keep &= ~blocked_by_box(
            m[:3, 3], pts, dict(matrix=box, extent=rig["body_extent"])
        )
        uv[name] = [p.round(2).tolist() if k else None for p, k in zip(pix.T, keep)]
    return uv


def annotations(refs, truth, grid, cal, rig):
    xy = np.vstack([ordered(s["corners"], -1.5) for s in refs])
    xy = (xy - truth[:2]) @ rot(-truth[2])
    pix = projections(xy, cal, rig)
    result = []
    for i, s in enumerate(refs):
        idx = slice(i * 4, i * 4 + 4)
        points = xy[idx]
        cells = grid.pixels(points)
        result.append(
            dict(
                id=s["id"],
                static_state=s["state"],
                corners_m=points.tolist(),
                bev_uv=cells.tolist(),
                in_grid=bool(grid.contains(cells).all()),
                camera_uv={k: v[idx] for k, v in pix.items()},
            )
        )
    return result


def aisle_labels():
    labels = record("maps", "town05_aisle_labels")
    validate_reference(labels)
    return labels


def sample_index(folder, entry, inputs, suite, variant, root):
    refs = aisle_labels()["slots"]
    if not entry["map"].endswith("/Town05_Opt"):
        raise ValueError("标签仅适用于 Town05_Opt")
    d = folder / "samples"
    cal = load(d / "calibration.json")
    rig = inputs["config"]["rig"]
    grid = GridSpec(**inputs["config"]["fusion"]["grid"])
    if set(cal) != set(VIEWS):
        raise ValueError("标定缺失")
    telemetry = (
        load(folder / "telemetry.json")
        if (folder / "telemetry.json").exists()
        else None
    )
    files = sorted(d.glob("*.npz"), key=lambda p: int(p.stem))
    if not files:
        raise ValueError(f"无样本 {folder}")
    last = None
    for path in files:
        with np.load(path, allow_pickle=False) as a:
            f, t, phase = int(a["frame"]), float(a["time_s"]), str(a["phase"])
            if f != int(path.stem) or not np.isfinite(t):
                raise ValueError(path)
            if last and (
                t <= last[1] or abs(t - last[1] - (f - last[0]) * 0.05) > 0.001
            ):
                raise ValueError("采样时钟不连续")
            last = f, t
            for n in VIEWS:
                im = a[n]
                spec = rig["sensors"][n]
                if im.dtype != np.uint8 or im.shape != (
                    spec["height"],
                    spec["width"],
                    3,
                ):
                    raise ValueError(f"{path} {n}")
            xyz = a["xyz"]
            if (
                xyz.ndim != 2
                or xyz.shape[1] != 3
                or len(xyz) < 100
                or not np.isfinite(xyz).all()
            ):
                raise ValueError(path)
            truth = a["truth"]
            if not np.isfinite(
                np.r_[truth, a["pose"], a["gnss"], a["imu"], a["speed"]]
            ).all():
                raise ValueError(path)
            if telemetry:
                i = f - telemetry["log"][0]["frame"]
                if i < 0 or not np.array_equal(truth, telemetry["truth"][i]):
                    raise ValueError("真值错位")
                row = telemetry["log"][i]
                if (
                    row["frame"] != f
                    or phase != row["phase"]
                    or not np.array_equal(a["pose"], row["pose"])
                ):
                    raise ValueError("位姿错位")
            labels = annotations(refs, truth, grid, cal, rig)
            # 所有场景共用同一批物理车位，不能随机拆帧并声称是独立测试。
            yield dict(
                session=entry["session"],
                suite=suite,
                variant=variant,
                run=entry["id"],
                split="development",
                group="Town05_Opt_aisle",
                phase=phase,
                frame=f,
                time_s=t,
                path=path.relative_to(root).as_posix(),
                points=len(xyz),
                supervised=bool(telemetry and phase == "SEARCH" and not entry["error"]),
                slots=labels,
            )


def load_example(root, item, inputs):
    """返回独立输入和稀疏标签。未标注区域、占用车位和边界带均不作为负例。"""
    root = Path(root).resolve()
    path = (root / item["path"]).resolve()
    if not path.is_relative_to(root):
        raise ValueError("样本路径越界")
    spec = GridSpec(**inputs["config"]["fusion"]["grid"])
    with np.load(path, allow_pickle=False) as a:
        if int(a["frame"]) != item["frame"] or float(a["time_s"]) != item["time_s"]:
            raise ValueError("索引已过期")
        x = {n: np.ascontiguousarray(a[n][:, :, ::-1]) for n in VIEWS}
        x.update(
            xyz=a["xyz"],
            pose=a["pose"],
            gnss=a["gnss"],
            imu=a["imu"],
            calibration=load(path.parent / "calibration.json"),
        )
    # 255 忽略，1 为侧线中心带，0 为已标空闲车位的内部。不会把入口画成实体横线。
    mask = np.full((spec.height, spec.width), 255, np.uint8)
    valid = []
    if item["supervised"]:
        for s in item["slots"]:
            if s["in_grid"] and s["static_state"] == "free":
                valid.append(s)
                poly = np.zeros_like(mask)
                cv2.fillConvexPoly(poly, np.int32(s["bev_uv"]), 1)
                mask[cv2.erode(poly, np.ones((15, 15), np.uint8)) > 0] = 0
        for s in valid:
            q = np.int32(s["bev_uv"])
            cv2.polylines(mask, [q[[3, 0]], q[[1, 2]]], False, 1, 3)
    # 点云伪标签有盲区。训练相机占用预测时不可将源点云当输入。
    cfg = inputs["parameters"]["occupancy"]
    size = round(20 / cfg["grid_m"])
    coarse = GridSpec(size, size, cfg["grid_m"])
    cells = rasterize(x["xyz"], coarse, inputs["config"]["rig"], cfg)
    return x, dict(slots=valid, weak_mask=mask, lidar_proxy=cells)


def index(root, batches, out):
    count = train = points = 0
    seen = set()
    cal = None
    with (out / "index.jsonl").open("w", encoding="utf8") as stream:
        for d, m, inputs in batches:
            for entry in m["runs"]:
                folder = d / entry["id"]
                if entry["session"] in seen:
                    raise ValueError("重复会话")
                seen.add(entry["session"])
                current = load(folder / "samples/calibration.json")
                if cal is not None and cal != current:
                    raise ValueError("跨会话标定变化")
                cal = current
                for item in sample_index(
                    folder, entry, inputs, m["suite"], m["variant"], root
                ):
                    count += 1
                    train += int(item["supervised"])
                    points += item["points"]
                    stream.write(
                        json.dumps(item, allow_nan=False, separators=(",", ":")) + "\n"
                    )
    return dict(
        frames=count,
        rgb=count * 4,
        points=points,
        search=train,
        sessions=len(seen),
        index_sha256=hashlib.sha256((out / "index.jsonl").read_bytes()).hexdigest(),
    )


def development_samples(results, *, bev=False):
    """按行惰性读取，输出 CHW RGB 和同帧标签。仅训练开发用，不做随机划分。"""
    root = Path(results) / "benchmarks"
    configs = {}
    sessions = {}
    with (Path(results) / "field/report/index.jsonl").open(encoding="utf8") as stream:
        for line in stream:
            item = json.loads(line)
            if not item["supervised"]:
                continue
            name = item["suite"] + ("-robust" if item["variant"] == "robust" else "")
            if name not in configs:
                configs[name] = load(root / name / "inputs.json")
                sessions[name] = {
                    r["id"]: r["session"]
                    for r in load(root / name / "manifest.json")["runs"]
                }
            if sessions[name].get(item["run"]) != item["session"]:
                raise ValueError("批次已更换，请重新构建训练索引")
            snap = configs[name]
            pair = model_example(root, item, snap, bev=bev)
            if pair is not None:
                yield pair


def model_example(root, item, snap, *, bev):
    """供训练与抽检共用，空监督样本跳过。"""
    x, y = load_example(root, item, snap)
    if not y["slots"]:
        return None
    if bev:
        # 既有 IPM 只用标定和局部地面。真值不会进入视觉输入。
        rig = snap["config"]["rig"]
        cameras = {}
        for n in VIEWS:
            c = x["calibration"][n]
            cameras[n] = Camera(
                x[n][:, :, ::-1].copy(),
                item["frame"],
                item["time_s"],
                Calibration(np.asarray(c["K"]), np.asarray(c["mount_to_actor"])),
            )
        box = np.eye(4)
        box[:3, 3] = rig["body_center"]
        view = fuse(
            Frame(
                item["frame"],
                cameras,
                dict(matrix=box, extent=rig["body_extent"]),
                GroundModel("local", 0),
            ),
            GridSpec(**snap["config"]["fusion"]["grid"]),
        )
        y["weak_mask"][~view.valid.astype(bool)] = 255
        x = dict(bev=view.bgr[:, :, ::-1].transpose(2, 0, 1).copy(), valid=view.valid)
    else:
        for n in VIEWS:
            x[n] = x[n].transpose(2, 0, 1).copy()
    return x, y
