"""配置选择、同步观测和多路融合。在线、回放、验证共享构造入口。"""
import json
from functools import partial
from uuid import uuid4
import cv2
import numpy as np
from apa.contracts import (
    Camera,
    Calibration,
    Frame,
    SimulationGeometry,
    GroundModel,
    GridSpec,
    Fusion,
    BirdView,
)
from apa.perception.ipm import fuse
from apa.configuration import settings, validate, intrinsic, channels, check_native
from apa.camera_models import mount_matrix
from apa.storage import experiment, save_image, write_json, read

ALGORITHMS = {
    "ipm": ("1", lambda grid: partial(fuse, spec=grid)),
    "nearest": ("1", lambda grid: partial(fuse, spec=grid, nearest=True)),
}


def build(cfg):
    validate(cfg)
    f = cfg["fusion"]
    if f["algorithm"] not in ALGORITHMS:
        raise ValueError("未知融合算法")
    version, factory = ALGORITHMS[f["algorithm"]]
    grid = GridSpec(**f["grid"])
    return version, grid, factory(grid)


def load_frame(folder, cfg=None):
    if cfg is None and (folder / "fusion_report.json").is_file():
        cfg = json.loads(read(folder / "fusion_report.json")).get("config")
    cfg = cfg or settings()
    validate(cfg)
    meta = json.loads(read(folder / "capture.json"))
    rig = cfg["rig"]
    sensors = channels(rig)
    if meta["frame"] != meta["snapshot_frame"] or set(meta["cameras"]) != set(sensors):
        raise ValueError("缺少视角或快照帧号不匹配")
    if meta.get("rig"):
        recorded = meta["rig"]
        if channels(recorded) != sensors or any(
            recorded[k] != rig[k] for k in ("vehicle", "step_s")
        ):
            raise ValueError("不能在回放时修改物理安装和采集参数")
    if meta.get("source") == "external" and cfg["fusion"]["ground"] != "local":
        raise ValueError("外部数据只支持局部感知模式")
    if (meta.get("source") == "carla" or "ego_to_world" in meta) and "sensors" in rig:
        check_native(rig)
    cameras = {}
    for name in sensors:
        c = meta["cameras"][name]
        image = cv2.imread(str(folder / f"{name}_rgb.png"))
        if image is None:
            raise FileNotFoundError(name)
        if image.shape[:2] != (c["height"], c["width"]):
            raise ValueError(name + " 图像尺寸错误")
        K = np.array(c["K"])
        mount = np.array(c["mount_to_actor"])
        if (
            K.shape != (3, 3)
            or mount.shape != (4, 4)
            or not np.isfinite(K).all()
            or not np.isfinite(mount).all()
            or min(K[0, 0], K[1, 1]) <= 0
        ):
            raise ValueError("无效标定")
        if meta.get("source") == "external":
            if (c["width"], c["height"]) != (
                sensors[name]["width"],
                sensors[name]["height"],
            ):
                raise ValueError("外部数据分辨率与标定不一致")
        elif "horizontal_fov_deg" in c:
            if not np.allclose(
                K,
                intrinsic(c["width"], c["height"], c["horizontal_fov_deg"]),
                atol=1e-4,
            ):
                raise ValueError("图像标定与相机视场角不一致")
            if (c["width"], c["height"], c["horizontal_fov_deg"]) != tuple(
                sensors[name][k] for k in ("width", "height", "fov_deg")
            ):
                raise ValueError("回放应使用采集时的图像尺寸和视场角")
        cal = rig.get("calibration", {}).get(
            name, dict(model="pinhole", distortion=[], mount=None, K=None)
        )
        if meta.get("source") == "external":
            if (
                cal["mount"] is None
                or not np.allclose(mount_matrix(cal["mount"]), mount)
                or c["model"] != cal["model"]
                or c["distortion"] != cal["distortion"]
                or cal["K"] is None
                or not np.allclose(cal["K"], K)
            ):
                raise ValueError("外部图像的原标定与配置不符")
        if cal["K"] is not None:
            K = np.asarray(cal["K"], dtype=float)
        if cal["mount"] is not None:
            mount = mount_matrix(cal["mount"])
        cameras[name] = Camera(
            image,
            c["frame"],
            c["simulation_time"],
            Calibration(K, mount, cal["model"], tuple(cal["distortion"])),
        )
    # 世界坐标和射线拟合只进入显式选中的仿真辅助路径。
    sim = None
    if cfg["fusion"]["ground"] == "simulator":
        if meta.get("ground_source") == "local":
            raise ValueError("本次采集没有仿真射线记录，请使用 local")
        sim = SimulationGeometry(
            meta["reference"],
            np.array(meta["ego_to_world"]),
            {n: np.array(meta["cameras"][n]["camera_to_world"]) for n in sensors},
        )
        ground = GroundModel(
            "simulator",
            meta["ground_z"],
            tuple(meta["ground_plane"]) if meta.get("ground_plane") else None,
        )
        box = meta["box"]
    else:
        rig = cfg["rig"]
        transform = np.eye(4)
        transform[:3, 3] = rig["body_center"]
        box = {"matrix": transform, "extent": rig["body_extent"]}
        ground = GroundModel("local", cfg["fusion"]["local_ground_z_m"])
    return Frame(
        meta["frame"],
        cameras,
        box,
        ground,
        sim,
        meta.get("session", str(folder.resolve())),
        meta.get("snapshot_time_s"),
        tuple(sensors),
    )


def check_time(sample, sync):
    if (
        not sample.cameras
        or set(sample.cameras) != set(sample.required_views)
        or any(c.frame != sample.frame for c in sample.cameras.values())
    ):
        raise ValueError("所有配置的视角必须齐全且同帧")
    times = [c.time_s for c in sample.cameras.values()]
    if sample.snapshot_time_s is not None:
        times.append(sample.snapshot_time_s)
    if not np.isfinite(times).all() or max(times) - min(times) > sync["max_skew_s"]:
        raise ValueError("时间戳无效或不同步")
    return max(times)


def process(sample: Frame, fusion: Fusion | None = None, *, sync=None) -> BirdView:
    check_time(sample, sync or settings()["sync"])
    if fusion is None:
        fusion = build(settings())[2]
    view = fusion(sample)
    if (
        view.frame != sample.frame
        or view.bgr.dtype != np.uint8
        or view.bgr.shape != (*view.valid.shape, 3)
        or view.valid.ndim != 2
        or view.valid.dtype != np.bool_
        or not view.valid.size
        or not 0 < view.resolution_m < float("inf")
    ):
        raise ValueError("融合结果不符合 BirdView 约定")
    return view


class Stream:
    """时序算法可实现 reset。缺帧、跨会话、时钟回退时清空历史。"""

    def __init__(self, fusion, sync):
        self.fusion, self.sync, self.last = fusion, sync, None

    def reset(self):
        self.last = None
        if hasattr(self.fusion, "reset"):
            self.fusion.reset()

    def __call__(self, sample):
        try:
            t = check_time(sample, self.sync)
            if self.last:
                session, frame, previous = self.last
                if (
                    sample.session != session
                    or sample.frame != frame + 1
                    or not 0 < t - previous <= self.sync["max_gap_s"]
                ):
                    self.reset()
            view = process(sample, self.fusion, sync=self.sync)
            self.last = (sample.session, sample.frame, t)
            return view
        except Exception:
            self.reset()
            raise


def compute(folder, cfg):
    version, spec, algorithm = build(cfg)
    sample = load_frame(folder, cfg)
    view = Stream(algorithm, cfg["sync"])(sample)
    if (
        view.valid.shape != (spec.height, spec.width)
        or view.resolution_m != spec.resolution_m
    ):
        raise ValueError("算法输出与配置网格不匹配")
    return sample, view, version


def produce(folder, cfg):
    sample, view, version = compute(folder, cfg)
    for name, image in view.previews.items():
        if (
            not name.replace("_", "").isalnum()
            or name.endswith("_rgb")
            or name in ("coverage", "fused", "camera_views", "rgb")
        ):
            raise ValueError("无效的预览名")
        save_image(folder / f"{name}.png", image)
    save_image(folder / "fused.png", view.bgr)
    save_image(folder / "coverage.png", view.valid.astype(np.uint8) * 255)
    previews = []
    for name, camera in sample.cameras.items():
        # 等比例缩放，混用 4:3 和 16:9 时避免预览误导。
        h, w = camera.bgr.shape[:2]
        scale = min(640 / w, 360 / h)
        ww, hh = max(1, round(w * scale)), max(1, round(h * scale))
        preview = np.zeros((360, 640, 3), dtype=np.uint8)
        x, y = (640 - ww) // 2, (360 - hh) // 2
        preview[y : y + hh, x : x + ww] = cv2.resize(camera.bgr, (ww, hh))
        cv2.putText(
            preview, name, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2
        )
        previews.append(preview)
    cols = int(np.ceil(np.sqrt(len(previews))))
    previews.extend(np.zeros_like(previews[0]) for _ in range(-len(previews) % cols))
    save_image(
        folder / "camera_views.png",
        np.vstack(
            [np.hstack(previews[i : i + cols]) for i in range(0, len(previews), cols)]
        ),
    )
    report = {
        **view.metrics,
        "frame": sample.frame,
        "result_id": uuid4().hex,
        "config": cfg,
        "version": version,
        "ground_source": sample.ground.source,
    }
    write_json(folder / "fusion_report.json", report)
    return report


def render(folder, output=None, *, cfg=None):
    target = output or folder
    if target.resolve() != folder.resolve() and (
        target.resolve() in folder.resolve().parents
        or folder.resolve() in target.resolve().parents
    ):
        raise ValueError("回放输出须使用独立同级目录")
    if cfg is None and (folder / "fusion_report.json").is_file():
        cfg = json.loads(read(folder / "fusion_report.json")).get("config")
    with experiment(target, source=folder) as work:
        return produce(work, cfg or settings())
