"""运行参数严格校验。配置只选择已注册实现，不执行外部代码。"""
import json
from pathlib import Path
import numpy as np
from apa.contracts import GridSpec, BODY_MARGIN_M
from apa.camera_models import OpenCVCamera
import re

DEFAULT = Path(__file__).resolve().parents[1] / "config/system.json"


def keys(data, names):
    if not isinstance(data, dict) or set(data) != set(names.split()):
        raise ValueError(f"配置字段应为 {names}")


def settings(path=None):
    cfg = json.loads(Path(path or DEFAULT).read_text(encoding="utf8"))
    r = cfg["rig"]
    if "vehicle_file" in r:
        keys(r, "vehicle_file sensors_file calibration_file step_s")
        base = Path(path or DEFAULT).parent

        def load(name):
            return json.loads((base / r[name + "_file"]).read_text(encoding="utf8"))

        vehicle = load("vehicle")
        keys(vehicle, "vehicle body_center body_extent front_axle_x_m rear_axle_x_m")
        cfg["rig"] = dict(
            **vehicle,
            step_s=r["step_s"],
            sensors=load("sensors"),
            calibration=load("calibration"),
        )
    validate(cfg)
    return cfg


def channels(r):
    # 旧记录缺少独立通道表，按其原始公共参数展开，避免篡改已有采集。
    if "sensors" in r:
        return r["sensors"]
    return {
        n: dict(
            width=r["width"], height=r["height"], fov_deg=r["fov_deg"], mount=[*pose, 0]
        )
        for n, pose in r["mounts"].items()
    }


def optical(s, c):
    K = (
        c["K"]
        if c["K"] is not None
        else intrinsic(s["width"], s["height"], s["fov_deg"])
    )
    return OpenCVCamera(s["width"], s["height"], K, c["model"], c["distortion"])


def check_native(r):
    for n, s in channels(r).items():
        # 安装点落入保守遮挡盒时，整路地面射线都可能被错误遮蔽。
        if np.all(
            np.abs(np.asarray(s["mount"][:3]) - r["body_center"])
            <= np.asarray(r["body_extent"]) + BODY_MARGIN_M
        ):
            raise ValueError(f"{n} 安装位置位于自车遮挡盒内，请检查车身参数")
        c = r["calibration"][n]
        cam = optical(s, c)
        if (
            cam.fisheye
            or cam.d.any()
            or not np.allclose(cam.K, intrinsic(s["width"], s["height"], s["fov_deg"]))
        ):
            raise ValueError("CARLA 原生采集只支持理想针孔。其他标定请使用离线数据接口。")


def validate(cfg):
    keys(cfg, "rig fusion sync evaluation")
    r, f, t, e = [cfg[k] for k in ("rig", "fusion", "sync", "evaluation")]
    axle_fields = ""
    if "rear_axle_x_m" in r:
        axle_fields = " front_axle_x_m rear_axle_x_m"
        if (
            not r["body_center"][0] - r["body_extent"][0]
            < r["rear_axle_x_m"]
            < r["front_axle_x_m"]
            < r["body_center"][0] + r["body_extent"][0]
        ):
            raise ValueError("前后轴须在车身范围内")
    keys(
        r,
        "vehicle step_s sensors calibration body_center body_extent" + axle_fields
        if "sensors" in r
        else "vehicle width height fov_deg step_s mounts body_center body_extent",
    )
    sensors = channels(r)
    if not sensors or set(sensors) != set(r.get("calibration", sensors)):
        raise ValueError("传感器与标定名称不匹配")
    for name, sensor in sensors.items():
        keys(sensor, "width height fov_deg mount")
        if (
            not re.fullmatch("[a-z][a-z0-9_]*", name)
            or any(
                type(sensor[k]) is not int or sensor[k] < 4 for k in ("width", "height")
            )
            or not 0 < sensor["fov_deg"] <= 360
        ):
            raise ValueError("相机参数无效")
        c = r.get("calibration", {}).get(
            name, dict(model="pinhole", K=None, distortion=[], mount=None)
        )
        keys(c, "model K distortion mount")
        if c["model"] == "pinhole" and sensor["fov_deg"] >= 180:
            raise ValueError("针孔水平视场角必须小于180度")
        if c["model"] == "fisheye" and c["K"] is None:
            raise ValueError("鱼眼需要实测内参")
        optical(sensor, c)
        for pose in [
            sensor["mount"],
            c["mount"] if c["mount"] is not None else sensor["mount"],
        ]:
            if np.shape(pose) != (6,) or not np.isfinite(pose).all():
                raise ValueError("安装位姿必须包含六个有限数值")

    keys(f, "algorithm ground local_ground_z_m grid")
    keys(t, "max_skew_s max_gap_s")
    keys(e, "min_std min_coverage max_line_p95_m white_min saturation_max")
    if set(f["grid"]) - {"width", "height", "resolution_m", "center_x_m", "center_y_m"}:
        raise ValueError("未定义的网格参数")
    if not {"width", "height", "resolution_m"} <= set(f["grid"]):
        raise ValueError("缺少网格参数")
    GridSpec(**f["grid"])
    if f["ground"] not in ("simulator", "local") or not np.isfinite(
        f["local_ground_z_m"]
    ):
        raise ValueError("地面来源或高度无效")
    if not isinstance(r["vehicle"], str) or not r["vehicle"].startswith("vehicle."):
        raise ValueError("车型无效")
    for v in [r["body_center"], r["body_extent"]]:
        if np.shape(v) != (3,) or not np.isfinite(v).all():
            raise ValueError("车身参数无效")
    if min(r["body_extent"]) <= 0 or not 0 < r["step_s"] <= 0.1:
        raise ValueError("车身尺寸或仿真步长无效")
    if (
        not np.isfinite([*t.values(), *e.values()]).all()
        or not 0 <= t["max_skew_s"] < t["max_gap_s"]
        or not 0 < e["min_coverage"] <= 1
        or min(e["min_std"], e["max_line_p95_m"]) <= 0
        or not 0 < e["white_min"] <= 255
        or not 0 <= e["saturation_max"] <= 255
    ):
        raise ValueError("时间或评价阈值无效")


def intrinsic(width, height, fov):
    focal = float(width / (2 * np.tan(np.deg2rad(fov / 2))))
    # OpenCV remap 的整数坐标位于像素中心，视口几何中心需扣除半像素。
    return [[focal, 0, (width - 1) / 2], [0, focal, (height - 1) / 2], [0, 0, 1]]
