"""从本地序列读取相机帧，不将仿真位姿传入感知模块。"""
import cv2
import numpy as np
from apa.contracts import Calibration, Camera, Frame, GroundModel
from apa.camera_models import mount_matrix


def sample_at(run, seq, row):
    cfg = seq["config"]
    r = cfg["rig"]
    box = np.eye(4)
    box[:3, 3] = r["body_center"]
    cameras = {}
    for name, cal in seq["calibration"].items():
        image = cv2.imread(str(run / str(row["frame"]) / (name + ".png")))
        sensor = r["sensors"][name]
        if image is None or image.shape[:2] != (sensor["height"], sensor["width"]):
            raise ValueError("原图缺失或尺寸错误")
        if image[::8, ::8].reshape(-1, 3).std(0).max() < cfg["evaluation"]["min_std"]:
            raise ValueError("相机信号异常")
        c = r["calibration"][name]
        mount = (
            mount_matrix(c["mount"])
            if c["mount"] is not None
            else np.array(cal["mount_to_actor"])
        )
        cameras[name] = Camera(
            image,
            row["frame"],
            row["times"][name],
            Calibration(np.array(cal["K"]), mount),
        )
    return Frame(
        row["frame"],
        cameras,
        dict(matrix=box, extent=r["body_extent"]),
        GroundModel("local", cfg["fusion"]["local_ground_z_m"]),
        session=seq["session"],
        snapshot_time_s=row["time"],
        required_views=tuple(r["sensors"]),
    )


def scan_at(run, lidar, row, skew):
    path = run / str(row["frame"]) / "lidar.npy"
    t = row["times"].get("lidar", float("nan"))
    if not abs(t - row["time"]) <= skew or not path.is_file():
        raise ValueError("雷达缺帧或不同步")
    scan = np.load(path, allow_pickle=False)
    if scan.ndim != 2 or scan.shape[1] != 4:
        raise ValueError("点云格式错误")
    # 车顶雷达的坐标轴与车身平行，使用录制时的平移外参。
    return scan[:, :3] + lidar["mount_m"]
