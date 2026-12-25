"""光学坐标 x右 y下 z前。点和射线按列排列，像素使用 (u,v)。"""
from typing import Protocol
import cv2
import numpy as np


class CameraModel(Protocol):
    def project(self, xyz: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        ...

    def unproject(self, uv: np.ndarray) -> np.ndarray:
        ...

    def is_valid(self, uv: np.ndarray, depth: np.ndarray) -> np.ndarray:
        ...


class OpenCVCamera:
    """支持针孔及真实鱼眼标定的前半球。不会生成或变形原始传感器图像。"""

    def __init__(self, width, height, K, model="pinhole", distortion=()):
        self.width, self.height = width, height
        self.K = np.asarray(K, dtype=float)
        self.d = np.asarray(distortion, dtype=float)
        self.fisheye = model == "fisheye"
        if (
            model not in ("fisheye", "pinhole")
            or self.d.ndim != 1
            or self.d.size not in ((4,) if self.fisheye else (0, 4, 5, 8))
        ):
            raise ValueError("相机模型或畸变系数不匹配")
        if (
            self.K.shape != (3, 3)
            or not np.isfinite(self.K).all()
            or not np.isfinite(self.d).all()
            or min(self.K[0, 0], self.K[1, 1]) <= 0
            or not np.allclose(self.K[2], [0, 0, 1])
            or not np.allclose([self.K[0, 1], self.K[1, 0]], 0)
        ):
            raise ValueError("需要无偏斜的有效内参")

    def project(self, xyz):
        depth = xyz[2]
        if not self.fisheye and not self.d.any():
            return (self.K @ xyz)[:2] / np.where(depth > 1e-6, depth, 1.0), depth
        # 畸变模型只投影前方点，避免零深度和背面射线折回图像。
        ok = depth > 1e-5
        uv = np.full((2, xyz.shape[1]), -1.0)
        if ok.any():
            pts = np.ascontiguousarray(xyz[:, ok].T, dtype=float).reshape(-1, 1, 3)
            fn = cv2.fisheye.projectPoints if self.fisheye else cv2.projectPoints
            xy, _ = fn(pts, np.zeros(3), np.zeros(3), self.K, self.d)
            uv[:, ok] = xy.reshape(-1, 2).T
        return uv, depth

    def unproject(self, uv):
        fn = cv2.fisheye.undistortPoints if self.fisheye else cv2.undistortPoints
        xy = fn(
            np.ascontiguousarray(uv.T, dtype=float).reshape(-1, 1, 2),
            self.K,
            self.d if self.d.size else None,
        )
        return np.vstack([xy.reshape(-1, 2).T, np.ones(uv.shape[1])])

    def is_valid(self, uv, depth):
        u, v = uv
        return (
            (depth > 1e-5)
            & (u >= 1)
            & (u < self.width - 2)
            & (v >= 1)
            & (v < self.height - 2)
            & np.isfinite(depth)
        )


def camera_model(width, height, calibration) -> CameraModel:
    """算法只依赖投影协议，具体成像实现集中在这里选择。"""
    return OpenCVCamera(
        width, height, calibration.K, calibration.model, calibration.distortion
    )


def mount_matrix(pose):
    """CARLA 左手车辆坐标，米和角度，顺序 x y z pitch yaw roll。"""
    x, y, z, pitch, yaw, roll = pose
    p, a, r = np.deg2rad([pitch, yaw, roll])
    cp, ca, cr = np.cos([p, a, r])
    sp, sa, sr = np.sin([p, a, r])
    return np.array(
        [
            [cp * ca, ca * sp * sr - sa * cr, -ca * sp * cr - sa * sr, x],
            [cp * sa, sa * sp * sr + ca * cr, -sa * sp * cr + ca * sr, y],
            [sp, -cp * sr, cp * cr, z],
            [0, 0, 0, 1],
        ]
    )
