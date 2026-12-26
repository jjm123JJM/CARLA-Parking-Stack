"""小范围平面定位。地图投影由适配器注入。"""
import numpy as np


def rot(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, s], [-s, c]])


def local(pose, origin):
    a = pose[2] - origin[2]
    return np.r_[
        (pose[:2] - origin[:2]) @ rot(-origin[2]), np.arctan2(np.sin(a), np.cos(a))
    ]


class Navigator:
    def __init__(self, project):
        self.project = project
        self.last = None

    def update(self, fix, imu):
        point = self.project(fix)
        yaw = imu.compass - np.pi / 2
        if not np.isfinite([*point, yaw, fix.timestamp]).all():
            raise ValueError("无效定位")
        speed = 0.0
        if self.last:
            old, t = self.last
            dt = fix.timestamp - t
            if not 0 < dt < 0.1:
                raise ValueError("定位中断")
            speed = np.linalg.norm(point - old) / dt
        self.last = point, fix.timestamp
        return np.r_[point, yaw], float(speed)


def rear_pose(pose, origin, v):
    rear = local(pose, origin)
    rear[:2] += np.array([v["rear_axle_x_m"], 0]) @ rot(rear[2])
    return rear
