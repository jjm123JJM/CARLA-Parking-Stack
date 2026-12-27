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


def transform_xy(points, pose, origin):
    """将采样车体系中的点变换到指定原点。角度单位为弧度。"""
    rel = local(np.asarray(pose), np.asarray(origin))
    return np.asarray(points) @ rot(rel[2]) + rel[:2]


class PoseHistory:
    def __init__(self, capacity):
        if capacity < 1:
            raise ValueError("位姿缓存为空")
        self.capacity = capacity
        self.frames = {}
        self.version = 0

    def add(self, frame, stamp, pose):
        if self.frames:
            prev = next(reversed(self.frames))
            if frame <= prev or stamp <= self.frames[prev][0]:
                raise ValueError("位姿时序倒退")
        if not np.isfinite([stamp, *pose]).all():
            raise ValueError("位姿无效")
        self.frames[frame] = (stamp, np.array(pose, copy=True))
        if len(self.frames) > self.capacity:
            self.frames.pop(next(iter(self.frames)))
        self.version += 1

    def at(self, frame, stamp):
        entry = self.frames.get(frame)
        if entry is None or abs(entry[0] - stamp) > 0.001:
            raise ValueError("缺少同帧位姿")
        return entry[1].copy()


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
