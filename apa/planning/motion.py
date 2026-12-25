"""局部坐标 x 前 y 右，后轴位姿 [m,m,rad]，正转角向右。"""
import numpy as np
from apa.geometry import wheelbase_m


def advance(start, distance, steer, vehicle):
    # 恒曲率自行车模型的精确积分。弧长带符号，负数为倒车。
    x, y, a = start
    d = np.asarray(distance)
    da = d * np.tan(steer) / wheelbase_m(vehicle)
    chord = d * np.sinc(da / (2 * np.pi))
    return np.stack(
        [x + chord * np.cos(a + da / 2), y + chord * np.sin(a + da / 2), a + da],
        axis=-1,
    )


def footprint(poses, vehicle, margin=0):
    x, y, a = np.moveaxis(np.asarray(poses), -1, 0)
    offset = np.array(vehicle["body_center"][:2]) - [vehicle["rear_axle_x_m"], 0]
    corners = offset + np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * (
        np.array(vehicle["body_extent"][:2]) + margin
    )
    c, s = np.cos(a), np.sin(a)
    rotation = np.stack([np.stack([c, s], -1), np.stack([-s, c], -1)], -2)
    return corners @ rotation + np.stack([x, y], -1)[..., None, :]


def goal(slot, vehicle):
    # 车尾朝车位内部。把期望车身中心换算到后轴中心。
    a = np.radians(slot["heading_deg"])
    yaw = np.arctan2(-np.sin(a), -np.cos(a))
    c, s = np.cos(yaw), np.sin(yaw)
    offset = np.array(vehicle["body_center"][:2]) - [vehicle["rear_axle_x_m"], 0]
    return np.r_[np.array(slot["center_m"]) - offset @ np.array([[c, s], [-s, c]]), yaw]


def maneuver(target, r, vehicle, step):
    # 先沿通道直行调整，再以固定曲率倒车，最后倒直线。解析解两段直线长度。
    start = np.array([vehicle["rear_axle_x_m"], 0.0, 0.0])
    angle = target[2]
    if abs(np.sin(angle)) < 0.9:
        return None
    steer = -np.sign(angle) * np.arctan(wheelbase_m(vehicle) / r)
    arc = -abs(angle) * r
    end = advance(start, arc, steer, vehicle)
    back = (target[1] - end[1]) / np.sin(angle)
    if back > 1e-7:
        return None
    approach = target[0] - end[0] - back * np.cos(angle)
    segments = []
    path = [start[None, :]]
    for length, delta in [(approach, 0.0), (arc, steer), (back, 0.0)]:
        if abs(length) < 1e-7:
            continue
        ds = np.linspace(0, length, int(np.ceil(abs(length) / step)) + 1)[1:]
        path.append(advance(path[-1][-1], ds, delta, vehicle))
        segments.append(
            dict(
                signed_m=float(length),
                steer_deg=float(np.degrees(delta)),
                steps=len(ds),
            )
        )
    return np.vstack(path), segments
