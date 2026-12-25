import numpy as np

AXES = np.array([[0, 1, 0], [0, 0, -1], [1, 0, 0]])


def ground_points(x, y, ref, z):
    # 地面点先按车辆航向旋转，再平移；参考点仍为 Actor 原点。
    angle = np.deg2rad(ref["yaw_deg"])
    return np.stack(
        [
            ref["x"] + np.cos(angle) * x - np.sin(angle) * y,
            ref["y"] + np.sin(angle) * x + np.cos(angle) * y,
            np.full_like(x, z),
            np.ones_like(x),
        ]
    )


def project(points, inverse, K):
    # 世界坐标 → CARLA 相机局部坐标 → 视觉相机坐标。
    optical = AXES @ (inverse @ points)[:3]
    depth = optical[2]
    pixel_h = K @ optical
    uv = pixel_h[:2] / np.where(depth > 1e-6, depth, 1.0)
    return uv, depth


def rear_axle_xy(xy, vehicle, *, to_actor=False):
    """车体平面内的同一点，Actor 原点与后轴中心间转换。两坐标系平行。"""
    delta = np.array([vehicle["rear_axle_x_m"], 0.0])
    return np.asarray(xy, dtype=float) + (delta if to_actor else -delta)


def wheelbase_m(vehicle):
    return vehicle["front_axle_x_m"] - vehicle["rear_axle_x_m"]
