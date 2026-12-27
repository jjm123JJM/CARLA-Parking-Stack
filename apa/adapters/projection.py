"""从当前地图采样地理坐标基。"""
import numpy as np
from apa.scenarios.catalog import affine


def projection(world_map, spawn):
    import carla

    def point(dx, dy):
        g = world_map.transform_to_geolocation(
            carla.Location(spawn["x"] + dx, spawn["y"] + dy, spawn["z"])
        )
        return np.array([g.longitude, g.latitude])

    return affine(
        point(0, 0), point(1, 0), point(0, 1), np.array([spawn["x"], spawn["y"]])
    )


PROFILES = ("nominal", "outage", "multipath")


class Receiver:
    """按仿真时间模拟 GNSS 降频、失锁或持续偏移，与滤波算法隔离。"""

    def __init__(self, project, cfg):
        self.project, self.cfg = project, cfg
        self.rng = np.random.default_rng(cfg["seed"])
        self.start = None
        self.index = 0
        if (
            cfg["profile"] not in PROFILES
            or type(cfg["gnss_period_frames"]) is not int
            or cfg["gnss_period_frames"] < 1
            or not 0 < cfg["fault_window_s"][0] < cfg["fault_window_s"][1]
            or np.shape(cfg["multipath_m"]) != (2,)
            or not np.isfinite(cfg["multipath_m"]).all()
        ):
            raise ValueError("GNSS 参数无效")

    def __call__(self, fix, t):
        cfg = self.cfg
        if self.start is None:
            self.start = t
        sample = self.index % cfg["gnss_period_frames"] == 0
        self.index += 1
        if not sample:
            return None, "skipped"
        begin, end = cfg["fault_window_s"]
        mode = cfg["profile"] if begin <= t - self.start < end else "nominal"
        # 相同种子及采样序号复用相同噪声，失锁时不读取坐标。
        noise = self.rng.normal(0, cfg["gnss_std_m"], 2)
        if mode == "outage" or fix is None:
            return None, "missing"
        if not np.isfinite(fix.timestamp) or abs(fix.timestamp - t) > 0.001:
            raise ValueError("GNSS 失步")
        point = self.project(fix)
        if not np.isfinite(point).all():
            return None, "missing"
        z = point + noise
        if mode == "multipath":
            z += cfg["multipath_m"]
        return z, "received"
