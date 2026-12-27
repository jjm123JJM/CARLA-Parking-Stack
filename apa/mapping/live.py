"""固定规划原点下的静态与近期观测。"""
import numpy as np
from apa.localization import transform_xy
from dataclasses import dataclass
from apa.contracts import GridSpec
from apa.mapping.grid import fill_ground


@dataclass(frozen=True)
class MapSnapshot:
    tick: int
    version: int
    cells: np.ndarray
    probability: np.ndarray
    source: np.ndarray
    uncertainty: np.ndarray
    risk: np.ndarray
    occluded: np.ndarray


class Map:
    def __init__(self, origin, ground_gap_m=0.10):
        self.ground_gap_m = ground_gap_m
        self.origin = np.array(origin, copy=True)
        self.origin.flags.writeable = False
        self.version = 0
        self.layers = {}
        self.frozen = False
        self.grid = GridSpec(400, 400, 0.05)
        self.base = np.zeros((400, 400), np.uint8)
        # 每格每帧最多计一次。观测支持度供诊断使用，不能等同于占用概率。
        self.support = np.zeros((2, 400, 400), dtype=np.uint16)
        self.last_seen = np.full((2, 400, 400), -1, dtype=np.int32)
        self.recent = np.full_like(self.base, -1000, dtype=np.int32)

        self.probability = np.full(self.base.shape, 0.5)
        self.risk = np.ones(self.base.shape)
        self.uncertainty = np.ones(self.base.shape)
        self.source = np.zeros_like(self.base)
        self._active = np.zeros_like(self.base, dtype=bool)

    def add(self, tick, pose, scan, lock=False):
        if self.frozen and lock:
            raise RuntimeError("融合底图已锁定")
        for state, points in enumerate(scan, 1):
            uv = self.grid.pixels(transform_xy(points, pose, self.origin))
            x, y = uv[self.grid.contains(uv)].T
            if lock:
                # 同一帧同一栅格内的密集回波只贡献一票。
                self.support[state - 1, y, x] += 1
                self.last_seen[state - 1, y, x] = tick
            if not self.frozen and (state == 1 or lock):
                self.base[y, x] = np.maximum(self.base[y, x], state)
            if state == 2:
                self.recent[y, x] = np.maximum(self.recent[y, x], tick)

    def active(self, tick):
        active = (self.recent >= tick - 5) & (self.recent <= tick)
        if not np.array_equal(active, self._active):
            self._active = active.copy()
            self.version += 1
        return active

    def snapshot(self, tick):
        # 融合底图只读。短时障碍覆盖所有输出层，到期整层回退。
        cells = self.cells(tick)
        hit = self.active(tick)
        prob, source, uncertainty, risk = [
            a.copy()
            for a in (self.probability, self.source, self.uncertainty, self.risk)
        ]
        occluded = self.layers.get("occluded", np.zeros_like(hit)).copy()
        dynamic = hit & (self.base != 2)
        prob[dynamic] = 1.0
        source[dynamic] = 6
        risk[dynamic] = 1.0
        uncertainty[dynamic] = 0.0
        occluded[dynamic] = False
        for a in (cells, prob, source, uncertainty, risk, occluded):
            a.flags.writeable = False
        return MapSnapshot(
            tick, self.version, cells, prob, source, uncertainty, risk, occluded
        )

    def cells(self, tick):
        a = self.base.copy()
        if self.frozen:
            a[self.active(tick)] = 2
            return a
        # 车身先验只覆盖当前投影，不能用作外推地面测量。
        if self.source.any():
            a[(self.source == 3) & (a == 1)] = 0
        fill_ground(a, self.grid, self.ground_gap_m, 5)
        if self.source.any():
            a[(self.source == 3) & (a == 0)] = 1
        a[self.active(tick)] = 2
        return a
