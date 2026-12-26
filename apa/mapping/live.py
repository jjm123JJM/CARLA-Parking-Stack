"""固定规划原点下的静态与近期观测。"""
import numpy as np
from apa.localization import local, rot
from apa.contracts import GridSpec
from apa.mapping.grid import fill_ground


class Map:
    def __init__(self, origin, ground_gap_m=0.10):
        self.ground_gap_m = ground_gap_m
        self.origin = origin
        self.grid = GridSpec(400, 400, 0.05)
        self.base = np.zeros((400, 400), np.uint8)
        self.recent = np.full_like(self.base, -1000, dtype=np.int32)

    def add(self, tick, pose, scan, lock=False):
        rel = local(pose, self.origin)
        for state, points in enumerate(scan, 1):
            uv = self.grid.pixels(points @ rot(rel[2]) + rel[:2])
            x, y = uv[self.grid.contains(uv)].T
            if state == 1 or lock:
                self.base[y, x] = np.maximum(self.base[y, x], state)
            if state == 2:
                self.recent[y, x] = tick

    def active(self, tick):
        return self.recent >= tick - 5

    def cells(self, tick):
        a = self.base.copy()
        fill_ground(a, self.grid, self.ground_gap_m, 5)
        a[self.active(tick)] = 2
        return a
