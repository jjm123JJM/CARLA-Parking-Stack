"""从受限的泊车终点反向扩展，反转有符号弧长得到实际执行方向。"""
import cv2
import numpy as np
from apa.planning.motion import footprint
from apa.planning.hybrid import connections


def seeds(start, end, cells, grid, v, parking, cfg):
    # 搜索快速筛除明显冲突，最终按原网格完整扫掠验收。
    blocked = np.ascontiguousarray(cells != 1, dtype=np.uint8)
    tmp = np.empty_like(blocked)

    def clear(path):
        boxes = grid.pixels(footprint(path, v, parking["margin_m"]))
        if not grid.contains(boxes).all():
            return False
        x, y = boxes.min((0, 1))
        u, w = boxes.max((0, 1)) + 1
        patch = tmp[y:w, x:u]
        patch.fill(0)
        for q in boxes - [x, y]:
            cv2.fillConvexPoly(patch, q, 1)
        return not cv2.countNonZero(cv2.bitwise_and(patch, blocked[y:w, x:u]))

    seen = set()
    for commands, n in connections(end, start, cells, grid, v, parking, cfg, clear):
        ctrl = np.array([(-d, k) for d, k in commands[::-1]])
        parts = np.split(ctrl, np.flatnonzero(np.diff(np.sign(ctrl[:, 0]))) + 1)
        signature = tuple(round(part[:, 0].sum(), 1) for part in parts)
        if signature in seen or min(abs(part[:, 0].sum()) for part in parts) < 0.25:
            continue
        seen.add(signature)
        yield parts, n
