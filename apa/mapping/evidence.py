"""冻结地图时融合有限重复证据。未观测、车体先验与测量分开记录。"""
import numpy as np
import cv2


def posterior(support, cfg):
    free, hit = cfg["ground_probability"], cfg["hit_probability"]
    cap = cfg["frame_cap"]
    if not 0 < free < 0.5 < hit < 1 or not 1 <= cap <= 100:
        raise ValueError("占用模型参数无效")
    weights = np.log([free / (1 - free), hit / (1 - hit)])
    odds = np.einsum("i,ijk->jk", weights, np.minimum(support, cap))
    return 1 / (1 + np.exp(-np.clip(odds, -12, 12)))


def complete(m, rig, cfg):
    raw = m.base.copy()
    m.measured = raw
    m.probability = posterior(m.support, cfg)
    m.source = raw.copy()
    x, y = m.grid.mesh()
    # 车身已经占据的投影只用作初始自车先验，不向车外作安全膨胀。
    own = (abs(x - rig["body_center"][0]) <= rig["body_extent"][0]) & (
        abs(y - rig["body_center"][1]) <= rig["body_extent"][1]
    )
    m.source[own & (raw == 0)] = 3
    # 远处扫描环间隙要求两端均有多帧地面，跨障碍或单侧外推一律禁止。
    reliable = (raw == 1) & (m.probability < 0.1)
    blocked = cv2.dilate((raw == 2).astype("uint8"), np.ones((5, 5), np.uint8)) > 0
    n = int(cfg["bridge_m"] / m.grid.resolution_m)
    if not 1 <= n <= 12:
        raise ValueError("插值跨度超限")
    for axis in (0, 1):
        idx = np.indices(raw.shape)[axis]
        before = np.maximum.accumulate(np.where(reliable, idx, -999), axis=axis)
        after = np.flip(
            np.minimum.accumulate(
                np.flip(np.where(reliable, idx, 999), axis), axis=axis
            ),
            axis,
        )
        obstacle = np.maximum.accumulate(np.where(blocked, idx, -999), axis=axis)
        ok = (after - before <= n) & (obstacle < before) & ~blocked
        # 两端之间不能存在靠近另一端的遮挡。
        next_hit = np.flip(
            np.minimum.accumulate(
                np.flip(np.where(blocked, idx, 999), axis), axis=axis
            ),
            axis,
        )
        m.source[ok & (next_hit > after) & (m.source == 0)] = 4
    m.base[m.source >= 3] = 1
    # 风险只参与已通过碰撞检查的候选排序，不能使未知或障碍变为可行。
    m.risk = np.where(m.source == 3, 0.0, m.probability)
