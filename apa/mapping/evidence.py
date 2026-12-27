"""冻结地图时融合有限重复证据。未观测、车体先验与测量分开记录。"""
import numpy as np


def posterior(support, cfg):
    free, hit = cfg["ground_probability"], cfg["hit_probability"]
    cap = cfg["frame_cap"]
    if not 0 < free < 0.5 < hit < 1 or not 1 <= cap <= 100:
        raise ValueError("占用模型参数无效")
    weights = np.log([free / (1 - free), hit / (1 - hit)])
    odds = np.einsum("i,ijk->jk", weights, np.minimum(support, cap))
    return 1 / (1 + np.exp(-np.clip(odds, -12, 12)))
