"""按感知候选锁定目标，不读取仿真标注。"""
import numpy as np


def select(slots, request):
    mode = request["mode"]
    if mode == "auto":
        return slots
    if mode == "track":
        return [s for s in slots if s["track_id"] == request["track"]]
    if mode != "fixed":
        raise ValueError("未知选位模式")
    # 固定测试意图是搜位结束时局部米制点击点，不能用参考框补全检测。
    near = [
        s
        for s in slots
        if np.linalg.norm(np.array(s["center_m"]) - request["click_m"])
        < request["gate_m"]
    ]
    return near if len(near) == 1 else []


def restricted(cells, grid, slot, policy, observed=()):
    # 仅用于直行通道垂直泊车。空位外按感知入口与通道宽度先验截断。
    x, y = grid.mesh()
    q = np.array(slot["corners_m"])
    # 按目标入口切线建立通道坐标，避免车体有偏航时切掉目标角点。
    tangent = q[1] - q[0]
    tangent = tangent / np.linalg.norm(tangent)
    normal = np.array([-tangent[1], tangent[0]]) * np.sign(slot["center_m"][1])
    d = x * normal[0] + y * normal[1]
    x = x * tangent[0] + y * tangent[1]
    entry = float(q[:2].mean(0) @ normal)
    target = abs(x - np.dot(slot["center_m"], tangent)) <= slot["width_m"] / 2
    # 对向车头遮挡时，用最近回波限定整段通道，避免从点云缺口穿过去。
    front = (cells == 2) & (d < 0) & (abs(x) < 6)
    lower = max(entry - policy["aisle_m"], d[front].max(initial=-np.inf) + 0.035)
    # 可见对排入口优先收紧通道，缺失时保留宽度上界和障碍约束。
    for other in observed:
        if other["center_m"][1] * slot["center_m"][1] < 0:
            lower = max(
                lower, -abs(np.mean(np.asarray(other["corners_m"])[:2] @ normal))
            )
    allowed = (d >= lower) & ((d <= entry) | target)
    return np.where(allowed, cells, 2).astype(np.uint8)
