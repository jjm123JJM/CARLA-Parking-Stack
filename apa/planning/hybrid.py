"""带方向状态的 Hybrid A*。解析连接逐段重新积分，终点和扫掠均独立检查。"""
import heapq
from apa.planning.metrics import add, timing
from itertools import count
import numpy as np
from rsplan import planner
from apa.geometry import wheelbase_m
from apa.planning.motion import advance
from apa.planning.collision import sweep


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rollout(start, controls, v, step):
    parts = [np.asarray(start)[None, :]]
    for length, steer in controls:
        d = np.linspace(0, length, int(np.ceil(abs(length) / step)) + 1)[1:]
        if len(d):
            parts.append(advance(parts[-1][-1], d, steer, v))
    return np.vstack(parts)


def shots(start, end, r, v, step):
    # rsplan 1.0.10 的枚举接口。方向由 direction 指定，段长字段本身也可能带符号。
    paths = planner._solve_path(tuple(start), tuple(end), r, step)
    for path in paths:
        yield [
            (
                float(abs(s.length) * s.direction),
                float(
                    np.arctan(
                        {"left": 1, "right": -1, "straight": 0}[s.type]
                        * wheelbase_m(v)
                        / r
                    )
                ),
            )
            for s in path.segments
            if abs(s.length) > 1e-7
        ]


def cost(commands, penalty, previous=0):
    total = 0.0
    for d, _ in commands:
        total += abs(d) + (penalty if d * previous < 0 else 0)
        previous = d
    return total


def search(start, end, cells, grid, v, p, cfg):
    paths = connections(start, end, cells, grid, v, p, cfg)
    try:
        return next(paths)
    except StopIteration as stop:
        return None, stop.value


def connections(start, end, cells, grid, v, p, cfg, check=None):
    """保留搜索队列。一个连接优化失败时，继续产生不同的候选。"""
    radius = min(p["radii_m"])
    steer = np.arctan(wheelbase_m(v) / radius)
    penalty = cfg["change_cost_m"]
    seq = count()
    queue = []
    best = {}

    def push(a, g, commands):
        direction = int(np.sign(commands[-1][0])) if commands else 0
        key = (
            round(a[0] / cfg["xy_bin_m"]),
            round(a[1] / cfg["xy_bin_m"]),
            round(np.degrees(wrap(a[2])) / cfg["yaw_bin_deg"]),
            direction,
        )
        if best.get(key, np.inf) <= g:
            return
        best[key] = g
        h = max(np.linalg.norm(a[:2] - end[:2]), radius * abs(wrap(a[2] - end[2])))
        heapq.heappush(queue, (g + 1.4 * h, next(seq), key, g, a, commands))

    def safe(path):
        if check is not None:
            add("checks")
            with timing("check_s"):
                return check(path)
        mask = sweep(path, grid, v, p, radius)
        return mask is not None and (cells[mask] == 1).all()

    if not safe(np.vstack([start, end])):
        return 0
    push(start, 0, [])
    expanded = 0
    while queue and expanded < cfg["expansions"]:
        _, _, key, g, a, commands = heapq.heappop(queue)
        if g > best[key]:
            continue
        expanded += 1
        add("expanded")
        # 每隔若干扩展尝试跨多段的前进/倒车连接，受阻时继续搜索。
        if (expanded - 1) % cfg["shot_interval"] == 0 or np.linalg.norm(
            a[:2] - end[:2]
        ) < 1.0:
            add("rs_calls")
            tails = sorted(
                shots(a, end, radius, v, p["sample_m"]),
                key=lambda t: cost(t, penalty, key[-1]),
            )
            add("rs_paths", len(tails))
            for tail in tails:
                if not tail:
                    continue
                path = rollout(a, tail, v, p["sample_m"])
                if (
                    np.linalg.norm(path[-1, :2] - end[:2]) > 1e-5
                    or abs(wrap(path[-1, 2] - end[2])) > 1e-5
                ):
                    continue
                if safe(path):
                    yield commands + tail, expanded
        for direction in [1, -1]:
            for delta in [0, steer, -steer, 0.5 * steer, -0.5 * steer]:
                ctrl = [(direction * cfg["primitive_m"], float(delta))]
                path = rollout(a, ctrl, v, p["sample_m"])
                if safe(path):
                    push(path[-1], g + cost(ctrl, penalty, key[-1]), commands + ctrl)
    return expanded
