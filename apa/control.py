"""分挡曲率标定与后轴 Pure Pursuit 误差反馈。"""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class TrackingState:
    progress: float
    speed: float
    steer: float


@dataclass(frozen=True)
class Control:
    state: TrackingState
    actuation: dict
    diagnostics: dict
    stop: bool


def ticks(p, key):
    return round(p[key] / p["dt"])


def validate_tracking(p):
    if any(
        type(x) not in (int, float) or not np.isfinite(x)
        for v in p.values()
        for x in (v if isinstance(v, list) else [v])
    ):
        raise ValueError("控制参数必须为有限数值")
    if not (
        p["margin_m"] >= 0
        and 0 <= p["steer_preview_s"] <= 0.3
        and 0 <= p["brake_preview_s"] <= 0.3
        and 0 < p["stop_buffer_m"] < 0.05
        and 0 < p["progress_gain"] <= 1
        and 0 < p["terminal_m"] <= 2
        and 0 < p["steer_rate_s"] <= 5
        and 0 < p["clear_s"] < p["hold_s"] <= 30
        and type(p["max_replans"]) is int
        and 0 <= p["max_replans"] <= 5
        and p["dt"] > 0
        and p["step_m"] > 0
    ):
        raise ValueError("控制参数越界")
    for key in ("shift_s", "settle_s", "segment_timeout_s", "hold_s", "clear_s"):
        if ticks(p, key) < 1 or abs(ticks(p, key) * p["dt"] - p[key]) > 1e-9:
            raise ValueError(key)
    if not (
        0 < p["stop_mps"] <= p["hold_stop_mps"] <= p["shift_max_mps"] <= 0.03
        and 0 < p["lateral_limit_m"] <= 0.30
        and 0 < p["overrun_m"] <= 0.14
        and 0
        < min(p["forward_feed"], p["reverse_feed"])
        <= max(p["forward_feed"], p["reverse_feed"])
        <= p["throttle_max"]
        <= 1
        and 0 <= p["overspeed_deadband_mps"] < p["reverse_mps"]
        and 0 < p["terminal_floor_mps"] < min(p["reverse_mps"], p["forward_mps"])
    ):
        raise ValueError("控制保护参数无效")
    for key in (
        "heading_gain",
        "speed_gain",
        "brake_gain",
        "terminal_gain",
        "accel",
        "decel",
        "lookahead_m",
        "lateral_accel",
        "steer_rate_s",
    ):
        if not 0 < p[key] < float("inf"):
            raise ValueError(key)
    for key in ("forward_k", "reverse_k", "steer_input"):
        a = np.asarray(p[key], float)
        if (
            a.ndim != 1
            or len(a) != len(p["steer_input"])
            or len(a) < 2
            or not np.isfinite(a).all()
            or a[0] != 0
            or not (np.diff(a) > 0).all()
        ):
            raise ValueError(key)
    if p["steer_input"][-1] != 1:
        raise ValueError("转向标定须覆盖全量程")


def limited(request, last, p):
    # 限制最终归一化指令，而非仅对轨迹曲率限速。制动不受转向约束阻塞。
    delta = p["steer_rate_s"] * p["dt"]
    return float(np.clip(request, max(-1, last - delta), min(1, last + delta)))


def exceeded(cmd, p):
    return (
        abs(cmd.diagnostics["lateral"]) > p["lateral_limit_m"]
        or cmd.diagnostics["remaining"] < -p["overrun_m"]
    )


def settled(cmd, p):
    return cmd.stop and cmd.state.speed < p["stop_mps"]


def command(segment, pose, speed, p, previous=None):
    q, s = segment["pose"], segment["s"]
    direction = segment["direction"]
    idx = int(np.argmin(np.linalg.norm(q[:, :2] - pose[:2], axis=1)))
    tangent = np.array([np.cos(q[idx, 2]), np.sin(q[idx, 2])])
    diff = pose[:2] - q[idx, :2]
    pos = s[idx] + direction * diff @ tangent
    lateral = diff @ np.array([-tangent[1], tangent[0]])
    raw_pos = pos
    # 末段只在同一挡内融合速度积分与几何投影，避免把一次定位跳变当作真实位移。
    if previous is not None and s[-1] - pos < p["terminal_m"]:
        predicted = previous.progress + 0.5 * (previous.speed + speed) * p["dt"]
        pos = predicted + p["progress_gain"] * (pos - predicted)
    remaining = s[-1] - pos
    look = p["lookahead_m"]
    sample = min(s[-1], pos + look)
    target = np.array([np.interp(sample, s, q[:, j]) for j in (0, 1)])
    if remaining < look:
        target += (
            direction
            * (look - remaining)
            * np.array([np.cos(q[-1, 2]), np.sin(q[-1, 2])])
        )

    def pursuit(a):
        d = target - a[:2]
        return 2 * d @ np.array([-np.sin(a[2]), np.cos(a[2])]) / max(d @ d, 0.04)

    # 从同一个前视点扣除参考轨迹自身的追踪曲率，保留误差反馈。
    preview = pos + speed * p["steer_preview_s"]
    ref = np.array([np.interp(pos, s, q[:, j]) for j in range(3)])
    error = ref[2] - pose[2]
    # 末端收敛航向。倒挡时相同曲率引起反向航向变化。
    weight = np.clip(remaining / p["terminal_m"], 0.0, 1.0)
    feedback = weight * (pursuit(pose) - pursuit(ref)) + (1 - weight) * direction * p[
        "heading_gain"
    ] * np.arctan2(np.sin(error), np.cos(error))
    k = np.interp(preview, s, segment["k"]) + feedback
    table = p["forward_k" if direction > 0 else "reverse_k"]
    steer = np.sign(k) * np.interp(abs(k), table, p["steer_input"])
    desired = np.interp(max(0.045, pos), s, segment["speed"])
    stop = remaining <= p["stop_buffer_m"] + speed * p["brake_preview_s"]
    if remaining < p["terminal_m"]:
        desired = min(
            desired, p["terminal_floor_mps"] + p["terminal_gain"] * max(remaining, 0)
        )
    # 低挡前馈补偿滚阻，误差反馈抑制起步冲击。超速时先撤油再制动。
    err = desired - speed
    feed = p["forward_feed" if direction > 0 else "reverse_feed"]
    throttle = np.clip(feed + p["speed_gain"] * err, 0.0, p["throttle_max"])
    brake = np.clip(-p["brake_gain"] * (err + p["overspeed_deadband_mps"]), 0, 0.35)
    if brake > 0:
        throttle = 0.0
    requested = float(steer)
    if previous is not None:
        steer = limited(requested, previous.steer, p)
    return Control(
        TrackingState(float(pos), float(speed), float(steer)),
        dict(
            throttle=float(0 if stop else throttle),
            brake=float(0.75 if stop else brake),
            steer=float(steer),
        ),
        dict(
            raw_progress=float(raw_pos),
            remaining=float(remaining),
            lateral=float(lateral),
            desired=float(desired),
            requested_steer=requested,
        ),
        bool(stop),
    )
