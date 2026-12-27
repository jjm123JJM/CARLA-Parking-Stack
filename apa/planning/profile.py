"""按挡积分连续曲率，并在弧长域内双向限制速度。"""
import numpy as np


def integrate(start, ds, k):
    da = ds * k
    yaw = start[2] + np.cumsum(da)
    theta = yaw - da / 2
    chord = ds * np.sinc(da / (2 * np.pi))
    return np.vstack(
        [
            start,
            np.c_[
                start[0] + np.cumsum(chord * np.cos(theta)),
                start[1] + np.cumsum(chord * np.sin(theta)),
                yaw,
            ],
        ]
    )


def speed_profile(s, k, q, sign, p):
    limit = p["forward_mps"] if sign > 0 else p["reverse_mps"]
    speed = np.minimum(limit, np.sqrt(p["lateral_accel"] / np.maximum(abs(k), 1e-6)))
    # 转向输入变化率约束和末段限速先合并，再双向传播至相邻采样点。
    table = p["forward_k" if sign > 0 else "reverse_k"]
    steer = np.sign(k) * np.interp(abs(k), table, p["steer_input"])
    ds = np.diff(s)
    slew = p["steer_rate_s"] * ds / np.maximum(abs(np.diff(steer)), 1e-8)
    speed[:-1] = np.minimum(speed[:-1], slew)
    speed[1:] = np.minimum(speed[1:], slew)
    speed[0] = speed[-1] = 0
    for i in range(1, len(s)):
        speed[i] = min(
            speed[i], np.sqrt(speed[i - 1] ** 2 + 2 * p["accel"] * ds[i - 1])
        )
    for i in range(len(s) - 2, -1, -1):
        speed[i] = min(speed[i], np.sqrt(speed[i + 1] ** 2 + 2 * p["decel"] * ds[i]))
    return dict(direction=sign, s=s, k=k, pose=q, speed=speed)
