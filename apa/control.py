"""分挡曲率标定与后轴 Pure Pursuit 误差反馈。"""
import numpy as np


def command(segment, pose, speed, p):
    q, s = segment["pose"], segment["s"]
    direction = segment["direction"]
    idx = int(np.argmin(np.linalg.norm(q[:, :2] - pose[:2], axis=1)))
    tangent = np.array([np.cos(q[idx, 2]), np.sin(q[idx, 2])])
    diff = pose[:2] - q[idx, :2]
    pos = s[idx] + direction * diff @ tangent
    lateral = diff @ np.array([-tangent[1], tangent[0]])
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
    k = np.interp(pos, s, segment["k"]) + pursuit(pose) - pursuit(q[idx])
    table = p["forward_k" if direction > 0 else "reverse_k"]
    steer = np.sign(k) * np.interp(abs(k), table, p["steer_input"])
    desired = np.interp(max(0.045, pos), s, segment["speed"])
    stop = remaining < 0.02
    err = desired - speed
    throttle = (
        np.clip(
            (0.165 if direction > 0 else 0.28) + (0.55 if err > 0 else 1.35) * err,
            0.012,
            0.42,
        )
        if err > -0.45
        else 0.0
    )
    brake = np.clip(-0.2 * (err + 0.45), 0, 0.35) if err < -0.45 else 0.0
    return dict(
        throttle=float(0 if stop else throttle),
        brake=float(0.75 if stop else brake),
        steer=float(steer),
        remaining=float(remaining),
        lateral=float(lateral),
        desired=float(desired),
        progress=float(pos),
    )
