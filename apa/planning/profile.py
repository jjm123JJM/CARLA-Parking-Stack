"""按换挡拆段。连续曲率插值，约束起终位姿并双向限制速度。"""
import numpy as np
from scipy.optimize import least_squares
from apa.geometry import wheelbase_m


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


def profile(case, v, p):
    controls = np.array(case["hybrid"]["controls"])
    groups = np.split(controls, np.where(np.diff(np.sign(controls[:, 0])) != 0)[0] + 1)
    count = len(groups)
    if not np.isfinite(controls).all() or np.any(controls[:, 0] == 0):
        raise ValueError("无效运动段")
    lengths = [abs(a[:, 0]).sum() for a in groups]
    base = []
    for group, length in zip(groups, lengths):
        s = np.linspace(0, length, max(2, round(length / 0.4) + 1))
        base.append(
            np.tan(
                group[
                    np.searchsorted(np.cumsum(abs(group[:, 0])), s).clip(
                        0, len(group) - 1
                    ),
                    1,
                ]
            )
            / wheelbase_m(v)
        )
    start = np.asarray(case.get("start", [v["rear_axle_x_m"], 0, 0]))
    target = np.array(case["goal"])

    def paths(z):
        a = start
        out = []
        i = 0
        for j, k0 in enumerate(base):
            knots = z[i : i + len(k0)]
            i += len(k0)
            size = int(np.ceil((lengths[j] + 0.6) / p["step_m"]))
            length = lengths[j] + z[-count + j]
            s = np.linspace(0, length, size + 1)
            k = np.interp(s, np.linspace(0, length, len(knots)), knots)
            ds = length / size * np.sign(groups[j][0, 0])
            q = integrate(a, ds, (k[1:] + k[:-1]) / 2)
            a = q[-1]
            out.append((s, k, q))
        return out

    def residual(z):
        tracks = paths(z)
        error = tracks[-1][-1][-1] - target
        terms = [error * 1000, z[-count:] * 0.6]
        i = 0
        for k0 in base:
            k = z[i : i + len(k0)]
            i += len(k0)
            terms.extend([k - k0, 2 * np.diff(k), 2 * np.diff(k, 2)])
        # 最后一段减小转角，使停车点附近的方向更稳定。
        return np.concatenate(terms + [3 * tracks[-1][1][-12::4]])

    bounds = np.r_[np.full(sum(map(len, base)), 1 / 3), np.full(count, 0.6)]
    z = least_squares(
        residual,
        np.concatenate(base + [np.zeros(count)]).clip(-bounds, bounds),
        bounds=(
            np.r_[-bounds[:-count], np.maximum(-0.6, 0.15 - np.array(lengths))],
            bounds,
        ),
        max_nfev=80,
    ).x
    result = []
    for j, (s, k, q) in enumerate(paths(z)):
        sign = int(np.sign(groups[j][0, 0]))
        result.append(speed_profile(s, k, q, sign, p))
    if np.linalg.norm(result[-1]["pose"][-1] - target) > 0.005:
        raise RuntimeError("平滑后终点偏移过大")
    return result


def speed_profile(s, k, q, sign, p):
    limit = p["forward_mps"] if sign > 0 else p["reverse_mps"]
    speed = np.minimum(limit, np.sqrt(p["lateral_accel"] / np.maximum(abs(k), 1e-6)))
    speed = np.minimum(speed, np.sqrt(2 * p["accel"] * s))
    speed = np.minimum(speed, np.sqrt(2 * p["decel"] * (s[-1] - s)))
    return dict(direction=sign, s=s, k=k, pose=q, speed=speed)
