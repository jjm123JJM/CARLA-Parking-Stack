"""垂直泊车换挡序列的直接打靶优化。距离场仅引导搜索，最终逐格验算。"""
from apa.planning.metrics import timing, add
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.ndimage import map_coordinates
from apa.planning.collision import sweep
from apa.planning.profile import integrate, speed_profile
from apa.geometry import wheelbase_m
from apa.planning.seed import seeds


def candidates(start, end, cells, grid, v, tracking, policy, parking, search_cfg):
    # 每段独立转角节点，挡内线性插值。多组变量批量积分，同时求有限差分。

    with timing("field_s"):
        field = (
            cv2.distanceTransform((cells == 1).astype("uint8"), cv2.DIST_L2, 5)
            * grid.resolution_m
        )
        field -= (
            cv2.distanceTransform((cells != 1).astype("uint8"), cv2.DIST_L2, 5)
            * grid.resolution_m
        )
        if "map_risk" in parking:
            # 风险只收紧优化偏好，不修改最终碰撞检查和未知区禁行约束。
            field -= parking["risk_margin_m"] * cv2.GaussianBlur(
                parking["map_risk"], (9, 9), 2
            )
    radius = min(parking["radii_m"])
    offset = np.array(v["body_center"][:2]) - [v["rear_axle_x_m"], 0]
    hx, hy = v["body_extent"][:2]
    body = (
        np.array(
            [(x, y) for x in np.linspace(-hx, hx, 17) for y in (-hy, hy)]
            + [(x, y) for x in (-hx, hx) for y in np.linspace(-hy, hy, 8)]
        )
        + offset
    )
    if radius < 3 or 1 / radius > min(
        tracking["forward_k"][-1], tracking["reverse_k"][-1]
    ):
        raise ValueError("曲率超出标定范围")
    options = seeds(start, end, cells, grid, v, parking, search_cfg)
    for attempt in range(policy["attempts"]):
        with timing("search_s"):
            option = next(options, None)
        if option is None:
            break
        parts, expanded = option
        add("attempts")
        # 方向、分段和转角初值全部来自带符号的实际搜索结果。
        gears = len(parts)
        signed = np.array([part[:, 0].sum() for part in parts])
        lengths = abs(signed)
        sign = np.sign(signed)
        curves = []
        for part, length in zip(parts, lengths):
            knots = np.linspace(0, length, 7)
            idx = np.searchsorted(np.cumsum(abs(part[:, 0])), knots).clip(
                0, len(part) - 1
            )
            curves.extend(np.tan(part[idx, 1]) / wheelbase_m(v))
        z0 = np.r_[lengths, curves]
        steps = 44
        u = (np.arange(steps) + 0.5) / steps
        mat = np.maximum(0, 1 - abs(6 * u[:, None] - np.arange(7)))

        def residual(z, active=None):
            z = z.reshape(-1, len(z0))
            k = z[:, gears:].reshape(len(z), gears, 7)
            ds = np.repeat(z[:, :gears] * sign / steps, steps, axis=1)
            da = ds * (k @ mat.T).reshape(ds.shape)
            yaw = start[2] + da.cumsum(1)
            mid = yaw - da / 2
            chord = ds * np.sinc(da / (2 * np.pi))
            x = start[0] + (chord * np.cos(mid)).cumsum(1)
            y = start[1] + (chord * np.sin(mid)).cumsum(1)
            c, s = np.cos(yaw)[..., None], np.sin(yaw)[..., None]
            # 差分只对可能触发距离惩罚的采样点插值，保留原残差行顺序。
            if active is None:
                bx, by = body.T
                xx, yy = x[..., None], y[..., None]
            else:
                i, j = active
                bx, by = body[j].T
                xx, yy = x[:, i], y[:, i]
                c, s = c[:, i, 0], s[:, i, 0]
            px = xx + c * bx - s * by
            py = yy + s * bx + c * by
            dist = map_coordinates(
                field,
                [
                    grid.height / 2 - 0.5 - px / grid.resolution_m,
                    grid.width / 2 - 0.5 + py / grid.resolution_m,
                ],
                order=1,
            )
            err = np.stack([x[:, -1], y[:, -1], yaw[:, -1]], 1) - end
            return (dist, px, py), np.concatenate(
                [
                    err * 400,
                    (z[:, :gears] - lengths) * 0.15,
                    np.diff(k, axis=2).reshape(len(z), -1) * 1.3,
                    # 抑制挡内曲率突变，末段逐步回正以降低车角对航向误差的敏感度。
                    np.diff(k, 2, axis=2).reshape(len(z), -1) * 0.65,
                    k[:, -1, -2:] * np.array([1.5, 4.0]),
                    np.minimum(dist - 0.23, 0).reshape(len(z), -1) * 5,
                ],
                1,
            )

        def jac(z):
            # 仅几何与积分多路并行，避免每一列重复调用求解器。
            (dist, px, py), base = residual(z)
            delta = np.eye(len(z)) * 1e-5
            # 单个曲率扰动引起的最远点位移上界。用网格斜率上界保留临界点。
            length = z[:gears].sum() + 1e-5
            reach = length + np.linalg.norm(body, axis=1).max()
            bound = 1e-5 * (1 + reach * max(length, 1 / radius))
            border = (
                abs(px[0]) >= (grid.height - 1) * grid.resolution_m / 2 - bound
            ) | (abs(py[0]) >= (grid.width - 1) * grid.resolution_m / 2 - bound)
            active = np.nonzero((dist[0] <= 0.23 + 4 * bound) | border)
            head = base.shape[1] - dist.size
            cols = np.r_[np.arange(head), head + active[0] * len(body) + active[1]]
            result = np.zeros((base.shape[1], len(z)), order="F")
            batch = max(1, 160 // gears)
            for i in range(0, len(z), batch):
                values = residual(z + delta[i : i + batch], active)[1]
                result[cols, i : i + batch] = ((values - base[:, cols]) / 1e-5).T
            return result

        with timing("solve_s"):
            sol = least_squares(
                lambda z: residual(z)[1][0],
                np.clip(
                    z0,
                    np.r_[lengths, np.full(7 * gears, -1 / radius)],
                    np.r_[lengths, np.full(7 * gears, 1 / radius)],
                ),
                jac=jac,
                bounds=(
                    np.r_[np.minimum(lengths, 0.45), np.full(gears * 7, -1 / radius)],
                    np.r_[
                        np.maximum(lengths + 1.0, 10.0), np.full(gears * 7, 1 / radius)
                    ],
                ),
                max_nfev=90,
            )
        z = sol.x
        pose = start
        path = []
        for d, length, knots in zip(sign, z[:gears], z[gears:].reshape(gears, 7)):
            arc = np.linspace(0, length, int(np.ceil(length / tracking["step_m"])) + 1)
            k = np.interp(arc, np.linspace(0, length, 7), knots)

            q = integrate(pose, d * arc[1], (k[1:] + k[:-1]) / 2)
            path.append(speed_profile(arc, k, q, int(d), tracking))
            pose = q[-1]
        if np.linalg.norm(pose - end) > 0.005:
            continue
        with timing("sweep_s"):
            mask = sweep(
                np.vstack([r["pose"] for r in path]),
                grid,
                v,
                dict(sample_m=tracking["step_m"], margin_m=tracking["margin_m"]),
                radius,
            )
        if mask is not None and (cells[mask] == 1).all():
            path[0]["search"] = dict(
                expanded=expanded,
                attempt=attempt + 1,
                signed_m=signed.tolist(),
                controls=np.vstack(parts).tolist(),
            )
            yield path, mask
