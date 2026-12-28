"""低速平面 EKF。状态为车身原点 x、y、航向和有符号纵横向速度。"""
import numpy as np


def wheel_speed(previous, current, radius, dt):
    """前进时轮转角递减。相邻帧转动小于半圈，角度解缠后换算为 m/s。"""
    return np.radians((previous - current + 180) % 360 - 180) * radius / dt


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def point_covariance(cov, yaw, offset):
    """车体系固定点的世界坐标协方差，包含位置与偏航交叉项。"""
    x, y = offset
    c, s = np.cos(yaw), np.sin(yaw)
    j = np.array([[1, 0, -s * x - c * y], [0, 1, c * x - s * y]])
    return j @ cov[:3, :3] @ j.T


class Odometry:
    def __init__(self, measure, vehicle, cfg):
        if (
            any(
                type(cfg[k]) is not int or cfg[k] < minimum
                for k, minimum in (("calibration_frames", 3), ("still_frames", 1))
            )
            or not 0 <= cfg["turn_weight"] <= 1
        ):
            raise ValueError("静态标定或转向权重无效")
        self.measure, self.cfg = measure, cfg
        self.arm = -vehicle["rear_axle_x_m"]
        self.length = vehicle["front_axle_x_m"] + self.arm
        cx, cy = vehicle["body_center"][:2]
        dx, dy = vehicle["body_extent"][:2]
        self.corners = [(cx + i * dx, cy + j * dy) for i in (-1, 1) for j in (-1, 1)]

        self.std = np.radians(cfg["compass_std_deg"])
        self.gravity = []
        self.still = 0
        self.reacquiring = False
        if (
            type(cfg["wheel_interval_frames"]) is not int
            or cfg["wheel_interval_frames"] < 1
            or not 0 < cfg["rear_track_m"] < 5
            or len(cfg["reverse_bias"]) != 3
            or not np.isfinite(cfg["reverse_bias"]).all()
            or not 0 < cfg["reverse_range_mps"][0] < cfg["reverse_range_mps"][1]
        ):
            raise ValueError("轮速参数无效")
        self.last_wheel = -cfg["wheel_interval_frames"]
        self.previous_wheel = None
        self.last = None
        self.index = 0
        self.sigma = 0.0
        if any(
            not np.isfinite(cfg[k]) or cfg[k] <= 0
            for k in (
                "gnss_std_m",
                "wheel_std_mps",
                "wheel_gate_mps",
                "accel_std_mps2",
                "gyro_std_rad_s",
                "compass_std_deg",
                "limit_sigma_m",
                "differential_gate_mps",
                "transient_gate_mps",
                "creep_mps",
                "lateral_std_mps",
            )
        ):
            raise ValueError("定位参数无效")

    def correct(self, indices, innovation, std, gate=np.inf, *, recovery=False):
        h = np.eye(5)[indices]
        r = np.eye(len(indices)) * std**2
        s = h @ self.p @ h.T + r
        if innovation @ np.linalg.solve(s, innovation) > gate:
            return False
        if recovery:
            # 重捕首点仍按原观测方差做离群门控，再限制单次更新对位置的牵引。
            r += h @ self.p @ h.T
            s = h @ self.p @ h.T + r
        gain = np.linalg.solve(s, h @ self.p).T
        self.x += gain @ innovation
        a = np.eye(5) - gain @ h
        self.p = a @ self.p @ a.T + gain @ r @ gain.T
        return True

    def predict(self, dt, acceleration, gyro, steer):
        cfg = self.cfg
        # 先将上一帧速度旋转到当前车体系，再叠加 IMU 差分加速度。
        k = np.tan(steer) / self.length
        weight = cfg["turn_weight"] if abs(gyro - self.x[3] * k) < 0.08 else 0.0
        delta = dt * (gyro + weight * (self.x[3] * k - gyro))
        yaw = self.x[2] + delta
        c, s = np.cos(yaw), np.sin(yaw)
        world = np.array([[c, -s], [s, c]])
        c, s = np.cos(delta), np.sin(delta)
        body = np.array([[c, s], [-s, c]])
        vx, vy = body @ self.x[3:]
        self.x[3:] = np.array([vx, vy]) + acceleration * dt
        self.x[2] = yaw
        dx, dy = dt * world @ self.x[3:]
        self.x[:2] += [dx, dy]
        # 对航向、转角运动模型及加速度的雅可比传播到位置和速度。
        f = np.eye(5)
        f[3:, 3:] = body
        f[:2, 3:] = dt * world @ body
        f[:2, 2] = [-dy, dx]
        g = np.r_[f[:2, 2] + dt * world @ [vy, -vx], 1.0, vy, -vx]
        f[:, 3] += g * dt * weight * k
        noise = np.column_stack(
            (
                np.vstack((dt * world, np.zeros((1, 2)), np.eye(2)))
                * dt
                * cfg["accel_std_mps2"],
                g * dt * cfg["gyro_std_rad_s"],
            )
        )
        self.p = f @ self.p @ f.T + noise @ noise.T

    def rolling(self, left, right, gyro, control):
        cfg = self.cfg
        wheel = (left + right) / 2
        # 转向时内外轮路径不同。先扣除横摆产生的轮速差，再检查异常。
        if (
            abs(left - right - gyro * cfg["rear_track_m"])
            > cfg["differential_gate_mps"]
        ):
            return None, "differential"
        if control is None:
            return wheel, "raw"
        if control.get("brake", 1.0) > 0:
            return None, "braking"
        if (
            self.previous_wheel is None
            or abs(wheel - self.previous_wheel) > cfg["transient_gate_mps"]
        ):
            return None, "transient"
        if abs(wheel) < cfg["creep_mps"]:
            return None, "creep"
        if control.get("throttle", 0.0) == 0:
            return wheel, "coast"
        low, high = cfg["reverse_range_mps"]
        if control.get("reverse", False) and low <= -wheel <= high:
            # 仅适用于已标定的倒挡驱动工况，禁止外推到蠕行、制动或滑行。
            return wheel + np.polyval(cfg["reverse_bias"], -wheel), "calibrated"
        return None, "uncalibrated"

    def update(self, fix, imu, wheels, control=None, *, use_rolling=True):
        cfg = self.cfg
        t = imu.timestamp
        yaw = imu.compass - np.pi / 2
        ax, gyro = imu.accelerometer.x, imu.gyroscope.z
        left, right, steer = wheels
        if (
            not np.isfinite([t, yaw, ax, gyro, left, right, steer]).all()
            or abs(steer) >= np.pi / 2
        ):
            raise ValueError("底盘或 IMU 无效")
        if self.last is not None and not 0 < t - self.last < 0.1:
            raise ValueError("定位中断")
        # 静止时估计地面微倾引起的水平重力分量，随航向转回车体。
        ay = imu.accelerometer.y
        c, s = np.cos(yaw), np.sin(yaw)
        if not np.isfinite(ay):
            raise ValueError("横向加速度无效")
        if 2 <= self.index < cfg["calibration_frames"]:
            if max(abs(left), abs(right), abs(gyro)) > 0.05 or np.hypot(ax, ay) > 0.5:
                raise ValueError("静态 IMU 标定期间检测到运动或异常")
            self.gravity.append([ax * c - ay * s, ax * s + ay * c])
        bias = (
            np.mean(self.gravity, axis=0) @ np.array([[c, -s], [s, c]])
            if self.gravity
            else np.zeros(2)
        )
        wheel = (left + right) / 2
        z, status = self.measure(fix, t)
        used = False
        observation, source = self.rolling(left, right, gyro, control)
        if self.last is None:
            if z is None:
                raise ValueError("初始化缺少 GNSS")
            # 任务开始时已由适配器确认静止，忽略 IMU 前两帧差分尖峰。
            self.x = np.r_[z, yaw, 0.0, 0.0]
            self.p = np.diag(
                [cfg["gnss_std_m"] ** 2] * 2 + [self.std**2, 0.01**2, 0.01**2]
            )
            status = "init"
        else:
            dt = t - self.last
            acceleration = np.zeros(2) if self.index == 1 else np.array([ax, ay]) - bias
            self.predict(dt, acceleration, gyro, steer)
            self.correct([2], np.array([wrap(yaw - self.x[2])]), self.std, 9.0)
            # 相邻轮速误差高度相关，按间隔更新，避免过度收缩协方差。
            # 轮胎制动抱死不等于车身静止。连续静止才同时校正两个速度。
            quiet = (
                max(abs(left), abs(right)) < 0.008
                and abs(gyro) < 0.005
                and np.linalg.norm(acceleration) < 0.08
            )
            self.still = self.still + 1 if quiet else 0
            if self.still >= cfg["still_frames"] and np.linalg.norm(self.x[3:]) < 0.1:
                source = "stationary"
                used = self.correct([3, 4], -self.x[3:], 0.002)
            elif (
                use_rolling
                and observation is not None
                and abs(observation) > 0.02
                and abs(observation - self.x[3]) < cfg["wheel_gate_mps"]
                and self.index - self.last_wheel >= cfg["wheel_interval_frames"]
            ):
                residual = observation - self.x[3]
                std = cfg["wheel_std_mps"] * (2 if source == "calibrated" else 1)
                used = self.correct([3], np.array([residual]), std, 9.0)
                if used:
                    self.last_wheel = self.index
            # 后轴近似无侧滑，车身原点横向速度约为横摆角速度乘后轴臂长。
            self.correct(
                [4],
                np.array([self.arm * gyro - self.x[4]]),
                cfg["lateral_std_mps"],
                9.0,
            )
            if status == "missing":
                self.reacquiring = True
            if z is not None:
                accepted = self.correct(
                    [0, 1],
                    z - self.x[:2],
                    cfg["gnss_std_m"],
                    9.21,
                    recovery=self.reacquiring,
                )
                if accepted:
                    self.reacquiring = False
                status = "accepted" if accepted else "rejected"
        self.previous_wheel = wheel
        self.last = t
        self.index += 1
        self.x[2] = wrap(self.x[2])
        self.sigma = float(
            np.sqrt(
                max(
                    np.linalg.eigvalsh(point_covariance(self.p, self.x[2], pt))[-1]
                    for pt in self.corners
                )
            )
        )
        self.diagnostic = dict(
            gnss=status,
            xy=None if z is None else z.tolist(),
            wheel_used=used,
            wheel_source=source,
            wheel_observation=observation,
            wheels_mps=[left, right],
            steer_rad=steer,
            gyro_rad_s=gyro,
            ax_mps2=ax,
            ay_mps2=ay,
            gravity_mps2=bias.tolist(),
            yaw_rad=yaw,
            signed_mps=self.x[3],
            lateral_mps=self.x[4],
            stamp_s=t,
            corner_sigma_m=self.sigma,
            cov=self.p.tolist(),
        )
        return self.x[:3].copy(), float(np.linalg.norm(self.x[3:]))
