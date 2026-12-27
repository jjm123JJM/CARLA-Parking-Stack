"""几何声学近似。上层只能取得首个过阈回波，不能取得方向或物体标识。"""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Echo:
    sensor_id: str
    transmit_s: float
    receive_s: float
    distance_m: float | None
    amplitude: float
    status: str


def sound_speed(temp):
    return 331.3 + 0.606 * temp


class Array:
    def __init__(self, cfg, dt):
        self.p = cfg
        self.rng = np.random.default_rng(cfg["seed"])
        self.speed = sound_speed(cfg["temperature_c"])
        self.window = 2 * cfg["max_m"] / self.speed
        ids = sum(cfg["groups"], [])
        if (
            sorted(ids) != sorted(cfg["mounts"])
            or len(ids) != 12
            or not 0 < self.window < dt
        ):
            raise ValueError("探头分组或收发窗口错误")
        if (
            not 0 < cfg["presence_m"] < cfg["min_m"] < cfg["max_m"]
            or not 0 <= cfg["crosstalk_probability"] <= 1
        ):
            raise ValueError("USS 参数错误")

    def measure(self, key, stamp, xyz, incidence, interference=None):
        p = self.p

        def invalid(status):
            return Echo(key, stamp, stamp + self.window, None, 0.0, status)

        if key in p["failed"]:
            return invalid("fault")
        if (
            xyz.shape != (len(incidence), 3)
            or not np.isfinite(xyz).all()
            or not np.isfinite(incidence).all()
        ):
            return invalid("fault")
        x, y, z = xyz.T
        d = np.linalg.norm(xyz, axis=1)
        az = np.degrees(np.arctan2(y, x))
        el = np.degrees(np.arctan2(z, np.hypot(x, y)))
        u = az / (p["horizontal_deg"] / 2)
        v = el / (p["vertical_deg"] / 2)
        # 边缘衰减、斜面反射和双程传播损失。归一到固定角采样密度。
        amp = (
            np.exp(-1.4 * (u * u + v * v) - 2 * p["attenuation"] * d)
            * np.clip(abs(incidence), 0, 1) ** p["incidence_power"]
            / (d * d + 0.04)
        )
        ok = (
            (abs(u) <= 1.001)
            & (abs(v) <= 1.001)
            & (d <= p["max_m"])
            & (d >= p["presence_m"])
        )
        if np.any((d < p["presence_m"]) & (x > 0)):
            return invalid("blind")
        times = 2 * d[ok] / self.speed
        weights = amp[ok]
        if interference is not None:
            times = np.append(times, interference[0])
            weights = np.append(weights, interference[1])
        bins = np.rint(times / p["bin_s"]).astype(int)
        energy = np.bincount(bins, weights=weights)
        peaks = np.flatnonzero(energy >= p["threshold"])
        if not len(peaks):
            return invalid("no_echo")
        i = peaks[0]
        tof = float(np.average(times[bins == i], weights=weights[bins == i]))
        distance = tof * sound_speed(p["compensation_c"]) / 2
        if distance < p["min_m"]:
            return Echo(key, stamp, stamp + tof, None, float(energy[i]), "presence")
        noisy = distance + self.rng.normal(0, p["noise_m"])
        value = round(noisy / p["quantum_m"]) * p["quantum_m"]
        return Echo(
            key,
            stamp,
            stamp + tof,
            float(np.clip(value, p["min_m"], p["max_m"])),
            float(energy[i]),
            "range",
        )

    def group(self, index, stamp, clouds):
        group = self.p["groups"][index % len(self.p["groups"])]
        for key in group:
            interference = None
            if self.rng.random() < self.p["crosstalk_probability"]:
                # 同时隙另一发射器的直达脉冲代理，接收端不获知串扰标记。
                other = group[(group.index(key) + 1) % len(group)]
                delta = np.subtract(
                    self.p["mounts"][key][:3], self.p["mounts"][other][:3]
                )
                interference = (float(np.linalg.norm(delta) / self.speed), 0.1)
            yield self.measure(key, stamp, *clouds[key], interference)
