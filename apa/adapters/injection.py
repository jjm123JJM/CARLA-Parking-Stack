"""只在试验适配层修改发布内容，算法看不到注入标志。"""
from dataclasses import replace
import numpy as np


class Injection:
    def __init__(self, kind):
        if kind not in ("camera", "r3", "sector"):
            raise ValueError(kind)
        self.kind = kind
        self.active = False
        self.events = []

    def arm(self, phase, speed):
        if self.kind == "sector":
            self.active = phase in ("BRAKE", "HOLD")
        elif not self.active:
            self.active = (
                phase == "FORWARD" and speed > 0.35
                if self.kind == "camera"
                else phase == "REVERSE" and speed > 0.2
            )

    def alter(self, topic, tick, value):
        if not self.active:
            return value
        removed = 0
        if self.kind == "camera" and topic == "camera":
            value = None
        elif self.kind == "r3" and topic == "uss/R3":
            value = replace(value, status="fault", distance_m=None, amplitude=0.0)
        elif self.kind == "sector" and topic == "lidar":
            keep = np.abs(value[:, 1]) > 0.72 * np.abs(value[:, 0] - 0.45)
            removed = int((~keep).sum())
            value = value[keep]
        else:
            return value
        self.events.append(dict(topic=topic, frame=tick, removed=removed))
        return value
