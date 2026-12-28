"""按仿真秒调度，采样、数据就绪、链路到达及消费可分开审计。"""
from collections import Counter, deque, defaultdict
from dataclasses import dataclass
import random
from math import isfinite


@dataclass(frozen=True)
class Message:
    topic: str
    sequence: int
    frame: int
    sampled: float
    arrival: float
    expires: float
    value: object


@dataclass(frozen=True)
class PlanStamp:
    version: int
    issued: float
    expires: float

    plan_id: int = 0
    pose_version: int = 0

    def valid(self, version, now):
        return self.version == version and self.issued <= now <= self.expires


class Bus:
    def __init__(self, cfg):
        self.cfg = cfg
        self.rng = random.Random(cfg["seed"])
        self.waiting = defaultdict(list)
        self.cache = defaultdict(lambda: deque(maxlen=cfg["capacity"]))
        self.seq = Counter()
        self.dropped = []
        self.stats = Counter()
        self.clock = -1.0
        if (
            type(cfg["capacity"]) is not int
            or cfg["capacity"] < 1
            or not 0 < cfg["plan_ttl_s"] < float("inf")
        ):
            raise ValueError("无效缓存或规划有效期")
        for c in cfg["channels"].values():
            if "drop_sequences" in c:
                pair = c["drop_sequences"]
                if (
                    not isinstance(pair, list)
                    or len(pair) != 2
                    or any(type(k) is not int for k in pair)
                    or not 1 <= pair[0] <= pair[1]
                ):
                    raise ValueError("通道中断序号无效")
            if (
                not all(
                    isfinite(c[k]) for k in ("loss", "delay_s", "jitter_s", "ttl_s")
                )
                or not 0 <= c["loss"] <= 1
                or min(c["jitter_s"], c["delay_s"]) < 0
                or c["ttl_s"] <= 0
            ):
                raise ValueError("无效链路")

    def send(self, topic, frame, sampled, value, ready=None):
        c = self.cfg["channels"][topic.split("/")[0]]
        ready = sampled if ready is None else ready
        if ready < sampled:
            raise ValueError("接收早于采样")
        self.seq[topic] += 1
        # 可复现的通道中断按发布序号注入，不向算法暴露故障标记。
        window = c.get("drop_sequences")
        if window and window[0] <= self.seq[topic] <= window[1]:
            self.dropped.append(dict(topic=topic, frame=frame, seq=self.seq[topic]))
            self.stats["lost"] += 1
            return
        if self.rng.random() < c["loss"]:
            self.stats["lost"] += 1
            return
        lag = max(0, c["delay_s"] + self.rng.uniform(-c["jitter_s"], c["jitter_s"]))
        msg = Message(
            topic,
            self.seq[topic],
            frame,
            sampled,
            ready + lag,
            sampled + c["ttl_s"],
            value,
        )
        q = self.waiting[topic]
        if len(q) >= self.cfg["capacity"]:
            q.pop(0)
            self.stats["overflow"] += 1
        q.append(msg)

    def advance(self, now):
        if now < self.clock:
            raise ValueError("时钟倒退")
        self.clock = now
        delivered = []
        for topic, q in self.waiting.items():
            keep = []
            for m in sorted(q, key=lambda m: m.arrival):
                if m.expires < now:
                    self.stats["expired"] += 1
                elif m.arrival > now:
                    keep.append(m)
                elif self.cache[topic] and self.cache[topic][-1].frame >= m.frame:
                    self.stats["late"] += 1
                else:
                    self.cache[topic].append(m)
                    delivered.append(m)
                    self.stats["received"] += 1
            self.waiting[topic] = keep
        return delivered

    def latest(self, topic):
        q = self.cache[topic]
        return q[-1] if q and q[-1].expires >= self.clock else None

    def paired(self, *, historical=False):
        """实时配对要求两路均新鲜。历史重建另受相机有效期和位姿缓存限制。"""
        # 相机和点云均可能后到。只输出最新且未消费过的同帧组合。
        # 历史几何配对沿用已入图扫描，实时控制仍通过 latest 独立检查点云时效。
        scans = {
            m.frame: m
            for m in self.cache["lidar"]
            if historical or m.expires >= self.clock
        }
        for m in reversed(self.cache["camera"]):
            if m.frame <= getattr(self, "paired_frame", -1):
                break
            if (
                m.frame in scans
                and abs(scans[m.frame].sampled - m.sampled) <= 0.001
                and m.expires >= self.clock
            ):
                self.paired_frame = m.frame
                return m.value
        return None

    def stamp(self, version, plan_id=0, pose_version=0):
        return PlanStamp(
            version,
            self.clock,
            self.clock + self.cfg["plan_ttl_s"],
            plan_id,
            pose_version,
        )


def inhibit_reason(bus, params):
    if bus is None:
        return None
    if any(bus.latest(k) is None for k in ("nav", "camera", "lidar")):
        return "SENSOR_TIMEOUT"
    near = False
    for key in params["ultrasonic"]["mounts"]:
        m = bus.latest("uss/" + key)
        if m is None:
            return "SENSOR_TIMEOUT"
        if m.value.status in ("fault", "blind"):
            return "SENSOR_FAULT"
        if m.value.status == "presence" or (
            m.value.distance_m is not None
            and m.value.distance_m <= params["ultrasonic"]["stop_m"]
        ):
            near = True
    return "NEAR_OBSTACLE" if near else None
