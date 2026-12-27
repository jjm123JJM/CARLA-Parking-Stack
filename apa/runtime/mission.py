"""在线任务调度。仿真对象、标注与评分不进入规划接口。"""
import numpy as np
from time import perf_counter
from apa.mapping.grid import returns
from apa.localization import local, rear_pose, PoseHistory
from apa.runtime.observations import SearchBuffer, finalize
from apa.runtime.tracking import Tracker
from apa.planning.online import choose
from apa.control import command
from apa.perception.refine import estimate
from apa.runtime.transport import inhibit_reason


class Mission:
    def __init__(
        self,
        session,
        case,
        cfg,
        params,
        live,
        nav,
        intervention,
        record,
        *,
        keyframes=None,
        planner=choose,
        controller=command,
        estimator=estimate,
        buffer_factory=SearchBuffer,
        tracker_factory=Tracker,
    ):
        self.search_m, self.speed_mps = case["search_m"], case["speed_mps"]
        self.params, self.vehicle = params, cfg["rig"]
        self.live, self.nav, self.intervention, self.record = (
            live,
            nav,
            intervention,
            record,
        )
        self.planner, self.controller, self.estimator = planner, controller, estimator
        self.buffer = buffer_factory(session, cfg, params)
        self.inhibit = None
        self.tracker_factory = tracker_factory
        self.phase = "SEARCH"
        self.request = case.get("request", {"mode": "auto"})
        self.locked = False
        self.map = None
        self.keyframes = keyframes
        self.bus = getattr(live, "bus", None)
        self.poses = PoseHistory(self.bus.cfg["capacity"]) if self.bus else None
        self.plan_id = 0
        self.stamp = None

    def event(self, name):
        self.record.event(name, self.t)

    def tick(self, **control):
        t, fix, imu, xyz = self.live.tick(parking=self.phase != "SEARCH", **control)
        self.t = t
        self.pose, self.speed = self.nav.update(fix, imu, self.live.wheels, control)
        if self.live.hits:
            self.record.collision(self.live.hits)
            raise RuntimeError("collision")
        if self.speed > 2.5:
            raise RuntimeError("overspeed")
        img = self.live.image(t)
        self.poses.add(t, imu.timestamp, self.pose)
        for m in self.live.arrived:
            if m.topic == "lidar":
                self.observe(m.frame, self.poses.at(m.frame, m.sampled), m.value)
            elif self.map is None and m.topic.startswith("uss/"):
                self.buffer.echoes[m.value.sensor_id] = (
                    m.value,
                    self.poses.at(m.frame, m.sampled),
                )
        # 仅消费真实同帧配对，未发布雷达的帧不伪造空闲观测。
        if img is not None and self.map is None and img.frame not in self.buffer.scans:
            img = None
        self.record.sample(t, self.pose, self.speed, control, self.phase)
        self.record.log[-1]["localization"] = self.nav.diagnostic
        if self.keyframes is not None:
            self.keyframes.add(img, fix, imu, xyz, self.record)
        return img

    def observe(self, t, pose, xyz):
        if self.map is None:
            self.buffer.scan(t, pose, xyz)
        else:
            self.map.add(t, pose, returns(xyz, self.vehicle, self.params["occupancy"]))

    def sensors_ready(self):
        self.inhibit = inhibit_reason(self.bus, self.params)
        if (
            "localization" in self.params
            and self.nav.sigma > self.params["localization"]["limit_sigma_m"]
        ):
            self.inhibit = "LOCALIZATION_UNRELIABLE"
        return self.inhibit is None

    def search(self):
        for _ in range(self.params["localization"]["calibration_frames"]):
            self.tick()
        start = self.pose
        # 零距离模式保持制动，只从停车处积累同步观测。
        stopping = self.search_m == 0
        stable = 0
        for _ in range(240):
            if not stopping and not self.sensors_ready():
                self.tick()
                raise RuntimeError(self.inhibit or "SENSOR_FAULT")
            err = self.speed_mps - self.speed
            offset = local(self.pose, start)
            img = (
                self.tick()
                if stopping
                else self.tick(
                    steer=float(
                        np.clip(-1.7 * offset[2] - 0.65 * offset[1], -0.15, 0.15)
                    ),
                    throttle=float(np.clip(0.15 + 0.32 * err, 0.02, 0.35)),
                    brake=float(np.clip(-0.22 * (err + 0.42), 0, 0.25)),
                )
            )
            self.buffer.image(img)
            # 以停车位置定义历史采集距离，给细化后的物理积分预留实测制动距离。
            reserve = self.speed**2 / (
                2 * self.params["tracking"]["approach_brake_mps2"]
            )
            stopping |= bool(local(self.pose, start)[0] + reserve >= self.search_m)
            stable = stable + 1 if stopping and self.speed < 0.025 else 0
            if stable >= (35 if self.search_m == 0 else 23):
                break
        else:
            raise RuntimeError("搜位超时")
        before = perf_counter()
        if self.bus is not None:
            self.buffer.echoes = {
                k: v
                for k, v in self.buffer.echoes.items()
                if self.bus.latest("uss/" + k) is not None
            }
        self.map = self.buffer.freeze(self.pose.copy())
        cells = self.map.cells(self.t)
        fusion_s = perf_counter() - before
        self.record.map_evidence(self.map, cells, self.t)
        raw = getattr(self.map, "measured", self.map.base)
        self.record.save(
            "mapping",
            dict(
                mode="stationary" if self.search_m == 0 else "history",
                fusion_s=fusion_s,
                frames=len(self.buffer.rows),
                raw_free=int((raw == 1).sum()),
                inferred=int(((raw == 0) & (cells == 1)).sum()),
                unknown=int((cells == 0).sum()),
            ),
        )
        self.record.save(
            "activation",
            dict(
                origin=self.pose.tolist(),
                distance_m=float(np.linalg.norm(local(self.pose, start)[:2])),
            ),
        )
        self.slots, elapsed = self.estimator(
            self.buffer.rows, self.buffer.views, self.buffer.sensor.grid, self.params
        )
        finalize(self.slots, self.buffer, self.pose, self.map, self.params)
        self.record.search(self.buffer, self.slots, elapsed, cells)

    def rear(self):
        return rear_pose(self.pose, self.map.origin, self.vehicle)

    def plan(self, start=None):
        p = self.params
        from apa.runtime.selection import options, request_target
        from apa.planning.target import select

        snapshot = self.map.snapshot(self.t)
        if self.locked:
            self.record.replan_input(self.t, snapshot, start)
        parking = options(p, snapshot.risk)
        if not self.locked:
            self.request = request_target(self, parking, snapshot.cells, start)
            self.observed = self.slots
            self.slots = select(self.slots, self.request)
            self.record.save(
                "selection",
                dict(
                    request=self.request,
                    candidates=[s["track_id"] for s in self.slots],
                ),
            )
            self.locked = True
        parking["observed"] = self.observed
        parking["aisle"] = p["aisle"]
        choice = self.record.timed_plan(
            self.planner,
            self.slots,
            snapshot.cells,
            self.map.grid,
            self.vehicle,
            parking,
            p["search"],
            p["tracking"],
            start,
        )

        if getattr(self, "bus", None) is not None:
            self.plan_id += 1
            self.stamp = self.bus.stamp(
                self.map.version, self.plan_id, self.poses.version
            )
            if not self.sensors_ready():
                self.record.save("inhibit", dict(reason=self.inhibit, frame=self.t))
                return None
        return choice

    def run(self):
        self.search()
        choice = self.plan()
        if not choice:
            return self.record.stop(
                getattr(self, "inhibit", None)
                or (
                    "NO_FEASIBLE_PATH"
                    if any(s["occupancy"] == "free" for s in self.slots)
                    else "NO_TARGET"
                ),
                self,
            )
        self.event("PLAN")
        tracker = self.tracker_factory(self)
        budget = self.params["tracking"]["max_replans"]
        for attempt in range(budget + 1):
            _, key, plan, slot, goal, mask = choice
            self.slots = [slot]
            self.record.target(self, plan, slot)
            self.event("TARGET_" + str(key))
            if tracker.execute(plan, mask, attempt):
                break
            if not tracker.wait(mask):
                reason = (
                    "BLOCKED"
                    if self.inhibit in (None, "NEAR_OBSTACLE")
                    else self.inhibit
                )
                return self.record.stop(reason, self)
            # 仅停稳、连续净空且传感器有效时重新求解，保持原车位锁定。
            if attempt >= budget:
                return self.record.stop("REPLAN_LIMIT", self)
            self.event("REPLAN")
            choice = self.plan(self.rear())
            if not choice:
                return self.record.stop(self.inhibit or "NO_FEASIBLE_PATH", self)
        self.event("PARKED")
        self.phase = "PARKED"
        for _ in range(16):
            tracker.step()
        self.record.finish(self, slot, goal)
