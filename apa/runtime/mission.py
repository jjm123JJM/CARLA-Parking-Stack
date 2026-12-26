"""在线任务调度。仿真对象、标注与评分不进入规划接口。"""
import numpy as np
from apa.mapping.grid import returns
from apa.localization import local, rear_pose
from apa.runtime.observations import SearchBuffer
from apa.runtime.tracking import Tracker
from apa.planning.online import choose
from apa.control import command
from apa.perception.refine import estimate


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
        self.tracker_factory = tracker_factory
        self.phase = "SEARCH"
        self.map = None

    def event(self, name):
        self.record.event(name, self.t)

    def tick(self, **control):
        t, fix, imu, xyz = self.live.tick(**control)
        self.t = t
        self.pose, self.speed = self.nav.update(fix, imu)
        if self.live.hits:
            self.record.collision(self.live.hits)
            raise RuntimeError("collision")
        if self.speed > 2.5:
            raise RuntimeError("overspeed")
        img = self.live.image(t)
        if self.map is None:
            self.buffer.scan(t, self.pose, xyz)
        else:
            self.map.add(
                t, self.pose, returns(xyz, self.vehicle, self.params["occupancy"])
            )
        self.record.sample(t, self.pose, self.speed, control, self.phase)
        return img

    def search(self):
        for _ in range(18):
            self.tick()
        start = self.pose
        stopping = False
        stable = 0
        for _ in range(240):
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
            stopping |= bool(local(self.pose, start)[0] >= self.search_m)
            stable = stable + 1 if stopping and self.speed < 0.025 else 0
            if stable >= 23:
                break
        else:
            raise RuntimeError("搜位超时")
        self.map = self.buffer.freeze(self.pose.copy())
        self.slots, elapsed = self.estimator(
            self.buffer.rows, self.buffer.views, self.buffer.sensor.grid, self.params
        )
        self.record.search(self.buffer, self.slots, elapsed, self.map.cells(self.t))

    def rear(self):
        return rear_pose(self.pose, self.map.origin, self.vehicle)

    def plan(self, start=None):
        p = self.params
        parking = dict(
            p["parking"], risk_weight=p.get("robust", {}).get("risk_weight", 0)
        )
        return self.record.timed_plan(
            self.planner,
            self.slots,
            self.map.cells(self.t),
            self.map.grid,
            self.vehicle,
            parking,
            p["search"],
            p["tracking"],
            start,
        )

    def run(self):
        self.search()
        choice = self.plan()
        if not choice:
            return self.record.stop("NO_TARGET", self)
        self.event("PLAN")
        tracker = self.tracker_factory(self)
        for attempt in range(3):
            _, key, plan, slot, goal, mask = choice
            self.record.target(self, plan, slot)
            self.event("TARGET_" + str(key))
            if tracker.execute(plan, mask, attempt):
                break
            if not tracker.wait(mask):
                return self.record.stop("BLOCKED", self)
            self.event("REPLAN")
            choice = self.plan(self.rear())
            if not choice:
                raise RuntimeError("重规划无解，保持停车")
        else:
            raise RuntimeError("多次阻断")
        self.event("PARKED")
        self.phase = "PARKED"
        for _ in range(16):
            self.tick(reverse=True)
        self.record.finish(self, slot, goal)
