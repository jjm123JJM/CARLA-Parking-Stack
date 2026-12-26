"""运行证据与回放输出。真值只由记录器和离线评分读取。"""
import time
import numpy as np
from apa.storage import write_json
from apa.evaluation.online import finish, hold_video


class Recorder:
    def __init__(self, out, live, dt):
        self.out, self.live, self.dt = out, live, dt
        self.log, self.truth, self.events = [], [], []
        self.times, self.decisions = [], []
        self.paths, self.maps = {}, {}

    def save(self, name, value):
        write_json(self.out / (name + ".json"), value)

    def event(self, name, t):
        self.events.append(dict(frame=t, name=name))
        print(name, t, flush=True)

    def collision(self, hits):
        self.save("collision", hits)

    def sample(self, t, pose, speed, control, phase):
        self.log.append(
            dict(frame=t, pose=pose.tolist(), speed=speed, control=control, phase=phase)
        )
        a = self.live.car.get_transform()
        self.truth.append([a.location.x, a.location.y, np.radians(a.rotation.yaw)])

    def search(self, buffer, slots, elapsed, cells):
        self.start = len(self.log) - 1
        if elapsed is not None:
            self.save("refinement_s", elapsed)
        self.save("candidates", slots)
        self.save("slots", buffer.rows)
        np.save(self.out / "map.npy", cells)
        np.savez_compressed(
            self.out / "views.npz",
            bgr=[a for a, _ in buffer.views],
            valid=[b for _, b in buffer.views],
        )
        buffer.views.clear()

    def timed_plan(self, planner, *args):
        before = time.perf_counter()
        choice, reasons = planner(*args)
        self.times.append(time.perf_counter() - before)
        self.decisions.append({str(k): v for k, v in reasons.items()})
        self.save("decisions", self.decisions)
        self.save("planning", self.times)
        return choice

    def target(self, m, plan, slot):
        self.paths[m.t] = (plan, slot)
        self.maps[m.t] = m.map.cells(m.t)

    def stop(self, reason, m):
        self.event(reason, m.t)
        self.save("telemetry", dict(log=self.log, truth=self.truth, slot=None))
        self.save(
            "summary",
            dict(
                status=reason,
                events=self.events,
                collisions=self.live.hits,
                speed_end=m.speed,
                seconds=(len(self.log) - 1) * self.dt,
            ),
        )
        if reason == "BLOCKED":
            hold_video(self.out, self.live, self.log, self.dt)

    def finish(self, m, slot, goal):
        finish(
            self.out,
            self.live,
            self.log,
            np.array(self.truth),
            self.start,
            self.events,
            self.maps,
            self.paths,
            slot,
            m.vehicle,
            goal,
            m.speed,
            m.buffer.rows,
            self.dt,
        )
