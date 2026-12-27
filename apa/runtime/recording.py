"""运行证据与回放输出。真值只由记录器和离线评分读取。"""
from apa.planning.metrics import profile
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

    def roof_evidence(self, history, origin, params):
        from apa.mapping.live import Map

        roof = Map(origin, params["tracking"]["ground_gap_m"])
        for t, pose, scan in history:
            roof.add(t, pose, scan, True)
        np.savez_compressed(self.out / "roof.npz", raw=roof.base, support=roof.support)

    def map_evidence(self, grid_map, cells, tick):
        # 规划三态图之外，保留直接回波与插值来源，供事后重建不同地图。
        raw = getattr(grid_map, "measured", grid_map.base)
        last = grid_map.last_seen
        np.savez_compressed(
            self.out / "evidence.npz",
            raw=raw,
            **grid_map.layers,
            probability=grid_map.probability,
            source=grid_map.source if grid_map.frozen or grid_map.source.any() else raw,
            inferred=(raw == 0) & (cells == 1),
            support=grid_map.support,
            age_ticks=np.where(last < 0, -1, tick - last),
        )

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
        with profile() as stats:
            choice, reasons = planner(*args)
        self.save(f"performance_{len(self.times)}", stats)
        self.times.append(stats["total_s"])
        self.decisions.append({str(k): v for k, v in reasons.items()})
        self.save("decisions", self.decisions)
        self.save("planning", self.times)
        return choice

    def target(self, m, plan, slot):
        if "search" in plan[0]:
            self.save(f"search_{m.t}", plan[0]["search"])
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
