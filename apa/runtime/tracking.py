"""换挡、跟踪和受阻停车。执行器只用近期回波判定扫掠区是否可用。"""
import numpy as np
import cv2
from apa.runtime.driver import Interrupt
from apa.control import ticks, limited, exceeded, settled, TrackingState


def renew(m, mask):
    stamp = m.stamp
    if stamp.plan_id != m.plan_id or stamp.issued > m.bus.clock:
        return False
    if stamp.valid(m.map.version, m.bus.clock):
        return True
    if m.poses.version <= stamp.pose_version or not m.sensors_ready():
        return False
    if np.any(m.map.cells(m.t)[mask] != 1):
        return False
    m.stamp = m.bus.stamp(m.map.version, m.plan_id, m.poses.version)
    return True


class Tracker:
    def __init__(self, mission):
        self.m = mission
        self.base = mission.t
        self.p = mission.params["tracking"]
        self.steer = float(mission.record.log[-1]["control"].get("steer", 0))

    def step(self, **control):
        m = self.m
        self.steer = limited(control.get("steer", 0), self.steer, self.p)
        control["steer"] = self.steer
        m.tick(reverse=self.reverse, **control)
        if (m.t - self.base) % 5 == 0:
            m.record.maps[m.t] = m.map.cells(m.t)

    def brake(self):
        if getattr(self.m, "inhibit", None):
            self.m.record.log[-1]["inhibit"] = self.m.inhibit
        if self.m.driver:
            self.m.driver.clear = 0
        self.m.event("BRAKE")
        self.m.phase = "BRAKE"
        return False

    def interrupted(self):
        m = self.m
        if m.driver:
            m.driver.reverse = self.reverse
            m.driver.poll(m, m.phase)
            if m.driver.paused:
                m.event("PAUSE")
                return True
        return False

    def execute(self, plan, mask, attempt):
        m = self.m
        if getattr(m, "bus", None) is not None and not m.stamp.valid(
            m.map.version, m.bus.clock
        ):
            raise RuntimeError("规划已过期")
        self.watch = cv2.dilate(
            mask.astype(np.uint8), np.ones((31, 31), np.uint8)
        ).astype(bool)
        self.novel = (
            cv2.dilate((m.map.base == 2).astype(np.uint8), np.ones((9, 9), np.uint8))
            == 0
        )
        for j, part in enumerate(plan):
            self.reverse = part["direction"] < 0
            m.phase = "SHIFT"
            if m.speed > self.p["shift_max_mps"]:
                raise RuntimeError("尚未停车")
            initial = m.controller(part, m.rear(), m.speed, self.p)
            for _ in range(ticks(self.p, "shift_s")):
                if self.interrupted():
                    m.event("SHIFT_ABORT")
                    return self.brake()
                self.step(steer=initial.state.steer)
            m.phase = "REVERSE" if self.reverse else "FORWARD"
            m.event(m.phase)
            previous = TrackingState(initial.state.progress, m.speed, self.steer)
            for _ in range(ticks(self.p, "segment_timeout_s")):
                if self.interrupted():
                    return self.brake()
                ready = m.sensors_ready()
                if not ready and m.driver and m.inhibit != "NEAR_OBSTACLE":
                    m.record.log[-1]["inhibit"] = m.inhibit
                    raise Interrupt(m.inhibit)
                if not ready or np.any(mask & m.map.active(m.t)):
                    return self.brake()
                if getattr(m, "bus", None) is not None:
                    # 换挡可能超过有效期。必须有更新的位姿、传感器及完整扫掠复核。
                    if not renew(m, mask):
                        return self.brake()
                cmd = m.controller(part, m.rear(), m.speed, self.p, previous)
                previous = cmd.state
                diag = cmd.diagnostics
                if exceeded(cmd, self.p):
                    raise RuntimeError("跟踪超限")
                if settled(cmd, self.p):
                    break
                if not j and not self.reverse:
                    m.intervention.trigger(m, cmd.state.progress)
                self.step(**cmd.actuation)
                m.record.log[-1].update(
                    requested_steer=diag["requested_steer"],
                    lateral=diag["lateral"],
                    remaining=diag["remaining"],
                    desired_mps=diag["desired"],
                    raw_remaining=float(part["s"][-1] - diag["raw_progress"]),
                )
                hits = int(np.count_nonzero(mask & m.map.active(m.t)))
                if hits:
                    m.record.log[-1]["blocked_cells"] = hits
                    return self.brake()
            else:
                raise RuntimeError("跟踪超时")
            for _ in range(ticks(self.p, "settle_s")):
                if self.interrupted():
                    return self.brake()
                self.step()
        return True

    def wait(self, mask):
        m = self.m
        clear = 0
        stopped_at = None
        waiting = paused = 0
        # 与驾驶员模式一致，传感器失效后锁存原因，链路恢复不能自行重新起步。
        fault = m.inhibit if m.inhibit != "NEAR_OBSTACLE" else None
        stable = 0
        # 保留制动前后曾命中的区域。短期回波过期本身不构成清空证据。
        region = mask | (self.watch & self.novel)
        since = m.t - m.map.recent_ticks
        while waiting < ticks(self.p, "hold_s"):
            if m.driver:
                was = m.driver.paused
                state = "PAUSED" if was and m.phase == "HOLD" else m.phase
                if m.driver.poll(m, state):
                    m.event("RESUME")
                if not was and m.driver.paused:
                    m.event("PAUSE")
                if m.driver.paused:
                    paused += 1
                    if paused >= ticks(m.driver.p, "pause_s"):
                        raise Interrupt("PAUSE_TIMEOUT")
                else:
                    waiting += 1
            else:
                waiting += 1
            self.step()
            if m.driver:
                m.record.log[-1]["paused"] = m.driver.paused
            if m.speed < self.p["hold_stop_mps"] and m.phase == "BRAKE":
                m.phase = "HOLD"
                m.event("STOP")
                stopped_at = m.t
            m.intervention.update(m.t)
            ready = m.sensors_ready()
            if m.driver and not ready and m.inhibit != "NEAR_OBSTACLE":
                m.record.log[-1]["inhibit"] = m.inhibit
                raise Interrupt(m.inhibit)
            if not ready and m.inhibit != "NEAR_OBSTACLE":
                fault = m.inhibit
            if fault:
                m.inhibit = fault
                ready = False
            hits = int(np.count_nonzero(region & m.map.active(m.t)))
            unknown = m.map.unconfirmed(region, since, m.t)
            # 等待时间从停车后下一完整周期开始，任何故障、移动或障碍均重新计数。
            ok = (
                ready
                and not hits
                and not unknown
                and m.speed < self.p["hold_stop_mps"]
                and stopped_at is not None
                and stopped_at < m.t
            )
            clear = clear + 1 if ok else 0
            m.record.log[-1].update(
                watch_hits=hits,
                watch_unknown=unknown,
                inhibit=m.inhibit,
                clear_ticks=clear,
            )
            stable = stable + 1 if fault and m.speed < self.p["stop_mps"] else 0
            if stable >= ticks(self.p, "settle_s"):
                return False
            if m.driver:
                m.driver.clear = clear
                if m.driver.paused:
                    continue
            if clear >= ticks(self.p, "clear_s"):
                return True
        if m.speed < self.p["hold_stop_mps"]:
            return False
        raise RuntimeError("受阻制动超时，未停稳")
